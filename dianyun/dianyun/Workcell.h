#pragma once
#include "StepModelLoader.h"
#include <QCheckBox>
#include <QCoreApplication>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFormLayout>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>
#include <QXmlStreamReader>
#include <vtkActor.h>
#include <vtkAxesActor.h>
#include <vtkMatrix4x4.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderer.h>
#include <vtkSTLReader.h>
#include <vtkSphereSource.h>
#include <Eigen/Geometry>
#include <Eigen/Cholesky>
#include <QSignalBlocker>
#include <QTimer>
#include <functional>
#include <vtkGenericOpenGLRenderWindow.h>
#include <array>

namespace cell {
using Pose = Eigen::Isometry3d;
using Vec = Eigen::Vector3d;
constexpr double rad = 0.017453292519943295;
inline void place(vtkProp3D* actor, const Pose& pose, double unit = 1)
{
    vtkNew<vtkMatrix4x4> matrix;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 4; ++c)
            matrix->SetElement(r,c, pose.matrix()(r,c) * (c == 3 ? 1 : unit));
    actor->SetUserMatrix(matrix);
}
// QVTK caches the last rendered frame. Changing an actor alone does not repaint it.
inline void redraw(pcl::visualization::PCLVisualizer* viewer)
{
    auto window = viewer->getRenderWindow();
    auto gl = vtkGenericOpenGLRenderWindow::SafeDownCast(window);
    if (gl && gl->GetReadyForRendering()) gl->Render();
}
using Axes = Eigen::Matrix<double,6,1>;
struct Joint {
    Pose origin = Pose::Identity();
    Vec axis = Vec::UnitZ();
    double low = 0, high = 0;
};
inline Vec triple(QString value)
{
    auto v = value.simplified().split(' ');
    return Vec(v.value(0).toDouble(),v.value(1).toDouble(),v.value(2).toDouble());
}

// The bundled FR10 has a serial chain, with a fixed flange after j6.
struct Robot {
    std::array<Joint,7> joints;
    QStringList files;
    bool read(QFile& file)
    {
        if (!file.open(QIODevice::ReadOnly)) return false;
        QXmlStreamReader xml(&file);
        int index = -1;
        bool collision = false;
        QString parent, child = "base_link";
        while (!xml.atEnd()) {
            xml.readNext();
            auto tag = xml.name();
            if (xml.isEndElement() && tag == "collision") collision = false;
            if (!xml.isStartElement()) continue;
            auto a = xml.attributes();
            if (tag == "collision") collision = true;
            if (collision && tag == "mesh")
                files << a.value("filename").toString().replace("package://","");
            if (tag != "joint" || a.value("name") == "world") continue;
            if (++index >= 7) return false;
            auto& j = joints[index];
            QString previous = child;
            while (xml.readNextStartElement()) {
                auto b = xml.attributes();
                if (xml.name() == "parent") parent = b.value("link").toString();
                if (xml.name() == "child") child = b.value("link").toString();
                if (xml.name() == "origin") {
                    j.origin.translation() = 1000 * triple(b.value("xyz").toString());
                    auto rpy = triple(b.value("rpy").toString());
                    for (int k = 2; k >= 0; --k)
                        j.origin.rotate(Eigen::AngleAxisd(rpy[k], Vec::Unit(k)));
                }
                if (xml.name() == "axis") j.axis = triple(b.value("xyz").toString()).normalized();
                if (xml.name() == "limit") {
                    j.low = b.value("lower").toDouble();
                    j.high = b.value("upper").toDouble();
                }
                xml.skipCurrentElement();
            }
            if (parent != previous || child.isEmpty() ||
                (index < 6 && (j.low >= j.high || j.axis.norm() < 0.99))) return false;
        }
        return !xml.hasError() && files.size() == 7 && index == 6 && child == "tool_Link";
    }
    Pose forward(const Axes& q, std::array<Pose,6>* frames=nullptr) const
    {
        Pose t = Pose::Identity();
        t.translation() = Vec(-550,0,20);
        for (int i=0;i<6;++i) {
            t = t*joints[i].origin;
            if (frames) (*frames)[i]=t;
            t.rotate(Eigen::AngleAxisd(q[i],joints[i].axis));
        }
        return tip(t*joints[6].origin);
    }
    // Damped least squares. Express angular error in equivalent mm at 200 mm.
    bool solve(const Pose& goal, Axes& seed) const
    {
        Axes q=seed;
        for (int iteration=0;iteration<120;++iteration) {
            std::array<Pose,6> frames;
            Pose current=forward(q,&frames);
            Eigen::AngleAxisd delta(goal.linear()*current.linear().transpose());
            Axes error;
            error.head<3>()=goal.translation()-current.translation();
            error.tail<3>()=200*delta.angle()*delta.axis();
            if (!error.allFinite()) return false;
            if (error.norm()<.02) { seed=q; return true; }
            Eigen::Matrix<double,6,6> J;
            for (int i=0;i<6;++i) {
                Vec axis=frames[i].linear()*joints[i].axis;
                J.col(i).head<3>()=axis.cross(current.translation()-frames[i].translation());
                J.col(i).tail<3>()=200*axis;
            }
            Eigen::Matrix<double,6,6> system=J.transpose()*J;
            system.diagonal().array()+=4;
            Axes step=system.ldlt().solve(J.transpose()*error);
            q+=step/std::max(1.,step.cwiseAbs().maxCoeff()/.16);
            for (int i=0;i<6;++i)
                q[i]=std::clamp(q[i],joints[i].low,joints[i].high);
        }
        return false;
    }
    static Pose tip(Pose flange) { return flange.translate(Vec(-0.065,-0.103,250)); }
};

class Workcell : public QObject {
    using Viewer = pcl::visualization::PCLVisualizer;
    Viewer::Ptr viewer;
    vtkRenderer* scene;
    Robot robot;
    std::array<QDoubleSpinBox*,6> angles{};
    std::array<QCheckBox*,4> shown{};
    std::array<vtkSmartPointer<vtkActor>,8> links;
    vtkSmartPointer<vtkAxesActor> axes = vtkSmartPointer<vtkAxesActor>::New();
    vtkSmartPointer<vtkActor> tcp = vtkSmartPointer<vtkActor>::New();
    QLabel* status;
    std::array<QDoubleSpinBox*,3> xyz{};
    QDoubleSpinBox* distance;
    bool targetXYZ(Vec position)
    {
        if (!ready) return false;
        Axes q=currentAngles();
        Pose target=robot.forward(q);
        target.translation()=position;
        if (!robot.solve(target,q)) {
            status->setText(tr("当前姿态下未找到限位内的解，保留原位置"));
            return false;
        }
        if (changed) changed();
        apply(q);
        return true;
    }
    bool ready = false;
    bool framed = false;
    void refresh()
    {
        auto clouds = viewer->getCloudActorMap();
        if (clouds->count("station_table"))
            clouds->at("station_table").actor->SetVisibility(shown[0]->isChecked());
        if (!ready) return;
        Pose frame = Pose::Identity();
        frame.translation() = Vec(-550,0,20);
        for (int i = 0; i < 8; ++i) {
            if (i) frame = frame * robot.joints[i-1].origin;
            if (i && i <= 6)
                frame.rotate(Eigen::AngleAxisd(angles[i-1]->value()*rad,robot.joints[i-1].axis));
            place(links[i],frame,i == 7 ? 1 : 1000);
            links[i]->SetVisibility(shown[i == 7 ? 2 : 1]->isChecked());
        }
        auto target = Robot::tip(frame);
        place(axes,target);
        place(tcp,target);
        axes->SetVisibility(shown[3]->isChecked());
        tcp->SetVisibility(shown[3]->isChecked());
        auto p = target.translation();
        for (int i=0;i<3;++i) xyz[i]->setValue(p[i]);
        status->setText(tr("离线预览 · 未检查碰撞\nTCP (mm)\n%1, %2, %3")
            .arg(p.x(),0,'f',1).arg(p.y(),0,'f',1).arg(p.z(),0,'f',1));
        scene->ResetCameraClippingRange();
        redraw(viewer.get());
    }
    void load()
    {
        QDir root(QCoreApplication::applicationDirPath()+"/models");
        if (!root.exists()) root = QDir(QCoreApplication::applicationDirPath()+"/../../models");
        QString path = root.filePath("workcell/WeldingTable.step");
        CadModelData table;
        QString error;
        auto fail = [&] {
            status->setText(tr("加载失败，保留原场景\n%1\n%2").arg(path,error));
        };
        if (!StepModelLoader().load(path,table,error)) return fail();
        path = root.filePath("frcobot_description/urdf/fr10v6_no_tool_mesh.urdf");
        QFile file(path);
        Robot next;
        if (!next.read(file)) return fail();
        next.files << "tcp250/TCP250.stl";
        decltype(links) meshes;
        for (int i = 0; i < 8; ++i) {
            path = root.filePath(next.files[i]);
            if (!QFile::exists(path)) return fail();
            vtkNew<vtkSTLReader> reader;
            reader->SetFileName(path.toUtf8().constData());
            reader->Update();
            if (!reader->GetOutput()->GetNumberOfPoints()) return fail();
            vtkNew<vtkPolyDataMapper> mapper;
            mapper->SetInputData(reader->GetOutput());
            auto actor = vtkSmartPointer<vtkActor>::New();
            actor->SetMapper(mapper);
            actor->PickableOff();
            if (i == 7) actor->GetProperty()->SetColor(.84,.55,.23);
            else if (i%2) actor->GetProperty()->SetColor(.25,.53,.74);
            else actor->GetProperty()->SetColor(.78,.81,.84);
            meshes[i] = actor;
        }
        if (changed) changed();
        ready = false;
        viewer->removePolygonMesh("station_table");
        viewer->addPolygonMesh(*table.mesh,"station_table");
        auto clouds = viewer->getCloudActorMap();
        if (!clouds->count("station_table")) return fail();
        auto base = clouds->at("station_table").actor;
        base->PickableOff();
        base->GetProperty()->SetColor(.38,.42,.46);
        robot = next;
        for (int i = 0; i < 8; ++i) {
            if (links[i]) scene->RemoveActor(links[i]);
            links[i] = meshes[i];
            scene->AddActor(links[i]);
            if (i < 6) {
                angles[i]->setRange(std::ceil(robot.joints[i].low/rad*10)/10,
                                    std::floor(robot.joints[i].high/rad*10)/10);
                angles[i]->setEnabled(true);
            }
        }
        ready = true;
        refresh();
        if (!framed) {
            viewer->setCameraPosition(1800,-2500,1550,0,0,150,0,0,1);
            scene->ResetCamera();
            framed = true;
        }
    }
public:
    std::function<void()> changed;
    const Robot& model() const { return robot; }
    bool loaded() const { return ready; }
    vtkActor* mesh(int i) const { return links[i]; }
    Axes currentAngles() const
    {
        Axes q;
        for(int i=0;i<6;++i) q[i]=angles[i]->value()*rad;
        return q;
    }
    void apply(const Axes& q)
    {
        for(int i=0;i<6;++i) {
            QSignalBlocker block(angles[i]);
            angles[i]->setValue(q[i]/rad);
        }
        refresh();
    }
    Workcell(Viewer::Ptr v, QVBoxLayout* panel)
        : QObject(panel), viewer(v), scene(v->getRenderWindow()->GetRenderers()->GetFirstRenderer())
    {
        QStringList names{tr("工作台"),tr("FR10 机械臂"),tr("TCP250 焊枪"),tr("TCP 与坐标轴")};
        auto checks = new QGridLayout;
        panel->addLayout(checks);
        for (int i = 0; i < 4; ++i) {
            shown[i] = new QCheckBox(names[i]);
            shown[i]->setChecked(true);
            checks->addWidget(shown[i],i/2,i%2);
            connect(shown[i],&QCheckBox::toggled,this,[this]{refresh();});
        }
        panel->addWidget(new QLabel(tr("离线关节预览（°）")));
        auto form = new QFormLayout;
        panel->addLayout(form);
        const std::array<double,6> start{10,-105,-90,-75,90,0};
        for (int i = 0; i < 6; ++i) {
            auto spin = angles[i] = new QDoubleSpinBox;
            spin->setObjectName(QString("joint%1").arg(i));
            spin->setDecimals(5);
            spin->setKeyboardTracking(false);
            spin->setRange(-360,360);
            spin->setValue(start[i]);
            spin->setEnabled(false);
            form->addRow(QString("J%1").arg(i+1),spin);
            connect(spin,qOverload<double>(&QDoubleSpinBox::valueChanged),this,[this]{ if(changed) changed(); refresh(); });
        }
        panel->addWidget(new QLabel(tr("TCP 世界坐标 (mm) · 保持姿态")));
        auto controls = new QGridLayout;
        panel->addLayout(controls);
        distance = new QDoubleSpinBox;
        distance->setRange(.01,500);
        distance->setValue(10);
        controls->addWidget(new QLabel(tr("步长")),0,0);
        controls->addWidget(distance,0,1,1,2);
        for(int i=0;i<3;++i) {
            xyz[i]=new QDoubleSpinBox;
            xyz[i]->setRange(-3000,3000);
            xyz[i]->setObjectName(QString("tcp%1").arg(i));
            controls->addWidget(xyz[i],i+1,1);
            for(int sign : {-1,1}) {
                auto jog=new QPushButton(QString("XYZ").mid(i,1)+(sign<0?"−":"+"));
                controls->addWidget(jog,i+1,1+sign);
                connect(jog,&QPushButton::clicked,this,[=]{
                    if (!ready) return;
                    Vec p=robot.forward(currentAngles()).translation();
                    p[i]+=sign*distance->value();
                    targetXYZ(p);
                });
            }
        }
        auto go=new QPushButton(tr("预览目标 XYZ"));
        auto targetButtons=new QHBoxLayout;
        auto restore=new QPushButton(tr("恢复初始姿态"));
        targetButtons->addWidget(go);
        targetButtons->addWidget(restore);
        controls->addLayout(targetButtons,4,0,1,3);
        connect(restore,&QPushButton::clicked,this,[this,start]{
            if (!ready) return;
            if (changed) changed();
            Axes q;
            for(int i=0;i<6;++i) q[i]=start[i]*rad;
            apply(q);
        });
        connect(go,&QPushButton::clicked,this,[this]{
            targetXYZ(Vec(xyz[0]->value(),xyz[1]->value(),xyz[2]->value()));
        });
        panel->addWidget(status = new QLabel);
        status->setWordWrap(true);
        auto reload = new QPushButton(tr("重新加载模型"));
        panel->addWidget(reload);
        connect(reload,&QPushButton::clicked,this,[this]{load();});
        vtkNew<vtkSphereSource> ball;
        ball->SetRadius(6);
        vtkNew<vtkPolyDataMapper> mapper;
        mapper->SetInputConnection(ball->GetOutputPort());
        tcp->SetMapper(mapper);
        tcp->GetProperty()->SetColor(1,.35,.15);
        axes->SetTotalLength(85,85,85);
        axes->AxisLabelsOff();
        for (vtkProp3D* marker : std::array<vtkProp3D*,2>{tcp.GetPointer(),axes.GetPointer()}) {
            marker->PickableOff();
            marker->VisibilityOff();
            scene->AddActor(marker);
        }
        load();
        if (QCoreApplication::arguments().contains("--offline-check")) {
            Pose zero = Pose::Identity();
            bool ok = ready && Robot::tip(zero).translation().isApprox(Vec(-.065,-.103,250));
            zero.rotate(Eigen::AngleAxisd(90*rad,Vec::UnitY()));
            ok &= Robot::tip(zero).translation().isApprox(Vec(250,-.103,.065),1e-8);
            if (ready) {
                Axes initial=currentAngles();
                auto ref=robot.forward(initial);
                for (int i=0;i<3;++i) {
                    Vec point=ref.translation()+10*Vec::Unit(i);
                    ok &= targetXYZ(point);
                    Pose actual=robot.forward(currentAngles());
                    ok &= (actual.translation()-point).norm()<.03 && (actual.linear()-ref.linear()).norm()<.001;
                }
                auto valid=currentAngles();
                ok &= !targetXYZ(Vec(3000,3000,3000)) && valid.isApprox(currentAngles());
                apply(initial);
                auto before = tcp->GetMatrix()->GetElement(1,3);
                angles[0]->setValue(20);
                ok &= std::abs(tcp->GetMatrix()->GetElement(1,3)-before)>1;
                angles[0]->setValue(start[0]);
                shown[0]->setChecked(false);
                ok &= !viewer->getCloudActorMap()->at("station_table").actor->GetVisibility();
                shown[0]->setChecked(true);
                load();
                ok &= ready && status->text().contains("TCP");
            }
            QCoreApplication::instance()->setProperty("stationCheck",ok);
        }
    }
};
}
