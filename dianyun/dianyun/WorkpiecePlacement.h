#pragma once
#include "Workcell.h"
#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <gp_Pln.hxx>
#include <pcl/conversions.h>
#include <QComboBox>
#include <QMouseEvent>
#include <QSettings>
#include <functional>
#include <vtkCellPicker.h>
#include <vtkRenderWindow.h>
#include <vtkRendererCollection.h>

namespace cell {
struct Plane {
    int id;
    double area;
    Vec normal, point;
};
struct Layout {
    Pose pose = Pose::Identity();
    bool seated = true;
    int face = -1;
};
struct Placement {
    std::vector<Plane> planes;
    pcl::PointCloud<pcl::PointXYZ> vertices;
    using Box = Eigen::AlignedBox3d;
    void read(const CadModelData& model)
    {
        planes.clear();
        pcl::fromPCLPointCloud2(model.mesh->cloud,vertices);
        for (int i = 0; i < int(model.faces.size()); ++i) {
            const auto& face = model.faces[i];
            BRepAdaptor_Surface s(face);
            if (s.GetType() != GeomAbs_Plane) continue;
            GProp_GProps props;
            BRepGProp::SurfaceProperties(face,props);
            auto plane = s.Plane();
            auto n = plane.Axis().Direction();
            auto p = plane.Location();
            Vec normal(n.X(),n.Y(),n.Z());
            if (face.Orientation() == TopAbs_REVERSED) normal *= -1;
            planes.push_back({i,props.Mass(),normal,Vec(p.X(),p.Y(),p.Z())});
        }
        std::stable_sort(planes.begin(),planes.end(),[](const Plane& a,const Plane& b) {
            if (a.area != b.area) return a.area > b.area;
            return a.normal.z() < b.normal.z();
        });
    }
    Box bounds(const Pose& t) const
    {
        Box b;
        for (const auto& p : vertices) b.extend(t*p.getVector3fMap().cast<double>());
        return b;
    }
    static QString problem(const Box& b)
    {
        if (b.isEmpty() || !b.min().allFinite() || !b.max().allFinite()) return "工件几何无效";
        if (b.min().z() < -0.01) return "工件穿过台面";
        if (b.min().x() < -800.01 || b.max().x() > 800.01 ||
            b.min().y() < -500.01 || b.max().y() > 500.01) return "超出台面范围";
        if (b.min().z() < 19.99 && b.min().x() < -370 && b.max().x() > -730 &&
            b.min().y() < 180 && b.max().y() > -180) return "包围盒与安装板重叠";
        return {};
    }
    Layout align(const Plane& face,const Vec& center) const
    {
        Layout l;
        l.face = face.id;
        l.pose.linear() = Eigen::Quaterniond::FromTwoVectors(face.normal,-Vec::UnitZ()).toRotationMatrix();
        Vec delta = center-bounds(l.pose).center();
        delta.z() = -(l.pose*face.point).z();
        l.pose.pretranslate(delta);
        return l;
    }
    Layout automatic(const Vec& center) const
    {
        for (auto& f : planes) {
            auto l = align(f,center);
            if (problem(bounds(l.pose)).isEmpty()) return l;
        }
        Layout l;
        auto b = bounds(l.pose);
        Vec delta = center-b.center();
        delta.z() = -b.min().z();
        l.pose.pretranslate(delta);
        return l;
    }
};

class Editor : public QObject {
    Placement geometry;
    Layout initial, committed, draft, original;
    std::vector<Layout> history;
    QDoubleSpinBox *xyz[3], *step, *degrees, *preset[2];
    QComboBox *faces;
    QLabel *message;
    QPushButton *confirm, *adjust, *pick;
    QWidget* tools;
    vtkRenderer* scene;
    QWidget* viewport;
    bool dragging = false;
    Vec last;
    Vec presetCenter() const { return Vec(preset[0]->value(),preset[1]->value(),0); }
    Vec center() const { return geometry.bounds(draft.pose).center(); }
    Vec screenPoint(const QPoint& point)
    {
        Vec c = center();
        scene->SetWorldPoint(c.x(),c.y(),c.z(),1);
        scene->WorldToDisplay();
        double depth = scene->GetDisplayPoint()[2];
        double scale = viewport->devicePixelRatioF();
        scene->SetDisplayPoint(point.x()*scale,(viewport->height()-point.y())*scale,depth);
        scene->DisplayToWorld();
        auto p = scene->GetWorldPoint();
        return Vec(p[0],p[1],p[2])/p[3];
    }
    bool eventFilter(QObject*,QEvent* e) override
    {
        if (!active) return false;
        if (e->type() == QEvent::MouseButtonPress) {
            auto m = static_cast<QMouseEvent*>(e);
            if (m->button() != Qt::LeftButton || !(m->modifiers() & Qt::AltModifier)) return false;
            vtkNew<vtkCellPicker> picker;
            auto scale = viewport->devicePixelRatioF();
            if (!picker->Pick(m->pos().x()*scale,(viewport->height()-m->pos().y())*scale,0,scene)) return false;
            last = screenPoint(m->pos());
            history.push_back(draft);
            dragging = true;
            return true;
        }
        if (dragging && e->type() == QEvent::MouseMove) {
            auto p = screenPoint(static_cast<QMouseEvent*>(e)->pos());
            draft.pose.pretranslate(Vec(p.x()-last.x(),p.y()-last.y(),0));
            last = p;
            refresh();
            return true;
        }
        if (dragging && e->type() == QEvent::MouseButtonRelease) {
            dragging = false;
            return true;
        }
        return false;
    }
    void refresh()
    {
        auto box = geometry.bounds(draft.pose);
        auto error = Placement::problem(box);
        confirm->setEnabled(error.isEmpty());
        QString info = error;
        if (info.isEmpty()) {
            if (box.min().z() > .01) info = tr("悬空 %1 mm，请核对支撑").arg(box.min().z(),0,'f',2);
            else if (draft.face < 0) info = tr("最低点贴台，请核对支撑面");
            else info = tr("已贴台");
        }
        message->setText(info);
        for (int i = 0; i < 3; ++i) xyz[i]->setValue(box.center()[i]);
        faces->setCurrentIndex(faces->findData(draft.face));
        preview(draft,!error.isEmpty());
    }
    void change(Layout l)
    {
        history.push_back(draft);
        draft = l;
        refresh();
    }
    void move(int axis,double distance)
    {
        auto l = draft;
        l.pose.translation()[axis] += distance;
        if (axis == 2) { l.seated = false; l.face = -1; }
        change(l);
    }
    void rotate(int axis,double angle)
    {
        auto l = draft;
        Vec c = center();
        l.pose = Eigen::Translation3d(c)*Eigen::AngleAxisd(angle*rad,Vec::Unit(axis))*
            Eigen::Translation3d(-c)*draft.pose;
        if (axis != 2) l.face = -1;
        if (l.seated) l.pose.translation().z() -= geometry.bounds(l.pose).min().z();
        change(l);
    }
public:
    bool active = false, replacing = false;
    void nudgeForCheck() { move(0,180); }
    bool checkControls()
    {
        auto before = draft;
        for (int i = 0; i < 3; ++i) {
            move(i,10);
            move(i,-10);
        }
        if (!draft.pose.matrix().isApprox(before.pose.matrix())) return false;
        draft = before;
        rotate(0,90);
        if (std::abs(center().z()-30) > .001) return false;
        undo();
        if (!draft.pose.matrix().isApprox(before.pose.matrix())) return false;
        move(0,25);
        return true;
    }
    void undo()
    {
        if (!history.empty()) { draft = history.back(); history.pop_back(); refresh(); }
    }
    CadModelData pending;
    std::function<void(const Layout&,bool)> preview;
    std::function<void(bool)> finish;
    std::function<void()> editCurrent;
    const Pose& pose() const { return active ? draft.pose : committed.pose; }
    bool picking() const { return active && pick->isChecked(); }
    void choose(int id)
    {
        for (auto& plane : geometry.planes) if (plane.id == id) {
            change(geometry.align(plane,center()));
            pick->setChecked(false);
            return;
        }
        message->setText(tr("该面不是平面，请重新选面"));
    }
    void available(bool enabled,bool loaded)
    {
        adjust->setEnabled(enabled && loaded && !active);
    }
    void begin(const CadModelData& model,bool replace)
    {
        geometry.read(model);
        replacing = replace;
        if (replace) pending = model;
        original = replace ? geometry.automatic(presetCenter()) : initial;
        draft = replace ? original : committed;
        history.clear();
        faces->clear();
        for (auto& plane : geometry.planes)
            faces->addItem(tr("面 %1 · %2 mm²").arg(plane.id+1).arg(plane.area,0,'f',1),plane.id);
        active = true;
        tools->show();
        adjust->hide();
        refresh();
    }
    QString blockingReason() const
    {
        return active && !confirm->isEnabled() ? message->text() : QString();
    }
    void end(bool accept)
    {
        if (!active || (accept && !confirm->isEnabled())) return;
        if (accept) { committed = draft; initial = original; }
        active = dragging = false;
        pick->setChecked(false);
        tools->hide();
        adjust->show();
        finish(accept);
        pending = CadModelData();
        geometry = Placement();
    }
    Editor(QVBoxLayout* panel,QWidget* view,vtkRenderer* renderer)
        : QObject(panel),scene(renderer),viewport(view)
    {
        viewport->installEventFilter(this);
        auto number = [](double value,double minimum = -100000.) {
            auto spin = new QDoubleSpinBox;
            spin->setRange(minimum,100000);
            spin->setDecimals(2);
            spin->setValue(value);
            spin->setKeyboardTracking(false);
            return spin;
        };
        auto row = new QHBoxLayout;
        bool checking = QCoreApplication::arguments().contains("--offline-check");
        panel->addWidget(new QLabel(tr("导入预设 X / Y (mm)")));
        panel->addLayout(row);
        for (int i = 0; i < 2; ++i) {
            QString key = QString("placement/%1").arg(i);
            row->addWidget(preset[i] = number(checking ? (i?0:200) : QSettings("dianyun","workcell").value(key,i?0:200).toDouble()));
            if (!checking) connect(preset[i],&QDoubleSpinBox::editingFinished,this,[=] {
                QSettings("dianyun","workcell").setValue(key,preset[i]->value());
            });
        }
        panel->addWidget(adjust = new QPushButton(tr("调整当前工件")));
        connect(adjust,&QPushButton::clicked,this,[this]{editCurrent();});
        tools = new QWidget;
        panel->addWidget(tools);
        auto stack = new QVBoxLayout(tools);
        stack->setContentsMargins(0,0,0,0);
        stack->addWidget(message = new QLabel);
        message->setWordWrap(true);
        auto actions = new QGridLayout;
        stack->addLayout(actions);
        auto button = [this](QGridLayout* grid,int r,int c,QString text,auto action) {
            auto b = new QPushButton(text);
            grid->addWidget(b,r,c);
            connect(b,&QPushButton::clicked,this,action);
            return b;
        };
        confirm = button(actions,0,0,tr("确认"),[this]{end(true);});
        button(actions,0,1,tr("取消"),[this]{end(false);});
        button(actions,1,0,tr("撤销"),[this]{undo();});
        button(actions,1,1,tr("复位"),[this]{change(original);});
        stack->addWidget(faces = new QComboBox);
        faces->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
        connect(faces,qOverload<int>(&QComboBox::activated),this,[this](int i){choose(faces->itemData(i).toInt());});
        auto seating = new QGridLayout;
        stack->addLayout(seating);
        pick = button(seating,0,0,tr("Ctrl 选面"),[]{});
        pick->setCheckable(true);
        button(seating,0,1,tr("最大可用面"),[this]{change(geometry.automatic(center()));});
        button(seating,1,0,tr("重新贴台"),[this]{
            auto l = draft;
            l.pose.translation().z() -= geometry.bounds(l.pose).min().z();
            l.seated = true;
            change(l);
        });
        button(seating,1,1,tr("移至预设"),[this]{
            auto l = draft;
            Vec delta = presetCenter()-center();
            delta.z() = 0;
            l.pose.pretranslate(delta);
            change(l);
        });
        stack->addWidget(new QLabel(tr("中心坐标 (mm) · Alt 拖动平移")));
        auto grid = new QGridLayout;
        stack->addLayout(grid);
        grid->addWidget(new QLabel(tr("步长")),0,0);
        grid->addWidget(step = number(10,.01),0,1,1,2);
        grid->addWidget(new QLabel(tr("角度")),4,0);
        grid->addWidget(degrees = number(90,.01),4,1,1,2);
        for (int i = 0; i < 3; ++i) {
            QString axis = QString("XYZ").mid(i,1);
            grid->addWidget(xyz[i] = number(0),i+1,1);
            connect(xyz[i],&QDoubleSpinBox::editingFinished,this,[=]{
                double delta = xyz[i]->value()-center()[i];
                if (active && std::abs(delta) > .005) move(i,delta);
            });
            for (int sign : {-1,1}) {
                QString label = axis + (sign < 0 ? "−" : "+");
                button(grid,i+1,1+sign,label,[=]{move(i,sign*step->value());});
                button(grid,i+5,1+sign,label,[=]{rotate(i,sign*degrees->value());});
            }
            button(grid,i+5,1,axis+" 180°",[=]{rotate(i,180);});
        }
        tools->hide();
    }
};
}
