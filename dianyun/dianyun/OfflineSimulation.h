#pragma once
#include "WeldRouteOptimizer.h"
#include <QProgressDialog>
#include <QApplication>
#include <QListWidget>
#include <QElapsedTimer>
#include <QSlider>
#include <QSet>
#include <QMenu>
#include <QTextBrowser>
#include <QScrollBar>
#include <QTabWidget>
#include <QComboBox>
#include <vtkCellArray.h>
#include <vtkPoints.h>

namespace cell {
class Simulation : public QObject {
    Workcell* station;
    pcl::visualization::PCLVisualizer* viewer;
    vtkRenderer* scene;
    const CadModelData& part;
    const std::vector<WeldSeamData>& seams;
    std::function<Pose()> placement;
    QListWidget* jobs=new QListWidget;
    QLabel* info=new QLabel;
    QLabel* report=new QLabel;
    QTextBrowser* results;
    QLabel* anglesInfo=new QLabel;
    void publish(const QString& description,const Cost& before,const Cost& after,bool baseline) {
        QString html="<table width='97%' cellspacing='2' cellpadding='2'><tr><th align='left'>指标</th>"
            "<th>优化前</th><th>当前方案</th><th>降幅</th></tr>";
        QStringList names{"空移距离 (mm)","末端姿态变化 (°)","六轴运动量 (°)"};
        for(int i=0;i<3;++i){
            QString old=baseline?QString::number(before[i],'f',2):"—";
            QString pct=baseline && before[i]>.005 ?
                QString("%1%").arg(100.*(before[i]-after[i])/before[i],0,'f',2):"—";
            html+=QString("<tr><td>%1</td><td align='center'>%2</td><td align='center'>%3</td>"
                "<td align='center'>%4</td></tr>").arg(names[i],old,QString::number(after[i],'f',2),pct);
        }
        results->setHtml(html+"</table><p>"+description.toHtmlEscaped().replace("\n","<br>")+"</p>");
        report->setText(tr("路径已生成，详见底部“优化结果”。"));
        if (auto tabs=qobject_cast<QTabWidget*>(results->parentWidget()->parentWidget()))
            tabs->setCurrentWidget(results);
    }
    QPushButton* play=new QPushButton("播放");
    QPushButton* generate=new QPushButton("生成离线路径");
    QSlider* progress=new QSlider(Qt::Horizontal);
    QComboBox* strategy=new QComboBox;
    QComboBox* rate=new QComboBox;
    QCheckBox* fixed=new QCheckBox("固定当前姿态");
    QCheckBox* alternatives=new QCheckBox("避障试角（行走 ±25° / 自转 ±90°）");
    QCheckBox* back=new QCheckBox("返回初始 TCP");
    QDoubleSpinBox *work,*travel,*roll,*lift,*speed,*gap;
    QTimer timer;
    QElapsedTimer elapsed;
    double cursor=0;
    std::vector<Sample> samples;
    std::vector<vtkSmartPointer<vtkActor>> graphics;
    vtkSmartPointer<vtkActor> trace;
    QWidget* playback;
    QAction* simulationMenu;
    QList<QAction*> playbackActions;
    bool available=true;
    void paint(const std::vector<Sample>& points,int type,double r,double g,double b,size_t end=SIZE_MAX)
    {
        vtkNew<vtkPoints> vertices;
        vtkNew<vtkCellArray> lines;
        for(size_t i=0;i<std::min(points.size(),end);++i) {
            vertices->InsertNextPoint(points[i].point.data());
            if (!i || (type!=2 && (points[i].stage=="跟踪")!=(type==1))) continue;
            vtkIdType ids[]={vtkIdType(i-1),vtkIdType(i)};
            lines->InsertNextCell(2,ids);
        }
        vtkNew<vtkPolyData> data;
        data->SetPoints(vertices);
        data->SetLines(lines);
        vtkNew<vtkPolyDataMapper> mapper;
        mapper->SetInputData(data);
        auto actor=vtkSmartPointer<vtkActor>::New();
        actor->SetMapper(mapper);
        actor->PickableOff();
        actor->GetProperty()->SetColor(r,g,b);
        actor->GetProperty()->SetLineWidth(type==2?5:3);
        scene->AddActor(actor);
        graphics.push_back(actor);
        if (type==2) trace=actor;
    }
    void stop()
    {
        timer.stop();
        play->setText("播放");
    }
    void showFrame(int index)
    {
        if (samples.empty()) return;
        index=std::clamp(index,0,int(samples.size()-1));
        QSignalBlocker guard(progress);
        progress->setValue(index);
        const auto& f=samples[index];
        Vec p=station->model().forward(f.q).translation();
        info->setText(tr("离线 · %1 %2\n%3 / %4 s\nTCP  %5, %6, %7 mm")
            .arg(f.seam,f.stage).arg(f.time,0,'f',2).arg(samples.back().time,0,'f',2)
            .arg(p.x(),0,'f',1).arg(p.y(),0,'f',1).arg(p.z(),0,'f',1));
        QStringList joints;
        for (int i=0;i<6;++i) joints<<QString("J%1   %2°").arg(i+1).arg(f.q[i]/rad,0,'f',2);
        anglesInfo->setText(joints.join("\n"));
        if (trace) {
            scene->RemoveActor(trace);
            graphics.pop_back();
            trace=nullptr;
        }
        if(index) paint(samples,2,1,.72,.1,index+1);
        station->apply(f.q);
    }
    void toggle()
    {
        if (samples.empty()) return;
        if (timer.isActive()) return stop();
        if (progress->value()==progress->maximum()) showFrame(0);
        cursor=samples[progress->value()].time;
        elapsed.restart();
        play->setText("暂停");
        timer.start(25);
    }
    void tick()
    {
        if(samples.empty()) return stop();
        cursor+=elapsed.restart()*.001*rate->currentData().toDouble();
        auto it=std::upper_bound(samples.begin(),samples.end(),cursor,
            [](double t,const Sample& f){return t<f.time;});
        int index=int(it-samples.begin())-1;
        if (progress->value()!=index) showFrame(index);
        if (cursor>=samples.back().time) stop();
    }
    void setPlayable(bool valid)
    {
        playback->setEnabled(valid);
        for(auto action:playbackActions) action->setEnabled(valid);
    }
    void plan()
    {
        clear();
        if (!available || !station->loaded() || !part.isValid()) {
            report->setText("请先加载工作站并确认工件"); return;
        }
        Interference collisions;
        Pose transform=placement();
        if (!collisions.init(station,viewer,transform)) {
            report->setText("碰撞几何缺失，未验证"); return;
        }
        OfflinePath path(station->model(),&collisions);
        path.work=work->value(); path.travel=travel->value(); path.roll=roll->value();
        path.standoff=gap->value();
        path.clearance=lift->value(); path.speed=speed->value();
        path.fixed=fixed->isChecked(); path.returnHome=back->isChecked();
        const Axes startQ=station->currentAngles();
        bool ok=path.start(startQ);
        std::vector<Visit> tasks,original;
        const bool automatic=alternatives->isChecked() && !path.fixed &&
            travel->value()==0 && roll->value()==0;
        QString comparison;
        QStringList adjustments;
        int count=0;
        for(int i=0;i<jobs->count();++i) {
            auto item=jobs->item(i);
            if (item->checkState()!=Qt::Checked) continue;
            auto id=item->data(Qt::UserRole).toString().toStdString();
            auto found=std::find_if(seams.begin(),seams.end(),[&](const auto& s){return s.id==id;});
            if (found==seams.end()) {report->setText("焊缝已变化，请重新选择");return;}
            ++count;
            tasks.push_back({&*found,item->data(Qt::UserRole+1).toBool(),travel->value(),roll->value()});
            if (!ok) continue;
            try {
                const auto offset=path.frames.size();
                const double pos=path.maxPosition,ang=path.maxAngle;
                QString firstError;
                Vec firstPoint=Vec::Zero();

                for (double turn : {0.,-90.,90.}) {
                    for (double angle : {0.,-25.,25.}) {
                        path.frames.resize(offset);
                        path.maxPosition=pos; path.maxAngle=ang;
                        path.error.clear();
                        path.travel=automatic?angle:travel->value();
                        path.roll=automatic?turn:roll->value();
                        ok=path.add(*found,part,transform,item->data(Qt::UserRole+1).toBool());
                        if (ok) {
                            original.push_back({&*found,tasks.back().reverse,path.travel,path.roll});
                            if (automatic && (turn!=0 || angle!=0))
                                adjustments << QString("%1 行走 %2° 自转 %3°").arg(found->name).arg(angle).arg(turn);
                            break;
                        }
                        if (firstError.isEmpty()) {
                            firstError=path.error; firstPoint=path.failed;
                        }
                        if (!automatic) break;
                    }
                    if (ok || !automatic) break;
                }
                if (!ok) {
                    path.error=firstError; path.failed=firstPoint;
                    path.frames.resize(offset);
                }
            }
            catch(const Standard_Failure&) { ok=path.fail("曲面求值失败",path.frames.back().point); }
        }
        if (ok && !count) { report->setText("请勾选焊缝"); return; }
        if (ok) ok=path.finish();
        const bool hasBaseline=ok && strategy->currentIndex()>0;
        const Cost baseline=hasBaseline ? measure(path) : Cost{};
        if (strategy->currentIndex()>0 && count) {
            QProgressDialog dialog("计算候选路径并复核碰撞…","取消",0,count+16,generate->window());
            dialog.setWindowModality(Qt::ApplicationModal);
            dialog.setMinimumDuration(0);
            auto progressCallback=[&](int step,int total){
                if (QCoreApplication::arguments().contains("--offline-check")) return true;
                dialog.setValue(step);
                return !dialog.wasCanceled();
            };
            WeldRouteOptimizer optimizer{part,transform,startQ,automatic,
                strategy->currentIndex()-1,progressCallback,{}};
            ok=optimizer.optimize(path,tasks,ok,original);
            if (dialog.wasCanceled()) { report->setText("已取消优化");return; }
            comparison=optimizer.summary;
            adjustments.clear();
        } else if(ok) comparison=costText(measure(path))+"\n"+describe(original);

        paint(path.frames,0,.25,.64,1);
        paint(path.frames,1,.25,1,.52);
        if (!ok) {
            vtkNew<vtkSphereSource> sphere;
            sphere->SetCenter(path.failed.data());
            sphere->SetRadius(8);
            vtkNew<vtkPolyDataMapper> mapper;
            mapper->SetInputConnection(sphere->GetOutputPort());
            auto mark=vtkSmartPointer<vtkActor>::New();
            mark->SetMapper(mapper);
            mark->GetProperty()->SetColor(1,.1,.1);
            mark->PickableOff();
            graphics.push_back(mark);
            scene->AddActor(mark);
            report->setText(path.error+QString("\nXYZ (%1, %2, %3) mm\n红点为异常位置，已禁止播放")
                .arg(path.failed.x(),0,'f',2).arg(path.failed.y(),0,'f',2).arg(path.failed.z(),0,'f',2));
            if (!comparison.isEmpty()) report->setText(report->text()+"\n"+comparison);
            if (path.error.contains("焊枪 与 工件"))
                report->setText(report->text()+"\n请核对内角空间、进枪方向及枪尖离缝距离");
            redraw(viewer);
            return;
        }
        const Cost finalCost=measure(path);
        samples=std::move(path.frames);
        report->setText(tr("%1 条焊缝 · %2 帧\n最大误差 %3 mm / %4°\n蓝色空移 · 绿色跟踪 · 黄色已走\n仅离线采样检查，不能用于实机验证")
            .arg(count).arg(samples.size()).arg(path.maxPosition,0,'f',3).arg(path.maxAngle,0,'f',4));
        report->setText(report->text()+"\n"+comparison);
        if (path.standoff>0) report->setText(report->text()+
            QString("\n枪尖离缝 %1 mm · 显示 TCP 轨迹").arg(path.standoff));
        if (!adjustments.empty()) report->setText(report->text()+"\n"+adjustments.join("\n"));
        publish(report->text(),baseline,finalCost,hasBaseline);
        setPlayable(true);
        progress->setRange(0,int(samples.size()-1));
        showFrame(0);
        simulationMenu->trigger();
    }
public:
    void runFixture(std::function<void(QString)> log)
    {
        rate->setCurrentIndex(4);
        auto configure=[](QDoubleSpinBox* box,const char* name) {
            if (qEnvironmentVariableIsSet(name)) box->setValue(qEnvironmentVariable(name).toDouble());
        };
        configure(roll,"DIANYUN_ROLL");
        configure(travel,"DIANYUN_TRAVEL");
        configure(work,"DIANYUN_WORK");
        configure(gap,"DIANYUN_GAP");
        fixed->setChecked(qEnvironmentVariableIsSet("DIANYUN_FIXED"));
        log(QString("gap %1 fixed %2 work %3 travel %4 roll %5").arg(gap->value()).arg(fixed->isChecked())
            .arg(work->value()).arg(travel->value()).arg(roll->value()));
        if (qEnvironmentVariableIsSet("DIANYUN_REVERSE"))
            for(int i=0;i<jobs->count();++i) jobs->item(i)->setData(Qt::UserRole+1,true);
        QElapsedTimer elapsedPlan;
        elapsedPlan.start();
        strategy->setCurrentIndex(qEnvironmentVariableIntValue("DIANYUN_STRATEGY"));
        const auto flips=qEnvironmentVariable("DIANYUN_FLIPS");
        for(int i=0;i<jobs->count() && i<flips.size();++i)
            jobs->item(i)->setData(Qt::UserRole+1,flips[i]=='1');
        log(strategy->currentText()+" flips "+flips);
        generate->click();
        log(QString("plan %1 ms").arg(elapsedPlan.elapsed()));
        log(samples.empty()?report->text():results->toPlainText());
        if (samples.empty()) {QCoreApplication::exit(35);return;}
        if (!results->toPlainText().contains("六轴运动量") || !playback->isVisible() ||
            anglesInfo->text().isEmpty()) {QCoreApplication::exit(42);return;}
        log(QString("duration %1 s").arg(samples.back().time));
        QSet<QString> tracked;
        for(const auto& f:samples) if (f.stage=="跟踪") tracked.insert(f.seam);
        if (tracked.size()!=jobs->count()) {QCoreApplication::exit(39);return;}
        if(!results->isVisible() || playbackActions.size()!=4) {QCoreApplication::exit(45);return;}
        play->click();
        if(!timer.isActive()) {QCoreApplication::exit(46);return;}
        play->click();
        if(timer.isActive()) {QCoreApplication::exit(47);return;}
        playbackActions[1]->trigger();
        if(progress->value()!=1) {QCoreApplication::exit(48);return;}
        progress->setValue(progress->maximum()/2);
        if(!station->currentAngles().isApprox(samples[progress->value()].q,1e-5)) {
            QCoreApplication::exit(49);return;
        }
        QApplication::processEvents();
        playback->window()->grab().save(QDir::tempPath()+"/simulation.png");
        log(QString("result horizontal overflow %1 px").arg(results->horizontalScrollBar()->maximum()));
        playbackActions[2]->trigger();
        if(progress->value()!=0) {QCoreApplication::exit(50);return;}
        log("Playback controls OK");
        play->click();
        if (!timer.isActive()) {QCoreApplication::exit(36);return;}
        auto poll=new QTimer(this);
        connect(poll,&QTimer::timeout,this,[this,poll,log,last=-1,changes=0,previous=station->currentAngles()]() mutable {
            if (samples.empty()) { QCoreApplication::exit(37); return; }
            int now=progress->value();
            if (last!=now && !previous.isApprox(station->currentAngles())) ++changes;
            if (last<0 || samples[last].stage!=samples[now].stage || samples[last].seam!=samples[now].seam)
                log(QString("%1 %2 %3").arg(now).arg(samples[now].seam,samples[now].stage));
            last=now;
            previous=station->currentAngles();
            if (timer.isActive()) return;
            poll->stop();
            log(QString("finished %1/%2, updates %3").arg(now).arg(progress->maximum()).arg(changes));
            bool ok=now==progress->maximum() && changes>1 &&
                previous.isApprox(samples.back().q,1e-5);
            playbackActions[3]->trigger();
            ok=ok && samples.empty() && !timer.isActive() && !play->isEnabled();
            QCoreApplication::exit(ok?0:38);
        });
        poll->start(40);
    }
    bool check()
    {
        if (!station->loaded() || seams.empty()) return false;
        Interference check;
        if (!check.init(station,viewer,placement())) return false;
        Axes initial=station->currentAngles();
        auto tool=station->model().forward(initial);
        Pose blocked=Pose::Identity();
        blocked.translation()=tool.translation()-Vec(50,30,20);
        check.bodies[9].set(blocked);
        if (check.check(station->model(),initial,false).isEmpty()) return false;
        check.bodies[9].set(placement());
        OfflinePath path(station->model(),&check);
        Eigen::Matrix3d basis;
        if (!path.orientation(Vec::UnitX(),Vec::UnitY(),Vec::UnitZ(),basis) ||
            !basis.col(2).isApprox(Vec(0,-1,-1).normalized())) return false;
        Vec p=station->model().forward(initial).translation();
        WeldSeamData one,two;
        one.name="A"; two.name="B";
        auto segment=[&](double x) {
            WeldSeamSegment s;
            s.start=(p+Vec(x,0,0)).cast<float>();
            s.end=(p+Vec(x+10,0,0)).cast<float>();
            return s;
        };
        one.segments.push_back(segment(0));
        one.segments.push_back(segment(25));
        two.segments.push_back(segment(50));
        if (WeldSeamService::offlineChains(one).size()!=2) return false;
        path.fixed=true;
        path.clearance=10;
        if (!path.start(initial) || !path.add(one,part,Pose::Identity(),false) ||
            !path.add(two,part,Pose::Identity(),true) || !path.finish()) {
            qWarning("%s",qPrintable(path.error));
            return false;
        }
        WeldSeamData ring;
        ring.name="闭环";
        Vec corner=p+Vec(10,10,0);
        std::array<Vec,5> square{p,p+Vec(10,0,0),corner,p+Vec(0,10,0),p};
        for(size_t i=1;i<square.size();++i) {
            WeldSeamSegment s;
            s.start=square[i-1].cast<float>();
            s.end=square[i].cast<float>();
            ring.segments.push_back(s);
        }
        OfflinePath loop(station->model(),&check);
        loop.fixed=true;
        loop.clearance=10;
        if (!loop.start(initial) || !loop.add(ring,part,Pose::Identity(),false) || !loop.finish()) return false;
        Pose unreachable=tool;
        unreachable.translation().x()=4000;
        if (loop.line(unreachable,"不可达") || loop.error.isEmpty()) return false;
        Vec n1,n2;
        const auto& seam=seams.front();
        Vec local=seam.points->front().getVector3fMap().cast<double>();
        if (!OfflinePath::normal(part.faces[seam.faceA],local,n1) ||
            !OfflinePath::normal(part.faces[seam.faceB],local,n2) ||
            !path.orientation(n1.cross(n2),n1,n2,basis)) return false;
        samples=path.frames;
        progress->setRange(0,int(samples.size()-1));
        showFrame(3);
        auto before=station->currentAngles();
        showFrame(0);
        showFrame(3);
        bool ok=before.isApprox(station->currentAngles()) &&
            (samples.back().point-p).norm()<.01 && path.maxPosition<.03;
        showFrame(0);
        clear();
        return ok && !playback->isEnabled() && !timer.isActive();
    }
    void clear()
    {
        stop();
        samples.clear();
        for(auto& item:graphics) scene->RemoveActor(item);
        trace=nullptr;
        graphics.clear();
        info->setText(tr("请先在规划页生成离线路径。"));
        anglesInfo->clear();
        progress->setRange(0,0);
        results->setPlainText("生成离线路径后，可在此查看指标和焊缝顺序。");
        report->setText("请生成离线路径");
        setPlayable(false);
        redraw(viewer);
    }
    void enable(bool on)
    {
        if (!on && available) clear();
        available=on;
        generate->setEnabled(on && jobs->count()>0);
    }
    void sync()
    {
        clear();
        QSignalBlocker block(jobs);
        for(int i=jobs->count()-1;i>=0;--i) {
            auto id=jobs->item(i)->data(Qt::UserRole).toString().toStdString();
            if (std::none_of(seams.begin(),seams.end(),[&](const auto& s){return s.id==id;}))
                delete jobs->takeItem(i);
        }
        for(const auto& seam:seams) {
            QString id=QString::fromStdString(seam.id);
            QListWidgetItem* item=nullptr;
            for(int i=0;i<jobs->count();++i)
                if (jobs->item(i)->data(Qt::UserRole)==id) item=jobs->item(i);
            if (!item) {
                item=new QListWidgetItem(jobs);
                item->setData(Qt::UserRole,id);
                item->setCheckState(Qt::Checked);
            }
            item->setText(seam.name+QString(" · %1 mm").arg(seam.length,0,'f',1)+
                (item->data(Qt::UserRole+1).toBool()?" ←":" →"));
        }
        enable(available);
    }
    Simulation(Workcell* w,pcl::visualization::PCLVisualizer* v,const CadModelData& cad,
        const std::vector<WeldSeamData>& list,std::function<Pose()> pose,
        QVBoxLayout* panel,QVBoxLayout* player,QMenu* planMenu,QMenu* simMenu,QTextBrowser* output)
        :QObject(panel),station(w),viewer(v),scene(v->getRenderWindow()->GetRenderers()->GetFirstRenderer()),
         part(cad),seams(list),placement(pose)
    {
        results=output;
        simulationMenu=simMenu->actions().first();
        panel->addWidget(new QLabel("勾选焊缝 · 拖动排序"));
        jobs->setDragDropMode(QAbstractItemView::InternalMove);
        jobs->setMinimumHeight(100);
        jobs->setMaximumHeight(150);
        panel->addWidget(jobs);
        auto reverse=new QPushButton("反向选中任务");
        panel->addWidget(reverse);
        connect(reverse,&QPushButton::clicked,this,[this]{
            if(auto item=jobs->currentItem()) {
                item->setData(Qt::UserRole+1,!item->data(Qt::UserRole+1).toBool());
                sync();
            }
        });
        auto form=new QFormLayout;
        panel->addLayout(form);
        auto field=[&](QString label,double low,double high,double value){
            auto spin=new QDoubleSpinBox;
            spin->setRange(low,high);
            spin->setValue(value);
            form->addRow(label,spin);
            connect(spin,qOverload<double>(&QDoubleSpinBox::valueChanged),this,[this]{clear();});
            return spin;
        };
        work=field("平分线偏角 °",-85,85,0);
        travel=field("行走角 °",-80,80,0);
        roll=field("自转角 °",-180,180,0);
        gap=field("枪尖离缝 mm",0,150,0);
        gap->setToolTip("仅离线预览，沿枪轴后退指定距离。保留全部焊缝，不修改 TCP 标定。");
        lift=field("进退距离 mm",2,300,50);
        speed=field("预览速度 mm/s",1,300,30);
        back->setChecked(true);
        alternatives->setChecked(true);
        connect(fixed,&QCheckBox::toggled,this,[this](bool on){
            for(auto field:{work,travel,roll}) field->setEnabled(!on);
            alternatives->setEnabled(!on);
        });
        alternatives->setToolTip("仅在默认角度失败时逐缝试算，不改变手动输入的非零角度");
        for(auto box:{fixed,back,alternatives}) {
            panel->addWidget(box);
            connect(box,&QCheckBox::toggled,this,[this]{clear();});
        }
        strategy->addItems({"按列表顺序","综合优化","空移最短优先","姿态变化最小优先","六轴运动最小优先"});
        strategy->setToolTip("优化会调整任务顺序和焊接方向。箭头相对原始焊缝，括号内为行走角、自转角。");
        panel->addWidget(strategy);
        connect(strategy,qOverload<int>(&QComboBox::currentIndexChanged),this,[this]{clear();});
        panel->addWidget(generate);
        report->setWordWrap(true);
        report->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
        panel->addWidget(report);
        planMenu->addAction("生成离线路径",generate,&QPushButton::click);
        connect(generate,&QPushButton::clicked,this,[this]{
            plan();
            if(samples.empty()) results->setPlainText(report->text());
        });
        connect(jobs,&QListWidget::itemChanged,this,[this]{clear();});
        connect(jobs->model(),&QAbstractItemModel::rowsMoved,this,[this]{clear();});
        playback=new QWidget;
        player->addWidget(playback);
        auto layout=new QVBoxLayout(playback);
        layout->setContentsMargins(0,0,0,0);
        auto buttons=new QGridLayout;
        layout->addLayout(buttons);
        buttons->addWidget(play,0,0);
        connect(play,&QPushButton::clicked,this,[this]{toggle();});
        auto step=new QPushButton("单步");
        buttons->addWidget(step,0,1);
        connect(step,&QPushButton::clicked,this,[this]{stop();showFrame(progress->value()+1);});
        auto reset=new QPushButton("复位");
        buttons->addWidget(reset,1,0);
        connect(reset,&QPushButton::clicked,this,[this]{stop();showFrame(0);});
        auto exitButton=new QPushButton("退出仿真");
        buttons->addWidget(exitButton,1,1);
        connect(exitButton,&QPushButton::clicked,this,[this]{showFrame(0);clear();});
        for(auto b:{play,step,reset,exitButton}) {
            auto action=simMenu->addAction(b==play?"播放 / 暂停":b->text(),b,&QPushButton::click);
            playbackActions.append(action);
            action->setEnabled(false);
        }
        progress->setObjectName("playbackProgress");
        layout->addWidget(progress);
        for(double x:{.25,.5,1.,2.,4.}) rate->addItem(QString("%1×").arg(x),x);
        rate->setCurrentIndex(2);
        layout->addWidget(rate);
        info->setWordWrap(true);
        info->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
        layout->addWidget(info);
        layout->addWidget(anglesInfo);
        player->addWidget(new QLabel("离线预览 · 不下发运动指令"));
        connect(progress,&QSlider::valueChanged,this,[this](int i){stop();showFrame(i);});
        connect(&timer,&QTimer::timeout,this,[this]{tick();});
        station->changed=[this]{clear();};
        sync();
    }
};
}
