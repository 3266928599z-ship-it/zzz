#pragma once
#include "Workcell.h"
#include "WeldSeamService.h"
#include <BRep_Tool.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomLProp_SLProps.hxx>
#include <vtkTriangle.h>
#include <vtkCellArray.h>
#include <vtkIntersectionPolyDataFilter.h>
#include <vtkTransformPolyDataFilter.h>
#include <vtkTransform.h>
#include <vtkTriangleFilter.h>
#include <algorithm>

namespace cell {
struct Interference {
    // Static geometry, moving rigid matrices. Narrow phase only for overlapping boxes.
    struct Body {
        vtkSmartPointer<vtkPolyData> data;
        // Build once in link coordinates. Traverse only overlapping branches at each sample.
        using Box=Eigen::AlignedBox3d;
        struct Triangle { Vec a,b,c,center; };
        struct Node { Box box; int begin,end,left=-1,right=-1; };
        std::vector<Triangle> faces;
        std::vector<Node> nodes;
        Pose worldPose=Pose::Identity();
        int split(int begin,int end)
        {
            int id=int(nodes.size());
            nodes.push_back(Node{Box(),begin,end});
            Box centers;
            for(int i=begin;i<end;++i) {
                auto& f=faces[i];
                nodes[id].box.extend(f.a).extend(f.b).extend(f.c);
                centers.extend(f.center);
            }
            if (end-begin>6) {
                int mid=(begin+end)/2;
                Eigen::Index axis;
                centers.sizes().maxCoeff(&axis);
                std::nth_element(faces.begin()+begin,faces.begin()+mid,faces.begin()+end,
                    [axis](const Triangle& a,const Triangle& b){return a.center[axis]<b.center[axis];});
                nodes[id].left=split(begin,mid);
                nodes[id].right=split(mid,end);
            }
            return id;
        }
        bool overlap(int i,const Body& other,int j,const Pose& relative,const Vec* tip) const
        {
            const auto& x=nodes[i];
            const auto& y=other.nodes[j];
            Vec c=relative*y.box.center();
            Vec h=relative.linear().cwiseAbs()*y.box.sizes()*.5;
            if (!x.box.intersects(Box(c-h,c+h))) return false;
            if (x.left>=0 && (y.left<0 || x.end-x.begin>=y.end-y.begin))
                return overlap(x.left,other,j,relative,tip) || overlap(x.right,other,j,relative,tip);
            if (y.left>=0)
                return overlap(i,other,y.left,relative,tip) || overlap(i,other,y.right,relative,tip);
            for(int k=y.begin;k<y.end;++k) {
                const auto& f=other.faces[k];
                Vec a=relative*f.a,b=relative*f.b,d=relative*f.c;
                for(int m=x.begin;m<x.end;++m) {
                    auto t=faces[m];
                    if (!vtkTriangle::TrianglesIntersect(t.a.data(),t.b.data(),t.c.data(),a.data(),b.data(),d.data())) continue;
                    if (!tip) return true;
                    int coplanar=0;
                    Vec p,q;
                    double ids[2];
                    if (!vtkIntersectionPolyDataFilter::TriangleTriangleIntersection(
                        t.a.data(),t.b.data(),t.c.data(),a.data(),b.data(),d.data(),coplanar,
                        p.data(),q.data(),ids,1e-8) || coplanar ||
                        (p-*tip).norm()>.5 || (q-*tip).norm()>.5) return true;
                }
            }
            return false;
        }
        Eigen::AlignedBox3d local,world;
        void set(const Pose& pose)
        {
            worldPose=pose;
            Vec c=pose*local.center(), half=pose.linear().cwiseAbs()*local.sizes()/2;
            world=Eigen::AlignedBox3d(c-half,c+half);
        }
        bool load(vtkActor* actor,double unit)
        {
            if (!actor || !actor->GetMapper()) return false;
            auto poly=vtkPolyData::SafeDownCast(actor->GetMapper()->GetInput());
            if (!poly || !poly->GetNumberOfCells()) return false;
            vtkNew<vtkTriangleFilter> triangles;
            triangles->SetInputData(poly);
            vtkNew<vtkTransform> scale;
            scale->Scale(unit,unit,unit);
            vtkNew<vtkTransformPolyDataFilter> transform;
            transform->SetInputConnection(triangles->GetOutputPort());
            transform->SetTransform(scale);
            transform->Update();
            data=transform->GetOutput();
            double b[6];
            data->GetBounds(b);
            local=Eigen::AlignedBox3d(Vec(b[0],b[2],b[4]),Vec(b[1],b[3],b[5]));
            vtkIdType count;
            const vtkIdType* ids=nullptr;
            auto polys=data->GetPolys();
            polys->InitTraversal();
            while(polys->GetNextCell(count,ids)) {
                if (count!=3) return false;
                Vec a,b,c;
                data->GetPoint(ids[0],a.data());
                data->GetPoint(ids[1],b.data());
                data->GetPoint(ids[2],c.data());
                faces.push_back({a,b,c,(a+b+c)/3.});
            }
            if (faces.empty()) return false;
            split(0,int(faces.size()));
            return !local.isEmpty();
        }
    };
    std::array<Body,10> bodies;

    bool init(Workcell* robot,pcl::visualization::PCLVisualizer* viewer,const Pose& part)
    {
        auto actors=viewer->getCloudActorMap();
        for(int i=0;i<8;++i)
            if (!bodies[i].load(robot->mesh(i),i==7?1:1000)) return false;
        for(int i=8;i<10;++i) {
            auto id=i==8?"station_table":"mesh_model";
            if (!actors->count(id) || !bodies[i].load(actors->at(id).actor,1)) return false;
            bodies[i].set(i==8?Pose::Identity():part);
        }
        return true;
    }
    QString check(const Robot& robot,const Axes& q,bool contact)
    {
        std::array<Pose,6> frames;
        Pose goal=robot.forward(q,&frames);
        Pose base=Pose::Identity();
        base.translation()=Vec(-550,0,20);
        bodies[0].set(base);
        for(int i=0;i<6;++i) {
            frames[i].rotate(Eigen::AngleAxisd(q[i],robot.joints[i].axis));
            bodies[i+1].set(frames[i]);
        }
        bodies[7].set(frames[5]*robot.joints[6].origin);
        for(int a=0;a<8;++a) for(int b=a+1;b<10;++b) {
            if ((b<8 && b==a+1) || (a==0 && b==8)) continue;
            auto& x=bodies[a]; auto& y=bodies[b];
            if (!x.world.intersects(y.world)) continue;
            const auto inverse=x.worldPose.inverse();
            Vec tip=inverse*goal.translation();
            if (!x.overlap(0,y,0,inverse*y.worldPose,a==7 && b==9 && contact?&tip:nullptr)) continue;
            auto label=[](int id)->QString {
                if (id==9) return "工件";
                if (id==8) return "工作台";
                if (id==7) return "焊枪";
                return id==0?QString("基座"):QString("J%1").arg(id);
            };
            return label(a)+" 与 "+label(b)+" 干涉";
        }
        return {};
    }
};

struct Sample {
    Axes q;
    Vec point;
    double time;
    QString seam,stage;
};
struct OfflinePath {
    const Robot& robot;
    Interference* collision;
    double work=0,travel=0,roll=0,clearance=50,speed=30,standoff=0;
    bool fixed=false,returnHome=true;
    std::vector<Sample> frames;
    QString error,name;
    Vec failed=Vec::Zero();
    double maxPosition=0,maxAngle=0;
    explicit OfflinePath(const Robot& r,Interference* c):robot(r),collision(c){}
    bool fail(QString why,Vec p)
    {
        error=QString("%1 · 采样 %2 · %3").arg(name).arg(frames.size()).arg(why);
        failed=p;
        return false;
    }
    static bool normal(const TopoDS_Face& f,const Vec& point,Vec& n)
    {
        auto surface=BRep_Tool::Surface(f);
        GeomAPI_ProjectPointOnSurf projection(gp_Pnt(point.x(),point.y(),point.z()),surface);
        if (!projection.NbPoints()) return false;
        double u,v;
        projection.LowerDistanceParameters(u,v);
        GeomLProp_SLProps props(surface,u,v,1,1e-8);
        if (!props.IsNormalDefined()) return false;
        auto dir=props.Normal();
        n=Vec(dir.X(),dir.Y(),dir.Z());
        if (f.Orientation()==TopAbs_REVERSED) n=-n;
        return true;
    }
    bool orientation(Vec tangent,Vec a,Vec b,Eigen::Matrix3d& basis) const
    {
        if (tangent.norm()<1e-8) return false;
        tangent.normalize();
        Vec out=a+b;
        out-=tangent.dot(out)*tangent;
        if (out.norm()<1e-6 || a.cross(b).norm()<1e-6) return false;
        Vec z=Eigen::AngleAxisd(work*rad,tangent)*(-out.normalized());
        z=std::cos(travel*rad)*z+std::sin(travel*rad)*tangent;
        Vec y=z.cross(tangent).normalized();
        basis.col(0)=y.cross(z);
        basis.col(1)=y;
        basis.col(2)=z;
        basis=basis*Eigen::AngleAxisd(roll*rad,Vec::UnitZ()).toRotationMatrix();
        return basis.allFinite();
    }
    bool start(const Axes& q)
    {
        name="初始位置";
        Pose t=robot.forward(q);
        if (collision) {
            auto why=collision->check(robot,q,false);
            if (!why.isEmpty()) return fail(why,t.translation());
        }
        frames.push_back({q,t.translation(),0,"","起点"});
        return true;
    }
    bool line(const Pose& to,QString stage,bool contact=false)
    {
        Pose from=robot.forward(frames.back().q);
        Eigen::Quaterniond a(from.linear()),b(to.linear());
        double length=(from.translation()-to.translation()).norm();
        int count=std::max(1,int(std::ceil(std::max(length/4.,a.angularDistance(b)/(.025)))));
        if (count>4000 || frames.size()+count>30000) return fail("路径过长",to.translation());
        for (int i=1;i<=count;++i) {
            double u=double(i)/count;
            Pose t=Pose::Identity();
            t.translation()=(1-u)*from.translation()+u*to.translation();
            t.linear()=a.slerp(u,b).toRotationMatrix();
            auto q=frames.back().q;
            if (!robot.solve(t,q)) return fail(stage+" 无连续逆解",t.translation());
            double step=(q-frames.back().q).cwiseAbs().maxCoeff();
            if (step>.22 || std::abs(std::sin(q[4]))<.01 || std::abs(std::sin(q[2]))<.01)
                return fail(stage+" 关节跳变或接近奇异位形",t.translation());
            if (collision) {
                QString why=collision->check(robot,q,contact && standoff==0);
                if (!why.isEmpty()) return fail(stage+" "+why,t.translation());
            }
            auto actual=robot.forward(q);
            maxPosition=std::max(maxPosition,(actual.translation()-t.translation()).norm());
            maxAngle=std::max(maxAngle,Eigen::AngleAxisd(actual.linear()*t.linear().transpose()).angle()/rad);
            double dt=std::max({.005,length/count/(stage=="跟踪"?speed:120.),step/.8});
            frames.push_back({q,t.translation(),frames.back().time+dt,name,stage});
        }
        return true;
    }
    bool transfer(Pose goal,QString stage)
    {
        auto old=frames.size();
        if (line(goal,stage)) return true;
        frames.resize(old);
        error.clear();
        Pose up=robot.forward(frames.back().q),over=goal;
        double height=std::max(up.translation().z(),goal.translation().z())+clearance;
        up.translation().z()=over.translation().z()=height;
        return line(up,"抬高") && line(over,stage) && line(goal,"下降");
    }
    bool add(const WeldSeamData& seam,const CadModelData& part,const Pose& placement,bool reverse)
    {
        auto paths=WeldSeamService::offlineChains(seam);
        name=seam.name;
        if (paths.empty()) return fail("缺少有效交线",frames.back().point);
        if (reverse) std::reverse(paths.begin(),paths.end());
        int chain=0;
        for(auto& points:paths) {
            name=seam.name+QString(" / %1").arg(++chain);
            if (reverse) std::reverse(points.begin(),points.end());
            bool closed=points.size()>2 && (points.front()-points.back()).norm()<.001;
            Pose t=robot.forward(frames.front().q);
            for(size_t i=0;i<points.size();++i) {
                Vec p=points[i].cast<double>();
                t.translation()=placement*p;
                if (!fixed) {
                    Vec n1,n2;
                    auto left=i?i-1:(closed?points.size()-2:0);
                    auto right=i+1<points.size()?i+1:(closed?1:i);
                    Vec tangent=(points[right]-points[left]).cast<double>();
                    Eigen::Matrix3d basis;
                    if (size_t(seam.faceA)>=part.faces.size() || size_t(seam.faceB)>=part.faces.size() ||
                        !normal(part.faces[seam.faceA],p,n1) || !normal(part.faces[seam.faceB],p,n2) ||
                        !orientation(tangent,n1,n2,basis)) return fail("面法向或切线退化",t.translation());
                    t.linear()=placement.linear()*basis;
                }
                // Keep the entire CAD curve. Offset the requested TCP, not the calibrated flange.
                for (int k=0;k<3;++k) t(k,3)-=standoff*t(k,2);
                if (!i) {
                    Pose approach=t;
                    approach.translation()-=clearance*t.linear().col(2);
                    if (!transfer(approach,"转场") || !line(t,"进入",true)) return false;
                } else if (!line(t,"跟踪",true)) return false;
            }
            t.translation()-=clearance*t.linear().col(2);
            if (!line(t,"退出",true)) return false;
        }
        return true;
    }
    bool finish()
    {
        if (returnHome && !transfer(robot.forward(frames.front().q),"返回")) return false;
        // Increase adjacent durations wherever the joint velocity changes too fast.
        double clock=0;
        Axes previous=Axes::Zero();
        for(size_t i=1;i<frames.size();++i) {
            double dt=std::max(.005,frames[i].time-clock);
            clock=frames[i].time;
            Axes dq=frames[i].q-frames[i-1].q;
            while (((dq/dt-previous)/dt).cwiseAbs().maxCoeff()>2.) dt*=1.15;
            previous=dq/dt;
            frames[i].time=frames[i-1].time+dt;
        }
        return true;
    }
};
}
