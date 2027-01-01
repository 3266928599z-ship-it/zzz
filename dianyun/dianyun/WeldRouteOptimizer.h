#pragma once
#include "OfflinePath.h"
#include "RouteSearch.h"
#include <map>
#include <QStringList>

namespace cell {
using routing::Cost;
struct Endpoint {
    Axes joints;
    Pose tcp;
};
inline Cost deltaCost(const Endpoint& a,const Endpoint& b,bool moving=true)
{
    return {moving?(a.tcp.translation()-b.tcp.translation()).norm():0.,
        Eigen::Quaterniond(a.tcp.linear()).angularDistance(Eigen::Quaterniond(b.tcp.linear()))/rad,
        (a.joints-b.joints).cwiseAbs().sum()/rad};
}
inline Cost measure(const OfflinePath& path,size_t first=0)
{
    Cost total{};
    auto& f=path.frames;
    if(first>=f.size()) return total;
    Endpoint prev{f[first].q,path.robot.forward(f[first].q)};
    for(size_t i=first+1;i<f.size();++i) {
        Endpoint now{f[i].q,path.robot.forward(f[i].q)};
        total=routing::sum(total,deltaCost(prev,now,f[i].stage!="跟踪"));
        prev=now;
    }
    return total;
}
inline QString costText(const Cost& c)
{
    return QString("空移 %1 mm · 姿态 %2° · 六轴 %3°")
        .arg(c[0],0,'f',2).arg(c[1],0,'f',2).arg(c[2],0,'f',2);
}
struct Visit {
    const WeldSeamData* seam;
    bool reverse;
    double angle,turn;
    QString text() const {
        return seam->name+(reverse?" ←":" →")+QString(" (%1°, %2°)").arg(angle).arg(turn);
    }
};
inline QString describe(const std::vector<Visit>& visits)
{
    QStringList names;
    for(const auto& v:visits) names<<v.text();
    return names.join(" / ");
}

struct WeldRouteOptimizer {
    struct State { Visit task; Endpoint entry,exit; };
    const CadModelData& part;
    Pose placement;
    Axes initial;
    bool automatic;
    int priority;
    std::function<bool(int,int)> progress;
    QString summary;

    bool optimize(OfflinePath& path,const std::vector<Visit>& tasks,bool baseline,
                  const std::vector<Visit>& original)
    {
        if(tasks.empty()) return false;
        bool feasible=baseline;
        const Cost reference=baseline?measure(path):Cost{1000.,360.,720.};
        routing::Search search;
        search.groups.resize(tasks.size());
        search.scale=reference;
        for(auto& v:search.scale) v=std::max(1.,v);
        summary=baseline?"原顺序 "+costText(reference)+"\n"+describe(original):"原顺序未通过检查";
        auto blank=[&](Interference* checks) {
            OfflinePath trial(path.robot,checks);
            trial.work=path.work;
            trial.speed=path.speed;
            trial.clearance=path.clearance;
            trial.standoff=path.standoff;
            trial.fixed=path.fixed;
            trial.returnHome=path.returnHome;
            return trial;
        };
        std::vector<State> states;
        auto home=Endpoint{initial,path.robot.forward(initial)};
        auto append=[&](OfflinePath& trial,const Visit& v) {
            trial.travel=v.angle; trial.roll=v.turn;
            try {return trial.add(*v.seam,part,placement,v.reverse);}
            catch(const Standard_Failure&) {return false;}
        };
        // Build the state library with kinematic samples. No surrogate route may be played.
        for(int g=0;g<int(tasks.size());++g) {
            if(!progress(g,int(tasks.size())+16)) return false;
            for(bool flip:{false,true}) for(double turn:{0.,-90.,90.}) for(double angle:{0.,-25.,25.}) {
                if(!automatic && (angle!=0 || turn!=0)) continue;
                auto v=tasks[g];
                v.reverse^=flip;
                if(automatic) { v.angle=angle; v.turn=turn; }
                auto trial=blank(nullptr);
                if(!trial.start(initial) || !append(trial,v)) continue;
                size_t first=1;
                while(first<trial.frames.size() && trial.frames[first].stage!="进入") ++first;
                if(first==trial.frames.size()) continue;
                --first;
                auto& a=trial.frames[first].q;
                auto& b=trial.frames.back().q;
                search.add(g,measure(trial,first));
                states.push_back({v,{a,path.robot.forward(a)},{b,path.robot.forward(b)}});
            }
        }
        std::map<std::pair<int,int>,Cost> cache;
        auto edge=[&](int i,int j)->Cost {
            if(j==-1 && !path.returnHome) return {};
            auto key=std::make_pair(i,j);
            auto it=cache.find(key);
            if(it!=cache.end()) return it->second;
            auto c=deltaCost(i<0?home:states[i].exit,j<0?home:states[j].entry);
            if(cache.size()<200000) cache.emplace(key,c);
            return c;
        };
        auto archive=search.run(edge);
        auto score=[&](const Cost& cost){return routing::score(cost,search.scale,priority);};
        std::stable_sort(archive.begin(),archive.end(),[&](const auto& a,const auto& b){
            return score(a.cost)<score(b.cost);
        });
        // Rebuild finalists from the same actual start, including obstacle avoidance,
        // collision tests, joint continuity and return. Retain a valid incumbent.
        auto selected=original;
        Cost best=reference;
        int tested=0,passed=0;
        for(auto& candidate:archive) {
            if(tested>=16) break;
            if(!progress(int(tasks.size())+tested,int(tasks.size())+16)) return false;
            ++tested;
            auto trial=blank(path.collision);
            bool ok=trial.start(initial);
            std::vector<Visit> order;
            for(int id:candidate.route) {
                auto& choice=states[id].task;
                if(!ok || !append(trial,choice)) {ok=false;break;}
                order.push_back(choice);
            }
            if(!ok || !trial.finish()) continue;
            ++passed;
            auto actual=measure(trial);
            if(feasible && score(actual)>=score(best)-1e-8) continue;
            feasible=true;
            selected=order;
            best=actual;
            path.frames.swap(trial.frames);
            path.error.clear();
            path.maxPosition=trial.maxPosition;
            path.maxAngle=trial.maxAngle;
        }
        summary+=QString("\n候选 %1 · 复核 %2 · 通过 %3").arg(archive.size()).arg(tested).arg(passed);
        if(feasible) summary+="\n选用 "+costText(best)+"\n"+describe(selected);
        return feasible;
    }
};
}
