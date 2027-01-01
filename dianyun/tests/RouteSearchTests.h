#pragma once
#include "../dianyun/RouteSearch.h"
inline bool checkRouteSearch()
{
    using namespace routing;
    Search empty;
    auto edge=[](int i,int j) -> Cost {
        double d=std::abs(i-j);
        return {d,d*d,double((i+2)*(j+3))};
    };
    if(!empty.run(edge).empty()) return false;
    std::vector<Candidate> population={
        {{0},{5,1,3}},{{1},{4,2,3}},{{2},{5,2,4}},{{3},{9,8,7}}};
    rankPopulation(population);
    if(population[0].rank || population[1].rank ||
        population[2].rank!=1 || population[3].rank!=2) return false;
    for(int n:{1,2,4,7,16,55}) {
        Search search;
        search.groups.resize(n);
        for(int i=0;i<n;++i)
            for(int k=0;k<2;++k) search.add(i,{double(k),double(1-k),1.});
        Route order(n);
        std::iota(order.begin(),order.end(),0);
        auto cost=[&](const Route& route) {
            Cost c{};
            int prev=-1;
            for(int j:route) {
                c=sum(sum(c,edge(prev,j)),search.inside[j]);
                prev=j;
            }
            return sum(c,edge(prev,-1));
        };
        if(n<=7) for(int mode=0;mode<4;++mode) {
            auto decoded=search.decode(order,mode,edge);
            double dp=score(cost(decoded),search.scale,mode);
            for(int mask=0;mask<(1<<n);++mask) {
                Route trial;
                for(int i=0;i<n;++i) trial.push_back(2*i+((mask>>i)&1));
                if(score(cost(trial),search.scale,mode)+1e-7<dp) return false;
            }
        }
        auto a=search.run(edge);
        if(a.empty()) return false;
        for(const auto& result:a) {
            Route visits;
            for(int id:result.route) visits.push_back(search.owner.at(id));
            std::sort(visits.begin(),visits.end());
            if(visits!=order || cost(result.route)!=result.cost) return false;
        }
    }
    return true;
}
