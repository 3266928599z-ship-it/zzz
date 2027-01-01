#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <random>
#include <set>
#include <vector>

// A GTSP cluster contains the alternative traversals of one task.
// This layer has no CAD, robot or UI dependencies.
namespace routing {
using Cost=std::array<double,3>;
using Route=std::vector<int>;
inline Cost sum(Cost a,const Cost& b) {
    for(int i=0;i<3;++i) a[i]+=b[i];
    return a;
}
inline double score(const Cost& c,const Cost& scale,int priority) {
    double s=0;
    for(int i=0;i<3;++i) s+=c[i]/scale[i];
    return priority ? c[priority-1]/scale[priority-1]+s*1e-9 : s;
}
inline bool dominates(const Cost& a,const Cost& b) {
    return a!=b && a[0]<=b[0] && a[1]<=b[1] && a[2]<=b[2];
}
struct Candidate {
    Route route;
    Cost cost;
    int rank=0;
    double crowd=0;
};
inline bool prefer(const Candidate& a,const Candidate& b) {
    return a.rank!=b.rank ? a.rank<b.rank : a.crowd>b.crowd;
}
inline void rankPopulation(std::vector<Candidate>& pop) {
    const int n=int(pop.size());
    std::vector<Route> lower(n);
    Route degree(n),front;
    for(int i=0;i<n;++i) {
        pop[i].crowd=0;
        for(int j=0;j<n;++j) if(dominates(pop[j].cost,pop[i].cost)) {
            lower[j].push_back(i);
            ++degree[i];
        }
        if(!degree[i]) front.push_back(i);
    }
    for(int rank=0;!front.empty();++rank) {
        for(int k=0;k<3;++k) {
            std::sort(front.begin(),front.end(),[&](int a,int b){return pop[a].cost[k]<pop[b].cost[k];});
            double range=pop[front.back()].cost[k]-pop[front.front()].cost[k];
            if(range<1e-10) continue;
            pop[front.front()].crowd=pop[front.back()].crowd=1e30;
            for(size_t j=1;j+1<front.size();++j)
                pop[front[j]].crowd+=(pop[front[j+1]].cost[k]-pop[front[j-1]].cost[k])/range;
        }
        Route next;
        for(int i:front) {
            pop[i].rank=rank;
            for(int j:lower[i]) if(--degree[j]==0) next.push_back(j);
        }
        front.swap(next);
    }
    std::stable_sort(pop.begin(),pop.end(),prefer);
}
struct Search {
    std::vector<Route> groups;
    Route owner;
    std::vector<Cost> inside;
    Cost scale{1,1,1};
    std::mt19937 rng{74129};
    int pick(int n) {return std::uniform_int_distribution<int>(0,n-1)(rng);}
    void add(int group,Cost cost) {
        groups[group].push_back(int(owner.size()));
        owner.push_back(group);
        inside.push_back(cost);
    }
    // Layered shortest path for one task ordering. -1 denotes the home state.
    template<class Edge> Route decode(const Route& order,int priority,Edge& edge) {
        std::vector<double> dist(owner.size(),1e100);
        Route prev(owner.size(),-1);
        int last=-1;
        for(int task:order) {
            for(int j:groups[task]) {
                double local=score(inside[j],scale,priority);
                if(last<0) dist[j]=local+score(edge(-1,j),scale,priority);
                else for(int i:groups[last]) {
                    double d=dist[i]+local+score(edge(i,j),scale,priority);
                    if(d<dist[j]) {dist[j]=d;prev[j]=i;}
                }
            }
            last=task;
        }
        double best=1e100;
        int node=-1;
        for(int i:groups[last]) {
            double d=dist[i]+score(edge(i,-1),scale,priority);
            if(d<best) {best=d;node=i;}
        }
        Route result;
        while(node>=0) {result.push_back(node);node=prev[node];}
        std::reverse(result.begin(),result.end());
        return result;
    }
    template<class Edge> std::vector<Candidate> run(Edge edge) {
        int n=int(groups.size());
        if(!n) return {};
        for(auto& group:groups) if(group.empty()) return {};
        Route order(n);
        std::iota(order.begin(),order.end(),0);
        std::set<Route> seen;
        std::vector<Candidate> pop,archive;
        auto insert=[&](Route r) {
            if(int(r.size())!=n || !seen.insert(r).second) return;
            int last=-1;
            Cost c{};
            for(int v:r) {
                c=sum(sum(c,edge(last,v)),inside[v]);
                last=v;
            }
            pop.push_back({r,sum(c,edge(last,-1))});
            archive.push_back(pop.back());
        };
        for(int seed=0;seed<24;++seed) {
            for(int mode=0;mode<4;++mode) insert(decode(order,mode,edge));
            if(n<=4) { if(!std::next_permutation(order.begin(),order.end())) break; }
            else std::shuffle(order.begin(),order.end(),rng);
        }
        constexpr int capacity=48;
        rankPopulation(pop);
        if(pop.size()>capacity) pop.resize(capacity);
        // NSGA-II: binary tournaments, ordered crossover, permutation and state mutation.
        for(int generation=0;generation<24;++generation) {
            int parents=int(pop.size());
            auto tournament=[&]{
                int a=pick(parents),b=pick(parents);
                return prefer(pop[a],pop[b])?a:b;
            };
            for(int child=0;child<capacity;++child) {
                auto a=pop[tournament()].route,b=pop[tournament()].route;
                Route r,used(n);
                int cut=pick(n)+1;
                for(int i=0;i<cut;++i) {r.push_back(a[i]);used[owner[a[i]]]=1;}
                for(int v:b) if(!used[owner[v]]) r.push_back(v);
                if(pick(2)) std::swap(r[pick(n)],r[pick(n)]);
                int k=pick(n);
                auto& cluster=groups[owner[r[k]]];
                if(pick(4)) r[k]=cluster[pick(int(cluster.size()))];
                if(child<2) {
                    for(int i=0;i<n;++i) order[i]=owner[r[i]];
                    insert(decode(order,pick(4),edge));
                }
                insert(std::move(r));
            }
            rankPopulation(pop);
            if(pop.size()>capacity) pop.resize(capacity);
        }
        return archive;
    }
};
}
