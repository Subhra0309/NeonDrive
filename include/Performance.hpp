#pragma once

// =====================================
// NEONDRIVE MODULE: Performance.hpp
// =====================================


// =====================================
// COMPONENT: Performance.hpp
// =====================================


#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <string>
#include <unordered_map>

#ifdef __APPLE__
#include <sys/resource.h>
#endif

namespace NeonPerf {

inline bool enabled(){

    static const bool on=[](){

        const char* p=
            std::getenv("NEONDRIVE_NO_OPT");

        return !p || std::string(p)!="1";

    }();

    return on;
}


// ==========================================
// SHADER UNIFORM LOCATION CACHE
// ==========================================

class Locations {

    std::unordered_map<std::string,int> cache_;

public:

    template<class Query>

    int get(
        const std::string& name,
        Query query,
        bool useCache=true
    ){

        if(!useCache)
            return query();

        auto i=cache_.find(name);

        if(i!=cache_.end())
            return i->second;

        int location=query();

        cache_.emplace(name,location);

        return location;
    }
};


// ==========================================
// CAMERA AND SHADOW FRUSTUM CULLING
// ==========================================

class Frustum {

    std::array<std::array<double,4>,6> planes_{};

public:

    template<class Matrix>

    explicit Frustum(const Matrix& m){

        for(int axis=0;axis<3;++axis)
        for(int side=0;side<2;++side){

            auto& p=planes_[axis*2+side];

            for(int k=0;k<4;++k){

                p[k]=m[k][3]+
                    (side?-1.:1.)*m[k][axis];
            }

            double len=std::sqrt(
                p[0]*p[0]+
                p[1]*p[1]+
                p[2]*p[2]
            );

            if(std::isfinite(len)&&len>1e-10){

                for(auto& v:p)
                    v/=len;

            }else{

                p={};
            }
        }
    }


    bool visible(
        double x,double y,double z,
        double radius
    )const{

        for(const auto& p:planes_){

            if(
                p[0]*x+
                p[1]*y+
                p[2]*z+
                p[3] < -radius-.01
            )
                return false;
        }

        return true;
    }
};


struct Counts {

    unsigned tested=0,culled=0;
};


inline bool drawVisible(

    const Frustum* f,

    Counts* c,

    double x,double y,double z,

    double radius

){

    if(c)
        ++c->tested;

    bool ok=!f||f->visible(x,y,z,radius);

    if(c&&!ok)
        ++c->culled;

    return ok;
}


// ==========================================
// PERFORMANCE TELEMETRY
// ==========================================

struct Metrics {

    double fps=0;
    double frameMs=0;
    double p95Ms=0;
    double renderMs=0;

    double cpu=0;
    double peakMiB=0;

    unsigned tested=0;
    unsigned culled=0;
    unsigned frames=0;
};


class Samples {

    std::array<double,240> frame_{},render_{};

    unsigned count_=0,next_=0;

public:

    void add(double frame,double render){

        if(
            !std::isfinite(frame)||
            !std::isfinite(render)||
            frame<=0||render<0
        )
            return;

        frame_[next_]=frame;

        render_[next_]=render;

        next_=(next_+1)%frame_.size();

        count_=std::min<unsigned>(
            count_+1,frame_.size()
        );
    }


    Metrics read()const{

        Metrics m;

        m.frames=count_;

        if(!count_)
            return m;

        auto sorted=frame_;

        std::sort(
            sorted.begin(),
            sorted.begin()+count_
        );

        for(unsigned i=0;i<count_;++i){

            m.frameMs+=frame_[i];

            m.renderMs+=render_[i];
        }

        m.frameMs/=count_;

        m.renderMs/=count_;

        m.fps=1000/m.frameMs;

        m.p95Ms=sorted[
            unsigned(std::ceil(.95*count_))-1
        ];

        return m;
    }


    void clear(){

        count_=next_=0;
    }
};


// ==========================================
// CPU AND MEMORY MONITOR
// ==========================================

class Monitor {

    Samples samples_;

    double elapsed_=0,logElapsed_=0;

    double lastCpu_=0,lastWall_=0;

    bool hasCpu_=false;

public:

    Metrics metrics;


    bool record(

        double frame,

        double render,

        double wall,

        Counts c

    ){

        samples_.add(frame,render);

        elapsed_+=frame/1000;

        logElapsed_+=frame/1000;


        // Update expensive statistics once per second.

        if(elapsed_<1)
            return false;

        elapsed_=0;

        metrics=samples_.read();

        samples_.clear();

        metrics.tested=c.tested;

        metrics.culled=c.culled;


#ifdef __APPLE__

        rusage u{};

        if(getrusage(RUSAGE_SELF,&u)==0){

            const double cpu=

                u.ru_utime.tv_sec+
                u.ru_utime.tv_usec*1e-6+

                u.ru_stime.tv_sec+
                u.ru_stime.tv_usec*1e-6;

            if(hasCpu_&&wall>lastWall_){

                metrics.cpu=std::max(

                    0.,

                    100*(cpu-lastCpu_)/
                    (wall-lastWall_)
                );
            }

            lastCpu_=cpu;

            lastWall_=wall;

            hasCpu_=true;


            // macOS reports peak RSS in bytes.

            metrics.peakMiB=
                u.ru_maxrss/1048576.;
        }

#else

        (void)wall;

#endif


        // Performance log every five gameplay seconds.

        if(logElapsed_<5)
            return false;

        logElapsed_=0;

        return true;
    }


    void pause(){

        samples_.clear();

        elapsed_=0;

        hasCpu_=false;
    }
};

}
