#pragma once

// =====================================
// NEONDRIVE MODULE: Audio.hpp
// =====================================


// =====================================
// COMPONENT: BrakeSound.hpp
// =====================================


#include <algorithm>
#include <cmath>

namespace NeonAudio {

class BrakeSound {

    float friction_=0, skid_=0;

    float bass_=0, mid_=0, high_=0;

    float texture_=0;

    float resonanceLow_=0;
    float resonanceBand_=0;


    static float smooth(float v){

        v=std::clamp(v,0.f,1.f);

        return v*v*(3.f-2.f*v);
    }


    static float follow(
        float current,
        float target,
        float rise,
        float fall
    ){

        return current+

            (target-current)*

            (target>current?rise:fall);
    }


public:

    float sample(
        float speed,
        float brake,
        float slip,
        float noise,
        bool destroyed
    ){

        speed=std::abs(speed);

        brake=std::clamp(brake,0.f,1.f);

        slip=std::clamp(slip,0.f,1.f);


        // Speed-dependent tire friction.

        float moving=
            smooth((speed-.15f)/2.f);

        float speedGain=
            .25f+.75f*smooth(speed/18.f);

        float frictionTarget=
            brake*moving*speedGain;


        // Emergency braking and traction loss.

        float skidTarget=

            std::max(
                slip,
                .28f*smooth((brake-.8f)/.2f)
            )*

            smooth((speed-3.f)/10.f);


        if(destroyed){

            frictionTarget=0;

            skidTarget=0;
        }


        // Smooth sound transitions.

        friction_=follow(
            friction_,
            frictionTarget,
            .0009f,.00055f
        );

        skid_=follow(
            skid_,
            skidTarget,
            .0011f,.00065f
        );


        // Filtered tire and road friction.

        bass_+=.035f*(noise-bass_);

        mid_+=.16f*(noise-mid_);

        high_+=.38f*(noise-high_);

        texture_+=.0015f*(noise-texture_);


        float grit=

            .68f*(mid_-bass_)+

            .32f*(high_-mid_);


        // Natural rubber resonance instead
        // of a fixed electronic sine tone.

        float f=

            .105f+

            .085f*std::clamp(
                speed/30.f,0.f,1.f
            );


        resonanceLow_+=f*resonanceBand_;

        float h=

            noise-resonanceLow_-

            .24f*resonanceBand_;

        resonanceBand_+=f*h;


        float scrub=

            .55f*(high_-bass_)+

            .45f*resonanceBand_;


        float flutter=std::clamp(

            1.f+3.f*texture_,

            .75f,1.25f
        );


        return

            moving*

            (destroyed?0.f:1.f)*

            flutter*

            (
                .23f*friction_*grit+

                .29f*skid_*scrub
            );
    }
};

}


// =====================================
// COMPONENT: AudioMixer.hpp
// =====================================

// Integrated dependency: BrakeSound.hpp

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace NeonAudio {

struct TrafficVoice {

    float gain=0,pan=0,hz=50;
};

struct Controls {

    float speed=0,throttle=0,brake=0,skid=0;

    bool destroyed=false,city=true,active=false;

    std::array<TrafficVoice,4> traffic{};
};


// ==========================================
// SPATIAL NPC AUDIO
// ==========================================

inline TrafficVoice trafficVoice(
    double dx,double dz,
    double yaw,double speed
){

    const double d=std::hypot(dx,dz);

    const double pan=
        (-std::cos(yaw)*dx+
          std::sin(yaw)*dz)/
        std::max(1.,d);

    return {

        float(
            .16/(1+d*d/144)*
            std::clamp((70-d)/15.,0.,1.)
        ),

        float(std::clamp(pan,-1.,1.)),

        float(38+std::abs(speed)*3)
    };
}


class Mixer {
    BrakeSound brakeSound_;

    static constexpr float pi=
        3.14159265358979323846f;

    static constexpr float dt=1.f/48000.f;

    float rpm_=850,load_=0,speed_=0;

    float alive_=1;

    float phase_=0,sub_=0;

    float low_=0,slow_=0;

    float impact_=0,blast_=0,boom_=0;

    float cueTime_=0;

    int cue_=0;


    struct Voice {

        float phase=0,gain=0,pan=0,hz=50;
    };

    std::array<Voice,4> traffic_{};

    std::uint32_t rng_=0x741b238du;


    float noise(){

        rng_^=rng_<<13;
        rng_^=rng_>>17;
        rng_^=rng_<<5;

        return float(rng_>>8)*
            (2.f/16777215.f)-1.f;
    }


    static float approach(
        float a,float b,float k
    ){

        return a+(b-a)*k;
    }


    static float wave(
        float& p,float hz
    ){

        p+=hz*dt;

        p-=std::floor(p);

        return std::sin(2*pi*p);
    }


public:

    static constexpr int sampleRate=48000;


    // ======================================
    // ENGINE RPM ESTIMATION
    // ======================================

    static float targetRPM(
        float speed,float throttle
    ){

        return std::clamp(
            850.f+
            std::abs(speed)*112.f+
            700.f*throttle,

            850.f,5800.f
        );
    }


    float rpm()const{

        return rpm_;
    }


    // ======================================
    // COLLISION AND EXPLOSION EVENTS
    // ======================================

    void collision(float joules){

        if(std::isfinite(joules)&&joules>100.f){

            impact_=std::max(

                impact_,

                std::clamp(
                    std::sqrt(joules/55000.f),
                    .045f,1.f
                )
            );
        }
    }


    void explosion(){

        blast_=1;

        boom_=1;
    }


    // 1: Pickup notification.
    // 2: Drop-off notification.

    void notify(int cue){

        if(cue==1||cue==2){

            cue_=cue;

            cueTime_=0;
        }
    }


    // ======================================
    // STEREO AUDIO GENERATION
    // ======================================

    void render(
        float* out,
        std::size_t n,
        const Controls& c,
        float volume,
        float effects=1
    ){

        if(!c.active){

            std::fill_n(out,n*2,0.f);

            return;
        }

        float v=std::clamp(
            std::abs(c.speed),0.f,40.f
        );

        float load=std::clamp(
            c.throttle,0.f,1.f
        );

        


        for(std::size_t i=0;i<n;++i){

            rpm_=approach(
                rpm_,targetRPM(v,load),.00013f
            );

            load_=approach(
                load_,load,.0004f
            );

            speed_=approach(
                speed_,v,.00035f
            );

            

            alive_=approach(
                alive_,
                c.destroyed?0.f:1.f,
                .001f
            );


            // Four-cylinder engine harmonics.

            wave(phase_,rpm_/30.f);

            float a=2*pi*phase_;

            float w=noise();

            low_=approach(low_,w,.045f);

            slow_=approach(slow_,w,.0025f);

            float high=w-low_;


            float engine=(

                .12f*std::sin(a)+
                .055f*std::sin(2*a)+
                .025f*std::sin(3*a)+
                .014f*std::sin(5*a)+
                .04f*low_

            )*(.50f+.85f*load_)*alive_;


            // Tire rolling sound.

            float road=

                std::min(speed_/33.f,1.f)*

                (.085f*low_+.026f*high)*

                alive_;


            // Braking and tire skid.

            float brakes=brakeSound_.sample(
                v,
                c.brake,
                c.skid,
                w,
                c.destroyed
            );


            // Environmental ambience.

            float ambience=

                c.city
                    ?.13f*slow_+.022f*low_
                    :0.f;


            // Collision and explosion sounds.

            float crash=

                impact_*(.53f*low_+.22f*high);


            float blast=

                blast_*(.67f*low_+.23f*high)+

                boom_*.19f*wave(sub_,48);


            float fire=

                c.destroyed
                    ?(.055f*high+.10f*low_)
                    :0.f;


            impact_*=.99978f;

            blast_*=.99991f;

            boom_*=.99996f;


            // Passenger mission notification.

            float chime=0;

            if(cue_){

                int note=int(cueTime_/.14f);

                float t=cueTime_-note*.14f;

                constexpr float notes[2][3]={

                    {523.25f,659.25f,783.99f},

                    {659.25f,783.99f,1046.5f}
                };

                if(note<3){

                    chime=

                        .11f*

                        std::sin(
                            2*pi*
                            notes[cue_-1][note]*t
                        )*

                        std::clamp(
                            t/.012f,0.f,1.f
                        )*

                        std::clamp(
                            (.14f-t)/.06f,0.f,1.f
                        );
                }

                cueTime_+=dt;

                if(cueTime_>=.42f)
                    cue_=0;
            }


            // Combine vehicle and environmental audio.

            float mix=

                engine+road+ambience+

                effects*(
                    brakes+crash+blast+fire+chime
                );

            float l=mix,r=mix;


            // NPC stereo sound sources.

            for(
                std::size_t j=0;
                j<traffic_.size();
                ++j
            ){

                auto& s=traffic_[j];

                const auto& t=c.traffic[j];

                s.gain=approach(
                    s.gain,
                    c.city?t.gain:0.f,
                    .0005f
                );

                s.pan=approach(
                    s.pan,t.pan,.0005f
                );

                s.hz=approach(
                    s.hz,t.hz,.0003f
                );

                float fundamental=
                    wave(s.phase,s.hz);

                float tone=s.gain*(

                    fundamental+

                    .28f*std::sin(
                        4*pi*s.phase
                    )
                );

                l+=tone*(1-s.pan)*.5f;

                r+=tone*(1+s.pan)*.5f;
            }


            // Prevent audio amplitude overflow.

            out[2*i]=std::clamp(
                l*volume,-1.f,1.f
            );

            out[2*i+1]=std::clamp(
                r*volume,-1.f,1.f
            );
        }
    }
};

}


// =====================================
// COMPONENT: GameAudio.hpp
// =====================================


// Integrated dependency: AudioMixer.hpp

#include <atomic>
#include <iostream>

#ifdef __APPLE__
#include <AudioToolbox/AudioToolbox.h>
#endif

namespace NeonAudio {

class GameAudio {

    std::atomic<float>
        speed_{0},
        throttle_{0},
        brake_{0},
        skid_{0},
        impact_{0};

    std::atomic<bool>
        active_{false},
        dead_{false},
        city_{true},
        explode_{false},
        muted_{false};

    std::atomic<int> cue_{0};


    struct Voice {

        std::atomic<float>
            gain{0},
            pan{0},
            hz{50};
    };

    std::array<Voice,4> traffic_{};

    std::uint64_t collisions_=0;

    std::uint64_t destructions_=0;

    std::uint64_t rides_=0;

    bool onboard_=false;

    bool muteKey_=false;

    float volume_,effects_;


#ifdef __APPLE__

    AudioQueueRef queue_=nullptr;

    std::atomic<bool> stopping_{false};

    Mixer mixer_;

    static constexpr unsigned frames=512;


    // ======================================
    // ASYNCHRONOUS AUDIO CALLBACK
    // ======================================

    static void callback(

        void* context,

        AudioQueueRef q,

        AudioQueueBufferRef b

    ){

        auto& self=
            *static_cast<GameAudio*>(context);

        if(self.stopping_.load())
            return;

        Controls c;

        c.speed=self.speed_.load();

        c.throttle=self.throttle_.load();

        c.brake=self.brake_.load();

        c.skid=self.skid_.load();

        c.destroyed=self.dead_.load();

        c.city=self.city_.load();

        c.active=self.active_.load();


        for(
            std::size_t i=0;
            i<c.traffic.size();
            ++i
        ){

            const auto& v=self.traffic_[i];

            c.traffic[i]={

                v.gain.load(),

                v.pan.load(),

                v.hz.load()
            };
        }


        if(c.active){

            self.mixer_.collision(
                self.impact_.exchange(0)
            );

            if(self.explode_.exchange(false))
                self.mixer_.explosion();

            self.mixer_.notify(
                self.cue_.exchange(0)
            );
        }


        self.mixer_.render(

            static_cast<float*>(b->mAudioData),

            frames,c,

            self.muted_.load()
                ?0.f:self.volume_,

            self.effects_
        );

        b->mAudioDataByteSize=
            frames*2*sizeof(float);


        if(!self.stopping_.load()){

            AudioQueueEnqueueBuffer(
                q,b,0,nullptr
            );
        }
    }


    void close(){

        stopping_.store(true);

        if(queue_){

            AudioQueueStop(queue_,true);

            AudioQueueDispose(queue_,true);

            queue_=nullptr;
        }
    }

#endif


public:

    // ======================================
    // INITIALIZE MACOS AUDIO
    // ======================================

    explicit GameAudio(
        float volume,float effects=1
    ):

        volume_(std::clamp(volume,0.f,1.f)),

        effects_(std::clamp(effects,0.f,1.f))

    {

#ifdef __APPLE__

        AudioStreamBasicDescription format{};

        format.mSampleRate=Mixer::sampleRate;

        format.mFormatID=kAudioFormatLinearPCM;

        format.mFormatFlags=

            kAudioFormatFlagIsFloat |

            kAudioFormatFlagIsPacked |

            kAudioFormatFlagsNativeEndian;

        format.mBytesPerPacket=2*sizeof(float);

        format.mFramesPerPacket=1;

        format.mBytesPerFrame=2*sizeof(float);

        format.mChannelsPerFrame=2;

        format.mBitsPerChannel=32;


        OSStatus status=AudioQueueNewOutput(

            &format,callback,this,

            nullptr,nullptr,0,&queue_
        );


        // Triple-buffered audio playback.

        if(status==0){

            for(int i=0;i<3&&status==0;++i){

                AudioQueueBufferRef b=nullptr;

                status=AudioQueueAllocateBuffer(

                    queue_,

                    frames*2*sizeof(float),

                    &b
                );

                if(status==0){

                    std::fill_n(

                        static_cast<float*>(
                            b->mAudioData
                        ),

                        frames*2,0.f
                    );

                    b->mAudioDataByteSize=

                        frames*2*sizeof(float);


                    status=AudioQueueEnqueueBuffer(

                        queue_,b,0,nullptr
                    );
                }
            }
        }


        if(status==0)
            status=AudioQueueStart(queue_,nullptr);


        // Audio failure must not crash the game.

        if(status!=0){

            close();

            std::cerr

                <<"AUDIO unavailable | OSStatus="

                <<status<<'\n';

        }else{

            std::cout

                <<"PHASE 31 AUDIO: ENABLED"

                <<" | 48000 Hz stereo"

                <<" | volume="<<volume_

                <<" | V toggles mute\n";
        }

#else

        std::cout

            <<"PHASE 31 AUDIO: native macOS backend unavailable\n";

#endif

    }


    ~GameAudio(){

#ifdef __APPLE__

        close();

#endif

    }


    GameAudio(const GameAudio&)=delete;

    GameAudio& operator=(const GameAudio&)=delete;


    // ======================================
    // PAUSE AND MUTE
    // ======================================

    void pause(){

        active_.store(false);
    }


    void muteKey(bool pressed){

        if(pressed&&!muteKey_){

            muted_.store(!muted_.load());

            std::cout

                <<"AUDIO MUTED: "

                <<muted_.load()<<'\n';
        }

        muteKey_=pressed;
    }


    // ======================================
    // GAMEPLAY AUDIO STATE
    // ======================================

    void update(

        const Controls& c,

        std::uint64_t collisions,

        float energy,

        std::uint64_t destructions,

        bool onboard,

        unsigned rides

    ){

        speed_.store(c.speed);

        throttle_.store(c.throttle);

        brake_.store(c.brake);

        skid_.store(c.skid);

        dead_.store(c.destroyed);

        city_.store(c.city);


        for(
            std::size_t i=0;
            i<c.traffic.size();
            ++i
        ){

            traffic_[i].gain.store(
                c.traffic[i].gain
            );

            traffic_[i].pan.store(
                c.traffic[i].pan
            );

            traffic_[i].hz.store(
                c.traffic[i].hz
            );
        }


        if(collisions>collisions_)
            impact_.store(energy);

        if(destructions>destructions_)
            explode_.store(true);


        if(rides>rides_)
            cue_.store(2);

        else if(onboard&&!onboard_)
            cue_.store(1);


        collisions_=collisions;

        destructions_=destructions;

        rides_=rides;

        onboard_=onboard;

        active_.store(c.active);
    }
};

}
