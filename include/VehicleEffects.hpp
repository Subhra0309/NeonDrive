#pragma once

// =====================================
// NEONDRIVE MODULE: VehicleEffects.hpp
// =====================================


// =====================================
// COMPONENT: VehicleEffects.hpp
// =====================================


#include "VehicleHealth.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

namespace VehicleFX {

enum class Kind {
    Smoke,
    Fire,
    Spark,
    Flash,
    Debris,
    Fireball
};

struct Vec {
    float x=0,y=0,z=0;
};

struct Particle {
    Kind kind;
    Vec position,velocity;
    float age,life,size,seed,spin;

    float fraction() const {
        return std::clamp(age/life,0.f,1.f);
    }
};


// ==========================================
// PROCEDURAL CHARCOAL MATERIAL TEXTURE
// ==========================================

inline constexpr int charSize=128;

inline float hash(int x,int y) {

    std::uint32_t n=
        std::uint32_t(x)*374761393u+
        std::uint32_t(y)*668265263u;

    n=(n^(n>>13))*1274126177u;

    return float((n^(n>>16))&65535u)/65535.f;
}

inline float noise(float x,float y,int period) {

    int i=int(std::floor(x));
    int j=int(std::floor(y));

    float u=x-i,v=y-j;

    u=u*u*(3-2*u);
    v=v*v*(3-2*v);

    auto h=[&](int a,int b){
        return hash(a%period,b%period);
    };

    return
        (1-v)*((1-u)*h(i,j)+u*h(i+1,j))+
        v*((1-u)*h(i,j+1)+u*h(i+1,j+1));
}

inline std::vector<unsigned char> charTexture() {

    std::vector<unsigned char> pixels(
        charSize*charSize*4
    );

    for(int y=0;y<charSize;++y)
    for(int x=0;x<charSize;++x) {

        float n=0,w=.56f;

        for(int f=4;f<=64;f*=2,w*=.5f)
            n+=w*noise(
                float(x)*f/charSize,
                float(y)*f/charSize,
                f
            );

        float grain=hash(x,y);

        float c=std::clamp(
            16.f+52.f*n+12.f*grain,
            0.f,255.f
        );

        auto i=4*(y*charSize+x);

        pixels[i]=static_cast<unsigned char>(c*1.10f);
        pixels[i+1]=static_cast<unsigned char>(c*.92f);
        pixels[i+2]=static_cast<unsigned char>(c*.80f);
        pixels[i+3]=255;
    }

    return pixels;
}


// ==========================================
// ADVANCED PARTICLE SIMULATION
// ==========================================

// Continuous smoke density curve.
inline double smokeRate(double health) {

    if (!std::isfinite(health) ||
        health <= 0 || health > 50)
        return 0;

    // Light smoke.

    if (health > 35)
        return 7.0 + (50.0-health)*11.0/15.0;

    // Increasingly dense smoke.

    if (health > 20)
        return 18.0 + (35.0-health)*12.0/15.0;

    // Heavy smoke.

    return 30.0 + (20.0-health)*12.0/20.0;
}

class System {

public:

    static constexpr std::size_t capacity=1536;

    System(){
        particles_.reserve(capacity);
    }

    const std::vector<Particle>& particles() const {
        return particles_;
    }

    unsigned explosions() const {
        return explosions_;
    }

    bool burnt() const {
        return dead_;
    }

    float lightIntensity() const {

        if(!dead_)
            return 0;

        return 1100.f*std::exp(-deadAge_*5.f)+
            (55.f+
             20.f*std::sin(deadAge_*17.f)+
             12.f*std::sin(deadAge_*31.f));
    }

    void update(
        double dt,
        double x,
        double z,
        double yaw,
        const VehicleHealth& h
    ){

        if(!std::isfinite(dt)||dt<=0||dt>.1||
           !std::isfinite(x)||
           !std::isfinite(z)||
           !std::isfinite(yaw))
            return;

        bool dead=h.destroyed();

        // Restore healthy appearance after respawn.

        if(!dead && (dead_||h.value()>50)){

            particles_.clear();

            smokeCredit_=fireCredit_=cabinCredit_=0;

            deadAge_=0;
        }

        float t=float(dt);

        Vec hood{
            float(x+1.35*std::sin(yaw)),
            .88f,
            float(z+1.35*std::cos(yaw))
        };

        Vec cabin{
            float(x-.35*std::sin(yaw)),
            .92f,
            float(z-.35*std::cos(yaw))
        };

        Vec center{float(x),.9f,float(z)};


        // Particle physics.

        for(auto& p:particles_){

            p.age+=t;

            if(p.kind==Kind::Spark||
               p.kind==Kind::Debris){

                p.velocity.y-=9.81f*t;

                float drag=std::exp(-.8f*t);

                p.velocity.x*=drag;
                p.velocity.z*=drag;

            }else if(p.kind!=Kind::Flash){

                float drag=std::exp(
                    -(p.kind==Kind::Fireball
                      ?2.6f:.35f)*t
                );

                p.velocity.x=
                    p.velocity.x*drag+
                    std::sin(p.seed+p.age*3.f)*.8f*t;

                p.velocity.z=
                    p.velocity.z*drag+
                    std::cos(p.seed+p.age*2.7f)*.8f*t;

                p.velocity.y+=.22f*t;
            }

            p.position.x+=p.velocity.x*t;
            p.position.y+=p.velocity.y*t;
            p.position.z+=p.velocity.z*t;


            // Debris ground bounce.

            if(p.kind==Kind::Debris&&
               p.position.y<.07f){

                p.position.y=.07f;

                p.velocity.y=
                    std::abs(p.velocity.y)*.28f;

                p.velocity.x*=.55f;
                p.velocity.z*=.55f;
            }
        }

        particles_.erase(
            std::remove_if(
                particles_.begin(),
                particles_.end(),
                [](const Particle& p){

                    return p.age>=p.life||
                           p.position.y<.02f;
                }
            ),
            particles_.end()
        );


        // One explosion per destruction.

        if(dead&&!dead_){

            ++explosions_;

            deadAge_=0;

            emit(Kind::Flash,center,1);
            emit(Kind::Fireball,center,72);
            emit(Kind::Spark,center,120);
            emit(Kind::Debris,center,28);
            emit(Kind::Smoke,center,48,true);
        }


        // Continuous engine and cabin fire.

        if(dead){

            deadAge_+=t;

            rate(Kind::Fire,hood,52,dt,fireCredit_);
            rate(Kind::Fire,cabin,35,dt,cabinCredit_);
            rate(Kind::Smoke,center,44,dt,smokeCredit_);

        } else if (h.value()<=50) {

            rate(
                Kind::Smoke,
                hood,
                smokeRate(h.value()),
                dt,
                smokeCredit_
            );
        }

        dead_=dead;
    }

private:

    std::vector<Particle> particles_;

    std::mt19937 rng_{162018};

    bool dead_=false;

    unsigned explosions_=0;

    float deadAge_=0;

    double smokeCredit_=0;
    double fireCredit_=0;
    double cabinCredit_=0;

    float random(float a,float b){

        return std::uniform_real_distribution<float>(
            a,b
        )(rng_);
    }

    void rate(
        Kind k,Vec pos,double n,
        double dt,double& credit
    ){

        credit+=n*dt;

        int count=int(credit);

        credit-=count;

        emit(k,pos,count);
    }

    void emit(
        Kind k,Vec pos,int n,
        bool burst=false
    ){

        for(int i=0;
            i<n&&particles_.size()<capacity;
            ++i){

            Particle p{
                k,pos,{0,0,0},
                0,1,1,
                random(0,100),
                random(-1.5f,1.5f)
            };

            if(k!=Kind::Flash){

                p.position.x+=random(-.48f,.48f);
                p.position.z+=random(-.48f,.48f);
            }

            switch(k){

            case Kind::Smoke:

                p.velocity={
                    random(-.6f,.6f),
                    random(.7f,1.8f),
                    random(-.6f,.6f)
                };

                p.life=random(3.f,5.2f);
                p.size=random(.48f,.95f);

                if(burst){

                    p.velocity.x*=5;
                    p.velocity.z*=5;
                }

                break;

            case Kind::Fire:

                p.velocity={
                    random(-.65f,.65f),
                    random(1.4f,3.f),
                    random(-.65f,.65f)
                };

                p.life=random(.5f,1.2f);
                p.size=random(.38f,.8f);
                break;

            case Kind::Fireball:

                p.velocity={
                    random(-6.f,6.f),
                    random(.8f,5.f),
                    random(-6.f,6.f)
                };

                p.life=random(.5f,1.1f);
                p.size=random(.85f,1.5f);
                break;

            case Kind::Spark:

                p.velocity={
                    random(-9.f,9.f),
                    random(2.f,10.f),
                    random(-9.f,9.f)
                };

                p.life=random(.3f,1.4f);
                p.size=random(.035f,.075f);
                break;

            case Kind::Debris:

                p.velocity={
                    random(-5.f,5.f),
                    random(2.f,6.f),
                    random(-5.f,5.f)
                };

                p.life=random(2.f,4.5f);
                p.size=random(.08f,.2f);
                break;

            case Kind::Flash:

                p.life=.22f;
                p.size=4.f;
                break;
            }

            particles_.push_back(p);
        }
    }
};

} // namespace VehicleFX


// =====================================
// COMPONENT: VehicleEffectsRenderer.hpp
// =====================================


// Integrated dependency: VehicleEffects.hpp
#include <glad/gl.h>
#include <glm/glm.hpp>

#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

namespace VehicleFX {

class Renderer {

    struct Instance {
        float x,y,z,size;
        float r,g,b,a;
        float kind,seed,age,angle;
        float stretch,depth;
    };

    GLuint program_=0,vao_=0,vbo_=0;

    std::vector<Instance> data_;


    // ======================================
    // BILLBOARD VERTEX SHADER
    // ======================================

    static constexpr const char* vertexSource=R"GLSL(
#version 410 core

layout(location=0) in vec3 center;
layout(location=1) in float diameter;
layout(location=2) in vec4 color;
layout(location=3) in vec4 params;
layout(location=4) in float stretch;

uniform mat4 view,projection;

out vec2 uv;
out vec4 tint;
flat out vec3 fx;

void main(){

    vec2 corner=vec2(
        (gl_VertexID==1||gl_VertexID==3)?1.0:-1.0,
        gl_VertexID>=2?1.0:-1.0
    );

    uv=corner;

    float c=cos(params.w);
    float s=sin(params.w);

    vec2 p=mat2(c,s,-s,c)*
        (corner*vec2(1.0,stretch));

    vec4 eye=view*vec4(center,1.0);

    eye.xy+=p*diameter*0.5;

    gl_Position=projection*eye;

    tint=color;
    fx=params.xyz;
}
)GLSL";


    // ======================================
    // PROCEDURAL PARTICLE FRAGMENT SHADER
    // ======================================

    static constexpr const char* fragmentSource=R"GLSL(
#version 410 core

in vec2 uv;
in vec4 tint;
flat in vec3 fx;

out vec4 frag;

float hash(vec2 p){

    return fract(
        sin(dot(p,vec2(127.1,311.7)))*43758.5453
    );
}

float noise(vec2 p){

    vec2 i=floor(p);
    vec2 f=fract(p);

    f=f*f*(3.0-2.0*f);

    return mix(
        mix(hash(i),hash(i+vec2(1,0)),f.x),
        mix(hash(i+vec2(0,1)),
            hash(i+vec2(1,1)),f.x),
        f.y
    );
}

float fbm(vec2 p){

    float a=0.52,n=0.0;

    for(int i=0;i<4;++i){

        n+=a*noise(p);

        p=p*2.03+vec2(17.3,9.2);

        a*=0.5;
    }

    return n;
}

void main(){

    float kind=fx.x;
    float seed=fx.y;
    float age=fx.z;

    vec2 p=uv;

    vec3 col=tint.rgb;

    float radius=length(p);
    float alpha=0.0;
    float glow=0.0;


    // Turbulent smoke.

    if(kind<0.5){

        float n=fbm(
            p*3.6+
            vec2(seed,seed*.31-age*1.7)
        );

        float detail=fbm(
            p*8.0+vec2(seed*.5,age)
        );

        float density=1.0-smoothstep(
            0.12,0.95,
            radius+(n-.5)*.45
        );

        alpha=density*smoothstep(
            .16,.69,n+detail*.22
        );

        col*=.54+n*.85;


    // Animated fire and explosion fireball.

    }else if(kind<1.5||kind>4.5){

        vec2 q=p*vec2(2.8,2.1)+
            vec2(seed,seed*.31-age*4.5);

        float n=fbm(q);
        float warp=fbm(q*1.5+9.0);

        float shape=length(
            vec2(
                p.x*(kind<1.5?1.18:1.0),
                p.y
            )
        );

        float f=1.0-smoothstep(
            .18,.98,
            shape+(warp-.5)*.52
        );

        float heat=clamp(
            f*.92+n*.45-age*.32,
            0.0,1.0
        );

        col=mix(
            vec3(.52,.035,.004),
            vec3(1.0,.34,.025),
            smoothstep(.1,.6,heat)
        );

        col=mix(
            col,
            vec3(1.0,.94,.64),
            smoothstep(.6,1.0,heat)
        );

        alpha=f*smoothstep(
            .12,.60,n+f*.45
        );

        glow=.28*alpha*heat*tint.a;


    // Hot sparks.

    }else if(kind<2.5){

        alpha=
            (1.0-smoothstep(.05,1.0,abs(p.x)))*
            (1.0-smoothstep(.12,1.0,abs(p.y)));

        glow=.55*alpha*tint.a;


    // Explosion flash.

    }else if(kind<3.5){

        alpha=exp(-radius*radius*5.0)*
            (1.0-smoothstep(.6,1.0,radius));

        glow=.6*alpha*tint.a;


    // Irregular dark debris.

    }else{

        float chip=abs(p.x)+abs(p.y)*.85+
            (noise(p*6.0+seed)-.5)*.38;

        alpha=1.0-smoothstep(.55,.85,chip);

        col*=.7+.6*noise(p*7.0+seed);
    }

    alpha=clamp(alpha*tint.a,0.0,1.0);

    if(alpha<.003)
        discard;

    // Premultiplied alpha plus emissive contribution.

    frag=vec4(col*(alpha+glow),alpha);
}
)GLSL";


    static GLuint compile(
        GLenum type,const char* source
    ){

        GLuint s=glCreateShader(type);

        glShaderSource(s,1,&source,nullptr);
        glCompileShader(s);

        GLint ok=0;

        glGetShaderiv(s,GL_COMPILE_STATUS,&ok);

        if(!ok){

            char log[4096]={};

            glGetShaderInfoLog(
                s,sizeof(log),nullptr,log
            );

            glDeleteShader(s);

            throw std::runtime_error(
                std::string("FX shader: ")+log
            );
        }

        return s;
    }

public:

    Renderer(){

        data_.reserve(System::capacity);

        GLuint vs=compile(
            GL_VERTEX_SHADER,vertexSource
        );

        GLuint fs=0;

        try{

            fs=compile(
                GL_FRAGMENT_SHADER,fragmentSource
            );

        }catch(...){

            glDeleteShader(vs);

            throw;
        }

        program_=glCreateProgram();

        glAttachShader(program_,vs);
        glAttachShader(program_,fs);

        glLinkProgram(program_);

        glDeleteShader(vs);
        glDeleteShader(fs);

        GLint ok=0;

        glGetProgramiv(
            program_,GL_LINK_STATUS,&ok
        );

        if(!ok){

            char log[4096]={};

            glGetProgramInfoLog(
                program_,sizeof(log),nullptr,log
            );

            glDeleteProgram(program_);

            throw std::runtime_error(
                std::string("FX link: ")+log
            );
        }

        GLint oldVAO,oldBuffer;

        glGetIntegerv(
            GL_VERTEX_ARRAY_BINDING,&oldVAO
        );

        glGetIntegerv(
            GL_ARRAY_BUFFER_BINDING,&oldBuffer
        );

        glGenVertexArrays(1,&vao_);
        glGenBuffers(1,&vbo_);

        glBindVertexArray(vao_);
        glBindBuffer(GL_ARRAY_BUFFER,vbo_);

        glBufferData(
            GL_ARRAY_BUFFER,
            System::capacity*sizeof(Instance),
            nullptr,GL_STREAM_DRAW
        );

        auto attr=[](
            GLuint i,GLint n,std::size_t offset
        ){

            glEnableVertexAttribArray(i);

            glVertexAttribPointer(
                i,n,GL_FLOAT,GL_FALSE,
                sizeof(Instance),
                reinterpret_cast<const void*>(offset)
            );

            glVertexAttribDivisor(i,1);
        };

        attr(0,3,offsetof(Instance,x));
        attr(1,1,offsetof(Instance,size));
        attr(2,4,offsetof(Instance,r));
        attr(3,4,offsetof(Instance,kind));
        attr(4,1,offsetof(Instance,stretch));

        glBindVertexArray(oldVAO);
        glBindBuffer(GL_ARRAY_BUFFER,oldBuffer);
    }

    ~Renderer(){

        glDeleteBuffers(1,&vbo_);
        glDeleteVertexArrays(1,&vao_);
        glDeleteProgram(program_);
    }

    Renderer(const Renderer&)=delete;

    Renderer& operator=(const Renderer&)=delete;


    void draw(
        const System& fx,
        const glm::mat4& view,
        const glm::mat4& projection,
        int height,
        bool night
    ){

        if(fx.particles().empty()||height<=0)
            return;

        data_.clear();

        for(const auto& p:fx.particles()){

            float t=p.fraction();

            auto eye=view*glm::vec4(
                p.position.x,
                p.position.y,
                p.position.z,1
            );

            if(eye.z>=-.05f)
                continue;

            Instance v{
                p.position.x,p.position.y,p.position.z,
                p.size,
                1,1,1,1-t,
                float(p.kind),
                p.seed,t,
                p.seed+p.spin*p.age,
                1,eye.z
            };

            switch(p.kind){

            case Kind::Smoke:

                v.size*=1+2.8f*t;

                v.r=v.g=v.b=night?.14f:.26f;

                v.a=(fx.burnt()?.65f:.46f)*
                    std::min(1.f,t*12.f)*(1-t);

                break;

            case Kind::Fire:

                v.size*=1+.55f*t;

                v.stretch=1.8f;

                v.angle=.23f*
                    std::sin(p.seed+p.age*3);

                v.a=.83f*(1-t);

                break;

            case Kind::Fireball:

                v.size*=1+1.2f*t;

                v.a=.9f*(1-t);

                break;

            case Kind::Spark: {

                auto vel=view*glm::vec4(
                    p.velocity.x,
                    p.velocity.y,
                    p.velocity.z,0
                );

                v.angle=std::atan2(-vel.x,vel.y);

                v.stretch=std::clamp(
                    std::hypot(vel.x,vel.y)*1.8f,
                    2.f,12.f
                );

                v.r=1;
                v.g=.65f;
                v.b=.14f;

                break;
            }

            case Kind::Flash:

                v.size*=1+1.7f*t;

                v.r=1;
                v.g=.78f;
                v.b=.35f;

                break;

            case Kind::Debris:

                v.r=.12f;
                v.g=.095f;
                v.b=.08f;

                v.a=std::min(1.f,(1-t)*5);

                break;
            }

            data_.push_back(v);
        }

        if(data_.empty())
            return;


        // Back-to-front transparency.

        std::sort(
            data_.begin(),data_.end(),
            [](const Instance& a,const Instance& b){

                return a.depth<b.depth;
            }
        );


        // Save OpenGL state.

        GLint oldProgram,oldVAO,oldBuffer;
        GLint srcRGB,dstRGB,srcA,dstA,eqRGB,eqA;

        GLboolean oldMask;

        glGetIntegerv(GL_CURRENT_PROGRAM,&oldProgram);
        glGetIntegerv(GL_VERTEX_ARRAY_BINDING,&oldVAO);
        glGetIntegerv(GL_ARRAY_BUFFER_BINDING,&oldBuffer);

        glGetIntegerv(GL_BLEND_SRC_RGB,&srcRGB);
        glGetIntegerv(GL_BLEND_DST_RGB,&dstRGB);
        glGetIntegerv(GL_BLEND_SRC_ALPHA,&srcA);
        glGetIntegerv(GL_BLEND_DST_ALPHA,&dstA);
        glGetIntegerv(GL_BLEND_EQUATION_RGB,&eqRGB);
        glGetIntegerv(GL_BLEND_EQUATION_ALPHA,&eqA);

        glGetBooleanv(GL_DEPTH_WRITEMASK,&oldMask);

        bool blend=glIsEnabled(GL_BLEND);
        bool depth=glIsEnabled(GL_DEPTH_TEST);
        bool cull=glIsEnabled(GL_CULL_FACE);

        glEnable(GL_BLEND);
        glEnable(GL_DEPTH_TEST);
        glDisable(GL_CULL_FACE);

        glDepthMask(GL_FALSE);

        glBlendEquation(GL_FUNC_ADD);

        glBlendFunc(GL_ONE,GL_ONE_MINUS_SRC_ALPHA);

        glUseProgram(program_);

        glUniformMatrix4fv(
            glGetUniformLocation(program_,"view"),
            1,GL_FALSE,&view[0][0]
        );

        glUniformMatrix4fv(
            glGetUniformLocation(program_,"projection"),
            1,GL_FALSE,&projection[0][0]
        );

        glBindVertexArray(vao_);
        glBindBuffer(GL_ARRAY_BUFFER,vbo_);

        glBufferSubData(
            GL_ARRAY_BUFFER,0,
            data_.size()*sizeof(Instance),
            data_.data()
        );


        // One instanced draw call for all particles.

        glDrawArraysInstanced(
            GL_TRIANGLE_STRIP,0,4,
            GLsizei(data_.size())
        );


        // Restore existing OpenGL state.

        glBindVertexArray(oldVAO);
        glBindBuffer(GL_ARRAY_BUFFER,oldBuffer);
        glUseProgram(oldProgram);

        glBlendFuncSeparate(
            srcRGB,dstRGB,srcA,dstA
        );

        glBlendEquationSeparate(eqRGB,eqA);

        glDepthMask(oldMask);

        if(!blend) glDisable(GL_BLEND);
        if(!depth) glDisable(GL_DEPTH_TEST);
        if(cull) glEnable(GL_CULL_FACE);
    }
};

} // namespace VehicleFX
