// Included once at the end of Model.cpp.

#include "Environment.hpp"

#include <cstdlib>
#include <cstddef>

namespace NeonSky {

namespace {

struct SkyVertex {

    glm::vec3 pos{0};

    glm::vec2 uv{0};

    glm::vec4 color{1};
};


struct Candidate {

    int node=-1;
    int prim=-1;
    int texture=-1;
    int uv=0;

    bool colors=false;

    glm::vec3 factor{1};

    glm::vec3 center{0};

    float radius=0;

    std::vector<SkyVertex> vertices;

    std::vector<unsigned int> indices;

    std::string id()const{

        return std::to_string(node)+
            ":"+std::to_string(prim);
    }
};

}


// ==========================================
// LOAD NIGHT SKY GLB
// ==========================================

GLBNightSky::GLBNightSky(

    const std::string& path,

    const std::string& shaders

):

    shader_(
        shaders+"/Rendering.vert#ND_NIGHT_GLB_VERT",
        shaders+"/Rendering.frag#ND_NIGHT_GLB_FRAG"
    )

{

    tinygltf::Model g;

    tinygltf::TinyGLTF loader;

    std::string error,warning;

    stbi_set_flip_vertically_on_load(false);

    if(!loader.LoadBinaryFromFile(

        &g,&error,&warning,path

    )){

        throw std::runtime_error(
            "Night GLB: "+error
        );
    }

    if(!warning.empty())
        std::cerr<<warning<<'\n';

    if(g.scenes.empty())
        throw std::runtime_error(
            "Night GLB has no scene"
        );


    std::vector<Candidate> candidates;

    std::vector<bool> visiting(
        g.nodes.size(),false
    );

    std::function<void(int,glm::mat4)> visit;


    // ======================================
    // INSPECT MODEL GEOMETRY
    // ======================================

    visit=[&](int ni,glm::mat4 parent){

        const auto& n=g.nodes.at(ni);

        if(visiting.at(ni))
            throw std::runtime_error(
                "Cyclic sky nodes"
            );

        visiting[ni]=true;

        glm::mat4 world=

            parent*getNodeMatrix(n);


        if(n.mesh>=0){

            const auto& mesh=
                g.meshes.at(n.mesh);


            for(

                std::size_t pi=0;

                pi<mesh.primitives.size();

                ++pi

            ){

                const auto& p=
                    mesh.primitives[pi];

                Candidate c;

                c.node=ni;

                c.prim=int(pi);


                if(

                    p.mode!=-1&&

                    p.mode!=TINYGLTF_MODE_TRIANGLES

                )
                    continue;


                auto pos=
                    p.attributes.find("POSITION");

                if(pos==p.attributes.end())
                    continue;


                // ==========================
                // SKY MATERIAL
                // ==========================

                if(p.material>=0){

                    const auto& m=
                        g.materials.at(p.material);

                    const auto& b=
                        m.pbrMetallicRoughness;

                    c.texture=
                        b.baseColorTexture.index;

                    c.uv=
                        b.baseColorTexture.texCoord;


                    if(b.baseColorFactor.size()==4){

                        c.factor=glm::vec3(

                            b.baseColorFactor[0],

                            b.baseColorFactor[1],

                            b.baseColorFactor[2]
                        );
                    }


                    // Support emissive sky textures.

                    if(

                        c.texture<0&&

                        m.emissiveTexture.index>=0

                    ){

                        c.texture=
                            m.emissiveTexture.index;

                        c.uv=
                            m.emissiveTexture.texCoord;

                        c.factor=glm::vec3(1);

                        if(m.emissiveFactor.size()==3){

                            c.factor=glm::vec3(

                                m.emissiveFactor[0],

                                m.emissiveFactor[1],

                                m.emissiveFactor[2]
                            );
                        }
                    }
                }


                auto color=
                    p.attributes.find("COLOR_0");

                c.colors=
                    color!=p.attributes.end();


                std::cout

                    <<"SKY PART "<<c.id()

                    <<" | "<<n.name

                    <<" / "<<mesh.name

                    <<" | texture="<<c.texture

                    <<" | vertexColors="<<c.colors

                    <<'\n';


                if(c.texture<0&&!c.colors)
                    continue;


                AccessorReader r(

                    g,

                    pos->second,

                    TINYGLTF_TYPE_VEC3
                );


                if(

                    r.accessor.count<12||

                    r.accessor.count>2000000

                )
                    continue;


                c.vertices.resize(
                    r.accessor.count
                );


                glm::vec3 lo(
                    std::numeric_limits<float>::max()
                );

                glm::vec3 hi(
                    -std::numeric_limits<float>::max()
                );


                for(

                    std::size_t i=0;

                    i<c.vertices.size();

                    ++i

                ){

                    auto& v=c.vertices[i];

                    v.pos=glm::vec3(

                        world*

                        glm::vec4(r.vec3(i),1)
                    );

                    lo=glm::min(lo,v.pos);

                    hi=glm::max(hi,v.pos);
                }


                // ==========================
                // DETECT SPHERICAL GEOMETRY
                // ==========================

                // The downloaded asset is a sky dome.
                // Preserve its original horizon origin.

                c.center=glm::vec3(0.0f);

                const auto d=hi-lo;

                const float span=
                    std::max(d.x,d.z);

                if(

                    !std::isfinite(span)||

                    span<=1e-6f ||

                    std::min(d.x,d.z)<.8f*span ||

                    d.y<.45f*span ||

                    lo.y>0 ||

                    hi.y<=0

                )
                    continue;


                float minR=

                    std::numeric_limits<float>::max();


                for(const auto& v:c.vertices){

                    const float rr=

                        glm::length(v.pos-c.center);

                    c.radius=

                        std::max(c.radius,rr);

                    minR=std::min(minR,rr);
                }


                if(

                    c.radius<=1e-6f ||

                    minR<.72f*c.radius

                )
                    continue;


                // ==========================
                // TEXTURE COORDINATES
                // ==========================

                if(c.texture>=0){

                    auto uv=p.attributes.find(

                        "TEXCOORD_"+

                        std::to_string(c.uv)
                    );

                    if(uv==p.attributes.end())
                        continue;


                    AccessorReader a(

                        g,

                        uv->second,

                        TINYGLTF_TYPE_VEC2
                    );

                    if(

                        a.accessor.count!=
                        c.vertices.size()

                    )
                        continue;


                    for(

                        std::size_t i=0;

                        i<c.vertices.size();

                        ++i

                    ){

                        c.vertices[i].uv=a.vec2(i);
                    }
                }


                // ==========================
                // VERTEX COLORS
                // ==========================

                if(c.colors){

                    int type=

                        g.accessors.at(
                            color->second
                        ).type;


                    if(

                        type!=TINYGLTF_TYPE_VEC3&&

                        type!=TINYGLTF_TYPE_VEC4

                    )
                        continue;


                    AccessorReader a(
                        g,color->second,type
                    );

                    if(

                        a.accessor.count!=
                        c.vertices.size()

                    )
                        continue;


                    for(

                        std::size_t i=0;

                        i<c.vertices.size();

                        ++i

                    ){

                        c.vertices[i].color=

                            glm::vec4(

                                a.vec3(i),

                                type==TINYGLTF_TYPE_VEC4

                                    ?a.component(i,3)

                                    :1.f
                            );
                    }
                }


                // ==========================
                // TRIANGLE INDICES
                // ==========================

                if(p.indices>=0){

                    AccessorReader a(

                        g,

                        p.indices,

                        TINYGLTF_TYPE_SCALAR
                    );

                    for(

                        std::size_t i=0;

                        i<a.accessor.count;

                        ++i

                    ){

                        c.indices.push_back(
                            a.index(i)
                        );
                    }

                }else{

                    for(

                        std::size_t i=0;

                        i<c.vertices.size();

                        ++i

                    ){

                        c.indices.push_back(
                            unsigned(i)
                        );
                    }
                }


                if(

                    c.indices.empty()||

                    c.indices.size()%3||

                    c.indices.size()>

                        std::size_t(
                            std::numeric_limits<
                                GLsizei
                            >::max()
                        )||

                    std::any_of(

                        c.indices.begin(),

                        c.indices.end(),

                        [&](unsigned i){

                            return i>=c.vertices.size();
                        }
                    )

                )
                    continue;


                std::cout

                    <<"SKY CANDIDATE "<<c.id()

                    <<" | triangles="

                    <<c.indices.size()/3

                    <<'\n';


                candidates.push_back(
                    std::move(c)
                );
            }
        }


        for(int child:n.children)
            visit(child,world);


        visiting[ni]=false;
    };


    for(

        int root:

        g.scenes.at(

            g.defaultScene>=0
                ?g.defaultScene:0

        ).nodes

    ){

        visit(root,glm::mat4(1));
    }


    // ======================================
    // SELECT SKY SPHERE
    // ======================================

    Candidate* chosen=nullptr;


    if(

        const char* wanted=

            std::getenv("NEONDRIVE_SKY_PART")

    ){

        for(auto& c:candidates){

            if(c.id()==wanted)
                chosen=&c;
        }

    }else if(candidates.size()==1){

        chosen=&candidates.front();

    }else{

        // Prefer a unique textured sky sphere.

        for(auto& c:candidates){

            if(c.texture>=0){

                if(chosen){

                    chosen=nullptr;

                    break;
                }

                chosen=&c;
            }
        }
    }


    if(!chosen){

        throw std::runtime_error(

            "No unique colored sky sphere; "

            "inspect SKY CANDIDATE lines "

            "(NEONDRIVE_SKY_PART=node:primitive)"
        );
    }


    auto& c=*chosen;

    factor_=c.factor;


    // ======================================
    // LOAD EMBEDDED SKY TEXTURE
    // ======================================

    if(c.texture>=0){

        const auto& t=
            g.textures.at(c.texture);

        const auto& im=
            g.images.at(t.source);


        if(

            im.width<=0||

            im.height<=0||

            im.bits!=8||

            im.component<1||

            im.component>4||

            im.image.size()!=

                std::size_t(im.width)*

                im.height*im.component

        ){

            throw std::runtime_error(
                "Unsupported sky image format"
            );
        }


        std::vector<unsigned char> rgba(

            std::size_t(im.width)*

            im.height*4
        );


        for(

            std::size_t i=0;

            i<rgba.size()/4;

            ++i

        ){

            auto* src=

                im.image.data()+i*im.component;


            rgba[i*4]=src[0];

            rgba[i*4+1]=
                im.component>=3?src[1]:src[0];

            rgba[i*4+2]=
                im.component>=3?src[2]:src[0];

            rgba[i*4+3]=

                im.component==2?src[1]:

                im.component==4?src[3]:255;
        }


        texture_=std::make_unique<Texture>(

            im.width,

            im.height,

            rgba.data(),

            true
        );

    }else{

        const unsigned char white[]={

            255,255,255,255
        };

        texture_=std::make_unique<Texture>(

            1,1,white,true
        );
    }


    // ======================================
    // CENTER SKY AROUND CAMERA ORIGIN
    // ======================================

    // Preserve the GLB's repeating UV coordinates.

    GLint oldUnit=0,oldBinding=0;

    glGetIntegerv(
        GL_ACTIVE_TEXTURE,&oldUnit
    );

    glActiveTexture(GL_TEXTURE0);

    glGetIntegerv(
        GL_TEXTURE_BINDING_2D,&oldBinding
    );

    texture_->bind(0);

    glTexParameteri(

        GL_TEXTURE_2D,

        GL_TEXTURE_WRAP_S,

        GL_REPEAT
    );

    glTexParameteri(

        GL_TEXTURE_2D,

        GL_TEXTURE_WRAP_T,

        GL_REPEAT
    );

    glBindTexture(
        GL_TEXTURE_2D,oldBinding
    );

    glActiveTexture(oldUnit);

    for(auto& v:c.vertices){

        v.pos=(v.pos-c.center)/c.radius;
    }

    count_=GLsizei(c.indices.size());


    // ======================================
    // UPLOAD SKY GEOMETRY TO OPENGL
    // ======================================

    glGenVertexArrays(1,&vao_);

    glGenBuffers(1,&vbo_);

    glGenBuffers(1,&ebo_);


    glBindVertexArray(vao_);

    glBindBuffer(GL_ARRAY_BUFFER,vbo_);


    glBufferData(

        GL_ARRAY_BUFFER,

        c.vertices.size()*sizeof(SkyVertex),

        c.vertices.data(),

        GL_STATIC_DRAW
    );


    glBindBuffer(
        GL_ELEMENT_ARRAY_BUFFER,ebo_
    );


    glBufferData(

        GL_ELEMENT_ARRAY_BUFFER,

        c.indices.size()*sizeof(unsigned int),

        c.indices.data(),

        GL_STATIC_DRAW
    );


    glEnableVertexAttribArray(0);

    glVertexAttribPointer(

        0,3,GL_FLOAT,GL_FALSE,

        sizeof(SkyVertex),

        reinterpret_cast<void*>(
            offsetof(SkyVertex,pos)
        )
    );


    glEnableVertexAttribArray(1);

    glVertexAttribPointer(

        1,2,GL_FLOAT,GL_FALSE,

        sizeof(SkyVertex),

        reinterpret_cast<void*>(
            offsetof(SkyVertex,uv)
        )
    );


    glEnableVertexAttribArray(2);

    glVertexAttribPointer(

        2,4,GL_FLOAT,GL_FALSE,

        sizeof(SkyVertex),

        reinterpret_cast<void*>(
            offsetof(SkyVertex,color)
        )
    );


    glBindVertexArray(0);

    glBindBuffer(GL_ARRAY_BUFFER,0);


    std::cout

        <<"NIGHT SKY GLB LOADED"

        <<" | part="<<c.id()

        <<" | triangles="<<count_/3

        <<'\n';
}


// ==========================================
// GPU RESOURCE CLEANUP
// ==========================================

GLBNightSky::~GLBNightSky(){

    if(ebo_)
        glDeleteBuffers(1,&ebo_);

    if(vbo_)
        glDeleteBuffers(1,&vbo_);

    if(vao_)
        glDeleteVertexArrays(1,&vao_);
}


// ==========================================
// RENDER NIGHT SKY
// ==========================================

void GLBNightSky::draw(

    const glm::mat4& view,

    const glm::mat4& projection,

    float exposure

)const{

    GLint program=0;

    GLint vao=0;

    GLint unit=0;

    GLint binding=0;

    GLboolean mask=GL_TRUE;


    glGetIntegerv(
        GL_CURRENT_PROGRAM,&program
    );

    glGetIntegerv(
        GL_VERTEX_ARRAY_BINDING,&vao
    );

    glGetIntegerv(
        GL_ACTIVE_TEXTURE,&unit
    );

    glGetBooleanv(
        GL_DEPTH_WRITEMASK,&mask
    );


    glActiveTexture(GL_TEXTURE0);

    glGetIntegerv(
        GL_TEXTURE_BINDING_2D,&binding
    );


    const auto depth=
        glIsEnabled(GL_DEPTH_TEST);

    const auto cull=
        glIsEnabled(GL_CULL_FACE);

    const auto blend=
        glIsEnabled(GL_BLEND);


    // Sky is visible from inside the sphere.

    glDisable(GL_DEPTH_TEST);

    glDepthMask(GL_FALSE);

    glDisable(GL_CULL_FACE);

    glDisable(GL_BLEND);


    shader_.use();


    // Remove camera translation while retaining
    // camera rotation.

    shader_.setMat4(

        "uVP",

        projection*

        glm::mat4(glm::mat3(view))
    );


    shader_.setVec3(
        "uFactor",factor_
    );

    shader_.setFloat(

        "uExposure",

        std::clamp(exposure,.1f,4.f)
    );

    shader_.setInt("uMap",0);

    texture_->bind(0);


    glBindVertexArray(vao_);

    glDrawElements(

        GL_TRIANGLES,

        count_,

        GL_UNSIGNED_INT,

        nullptr
    );


    // Restore the original OpenGL state.

    glBindVertexArray(vao);

    glUseProgram(program);

    glBindTexture(
        GL_TEXTURE_2D,binding
    );

    glActiveTexture(unit);

    glDepthMask(mask);


    if(depth)
        glEnable(GL_DEPTH_TEST);

    if(cull)
        glEnable(GL_CULL_FACE);

    if(blend)
        glEnable(GL_BLEND);
}

}
