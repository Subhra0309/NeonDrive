#pragma once

// =====================================
// NEONDRIVE MODULE: City.hpp
// =====================================


// =====================================
// COMPONENT: CityLayout.hpp
// =====================================


#include <array>
#include <vector>
#include <algorithm>
#include <cstddef>

namespace CityLayout {

struct Box {
    double x, z;
    double hx, hz;
    double height;
};

struct Interval {
    double lo, hi;
};


// ==============================================
// CITY CONFIGURATION
// ==============================================

inline constexpr double limit = 220.0;
inline constexpr double roadHalfWidth = 7.0;
inline constexpr double laneWidth = 3.5;

inline constexpr std::array<double, 5> xRoads{{
    -150.0, -78.0, 0.0, 72.0, 148.0
}};

inline constexpr std::array<double, 5> zRoads{{
    -166.0, -94.0, -20.0, 74.0, 160.0
}};

inline constexpr double spawnX =
    xRoads[2] + laneWidth / 2.0;

inline constexpr double spawnZ = -122.0;

inline constexpr auto roads = xRoads;


// ==============================================
// CITY BLOCK GENERATION
// ==============================================

template <std::size_t N>
constexpr auto makeAxisBlocks(
    const std::array<double, N>& roads
) {

    std::array<Interval, N + 1> result{};

    result[0] = {
        -limit,
        roads[0] - roadHalfWidth
    };

    for (std::size_t i = 1; i < N; ++i) {

        result[i] = {
            roads[i - 1] + roadHalfWidth,
            roads[i] - roadHalfWidth
        };
    }

    result[N] = {
        roads[N - 1] + roadHalfWidth,
        limit
    };

    return result;
}

inline constexpr auto xBlocks =
    makeAxisBlocks(xRoads);

inline constexpr auto zBlocks =
    makeAxisBlocks(zRoads);


// ==============================================
// EXISTING BUILDING GEOMETRY
// ==============================================

constexpr auto makeBuildings() {

    std::array<
        Box,
        xBlocks.size() * zBlocks.size()
    > a{};

    for (
        std::size_t i = 0;
        i < xBlocks.size();
        ++i
    ) {

        for (
            std::size_t j = 0;
            j < zBlocks.size();
            ++j
        ) {

            const auto x = xBlocks[i];
            const auto z = zBlocks[j];

            const std::size_t k =
                i * zBlocks.size() + j;

            const double width = x.hi - x.lo;
            const double depth = z.hi - z.lo;

            const double setbackX =
                2.5 + double((i + 2*j) % 4);

            const double setbackZ =
                2.0 + double((2*i + j) % 5);

            a[k] = {

                (x.lo + x.hi) * 0.5 +
                ((int(i)*37 + int(j)*19)%7-3)*0.55,

                (z.lo + z.hi) * 0.5 +
                ((int(i)*11 + int(j)*23)%7-3)*0.45,

                std::max(
                    4.0,
                    width*0.5-setbackX
                ),

                std::max(
                    4.0,
                    depth*0.5-setbackZ
                ),

                10.0 +
                2.5*((i*3+j*5)%8) +
                (i%2==0 ? 2.0 : 0.0)
            };
        }
    }

    return a;
}


// ==============================================
// PRESERVE EXISTING LAMPPOSTS
// ==============================================

constexpr auto makeLegacyLamps() {

    std::array<
        Box,
        xBlocks.size() * zBlocks.size()
    > a{};

    for (
        std::size_t i = 0;
        i < xBlocks.size();
        ++i
    ) {

        for (
            std::size_t j = 0;
            j < zBlocks.size();
            ++j
        ) {

            const auto x = xBlocks[i];
            const auto z = zBlocks[j];

            a[i*zBlocks.size()+j] = {

                i%2==0
                    ? x.lo+1.6
                    : x.hi-1.6,

                j%2==0
                    ? z.hi-1.6
                    : z.lo+1.6,

                0.18,
                0.18,
                5.8
            };
        }
    }

    return a;
}


// ==============================================
// INTERSECTION LAMPPOST CONFIGURATION
// ==============================================

inline constexpr double lampOffset =
    roadHalfWidth + 1.6;


constexpr double absValue(double x) {

    return x < 0 ? -x : x;
}


constexpr bool atIntersectionCorner(
    const Box& lamp
) {

    for (double x : xRoads) {

        for (double z : zRoads) {

            if (

                absValue(
                    absValue(lamp.x-x)-lampOffset
                ) < 1e-8 &&

                absValue(
                    absValue(lamp.z-z)-lampOffset
                ) < 1e-8
            ) {

                return true;
            }
        }
    }

    return false;
}


// Count existing lamps outside intersections.

constexpr std::size_t boundaryLampCount() {

    std::size_t count = 0;

    for (auto lamp : makeLegacyLamps()) {

        if (!atIntersectionCorner(lamp))
            ++count;
    }

    return count;
}


// ==============================================
// COMPLETE INTERSECTION LAMP GENERATION
// ==============================================

constexpr auto makeLamps() {

    std::array<
        Box,

        4*xRoads.size()*zRoads.size()
        + boundaryLampCount()

    > result{};

    std::size_t out = 0;


    // Preserve all original lampposts.

    for (auto lamp : makeLegacyLamps()) {

        result[out++] = lamp;
    }


    // Generate all four corners of every
    // intersection.

    for (double x : xRoads) {

        for (double z : zRoads) {

            for (
                double dx :
                {-lampOffset, lampOffset}
            ) {

                for (
                    double dz :
                    {-lampOffset, lampOffset}
                ) {

                    Box lamp{

                        x + dx,

                        z + dz,

                        0.18,
                        0.18,
                        5.8
                    };

                    bool exists = false;


                    // Prevent duplicate lampposts.

                    for (
                        std::size_t i = 0;
                        i < out;
                        ++i
                    ) {

                        if (

                            absValue(
                                result[i].x-lamp.x
                            ) < 1e-8 &&

                            absValue(
                                result[i].z-lamp.z
                            ) < 1e-8
                        ) {

                            exists = true;
                            break;
                        }
                    }

                    if (!exists) {

                        result[out++] = lamp;
                    }
                }
            }
        }
    }

    return result;
}


// ==============================================
// STREETLIGHT AIM DIRECTION
// ==============================================

struct LampAim {

    double x;
    double z;
};


constexpr LampAim lampAim(
    const Box& lamp
) {

    double x = xRoads.front();

    double z = zRoads.front();


    // Find nearest north-south road.

    for (double r : xRoads) {

        if (

            absValue(r-lamp.x) <
            absValue(x-lamp.x)
        ) {

            x = r;
        }
    }


    // Find nearest east-west road.

    for (double r : zRoads) {

        if (

            absValue(r-lamp.z) <
            absValue(z-lamp.z)
        ) {

            z = r;
        }
    }


    // Intersection lamps face the junction.

    if (atIntersectionCorner(lamp)) {

        return {

            x-lamp.x,

            z-lamp.z
        };
    }


    // Boundary lamps face their nearest road.

    if (

        absValue(x-lamp.x) <
        absValue(z-lamp.z)
    ) {

        return {

            x-lamp.x,

            0.0
        };
    }

    return {

        0.0,

        z-lamp.z
    };
}


// ==============================================
// EXISTING ROADSIDE SIGNS
// ==============================================

constexpr auto makeSigns() {

    std::array<
        Box,

        (
            xBlocks.size()*zBlocks.size()+1
        )/2

    > a{};

    std::size_t out = 0;

    const auto originalLamps =
        makeLegacyLamps();


    for (
        std::size_t i = 0;
        i < xBlocks.size();
        ++i
    ) {

        for (
            std::size_t j = 0;
            j < zBlocks.size();
            ++j
        ) {

            if (((i+j)%2)!=0)
                continue;

            Box p =
                originalLamps[
                    i*zBlocks.size()+j
                ];

            p.z += (
                j%3==1 ? -1.2 : 1.2
            );

            p.hx = p.hz = 0.12;

            p.height = 2.4;

            a[out++] = p;
        }
    }

    return a;
}


inline constexpr auto buildings =
    makeBuildings();

inline constexpr auto lamps =
    makeLamps();

inline constexpr auto signs =
    makeSigns();


// ==============================================
// SHARED COLLISION GEOMETRY
// ==============================================

inline constexpr auto solids = [] {

    std::array<
        Box,

        buildings.size() +
        lamps.size() +
        signs.size()

    > a{};

    std::size_t i = 0;

    for (auto b : buildings)
        a[i++] = b;

    for (auto b : lamps)
        a[i++] = b;

    for (auto b : signs)
        a[i++] = b;

    return a;

}();


// ==============================================
// CITY MATERIALS
// ==============================================

enum class Material {

    Asphalt,
    Pavement,
    White,
    Yellow,

    Brick,
    Concrete,
    Sandstone,

    Glass,
    Metal,
    BlueSign,

    Lamp,
    Wall,

    Count
};


struct Piece {

    double x, y, z;

    double sx, sy, sz;

    Material material;
};


// ==============================================
// GENERATE COMPLETE CITY GEOMETRY
// ==============================================

inline std::vector<Piece> makePieces() {

    using M = Material;

    std::vector<Piece> p;

    p.reserve(5000);


    auto add = [&](
        double x,
        double y,
        double z,

        double sx,
        double sy,
        double sz,

        M m
    ) {

        p.push_back({

            x,y,z,

            sx,sy,sz,

            m
        });
    };


    auto solid = [&](
        const Box& b,
        M m
    ) {

        add(

            b.x,
            b.height/2,
            b.z,

            2*b.hx,
            b.height,
            2*b.hz,

            m
        );
    };


    // ==========================================
    // ASPHALT BASE
    // ==========================================

    add(

        0,-0.04,0,

        2*(limit+10.0),
        0.08,
        2*(limit+10.0),

        M::Asphalt
    );


    // ==========================================
    // SIDEWALKS
    // ==========================================

    for (auto x : xBlocks) {

        for (auto z : zBlocks) {

            add(

                (x.lo+x.hi)/2,
                -0.018,
                (z.lo+z.hi)/2,

                x.hi-x.lo,
                0.04,
                z.hi-z.lo,

                M::Pavement
            );
        }
    }


    // ==========================================
    // NORTH-SOUTH ROAD MARKINGS
    // ==========================================

    for (double r : xRoads) {

        for (auto s : zBlocks) {

            const double lo = s.lo+3.2;
            const double hi = s.hi-3.2;

            for (
                double off :
                {-0.13,0.13}
            ) {

                add(

                    r+off,
                    0.005,
                    (lo+hi)/2,

                    0.10,
                    0.006,
                    hi-lo,

                    M::Yellow
                );
            }


            for (
                double t = lo;
                t < hi-0.3;
                t += 5.0
            ) {

                const double len =
                    std::min(2.5,hi-t);

                for (
                    double off :
                    {-laneWidth,laneWidth}
                ) {

                    add(

                        r+off,
                        0.005,
                        t+len/2,

                        0.12,
                        0.006,
                        len,

                        M::White
                    );
                }
            }
        }
    }


    // ==========================================
    // EAST-WEST ROAD MARKINGS
    // ==========================================

    for (double r : zRoads) {

        for (auto s : xBlocks) {

            const double lo = s.lo+3.2;
            const double hi = s.hi-3.2;

            for (
                double off :
                {-0.13,0.13}
            ) {

                add(

                    (lo+hi)/2,
                    0.005,
                    r+off,

                    hi-lo,
                    0.006,
                    0.10,

                    M::Yellow
                );
            }

            for (
                double t = lo;
                t < hi-0.3;
                t += 5.0
            ) {

                const double len =
                    std::min(2.5,hi-t);

                for (
                    double off :
                    {-laneWidth,laneWidth}
                ) {

                    add(

                        t+len/2,
                        0.005,
                        r+off,

                        len,
                        0.006,
                        0.12,

                        M::White
                    );
                }
            }
        }
    }


    // ==========================================
    // ZEBRA CROSSINGS
    // ==========================================

    for (double x : xRoads) {

        for (double z : zRoads) {

            for (
                double sign :
                {-1.0,1.0}
            ) {

                for (
                    int k = -4;
                    k <= 4;
                    ++k
                ) {

                    add(

                        x+1.5*k,
                        0.006,
                        z+sign*8.5,

                        0.65,
                        0.006,
                        2.4,

                        M::White
                    );

                    add(

                        x+sign*8.5,
                        0.006,
                        z+1.5*k,

                        2.4,
                        0.006,
                        0.65,

                        M::White
                    );
                }
            }
        }
    }


    // ==========================================
    // BUILDINGS AND WINDOWS
    // ==========================================

    for (
        std::size_t i = 0;
        i < buildings.size();
        ++i
    ) {

        Box b = buildings[i];

        M m =

            i%3==0 ? M::Brick :

            i%3==1 ? M::Concrete :

                     M::Sandstone;


        Box body = b;

        body.hx -= 0.025;
        body.hz -= 0.025;

        body.height -= 0.4;

        solid(body,m);


        add(

            b.x,
            b.height-0.20,
            b.z,

            2*b.hx,
            0.4,
            2*b.hz,

            M::Metal
        );


        for (
            double y = 2.0;
            y < b.height-1.2;
            y += 3.0
        ) {

            for (
                double x = -b.hx+1.4;
                x < b.hx-1;
                x += 2.5
            ) {

                for (
                    double side :
                    {-1.0,1.0}
                ) {

                    add(

                        b.x+x,
                        y,

                        b.z+
                        side*(b.hz-0.0125),

                        1.35, 1.5, 0.125, M::Glass
                    );
                }
            }


            for (
                double z = -b.hz+1.4;
                z < b.hz-1;
                z += 2.5
            ) {

                for (
                    double side :
                    {-1.0,1.0}
                ) {

                    add(

                        b.x+
                        side*(b.hx-0.0125),

                        y,
                        b.z+z,

                        0.125, 1.5, 1.35, M::Glass
                    );
                }
            }
        }
    }


    // ==========================================
    // ALL 112 LAMPPOSTS
    // ==========================================

    for (auto b : lamps) {

        // Physical lamppost.

        solid(b,M::Metal);


        // Existing lamp housing design.

        add(

            b.x,
            5.85,
            b.z,

            0.8,
            0.28,
            0.8,

            M::Metal
        );


        // Emissive light panel.

        add(

            b.x,
            5.62, b.z, 0.74, 0.20, 0.74, M::Lamp
        );
    }


    // ==========================================
    // EXISTING ROADSIDE SIGNS
    // ==========================================

    for (auto b : signs) {

        solid(b,M::Metal);

        add(

            b.x,2.4,b.z,

            0.86,0.55,0.12,

            M::BlueSign
        );

        add(

            b.x,2.4,b.z+0.065,

            0.58,0.06,0.01,

            M::White
        );

        add(

            b.x,2.4,b.z-0.065,

            0.58,0.06,0.01,

            M::White
        );
    }


    // ==========================================
    // CITY BOUNDARIES
    // ==========================================

    for (
        double side :
        {-1.0,1.0}
    ) {

        add(

            0,
            0.5,
            side*(limit+0.5),

            2*limit+2.0,
            1,
            1,

            M::Wall
        );

        add(

            side*(limit+0.5),
            0.5,
            0,

            1,
            1,
            2*limit,

            M::Wall
        );
    }

    return p;
}

}


// =====================================
// COMPONENT: CityVisualSafety.hpp
// =====================================


// Integrated dependency: CityLayout.hpp

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace CityVisual {

// ==========================================
// STABLE WINDOW LIGHTING DISTRIBUTION
// ==========================================

inline unsigned windowGroup(std::uint32_t n) {

    n += 0x9e3779b9u;

    n = (n ^ (n >> 16)) * 0x85ebca6bu;

    n = (n ^ (n >> 13)) * 0xc2b2ae35u;

    n ^= n >> 16;

    const unsigned p = n % 100;

    // 0: Dark
    // 1: Warm yellow
    // 2: Soft white
    // 3: Cool white

    return p < 30 ? 0 :
           p < 65 ? 1 :
           p < 90 ? 2 : 3;
}


// ==========================================
// 3D CAMERA COLLISION DETECTION
// ==========================================

struct Point3 {

    double x,y,z;
};


inline double hitFraction(

    Point3 a,

    Point3 b,

    const CityLayout::Box& box,

    double padding=.35

){

    const double lo[] = {

        box.x-box.hx-padding,

        -padding,

        box.z-box.hz-padding
    };


    const double hi[] = {

        box.x+box.hx+padding,

        box.height+padding,

        box.z+box.hz+padding
    };


    const double origin[] = {

        a.x,a.y,a.z
    };


    const double delta[] = {

        b.x-a.x,

        b.y-a.y,

        b.z-a.z
    };


    double enter=0,exit=1;


    for(int i=0;i<3;++i){

        if(std::abs(delta[i])<1e-9){

            if(origin[i]<lo[i] ||
               origin[i]>hi[i])

                return 1;

            continue;
        }


        double t0=

            (lo[i]-origin[i])/delta[i];

        double t1=

            (hi[i]-origin[i])/delta[i];


        if(t0>t1)
            std::swap(t0,t1);


        enter=std::max(enter,t0);

        exit=std::min(exit,t1);


        if(enter>exit)
            return 1;
    }


    const double length=

        std::hypot(

            delta[0],

            delta[1],

            delta[2]
        );


    return std::max(

        0.,

        enter-.02/std::max(length,.02)
    );
}


// ==========================================
// CHECK ALL CITY BUILDINGS
// ==========================================

inline double safeFraction(

    Point3 a,

    Point3 b

){

    double result=1;


    for(const auto& box:CityLayout::buildings){

        result=std::min(

            result,

            hitFraction(a,b,box)
        );
    }


    return result;
}


// ==========================================
// SMOOTH CAMERA DISTANCE RECOVERY
// ==========================================

inline double recover(

    double previous,

    double limit,

    double dt

){

    previous=std::clamp(previous,0.,1.);

    limit=std::clamp(limit,0.,1.);


    // Immediately retract when obstructed.

    if(limit<=previous)
        return limit;


    // Smoothly restore the original distance.

    return previous+

        (limit-previous)*

        (1-std::exp(

            -6*std::clamp(dt,0.,.1)
        ));
}

}


// =====================================
// COMPONENT: CityLampField.hpp
// =====================================


// Integrated dependency: CityLayout.hpp

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>
#include <vector>

namespace CityLampField {

inline constexpr double extent=
    CityLayout::limit+10.;

inline constexpr int resolution=512;

inline constexpr double fadeWidth=18.;


// ==========================================
// SMOOTH LIGHT TRANSITIONS
// ==========================================

inline double smooth(double t){

    t=std::clamp(t,0.,1.);

    return t*t*(3.-2.*t);
}


inline double weight(

    double distance,

    double cutoff

){

    return smooth(

        (cutoff-distance)/fadeWidth
    );
}


// ==========================================
// INDIVIDUAL STREETLIGHT ILLUMINATION
// ==========================================

inline double pool(

    double x,

    double z,

    const CityLayout::Box& lamp

){

    const auto aim=
        CityLayout::lampAim(lamp);

    const double len=
        std::hypot(aim.x,aim.z);


    const double dx=

        len>1e-8
            ?3.64*aim.x/len
            :0.;


    const double dz=

        len>1e-8
            ?3.64*aim.z/len
            :0.;


    const double r=

        std::hypot(

            x-lamp.x-dx,

            z-lamp.z-dz
        );


    const double f=

        1.-smooth(r/14.);

    return f*f;
}


// ==========================================
// COMPLETE CITY ILLUMINATION
// ==========================================

inline double illumination(

    double x,

    double z

){

    double sum=0.;

    for(const auto& lamp:CityLayout::lamps){

        sum+=pool(x,z,lamp);
    }

    return std::clamp(sum,0.,1.);
}


// ==========================================
// GENERATE STATIC LIGHTMAP ONCE
// ==========================================

inline std::vector<unsigned char> bake(){

    std::vector<unsigned char> pixels(

        resolution*resolution*4,

        255
    );


    for(int y=0;y<resolution;++y){

        for(int x=0;x<resolution;++x){

            const double wx=

                -extent+

                (x+.5)*2*extent/resolution;


            const double wz=

                -extent+

                (y+.5)*2*extent/resolution;


            const auto value=

                static_cast<unsigned char>(

                    std::lround(

                        255*illumination(wx,wz)
                    )
                );


            const auto i=

                4*(y*resolution+x);


            pixels[i]=

            pixels[i+1]=

            pixels[i+2]=value;
        }
    }

    return pixels;
}

}


// =====================================
// COMPONENT: CityLampPass.hpp
// =====================================


// Integrated dependency: CityLampField.hpp
#include "Rendering.hpp"
#include "Environment.hpp"

#include <memory>


class CityLampPass {

    Shader shader_;

    std::unique_ptr<Texture> field_;


public:

    explicit CityLampPass(

        const std::string& dir

    ):

        shader_(

            dir+"/Rendering.vert#ND_CITY_LAMP_FIELD_VERT",

            dir+"/Rendering.frag#ND_CITY_LAMP_FIELD_FRAG"
        )

    {

        const auto pixels=

            CityLampField::bake();


        field_=std::make_unique<Texture>(

            CityLampField::resolution,

            CityLampField::resolution,

            pixels.data(),

            false
        );
    }


    template<class Draw>

    void draw(

        const glm::mat4& view,

        const glm::mat4& projection,

        Draw drawGround

    )const{


        // ==================================
        // PRESERVE OPENGL STATE
        // ==================================

        GLint program=0,vao=0;

        GLint unit=0,texture=0;

        GLint depthFunc=0;

        GLint srcRGB=0,dstRGB=0;

        GLint srcAlpha=0,dstAlpha=0;

        GLint eqRGB=0,eqAlpha=0;

        GLfloat factor=0,units=0;

        GLboolean depthMask=GL_TRUE;


        glGetIntegerv(

            GL_CURRENT_PROGRAM,&program
        );

        glGetIntegerv(

            GL_VERTEX_ARRAY_BINDING,&vao
        );

        glGetIntegerv(

            GL_ACTIVE_TEXTURE,&unit
        );


        glActiveTexture(GL_TEXTURE0);


        glGetIntegerv(

            GL_TEXTURE_BINDING_2D,&texture
        );

        glGetIntegerv(

            GL_DEPTH_FUNC,&depthFunc
        );

        glGetBooleanv(

            GL_DEPTH_WRITEMASK,&depthMask
        );


        glGetIntegerv(

            GL_BLEND_SRC_RGB,&srcRGB
        );

        glGetIntegerv(

            GL_BLEND_DST_RGB,&dstRGB
        );

        glGetIntegerv(

            GL_BLEND_SRC_ALPHA,&srcAlpha
        );

        glGetIntegerv(

            GL_BLEND_DST_ALPHA,&dstAlpha
        );

        glGetIntegerv(

            GL_BLEND_EQUATION_RGB,&eqRGB
        );

        glGetIntegerv(

            GL_BLEND_EQUATION_ALPHA,&eqAlpha
        );


        glGetFloatv(

            GL_POLYGON_OFFSET_FACTOR,&factor
        );

        glGetFloatv(

            GL_POLYGON_OFFSET_UNITS,&units
        );


        const bool depth=

            glIsEnabled(GL_DEPTH_TEST);

        const bool blend=

            glIsEnabled(GL_BLEND);

        const bool offset=

            glIsEnabled(GL_POLYGON_OFFSET_FILL);


        // ==================================
        // LIGHTMAP RENDERING
        // ==================================

        glEnable(GL_DEPTH_TEST);

        glDepthFunc(GL_LEQUAL);

        glDepthMask(GL_FALSE);


        glEnable(GL_POLYGON_OFFSET_FILL);

        glPolygonOffset(-1.f,-1.f);


        glEnable(GL_BLEND);

        glBlendEquationSeparate(

            GL_FUNC_ADD,GL_FUNC_ADD
        );

        glBlendFuncSeparate(

            GL_ONE,GL_ONE,

            GL_ZERO,GL_ONE
        );


        shader_.use();


        shader_.setMat4("uView",view);

        shader_.setMat4(

            "uProjection",projection
        );


        shader_.setFloat(

            "uExtent",

            float(CityLampField::extent)
        );


        shader_.setInt("uField",0);

        field_->bind(0);


        drawGround();


        // ==================================
        // RESTORE ORIGINAL RENDERING STATE
        // ==================================

        glBindVertexArray(vao);

        glUseProgram(program);


        glActiveTexture(GL_TEXTURE0);

        glBindTexture(

            GL_TEXTURE_2D,texture
        );

        glActiveTexture(unit);


        glBlendFuncSeparate(

            srcRGB,dstRGB,

            srcAlpha,dstAlpha
        );


        glBlendEquationSeparate(

            eqRGB,eqAlpha
        );


        glPolygonOffset(factor,units);

        glDepthFunc(depthFunc);

        glDepthMask(depthMask);


        if(!offset)

            glDisable(GL_POLYGON_OFFSET_FILL);


        if(!blend)

            glDisable(GL_BLEND);


        if(!depth)

            glDisable(GL_DEPTH_TEST);
    }
};


// =====================================
// COMPONENT: CityRenderer.hpp
// =====================================


// Integrated dependency: CityLayout.hpp
// Integrated dependency: CityVisualSafety.hpp
// Integrated dependency: CityLampPass.hpp
#include "Rendering.hpp"
#include "Rendering.hpp"
#include "Environment.hpp"
#include "Lighting.hpp"

#include <memory>
#include <string>
#include <utility>
#include <iostream>
#include <algorithm>
#include <cmath>


class CityRenderer {

    using M = CityLayout::Material;

    static constexpr std::size_t N =
        static_cast<std::size_t>(M::Count);

    inline static constexpr unsigned char
        whitePixel[4] = {255,255,255,255};

    Texture white{
        1,1,whitePixel,false
    };

    std::array<
        std::unique_ptr<Mesh>,N+3
    > meshes{};

    std::array<
        std::unique_ptr<Texture>,N
    > albedo{};

    std::array<
        std::unique_ptr<Texture>,N
    > normalsMap{};

    std::unique_ptr<Mesh> shadowBuildings;

    std::unique_ptr<CityLampPass> lampPass_;


    struct Batch {

        std::vector<Vertex> v;

        std::vector<unsigned int> i;
    };


    // ==========================================
    // APPEND CUBE GEOMETRY
    // ==========================================

    static void append(

        Batch& b,

        const CityLayout::Piece& p
    ) {

        const glm::vec3 size(

            p.sx,p.sy,p.sz
        );

        const glm::vec3 center(

            p.x,p.y,p.z
        );


        const glm::vec3 normals[] = {

            { 1, 0, 0},
            {-1, 0, 0},

            { 0, 1, 0},
            { 0,-1, 0},

            { 0, 0, 1},
            { 0, 0,-1}
        };


        const glm::vec2 uv[] = {

            {0,0},
            {1,0},
            {1,1},
            {0,1}
        };


        for (auto n : normals) {

            const glm::vec3 ref =

                std::abs(n.y)>0.9f

                ? glm::vec3(0,0,1)

                : glm::vec3(0,1,0);


            const glm::vec3 r =

                glm::normalize(
                    glm::cross(ref,n)
                );


            const glm::vec3 u =

                glm::cross(n,r);


            const glm::vec3 c =
                n*0.5f;


            const glm::vec3 corners[] = {

                c-r*0.5f-u*0.5f,

                c+r*0.5f-u*0.5f,

                c+r*0.5f+u*0.5f,

                c-r*0.5f+u*0.5f
            };


            const auto base =

                static_cast<unsigned int>(
                    b.v.size()
                );


            for (int k=0;k<4;++k) {

                Vertex v{};

                v.position =

                    center+corners[k]*size;

                v.normal = n;


                const bool tiled =

                    p.material==M::Asphalt ||

                    p.material==M::Pavement ||

                    p.material==M::Brick ||

                    p.material==M::Concrete ||

                    p.material==M::Sandstone;


                v.texCoords = tiled

                    ? glm::vec2(

                        glm::dot(v.position,r),

                        glm::dot(v.position,u)

                    )*0.5f

                    : uv[k];


                v.normalTexCoords =
                    v.texCoords;

                v.metallicRoughnessTexCoords =
                    uv[k];

                v.emissiveTexCoords =
                    uv[k];

                b.v.push_back(v);
            }


            b.i.insert(

                b.i.end(),

                {
                    base,
                    base+1,
                    base+2,

                    base,
                    base+2,
                    base+3
                }
            );
        }
    }


public:

    // ==========================================
    // INITIALIZE STATIC CITY MESHES
    // ==========================================

    explicit CityRenderer(
        const std::string& dir,

        const std::string& shaders

    ){

        lampPass_=

            std::make_unique<CityLampPass>(
                shaders
            );

        auto load = [&](

            M m,

            const std::string& name,

            bool normal
        ) {

            auto i =

                static_cast<std::size_t>(m);


            albedo[i] =

                std::make_unique<Texture>(

                    dir+"/"+name+".ppm",

                    false
                );


            if (normal) {

                normalsMap[i] =

                    std::make_unique<Texture>(

                        dir+"/"+name+"_normal.ppm",

                        false
                    );
            }
        };


        load(M::Asphalt,"asphalt",true);

        load(M::Pavement,"pavement",true);

        load(M::Brick,"brick",true);

        load(M::Concrete,"concrete",true);

        load(M::Sandstone,"sandstone",true);

        load(M::Glass,"glass",false);


        // ======================================
        // BUILDING SHADOW PROXIES
        // ======================================

        Batch proxy;

        for (
            const auto& b :
            CityLayout::buildings
        ) {

            append(proxy,{

                b.x,

                (b.height-0.4)/2,

                b.z,

                2*(b.hx-0.025),

                b.height-0.4,

                2*(b.hz-0.025),

                M::Concrete
            });
        }


        shadowBuildings =

            std::make_unique<Mesh>(

                proxy.v,

                proxy.i
            );


        std::cout

            << "CITY VISUAL MATERIALS: "

            << "6 albedo maps, "

            << "5 normal maps, "

            << CityLayout::buildings.size()

            << " shadow proxies"

            << std::endl;


        // ======================================
        // MATERIAL BATCH GENERATION
        // ======================================

        std::array<Batch,N+3> batches;

        auto pieces =
            CityLayout::makePieces();


        unsigned windowIndex=0;

        for(const auto& p:pieces){

            std::size_t i=

                static_cast<std::size_t>(
                    p.material
                );

            if(p.material==M::Glass){

                const unsigned g=

                    CityVisual::windowGroup(
                        windowIndex++
                    );

                if(g)
                    i=N+g-1;
            }

            append(batches[i],p);
        }


        std::size_t count = 0;

        std::size_t triangles = 0;


        for (
            std::size_t i=0;
            i<N+3;
            ++i
        ) {

            if (batches[i].i.empty())
                continue;


            meshes[i] =

                std::make_unique<Mesh>(

                    batches[i].v,

                    batches[i].i
                );

            ++count;

            triangles +=
                batches[i].i.size()/3;
        }


        std::cout

            << "CITY GEOMETRY pieces="

            << pieces.size()

            << " batches="

            << count

            << " triangles="

            << triangles

            << std::endl;


        std::cout

            << "CITY LAMPPOSTS: "

            << CityLayout::lamps.size()

            << " total | "

            << 4*CityLayout::xRoads.size()
                *CityLayout::zRoads.size()

            << " intersection lamps | "

            << CityLayout::boundaryLampCount()

            << " boundary lamps"

            << std::endl;
    }


    // ==========================================
    // RENDER CITY MATERIAL BATCHES
    // ==========================================

    void draw(

        const Shader& s,

        bool shadow,

        bool night,

        bool contact

    ) const {

        const glm::vec3 colors[N] = {

            // Asphalt
            {0.055f,0.060f,0.065f},

            // Pavement
            {0.38f,0.39f,0.40f},

            // White road markings
            {0.85f,0.86f,0.83f},

            // Yellow road markings
            {0.9f,0.62f,0.05f},

            // Brick buildings
            {0.42f,0.16f,0.10f},

            // Concrete buildings
            {0.43f,0.46f,0.49f},

            // Sandstone buildings
            {0.62f,0.48f,0.32f},

            // Glass
            {0.16f,0.24f,0.32f},

            // Metal
            {0.16f,0.19f,0.22f},

            // Signs
            {0.045f,0.15f,0.48f},

            // Lamp panels
            {0.82f,0.78f,0.62f},

            // Boundary walls
            {0.31f,0.33f,0.36f}
        };


        // ======================================
        // INITIALIZE MATERIAL STATE
        // ======================================

        white.bind(0);

        white.bind(1);

        white.bind(2);


        s.setMat4(
            "uModel",
            glm::mat4(1)
        );

        s.setInt(
            "uEmissiveMap",
            0
        );

        s.setFloat("uNormalScale",1);

        s.setFloat("uSpecularFactor",1);

        s.setVec3(
            "uSpecularColor",
            glm::vec3(1)
        );

        s.setVec3(
            "uLightingVisibility",
            glm::vec3(1)
        );

        s.setBool(
            "uHasNormalMap",
            false
        );

        s.setBool(
            "uHasMetallicRoughnessMap",
            false
        );

        s.setFloat("uAlpha",1);

        s.setInt("uAlphaMode",0);

        s.setFloat("uAlphaCutoff",0.5f);

        s.setBool("uUnlit",false);


        // ======================================
        // DRAW MATERIAL BATCHES
        // ======================================

        if (shadow)
            shadowBuildings->draw();


        for (
            std::size_t i=0;
            i<N+3;
            ++i
        ) {

            if (!meshes[i])
                continue;


            const bool litWindow=i>=N;

            const std::size_t materialIndex=

                litWindow

                    ?static_cast<std::size_t>(M::Glass)

                    :i;

            const auto m=

                static_cast<M>(materialIndex);


            const bool flat =

                i <= static_cast<std::size_t>(
                    M::Yellow
                );


            if (

                shadow && (

                    flat ||

                    m==M::Glass ||

                    m==M::Brick ||

                    m==M::Concrete ||

                    m==M::Sandstone
                )
            ) {

                continue;
            }


            if(!shadow && night && litWindow)

                white.bind(0);

            else if(!shadow && albedo[materialIndex])

                albedo[materialIndex]->bind(0);

            else
                white.bind(0);


            const bool hasNormal =

                !shadow && bool(normalsMap[materialIndex]);


            if (hasNormal)
                normalsMap[materialIndex]->bind(2);

            else
                white.bind(2);


            s.setBool(

                "uHasNormalMap",

                hasNormal
            );


            s.setBool(

                "uContactEnabled",

                !shadow && contact && flat
            );


            s.setVec3(
                "uTint",
                colors[materialIndex]
            );


            s.setFloat(

                "uMetallic",

                m==M::Metal ? 0.45f :

                m==M::Glass ? 0.25f :

                              0.0f
            );


            s.setFloat(

                "uRoughness",

                m==M::Glass ? 0.24f :

                m==M::Metal ? 0.48f :

                              0.86f
            );


            // All lamppost panels emit light
            // visually during nighttime.

            s.setVec3(

                "uEmissiveRadiance",

                !shadow && night && m==M::Lamp

                    ? glm::vec3(
                        4.0f,3.2f,2.2f
                    )

                    : glm::vec3(0)
            );


            if(!shadow && night && litWindow){

                const glm::vec3 glow[] = {

                    // Warm yellow.

                    {2.0f,1.25f,.55f},

                    // Soft white.

                    {1.6f,1.5f,1.25f},

                    // Cool white.

                    {1.05f,1.45f,1.8f}
                };

                s.setVec3(

                    "uEmissiveRadiance",

                    glow[i-N]
                );

                s.setVec3(

                    "uTint",

                    glm::vec3(.18f)
                );
            }

            meshes[i]->draw();
        }


        // ======================================
        // RESTORE MATERIAL STATE
        // ======================================

        white.bind(0);

        white.bind(2);

        s.setBool(
            "uHasNormalMap",
            false
        );

        s.setVec3(
            "uEmissiveRadiance",
            glm::vec3(0)
        );

        s.setBool(
            "uContactEnabled",
            false
        );
    }


    // ==========================================
    // NEARBY STREETLIGHT ILLUMINATION
    // ==========================================

    void drawNightGround(

        const glm::mat4& view,

        const glm::mat4& projection

    )const{

        lampPass_->draw(

            view,projection,

            [&](){

                for(

                    std::size_t i=0;

                    i<=static_cast<std::size_t>(
                        M::Yellow
                    );

                    ++i

                ){

                    if(meshes[i])

                        meshes[i]->draw();
                }
            }
        );
    }

    static LightManager lights(

        const LightManager& base,

        const glm::vec3& position
    ) {

        LightManager result = base;


        std::array<

            std::pair<double,std::size_t>,

            CityLayout::lamps.size()

        > order{};


        // Calculate distance to each lamppost.

        for (
            std::size_t i=0;
            i<order.size();
            ++i
        ) {

            const auto& b =
                CityLayout::lamps[i];

            const double dx =
                b.x-position.x;

            const double dz =
                b.z-position.z;


            order[i] = {

                dx*dx+dz*dz,

                i
            };
        }


        // Preserve existing GPU light limit.

        std::sort(

            order.begin(),

            order.end()
        );


        const std::size_t count =

            std::min(

                std::size_t(8),

                order.size()
            );

        const double cutoff=

            count<order.size()

                ?std::sqrt(order[count].first)

                :1e6;


        for (
            std::size_t i=0;
            i<count;
            ++i
        ) {

            const auto& b =

                CityLayout::lamps[
                    order[i].second
                ];


            // Aim at intersection or nearest road.

            const auto aim =
                CityLayout::lampAim(b);


            const double length =

                std::hypot(

                    aim.x,

                    aim.z
                );


            float dx = 0.0f;

            float dz = 0.0f;


            if (length>1e-8) {

                dx = static_cast<float>(

                    0.65*aim.x/length
                );

                dz = static_cast<float>(

                    0.65*aim.z/length
                );
            }


            result.addSpot({

                glm::vec3(

                    b.x,

                    5.60,

                    b.z
                ),


                glm::normalize(

                    glm::vec3(

                        dx,

                        -1.0f,

                        dz
                    )
                ),


                glm::vec3(

                    1.0f,

                    0.82f,

                    0.58f
                ),


                180.0f*float(

                    CityLampField::weight(

                        std::sqrt(order[i].first),

                        cutoff
                    )
                ),

                18.0f,

                30.0f,

                65.0f,

                true
            });
        }

        return result;
    }
};
