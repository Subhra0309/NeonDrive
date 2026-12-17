#pragma once

// =====================================
// NEONDRIVE MODULE: VehiclePhysics.hpp
// =====================================


// =====================================
// COMPONENT: TrafficSignalPoleColliders.hpp
// =====================================

#include "City.hpp"
#include <array>
#include <cstddef>

namespace TrafficSignalPoleColliders {

inline constexpr std::size_t count = 0;

inline constexpr std::array<CityLayout::Box, count> poles{};

}


// =====================================
// COMPONENT: VehiclePhysics.hpp
// =====================================



#include "City.hpp"
// Integrated dependency: TrafficSignalPoleColliders.hpp

#include <algorithm>
#include <array>
#include <cmath>

namespace VehiclePhysics {

// Physics constants.

constexpr double pi = 3.14159265358979323846;
constexpr double mass = 1600.0;
constexpr double gravity = 9.81;
constexpr double friction = 0.95;

constexpr double grip = friction * gravity;
constexpr double wheelbase = 2.69;

constexpr double halfWidth = 2.02152 / 2.0;
constexpr double halfLength = 4.5 / 2.0;

constexpr double limit = 70.0;
constexpr double cityLimit = CityLayout::limit;
constexpr double skin = 0.02;


// Independent environment boundaries.

constexpr double boundaryLimit(bool city) {

    return city ? cityLimit : limit;
}


// Collision geometry.

struct Pose {

    double x = 0;
    double z = 0;
    double yaw = 0;
};

using Box = CityLayout::Box;


inline constexpr std::array<Box, 3> obstacles{{

    {  0,  24, 3.0, 1.0, 1.2 },
    { 18, -12, 2.5, 2.0, 1.2 },
    {-18,  12, 2.0, 2.0, 1.2 }
}};


// Generate boundary walls for either environment.

constexpr std::array<Box, 4> makeWalls(double edge) {

    return {{

        {0, edge + 0.5, edge + 1, 0.5, 1},

        {0, -edge - 0.5, edge + 1, 0.5, 1},

        {edge + 0.5, 0, 0.5, edge, 1},

        {-edge - 0.5, 0, 0.5, edge, 1}
    }};
}

inline constexpr auto walls = makeWalls(limit);

inline constexpr auto cityWalls = makeWalls(cityLimit);


// Combined city collision count.

inline constexpr std::size_t cityColliderCount =

    CityLayout::solids.size() +

    TrafficSignalPoleColliders::poles.size();


// Separating Axis Theorem.

inline bool overlaps(

    const Pose& p,

    const Box& b,

    double padding = 0

) {

    const double c = std::cos(p.yaw);
    const double s = std::sin(p.yaw);

    const double ac = std::abs(c);
    const double as = std::abs(s);

    const double w = halfWidth + padding;
    const double l = halfLength + padding;

    const double dx = b.x - p.x;
    const double dz = b.z - p.z;

    return

        std::abs(dx) <= w*ac + l*as + b.hx &&

        std::abs(dz) <= w*as + l*ac + b.hz &&

        std::abs(dx*c - dz*s) <=
            w + b.hx*ac + b.hz*as &&

        std::abs(dx*s + dz*c) <=
            l + b.hx*as + b.hz*ac;
}


// Complete collision-free pose test.

inline bool clear(

    const Pose& p,

    bool useObstacles,

    double padding = 0,

    bool city = false

) {

    const double c = std::abs(std::cos(p.yaw));
    const double s = std::abs(std::sin(p.yaw));

    const double w = halfWidth + padding;
    const double l = halfLength + padding;

    const double edge = boundaryLimit(city);


    // Complete vehicle footprint boundary check.

    if (

        std::abs(p.x) + w*c + l*s >= edge ||

        std::abs(p.z) + w*s + l*c >= edge

    ) {

        return false;
    }


    if (city) {

        // Preserve all 166 original city colliders.

        for (const auto& b : CityLayout::solids) {

            if (overlaps(p, b, padding))
                return false;
        }


        // Phase 11.5: Traffic signal pole collisions.

        for (const auto& b :
             TrafficSignalPoleColliders::poles) {

            if (overlaps(p, b, padding))
                return false;
        }
    }


    // Preserve original training obstacles.

    if (useObstacles) {

        for (const auto& b : obstacles) {

            if (overlaps(p, b, padding))
                return false;
        }
    }

    return true;
}


// Pose interpolation.

inline Pose interpolate(

    const Pose& a,

    const Pose& b,

    double t

) {

    return {

        a.x + (b.x-a.x)*t,

        a.z + (b.z-a.z)*t,

        a.yaw + (b.yaw-a.yaw)*t
    };
}


// Conservative swept collision detection.

inline double sweep(

    const Pose& a,

    const Pose& b,

    bool useObstacles,

    bool city = false

) {

    const double radius =
        std::hypot(halfWidth, halfLength);

    const double motion =

        std::hypot(b.x-a.x, b.z-a.z) +

        radius * std::abs(b.yaw-a.yaw);

    const int n = std::max(

        1,

        static_cast<int>(std::ceil(motion/0.025))
    );


    for (int i = 0; i < n; ++i) {

        const double middle = (i+0.5)/n;

        if (!clear(

            interpolate(a, b, middle),

            useObstacles,

            skin + motion/(2*n),

            city

        )) {

            return static_cast<double>(i)/n;
        }
    }

    return 1.0;
}


// Friction-limited longitudinal acceleration.

inline double forceAcceleration(double requested) {

    return std::clamp(

        mass * requested,

        -mass * grip,

        mass * grip

    ) / mass;
}


// Traction-limited vehicle curvature.

inline double curvature(

    double steering,

    double speed,

    double longitudinal

) {

    const double requested =

        std::tan(steering*pi/180.0) /

        wheelbase;

    if (std::abs(speed) < 1e-6)
        return requested;

    const double available = std::sqrt(

        std::max(

            0.0,

            grip*grip - longitudinal*longitudinal
        )
    );

    const double cap = available/(speed*speed);

    return std::clamp(requested, -cap, cap);
}


// Calculate candidate vehicle movement.

inline Pose advance(

    const Pose& p,

    double distance,

    double k

) {

    const double turn = distance*k;

    return {

        p.x + distance *
            std::sin(p.yaw + turn*0.5),

        p.z + distance *
            std::cos(p.yaw + turn*0.5),

        p.yaw + turn
    };
}

} // namespace VehiclePhysics
