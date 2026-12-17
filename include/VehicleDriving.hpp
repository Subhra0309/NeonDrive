#pragma once

// =====================================
// NEONDRIVE MODULE: VehicleDriving.hpp
// =====================================


// =====================================
// COMPONENT: Steering.hpp
// =====================================


#include <algorithm>
#include <cmath>

class Steering {

public:

    Steering() = default;

    // ==================================================
    // UPDATE PROGRESSIVE STEERING ANGLE
    // ==================================================

    void update(
        bool leftPressed,
        bool rightPressed,
        float deltaTime
    ) {

        float dt = std::clamp(
            deltaTime,
            0.0f,
            0.1f
        );

        float targetAngle = 0.0f;
        float movementSpeed = returnSpeed;

        // Progressive left steering
        if (leftPressed && !rightPressed) {

            targetAngle = maxSteeringAngle;
            movementSpeed = steeringSpeed;
        }

        // Progressive right steering
        else if (rightPressed && !leftPressed) {

            targetAngle = -maxSteeringAngle;
            movementSpeed = steeringSpeed;
        }

        // When neither or both keys are pressed,
        // smoothly return to the neutral position.

        float maxMovement = movementSpeed * dt;

        float difference =
            targetAngle - currentAngle;

        // Gradually approach the target angle
        if (std::abs(difference) <= maxMovement) {

            currentAngle = targetAngle;

        } else {

            currentAngle += std::copysign(
                maxMovement,
                difference
            );
        }

        // Restrict steering to the maximum limit
        currentAngle = std::clamp(
            currentAngle,
            -maxSteeringAngle,
            maxSteeringAngle
        );
    }

    // ==================================================
    // GET CURRENT STEERING ANGLE
    // ==================================================

    float getAngle() const {

        return currentAngle;
    }

    // ==================================================
    // GET STEERING ANGLE IN RADIANS
    // ==================================================

    float getAngleRadians() const {

        constexpr float PI =
            3.14159265358979323846f;

        return currentAngle * PI / 180.0f;
    }

    // ==================================================
    // GET NORMALIZED STEERING ANGLE
    // ==================================================

    float getNormalizedAngle() const {

        return currentAngle / maxSteeringAngle;
    }

    // ==================================================
    // GET MAXIMUM STEERING ANGLE
    // ==================================================

    float getMaxAngle() const {

        return maxSteeringAngle;
    }

    // ==================================================
    // RESET STEERING
    // ==================================================

    void reset() {

        currentAngle = 0.0f;
    }

private:

    // Current front-wheel steering angle
    float currentAngle = 0.0f;

    // Maximum front-wheel steering angle
    static constexpr float maxSteeringAngle = 35.0f;

    // Reduced steering rotation speed
    static constexpr float steeringSpeed = 25.0f;

    // Reduced return-to-centre speed
    static constexpr float returnSpeed = 40.0f;
};


// =====================================
// COMPONENT: VehicleDrivingController.hpp
// =====================================



// Integrated dependency: Steering.hpp
#include "VehiclePhysics.hpp"
#include "VehicleHealth.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <utility>

class VehicleDrivingController {

public:

    enum class Gear {
        Neutral,
        Forward,
        Reverse
    };

    struct Input {

        bool forward = false;
        bool backward = false;
        bool left = false;
        bool right = false;
        bool brake = false;
    };

    struct State {

        double x = 0;
        double z = 0;
        double yaw = 0;

        double speed = 0;
        double steering = 0;
        double travel = 0;

        Gear gear = Gear::Neutral;

        bool braking = false;
        bool blocked = false;
        bool tractionLimited = false;

        double longitudinalAcceleration = 0;
        double lateralAcceleration = 0;

        std::uint64_t collisionCount = 0;

        double impactSpeed = 0;
        double impactEnergy = 0;
        double impactImpulse = 0;
    };

    static constexpr double maxForward =
        120.0/3.6;

    static constexpr double maxReverse =
        20.0/3.6;

    static constexpr double limit =
        VehiclePhysics::limit;

    static constexpr double pi =
        VehiclePhysics::pi;


    const State& state() const {

        return s;
    }


    float cockpitSteeringInputAngle() const {

        return cockpitSteeringController.getAngle();
    }


    // ==========================================
    // DYNAMIC COLLISION CALLBACK
    // ==========================================

    using DynamicSweep = std::function<double(

        const VehiclePhysics::Pose&,

        const VehiclePhysics::Pose&

    )>;


    void setDynamicSweep(DynamicSweep sweep) {

        dynamicSweep_ = std::move(sweep);
    }


    // ==========================================
    // ENVIRONMENT CONFIGURATION
    // ==========================================

    void enableTrainingObstacles(bool enabled) {

        training = enabled;

        city = false;

        reset();
    }


    void enableCity() {

        training = false;

        city = true;

        reset();
    }


    const VehicleHealth& health() const {
        return health_;
    }

    void enableHealth(bool enabled = true) {
        healthEnabled_ = enabled;
        health_.reset();
    }

    void reset() {
        health_.reset();
        resetMotion();
    }

private:
    void resetMotion() {

        s = {};

        if (city) {

            s.x = CityLayout::spawnX;

            s.z = CityLayout::spawnZ;
        }

        steeringController.reset();

        cockpitSteeringController.reset();

        blockedDirection = 0;
    }


    // ==========================================
    // PHYSICS UPDATE
    // ==========================================

public:
    void update(

        const Input& in,

        double dt

    ) {

        s.travel = 0;

        if (!std::isfinite(dt) || dt <= 0)
            return;

        dt = std::min(dt,0.1);

        if (healthEnabled_ && health_.destroyed()) {

            health_.update(dt);

            if (health_.readyToRespawn()) {

                const VehiclePhysics::Pose spawn{
                    city ? CityLayout::spawnX : 0.0,
                    city ? CityLayout::spawnZ : 0.0,
                    0.0
                };

                if (sweepMotion(spawn,spawn) >= 1.0 &&
                    health_.respawn()) {

                    const auto count = s.collisionCount;

                    resetMotion();

                    s.collisionCount = count;
                }
            }

            return;
        }

        const int steps =

            static_cast<int>(
                std::ceil(dt*120.0)
            );

        for (int i=0;i<steps;++i) {

            step(in,dt/steps);

            if (healthEnabled_ && health_.destroyed())
                break;
        }
    }


private:

    State s;
    VehicleHealth health_;
    bool healthEnabled_ = false;

    Steering steeringController;

    Steering cockpitSteeringController;

    DynamicSweep dynamicSweep_;

    bool training = false;

    bool city = false;

    int blockedDirection = 0;


    // ==========================================
    // COMBINED STATIC AND DYNAMIC COLLISION
    // ==========================================

    double sweepMotion(

        const VehiclePhysics::Pose& from,

        const VehiclePhysics::Pose& to

    ) const {

        const double fixed =

            VehiclePhysics::sweep(

                from,

                to,

                training,

                city
            );


        // Training-pad physics remains unchanged.

        if (!city || !dynamicSweep_)

            return fixed;


        // Sweep against autonomous vehicles.

        const double moving =
            dynamicSweep_(from,to);

        if (!std::isfinite(moving))
            return 0;


        // Stop at whichever collision occurs first.

        return std::min(

            fixed,

            std::clamp(moving,0.0,1.0)
        );
    }


    static double approach(

        double value,

        double target,

        double amount

    ) {

        return value+std::clamp(

            target-value,

            -amount,

            amount
        );
    }


    // ==========================================
    // INDIVIDUAL PHYSICS SUBSTEP
    // ==========================================

    void step(

        const Input& in,

        double dt

    ) {

        namespace P = VehiclePhysics;


        // Physical front wheels immediately center.

        if (!in.left && !in.right) {

            steeringController.reset();

        } else {

            steeringController.update(

                in.left,

                in.right,

                static_cast<float>(dt)
            );
        }

        s.steering =
            steeringController.getAngle();


        // Preserve smooth cockpit wheel animation.

        cockpitSteeringController.update(

            in.left,

            in.right,

            static_cast<float>(dt)
        );


        // ======================================
        // PEDAL AND BRAKING STATE
        // ======================================

        const double old = s.speed;

        s.blocked = false;

        s.braking =

            in.brake ||

            (in.forward && in.backward) ||

            (in.backward && old > 0) ||

            (in.forward && old < 0);


        const int direction =

            (!s.braking && in.forward)

                ? 1

                : (!s.braking && in.backward)

                    ? -1 : 0;


        const P::Pose start{

            s.x,

            s.z,

            s.yaw*pi/180.0
        };


        s.longitudinalAcceleration = 0;

        s.lateralAcceleration = 0;

        s.tractionLimited = false;


        // ======================================
        // STABLE COLLISION CONTACT LATCH
        // ======================================

        if (

            old == 0 &&

            direction != 0 &&

            direction == blockedDirection

        ) {

            const auto probe = P::advance(

                start,

                direction*0.15,

                P::curvature(s.steering,0,0)
            );


            if (sweepMotion(start,probe) < 1.0) {

                s.blocked = true;

                s.braking = true;

                s.gear = Gear::Neutral;

                return;
            }
        }


        // ======================================
        // FRICTION-LIMITED ACCELERATION
        // ======================================

        if (s.braking) {

            s.speed = approach(

                old,

                0,

                P::forceAcceleration(

                    in.brake ? 12.0 : 9.0

                )*dt
            );

        } else if (in.forward) {

            s.speed = std::min(

                maxForward,

                old+P::forceAcceleration(2.925)*dt
            );

        } else if (in.backward) {

            s.speed = std::max(

                -maxReverse,

                old-P::forceAcceleration(2.5)*dt
            );

        } else {

            s.speed = approach(

                old,

                0,

                P::forceAcceleration(1.2)*dt
            );
        }


        s.longitudinalAcceleration =

            (s.speed-old)/dt;


        // ======================================
        // TRACTION-LIMITED STEERING
        // ======================================

        const double mean =
            (old+s.speed)*0.5;

        const double distance =
            mean*dt;

        const double k = P::curvature(

            s.steering,

            mean,

            s.longitudinalAcceleration
        );

        s.lateralAcceleration =
            mean*mean*k;

        s.tractionLimited =

            std::abs(

                k-

                std::tan(s.steering*pi/180.0)

                /P::wheelbase

            ) > 1e-9;


        // ======================================
        // COLLISION DETECTION AND RESPONSE
        // ======================================

        if (distance != 0) {

            const auto end = P::advance(

                start,

                distance,

                k
            );


            // Combined static and NPC sweep.

            const double fraction =
                sweepMotion(start,end);


            const auto accepted = P::interpolate(

                start,

                end,

                fraction
            );


            s.x = accepted.x;

            s.z = accepted.z;

            s.yaw = std::remainder(

                accepted.yaw*180.0/pi,

                360.0
            );


            // Rotate wheels only through accepted
            // physically travelled distance.

            s.travel += distance*fraction;


            // ==================================
            // IMPACT RESPONSE
            // ==================================

            if (fraction < 1.0) {

                const int hitDirection =

                    distance > 0 ? 1 : -1;


                if (

                    blockedDirection != hitDirection ||

                    old != 0

                ) {

                    ++s.collisionCount;

                    s.impactSpeed = std::abs(

                        old+

                        (s.speed-old)*fraction
                    );

                    s.impactEnergy =

                        0.5*P::mass*

                        s.impactSpeed*

                        s.impactSpeed;

                    s.impactImpulse =

                        P::mass*s.impactSpeed;

                    if (healthEnabled_)
                        health_.impact(s.impactEnergy);
                }


                blockedDirection = hitDirection;

                s.speed = 0;

                s.blocked = true;

                s.braking = true;

            } else {

                blockedDirection = 0;
            }
        }


        // ======================================
        // AUTOMATIC GEAR SYNCHRONIZATION
        // ======================================

        s.gear =

            s.speed > 0

                ? Gear::Forward

                : s.speed < 0

                    ? Gear::Reverse

                    : Gear::Neutral;
    }
};
