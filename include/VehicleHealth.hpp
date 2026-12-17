#pragma once

// =====================================
// NEONDRIVE MODULE: VehicleHealth.hpp
// =====================================


// =====================================
// COMPONENT: VehicleHealth.hpp
// =====================================


#include <algorithm>
#include <cmath>
#include <cstdint>

class VehicleHealth {
public:
    static constexpr double maxHealth = 100.0;
    static constexpr double harmlessEnergy = 2000.0;
    static constexpr double damageScaleEnergy = 180000.0;
    static constexpr double maxDamagePerImpact = 25.0;
    static constexpr double respawnDelay = 5.0;

    double value() const { return health_; }
    bool destroyed() const { return health_ <= 0; }
    double destroyedSeconds() const { return deadTime_; }
    double lastDamage() const { return lastDamage_; }

    std::uint64_t destructions() const {
        return destructions_;
    }

    std::uint64_t respawns() const {
        return respawns_;
    }

    void reset() {
        *this = VehicleHealth{};
    }

    double impact(double energy) {

        if (destroyed() ||
            !std::isfinite(energy) ||
            energy <= harmlessEnergy)
            return 0;

        lastDamage_ = std::min({
            health_,
            maxDamagePerImpact,
            maxHealth * std::clamp(
                (energy-harmlessEnergy) /
                (damageScaleEnergy-harmlessEnergy),
                0.0, 1.0
            )
        });

        health_ -= lastDamage_;

        if (destroyed()) {
            ++destructions_;
            deadTime_ = 0;
        }

        return lastDamage_;
    }

    void update(double dt) {

        if (destroyed() &&
            std::isfinite(dt) && dt > 0)

            deadTime_ = std::min(
                respawnDelay, deadTime_+dt
            );
    }

    bool readyToRespawn() const {
        return destroyed() &&
               deadTime_ >= respawnDelay-1e-9;
    }

    bool respawn() {

        if (!readyToRespawn())
            return false;

        health_ = maxHealth;
        deadTime_ = lastDamage_ = 0;

        ++respawns_;

        return true;
    }

private:
    double health_ = maxHealth;
    double deadTime_ = 0;
    double lastDamage_ = 0;

    std::uint64_t destructions_ = 0;
    std::uint64_t respawns_ = 0;
};
