#pragma once

// =====================================
// NEONDRIVE MODULE: NPCTraffic.hpp
// =====================================


// =====================================
// COMPONENT: NPCTrafficState.hpp
// =====================================



#include "RoadGraph.hpp"
#include "VehiclePhysics.hpp"
#include "TrafficSignals.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>

namespace NPCTraffic {

using VehicleId = std::uint64_t;

inline constexpr VehicleId invalidId = 0;
inline constexpr std::size_t defaultCapacity = 32;

inline constexpr double speedLimit = 50.0/3.6;
inline constexpr double intersectionSpeed = 3.5;
inline constexpr double exitClearance = 5.5;
inline constexpr double pathTolerance = 1e-8;

inline constexpr double laneChangeLength = 20.0;
inline constexpr double laneChangeMargin = 10.0;
inline constexpr double laneChangeMinSpeed = 3.0;
inline constexpr double laneChangeMaxSpeed = 10.0;


// ==============================================
// VEHICLE MOTION STATES
// ==============================================

enum class Motion {
    Stopped,
    Cruising,
    Braking,
    WaitingForSignal,
    FollowingVehicle,
    TraversingIntersection,
    ChangingLane
};


// ==============================================
// INDIVIDUAL NPC STATE
// ==============================================

struct VehicleState {

    VehicleId id = invalidId;

    int laneId = -1;
    int plannedConnector = -1;

    double progress = 0;

    VehiclePhysics::Pose pose{};

    double speed = 0;
    double targetSpeed = 0;

    Motion motion = Motion::Stopped;

    int activeConnector = -1;
    double crossingProgress = 0;

    int changeTarget = -1;
    int changeConnector = -1;

    double changeStart = 0;

    VehicleId passing = invalidId;

    bool crossing() const {
        return activeConnector != -1;
    }

    bool changing() const {
        return changeTarget != -1;
    }
};


// ==============================================
// CONTINUOUS INTERSECTION PATH
// ==============================================

struct CrossingPath {

    const RoadGraph::Lane& in;
    const RoadGraph::Lane& out;
    const RoadGraph::Connector& connector;

    double entry;
    double exit;

    double approachLength() const {
        return in.length-entry;
    }

    double length() const {
        return approachLength()
            + connector.length + exit;
    }

    VehiclePhysics::Pose poseAt(double s) const {

        s = std::clamp(s,0.0,length());

        const double yaw = std::atan2(
            in.direction.x,
            in.direction.z
        );

        const double q = s-approachLength();

        RoadGraph::Point p;

        double heading = yaw;

        if (q <= 0) {

            p = in.start + in.direction*(entry+s);

        } else if (q < connector.length) {

            if (
                connector.turn ==
                    RoadGraph::Turn::Straight
            ) {

                p = in.end + in.direction*q;

            } else {

                const double sign =

                    connector.turn ==
                        RoadGraph::Turn::Left

                    ? 1.0 : -1.0;

                const double angle =
                    q/connector.radius;

                p = in.end

                    + in.direction*(
                        connector.radius*
                        std::sin(angle)
                    )

                    + RoadGraph::left(in.direction)*(
                        sign*connector.radius*
                        (1-std::cos(angle))
                    );

                heading += sign*angle;
            }

        } else {

            p = out.start + out.direction*(
                q-connector.length
            );

            if (
                connector.turn !=
                    RoadGraph::Turn::Straight
            ) {

                heading +=

                    connector.turn ==
                        RoadGraph::Turn::Left

                    ? RoadGraph::pi/2

                    : connector.turn == RoadGraph::Turn::UTurn
                        ? -RoadGraph::pi : -RoadGraph::pi/2;
            }
        }

        return {p.x,p.z,heading};
    }
};


// ==============================================
// SMOOTH LANE CHANGE PATH
// ==============================================

// Quintic lateral displacement.
// Zero slope and curvature at both endpoints.

struct LaneChangePath {

    const RoadGraph::Lane& from;
    const RoadGraph::Lane& to;

    double start;

    double end() const {
        return start+laneChangeLength;
    }

    double fraction(double s) const {

        return std::clamp(
            (s-start)/laneChangeLength,
            0.0,
            1.0
        );
    }

    double slope(double s) const {

        const double u = fraction(s);

        return 30*u*u*(1-u)*(1-u)
            / laneChangeLength;
    }

    double scale(double s) const {

        return RoadGraph::norm(

            from.direction +

            (to.start-from.start)*slope(s)
        );
    }

    VehiclePhysics::Pose poseAt(double s) const {

        const double u = fraction(s);

        const double blend =
            u*u*u*(10+u*(-15+6*u));

        const auto delta =
            to.start-from.start;

        const auto p =

            from.start +

            from.direction*s +

            delta*blend;

        const auto d =
            from.direction+delta*slope(s);

        return {

            p.x,

            p.z,

            std::atan2(d.x,d.z)
        };
    }
};


// ==============================================
// NPC FLEET MANAGEMENT
// ==============================================

class Fleet {

    const RoadGraph::Graph& graph_;

    std::size_t capacity_;

    VehicleId nextId_ = 1;

    std::map<VehicleId,VehicleState> vehicles_;


    const RoadGraph::Lane* lane(int id) const {

        if (
            id < 0 ||
            static_cast<std::size_t>(id)
                >= graph_.lanes.size()
        )
            return nullptr;

        const auto& l = graph_.lanes[id];

        return l.id == id ? &l : nullptr;
    }

    static bool validProgress(
        const RoadGraph::Lane& l,
        double s
    ) {

        return std::isfinite(s)
            && s >= 0
            && s <= l.length;
    }

    static VehiclePhysics::Pose poseAt(
        const RoadGraph::Lane& l,
        double s
    ) {

        const auto p =
            l.start+l.direction*s;

        return {

            p.x,

            p.z,

            std::atan2(
                l.direction.x,
                l.direction.z
            )
        };
    }

    static bool validSpeed(double v) {

        return std::isfinite(v)
            && v >= 0
            && v <= speedLimit;
    }


public:

    explicit Fleet(
        const RoadGraph::Graph& graph,
        std::size_t capacity = defaultCapacity
    )

        : graph_(graph),
          capacity_(capacity)

    {}

    Fleet(const Fleet&) = delete;

    Fleet& operator=(const Fleet&) = delete;


    std::size_t size() const {
        return vehicles_.size();
    }

    std::size_t capacity() const {
        return capacity_;
    }

    const std::map<VehicleId,VehicleState>&
    vehicles() const {
        return vehicles_;
    }

    const VehicleState* find(VehicleId id) const {

        auto it = vehicles_.find(id);

        return it == vehicles_.end()
            ? nullptr
            : &it->second;
    }


    // ==========================================
    // VEHICLE REGISTRATION
    // ==========================================

    VehicleId registerOnLane(
        int laneId,
        double progress
    ) {

        const auto* l = lane(laneId);

        if (
            !l ||
            !validProgress(*l,progress) ||
            size() >= capacity_ ||
            nextId_ ==
                std::numeric_limits<VehicleId>::max()
        )
            return invalidId;

        VehicleState v;

        v.id = nextId_;
        v.laneId = laneId;
        v.progress = progress;
        v.pose = poseAt(*l,progress);

        vehicles_.emplace(v.id,v);

        ++nextId_;

        return v.id;
    }

    bool remove(VehicleId id) {
        return vehicles_.erase(id) == 1;
    }


    // ==========================================
    // ROUTE MANAGEMENT
    // ==========================================

    bool setPlannedConnector(
        VehicleId id,
        int connectorId
    ) {

        auto it = vehicles_.find(id);

        if (it == vehicles_.end())
            return false;

        if (it->second.crossing())

            return connectorId ==
                it->second.activeConnector;

        if (it->second.changing())

            return connectorId ==
                it->second.plannedConnector;

        if (connectorId != -1) {

            if (
                connectorId < 0 ||
                static_cast<std::size_t>(connectorId)
                    >= graph_.connectors.size()
            )
                return false;

            const auto& c =
                graph_.connectors[connectorId];

            if (
                c.id != connectorId ||
                c.fromLane != it->second.laneId ||
                !lane(c.toLane)
            )
                return false;
        }

        it->second.plannedConnector = connectorId;

        return true;
    }


    // ==========================================
    // ORDINARY LANE MOVEMENT
    // ==========================================

    bool setMotion(
        VehicleId id,
        Motion mode,
        double speed,
        double target
    ) {

        auto it = vehicles_.find(id);

        if (
            it == vehicles_.end() ||
            it->second.crossing() ||
            it->second.changing() ||
            !validSpeed(speed) ||
            !validSpeed(target)
        )
            return false;

        switch (mode) {

            case Motion::Stopped:

            case Motion::WaitingForSignal:

                if (speed != 0 || target != 0)
                    return false;

                break;

            case Motion::Cruising:

            case Motion::Braking:

            case Motion::FollowingVehicle:

                break;

            default:

                return false;
        }

        auto& v = it->second;

        v.motion = mode;
        v.speed = speed;
        v.targetSpeed = target;

        return true;
    }

    bool setLaneProgress(
        VehicleId id,
        double progress
    ) {

        auto it = vehicles_.find(id);

        if (
            it == vehicles_.end() ||
            it->second.crossing() ||
            it->second.changing()
        )
            return false;

        auto& v = it->second;

        const auto* l = lane(v.laneId);

        if (
            !l ||
            !validProgress(*l,progress) ||
            progress < v.progress
        )
            return false;

        v.pose = poseAt(*l,progress);

        v.progress = progress;

        return true;
    }


    // ==========================================
    // INTERSECTION TRAVERSAL
    // ==========================================

    bool beginCrossing(VehicleId id) {

        auto it = vehicles_.find(id);

        if (it == vehicles_.end())
            return false;

        auto& v = it->second;

        const auto* l = lane(v.laneId);

        const int cid = v.plannedConnector;

        if (
            !l ||
            v.crossing() ||
            v.changing() ||
            v.speed != 0 ||
            cid < 0 ||
            static_cast<std::size_t>(cid)
                >= graph_.connectors.size()
        )
            return false;

        const auto& c = graph_.connectors[cid];

        const auto* out = lane(c.toLane);

        const double entry = std::max(

            0.0,

            l->length

            - VehiclePhysics::halfLength

            - TrafficStopLines::thickness/2

            - TrafficStopLines::stoppingGap
        );

        if (
            !out ||
            c.id != cid ||
            c.fromLane != l->id ||
            c.junction != l->to ||
            out->from != l->to ||
            (out->to == l->from && c.turn != RoadGraph::Turn::UTurn) ||
            out->length < exitClearance ||

            std::abs(v.progress-entry)
                > pathTolerance ||

            !std::isfinite(c.length) ||
            c.length <= 0 ||

            (
                c.turn != RoadGraph::Turn::Straight &&

                (
                    !std::isfinite(c.radius) ||
                    c.radius <= 0
                )
            )
        )
            return false;

        v.activeConnector = cid;

        v.crossingProgress = 0;

        v.motion = Motion::TraversingIntersection;

        v.targetSpeed = intersectionSpeed;

        return true;
    }

    bool advanceCrossing(
        VehicleId id,
        double s,
        double speed
    ) {

        auto it = vehicles_.find(id);

        if (
            it == vehicles_.end() ||
            !it->second.crossing() ||
            !std::isfinite(s) ||
            !validSpeed(speed) ||
            speed > intersectionSpeed
        )
            return false;

        auto& v = it->second;

        const auto& c =
            graph_.connectors.at(v.activeConnector);

        const CrossingPath path{

            graph_.lanes.at(c.fromLane),

            graph_.lanes.at(c.toLane),

            c,

            v.progress,

            exitClearance
        };

        if (
            s < v.crossingProgress ||
            s > path.length()
        )
            return false;

        v.pose = path.poseAt(s);

        v.crossingProgress = s;

        v.speed = speed;

        return true;
    }

    bool finishCrossing(VehicleId id) {

        auto it = vehicles_.find(id);

        if (
            it == vehicles_.end() ||
            !it->second.crossing()
        )
            return false;

        auto& v = it->second;

        const auto& c =
            graph_.connectors.at(v.activeConnector);

        const CrossingPath path{

            graph_.lanes.at(c.fromLane),

            graph_.lanes.at(c.toLane),

            c,

            v.progress,

            exitClearance
        };

        if (v.crossingProgress != path.length())
            return false;

        v.laneId = c.toLane;

        v.progress = exitClearance;

        v.pose = poseAt(path.out,exitClearance);

        v.plannedConnector = -1;

        v.activeConnector = -1;

        v.crossingProgress = 0;

        v.motion = Motion::Cruising;

        v.targetSpeed = speedLimit;

        v.passing = invalidId;

        return true;
    }


    // ==========================================
    // BEGIN LANE CHANGE
    // ==========================================

    // Low-level commit operation.
    // LaneChangeController validates occupancy.

    bool beginLaneChange(
        VehicleId id,
        int target,
        int next,
        VehicleId passing
    ) {

        auto it = vehicles_.find(id);

        if (it == vehicles_.end())
            return false;

        auto& v = it->second;

        const auto* a = lane(v.laneId);

        const auto* b = lane(target);

        if (
            !a ||
            !b ||
            v.crossing() ||
            v.changing() ||

            a->neighbor != target ||

            b->neighbor != a->id ||

            a->from != b->from ||

            a->to != b->to ||

            a->rank == b->rank ||

            RoadGraph::norm(
                a->direction-b->direction
            ) > pathTolerance ||

            std::abs(a->length-b->length)
                > pathTolerance ||

            std::abs(

                RoadGraph::dot(

                    b->start-a->start,

                    a->direction
                )

            ) > pathTolerance ||

            v.speed < laneChangeMinSpeed ||

            v.speed > laneChangeMaxSpeed ||

            v.progress < laneChangeMargin ||

            v.progress+laneChangeLength
                +laneChangeMargin >

                a->length-(

                    (graph_.nodes.at(a->to).junction || graph_.loopTerminals)

                    ? VehiclePhysics::halfLength

                    + TrafficStopLines::thickness/2

                    + TrafficStopLines::stoppingGap

                    : 0.0
                )
        )
            return false;


        // Preserve straight route across lanes.

        if (graph_.nodes.at(a->to).junction || graph_.loopTerminals) {

            if (
                v.plannedConnector < 0 ||
                next < 0 ||

                static_cast<std::size_t>(
                    v.plannedConnector
                ) >= graph_.connectors.size() ||

                static_cast<std::size_t>(next)
                    >= graph_.connectors.size()
            )
                return false;

            const auto& old =
                graph_.connectors[v.plannedConnector];

            const auto& c =
                graph_.connectors[next];

            if (
                old.fromLane != a->id ||

                c.fromLane != b->id ||

                c.junction != b->to ||

                (old.turn != RoadGraph::Turn::Straight &&
                 old.turn != RoadGraph::Turn::UTurn) ||

                c.turn != old.turn ||

                graph_.lanes.at(old.toLane).to !=

                    graph_.lanes.at(c.toLane).to
            )
                return false;

        } else if (

            next != -1 ||

            v.plannedConnector != -1

        )
            return false;

        v.changeTarget = target;

        v.changeConnector = next;

        v.changeStart = v.progress;

        v.passing = passing;

        v.motion = Motion::ChangingLane;

        v.targetSpeed = laneChangeMaxSpeed;

        return true;
    }


    // ==========================================
    // ADVANCE LANE CHANGE
    // ==========================================

    bool advanceLaneChange(
        VehicleId id,
        double s,
        double speed
    ) {

        auto it = vehicles_.find(id);

        if (
            it == vehicles_.end() ||
            !it->second.changing() ||
            !std::isfinite(s) ||
            !validSpeed(speed)
        )
            return false;

        auto& v = it->second;

        const LaneChangePath path{

            graph_.lanes.at(v.laneId),

            graph_.lanes.at(v.changeTarget),

            v.changeStart
        };

        if (
            s < v.progress ||
            s > path.end()
        )
            return false;

        v.pose = path.poseAt(s);

        v.progress = s;

        v.speed = speed;

        return true;
    }


    // ==========================================
    // FINISH LANE CHANGE
    // ==========================================

    bool finishLaneChange(VehicleId id) {

        auto it = vehicles_.find(id);

        if (
            it == vehicles_.end() ||
            !it->second.changing()
        )
            return false;

        auto& v = it->second;

        if (

            v.progress !=
                v.changeStart+laneChangeLength

        )
            return false;

        v.laneId = v.changeTarget;

        v.plannedConnector = v.changeConnector;

        v.pose = poseAt(

            graph_.lanes.at(v.laneId),

            v.progress
        );

        v.changeTarget = -1;

        v.changeConnector = -1;

        v.changeStart = 0;

        v.motion = Motion::Cruising;

        v.targetSpeed = speedLimit;

        return true;
    }
};

} // namespace NPCTraffic


// =====================================
// COMPONENT: NPCVehicleLifecycle.hpp
// =====================================



// Integrated dependency: NPCTrafficState.hpp

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

namespace NPCTraffic {

// ==============================================
// NPC LIFECYCLE CONFIGURATION
// ==============================================

inline constexpr double spawnEndMargin = 5.0;
inline constexpr double spawnSpacing = 5.0;
inline constexpr double playerExclusion = 25.0;
inline constexpr double staticPadding = 0.25;
inline constexpr double npcPadding = 0.50;
inline constexpr double spawnInterval = 0.50;
inline constexpr double terminalTolerance = 1e-6;

inline constexpr std::uint32_t defaultSeed = 12345;


// ==============================================
// VEHICLE POSE VALIDATION
// ==============================================

inline bool finitePose(
    const VehiclePhysics::Pose& p
) {
    return std::isfinite(p.x) &&
           std::isfinite(p.z) &&
           std::isfinite(p.yaw);
}


inline double distance(
    const VehiclePhysics::Pose& a,
    const VehiclePhysics::Pose& b
) {
    return std::hypot(a.x-b.x, a.z-b.z);
}


// ==============================================
// VEHICLE-TO-VEHICLE COLLISION DETECTION
// ==============================================

// Oriented rectangle overlap using four
// separating axes.
//
// Both vehicle footprints are inflated
// by the specified safety padding.

inline bool vehicleOverlap(
    const VehiclePhysics::Pose& a,
    const VehiclePhysics::Pose& b,
    double padding = npcPadding
) {
    if (
        !finitePose(a) ||
        !finitePose(b) ||
        !std::isfinite(padding) ||
        padding < 0
    ) {
        return true;
    }

    using RoadGraph::Point;

    // Vehicle forward directions.

    const Point af{
        std::sin(a.yaw),
        std::cos(a.yaw)
    };

    const Point bf{
        std::sin(b.yaw),
        std::cos(b.yaw)
    };

    // Vehicle lateral directions.

    const Point ar = RoadGraph::left(af);
    const Point br = RoadGraph::left(bf);

    const Point delta{
        b.x-a.x,
        b.z-a.z
    };

    const double w =
        VehiclePhysics::halfWidth + padding;

    const double l =
        VehiclePhysics::halfLength + padding;

    // Test all four separating axes.

    for (Point axis : {af, ar, bf, br}) {

        const double ra =
            l*std::abs(RoadGraph::dot(af,axis)) +
            w*std::abs(RoadGraph::dot(ar,axis));

        const double rb =
            l*std::abs(RoadGraph::dot(bf,axis)) +
            w*std::abs(RoadGraph::dot(br,axis));

        if (
            std::abs(RoadGraph::dot(delta,axis))
                > ra+rb
        ) {
            return false;
        }
    }

    return true;
}


// ==============================================
// SPAWN CANDIDATE
// ==============================================

struct SpawnCandidate {
    int laneId;
    double progress;
};


// ==============================================
// LIFECYCLE UPDATE RESULT
// ==============================================

struct LifecycleResult {
    std::size_t removed = 0;
    VehicleId spawned = invalidId;
};


// ==============================================
// NPC VEHICLE LIFECYCLE MANAGER
// ==============================================

// Owns the NPC fleet.
//
// The road graph must outlive this manager
// and remain unchanged.
//
// Player yaw must be supplied in radians.

class VehicleLifecycle {

private:

    const RoadGraph::Graph& graph_;

    Fleet fleet_;

    std::mt19937 rng_;

    std::vector<SpawnCandidate> candidates_;

    double spawnClock_ = 0.0;


    // ==========================================
    // VALIDATE ROAD LANE
    // ==========================================

    const RoadGraph::Lane* lane(int id) const {

        if (
            id < 0 ||
            static_cast<std::size_t>(id)
                >= graph_.lanes.size()
        ) {
            return nullptr;
        }

        const auto& l = graph_.lanes[id];

        return l.id == id ? &l : nullptr;
    }


    // ==========================================
    // CONVERT LANE POSITION TO WORLD POSE
    // ==========================================

    static VehiclePhysics::Pose poseAt(
        const RoadGraph::Lane& l,
        double progress
    ) {
        const auto p =
            l.start + l.direction*progress;

        return {
            p.x,
            p.z,
            std::atan2(
                l.direction.x,
                l.direction.z
            )
        };
    }


public:

    // ==========================================
    // INITIALIZE VEHICLE LIFECYCLE MANAGER
    // ==========================================

    explicit VehicleLifecycle(
        const RoadGraph::Graph& graph,
        std::size_t capacity = defaultCapacity,
        std::uint32_t seed = defaultSeed
    )
        : graph_(graph),
          fleet_(graph,capacity),
          rng_(seed)
    {
        // Precalculate valid spawn candidates.

        for (const auto& l : graph_.lanes) {

            for (
                double s = spawnEndMargin;

                s <= l.length-spawnEndMargin;

                s += spawnSpacing
            ) {

                if (
                    VehiclePhysics::clear(
                        poseAt(l,s),
                        false,
                        staticPadding,
                        true
                    )
                ) {
                    candidates_.push_back({
                        l.id,
                        s
                    });
                }
            }
        }
    }


    // ==========================================
    // FLEET ACCESS
    // ==========================================

    Fleet& fleet() {
        return fleet_;
    }

    const Fleet& fleet() const {
        return fleet_;
    }


    // ==========================================
    // SPAWN CANDIDATE ACCESS
    // ==========================================

    const std::vector<SpawnCandidate>&
    candidates() const {
        return candidates_;
    }


    // ==========================================
    // VALIDATE A SPAWN POSITION
    // ==========================================

    bool canSpawn(
        int laneId,
        double progress,
        const VehiclePhysics::Pose& player
    ) const {

        const auto* l = lane(laneId);

        // Validate lane, progress and capacity.

        if (
            !l ||
            !finitePose(player) ||
            !std::isfinite(progress) ||
            progress < spawnEndMargin ||
            progress > l->length-spawnEndMargin ||
            fleet_.size() >= fleet_.capacity()
        ) {
            return false;
        }

        const auto pose = poseAt(*l,progress);


        // Player exclusion zone and
        // existing static city collisions.

        if (
            distance(pose,player) < playerExclusion ||

            !VehiclePhysics::clear(
                pose,
                false,
                staticPadding,
                true
            )
        ) {
            return false;
        }


        // Check every existing NPC vehicle.

        for (const auto& entry : fleet_.vehicles()) {

            if (
                vehicleOverlap(
                    pose,
                    entry.second.pose
                )
            ) {
                return false;
            }
        }

        return true;
    }


    // ==========================================
    // SPAWN ONE NPC VEHICLE
    // ==========================================

    // Choose a random starting candidate.
    // Examine all candidates before failing.

    VehicleId trySpawn(
        const VehiclePhysics::Pose& player
    ) {
        if (
            !finitePose(player) ||
            candidates_.empty() ||
            fleet_.size() >= fleet_.capacity()
        ) {
            return invalidId;
        }

        std::uniform_int_distribution<std::size_t>
            pick(0,candidates_.size()-1);

        const auto first = pick(rng_);

        for (
            std::size_t k = 0;
            k < candidates_.size();
            ++k
        ) {
            const auto& c =
                candidates_[
                    (first+k)%candidates_.size()
                ];

            if (
                canSpawn(
                    c.laneId,
                    c.progress,
                    player
                )
            ) {
                return fleet_.registerOnLane(
                    c.laneId,
                    c.progress
                );
            }
        }

        // No safe position is currently available.

        return invalidId;
    }


    // ==========================================
    // DESPAWN FINISHED NPC VEHICLES
    // ==========================================

    // Remove only vehicles that have reached
    // outbound road terminals.
    //
    // Retain vehicles when the player is nearby.

    std::size_t despawnFinished(
        const VehiclePhysics::Pose& player
    ) {
        if (graph_.loopTerminals || !finitePose(player))
            return 0;

        std::vector<VehicleId> finished;

        for (const auto& entry : fleet_.vehicles()) {

            const auto& v = entry.second;

            const auto* l = lane(v.laneId);

            if (
                l &&

                !graph_.nodes.at(l->to).junction &&

                v.progress >=
                    l->length-terminalTolerance &&

                v.plannedConnector == -1 &&

                distance(v.pose,player)
                    >= playerExclusion
            ) {
                finished.push_back(v.id);
            }
        }

        // Remove after iteration to preserve
        // valid fleet iterators.

        for (auto id : finished) {
            fleet_.remove(id);
        }

        return finished.size();
    }


    // ==========================================
    // AUTOMATIC LIFECYCLE UPDATE
    // ==========================================

    LifecycleResult update(
        double dt,
        const VehiclePhysics::Pose& player
    ) {
        LifecycleResult result;

        // Ignore invalid simulation updates.

        if (
            !std::isfinite(dt) ||
            dt <= 0 ||
            !finitePose(player)
        ) {
            return result;
        }


        // Remove completed NPC journeys.

        result.removed =
            despawnFinished(player);


        // Advance the bounded spawn timer.

        spawnClock_ = std::min(
            spawnInterval,

            spawnClock_ +
                std::min(dt,spawnInterval)
        );


        // Attempt at most one spawn per update.

        if (spawnClock_ >= spawnInterval) {

            spawnClock_ = 0;

            result.spawned = trySpawn(player);
        }

        return result;
    }
};

} // namespace NPCTraffic


// =====================================
// COMPONENT: NPCPlayerInteraction.hpp
// =====================================



// Integrated dependency: NPCVehicleLifecycle.hpp

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace NPCTraffic {

using PlayerPose = VehiclePhysics::Pose;

inline constexpr double playerPadding = 0.05;
inline constexpr double playerFollowingGap = 1.5;
inline constexpr double playerSweepTolerance = 1e-7;


// ==============================================
// PLAYER-TO-NPC SEPARATION
// ==============================================

// Positive gap is a lower bound on separation
// between the padded oriented rectangles.

inline double playerSeparation(
    const PlayerPose& a,
    const PlayerPose& b
) {

    using namespace RoadGraph;

    const RoadGraph::Point af{
        std::sin(a.yaw),
        std::cos(a.yaw)
    };

    const RoadGraph::Point bf{
        std::sin(b.yaw),
        std::cos(b.yaw)
    };

    const RoadGraph::Point ar = left(af);
    const RoadGraph::Point br = left(bf);

    const RoadGraph::Point delta{
        b.x-a.x,
        b.z-a.z
    };

    const double w =
        VehiclePhysics::halfWidth+playerPadding;

    const double l =
        VehiclePhysics::halfLength+playerPadding;

    double gap =
        -std::numeric_limits<double>::infinity();

    for (RoadGraph::Point axis : {af,ar,bf,br}) {

        const double ra =
            l*std::abs(dot(af,axis)) +
            w*std::abs(dot(ar,axis));

        const double rb =
            l*std::abs(dot(bf,axis)) +
            w*std::abs(dot(br,axis));

        gap = std::max(
            gap,
            std::abs(dot(delta,axis))-ra-rb
        );
    }

    return gap;
}


// ==============================================
// PLAYER OCCUPANCY CHECK
// ==============================================

inline bool playerBlocks(
    const PlayerPose& pose,
    const PlayerPose* player
) {

    return player &&

        vehicleOverlap(
            pose,
            *player,
            playerPadding
        );
}


// ==============================================
// PLAYER-AWARE STOPPING DISTANCE
// ==============================================

// Project the player's oriented footprint
// onto the NPC lane driving corridor.

inline double playerStopProgress(
    const RoadGraph::Lane& lane,
    double progress,
    const PlayerPose* player
) {

    using namespace RoadGraph;

    const double inf =
        std::numeric_limits<double>::infinity();

    if (!player)
        return inf;

    if (!finitePose(*player))
        return progress;

    const RoadGraph::Point f{
        std::sin(player->yaw),
        std::cos(player->yaw)
    };

    const RoadGraph::Point r = left(f);

    const RoadGraph::Point side = left(lane.direction);

    const RoadGraph::Point delta{
        player->x-lane.start.x,
        player->z-lane.start.z
    };

    const double s =
        dot(delta,lane.direction);

    const double lateral =
        std::abs(dot(delta,side));

    const double longitudinalExtent =

        VehiclePhysics::halfLength *
            std::abs(dot(f,lane.direction))

        + VehiclePhysics::halfWidth *
            std::abs(dot(r,lane.direction));

    const double lateralExtent =

        VehiclePhysics::halfLength *
            std::abs(dot(f,side))

        + VehiclePhysics::halfWidth *
            std::abs(dot(r,side));


    // Ignore players behind the NPC or outside
    // its current driving corridor.

    if (
        s <= progress ||

        lateral >
            VehiclePhysics::halfWidth
            + lateralExtent
            + 2*playerPadding
    )
        return inf;


    // Maintain bumper-to-bumper clearance.

    return s

        - longitudinalExtent

        - VehiclePhysics::halfLength

        - playerFollowingGap;
}


// ==============================================
// PLAYER COLLISION SWEEP RESULT
// ==============================================

struct PlayerSweepResult {

    bool valid = false;

    double fraction = 0;

    VehicleId blocker = invalidId;

    bool blocked() const {

        return valid && fraction < 1;
    }
};


// ==============================================
// CONTINUOUS PLAYER COLLISION DETECTION
// ==============================================

// Sweep against stationary NPC poses.
//
// Input yaw must be unwrapped radians.
// Apply the accepted fraction to exactly
// the same interpolated motion.

inline PlayerSweepResult sweepPlayer(
    const Fleet& fleet,
    const PlayerPose& from,
    const PlayerPose& to
) {

    if (!finitePose(from) || !finitePose(to))
        return {};

    const double radius = std::hypot(

        VehiclePhysics::halfWidth
            + playerPadding,

        VehiclePhysics::halfLength
            + playerPadding
    );

    const double motion =

        distance(from,to)

        + radius*std::abs(to.yaw-from.yaw);

    if (!std::isfinite(motion))
        return {};


    // Find the nearest separating gap.

    auto clearance = [&](double t) {

        const auto p =
            VehiclePhysics::interpolate(
                from,to,t
            );

        double gap =
            std::numeric_limits<double>::infinity();

        VehicleId id = invalidId;

        for (const auto& e : fleet.vehicles()) {

            if (!finitePose(e.second.pose))
                return std::make_pair(-1.0,e.first);

            const double d =
                playerSeparation(
                    p,
                    e.second.pose
                );

            if (d < gap) {

                gap = d;

                id = e.first;
            }
        }

        return std::make_pair(gap,id);
    };


    double t = 0;

    auto [gap,id] = clearance(t);

    if (gap <= playerSweepTolerance)
        return {true,0,id};

    if (motion == 0)
        return {true,1,invalidId};


    // Conservative advancement:
    // maximum point displacement is bounded
    // by motion * change in fraction.

    for (int i=0; i<128; ++i) {

        if (
            gap >
                motion*(1-t)+playerSweepTolerance
        )
            return {true,1,invalidId};

        const double next = std::min(

            1.0,

            t+0.8*gap/motion
        );

        if (next <= t)
            return {true,t,id};

        auto [g,j] = clearance(next);

        if (g <= playerSweepTolerance)
            return {true,t,j};

        t = next;

        gap = g;

        id = j;

        if (t == 1)
            return {true,1,invalidId};
    }


    // Iteration limit:
    // retain the last proven safe pose.

    return {true,t,id};
}

} // namespace NPCTraffic


// =====================================
// COMPONENT: NPCRoutePlanner.hpp
// =====================================



// Integrated dependency: NPCTrafficState.hpp

#include <algorithm>
#include <cstdint>
#include <random>
#include <vector>

namespace NPCTraffic {

inline constexpr std::uint32_t routeSeed = 67890;


// Route planning result.

enum class RouteStatus {
    Ready,
    Terminal,
    Unavailable,
    UnknownVehicle
};


struct RouteReport {
    std::size_t ready = 0;
    std::size_t terminal = 0;
    std::size_t unavailable = 0;
};


// Autonomous route planner.

class RoutePlanner {

private:

    const RoadGraph::Graph& graph_;

    std::mt19937 rng_;

    std::vector<std::vector<int>> choices_;


    // Validate lane ID.

    const RoadGraph::Lane* lane(int id) const {

        if (
            id < 0 ||
            static_cast<std::size_t>(id) >=
                graph_.lanes.size()
        ) {
            return nullptr;
        }

        const auto& l = graph_.lanes[id];

        return l.id == id ? &l : nullptr;
    }


    // Validate junction ID.

    bool junction(int id) const {

        return

            id >= 0 &&

            static_cast<std::size_t>(id) <
                graph_.nodes.size() &&

            graph_.nodes[id].id == id &&

            graph_.nodes[id].junction;
    }


    // Validate connector topology and turning rules.

    bool legal(
        const RoadGraph::Lane& a,
        int id
    ) const {

        using RoadGraph::Turn;

        if (
            id < 0 ||
            static_cast<std::size_t>(id) >=
                graph_.connectors.size()
        ) {
            return false;
        }

        const auto& c = graph_.connectors[id];

        const auto* b = lane(c.toLane);

        if (c.turn == Turn::UTurn) {
            return graph_.loopTerminals && b && c.id==id &&
                !junction(a.to) && c.fromLane==a.id &&
                c.junction==a.to && b->from==a.to &&
                b->to==a.from && b->rank!=a.rank &&
                c.length>0 && c.points.size()>=2;
        }

        if (

            !b ||

            c.id != id ||

            c.fromLane != a.id ||

            !junction(a.to) ||

            c.junction != a.to ||

            b->from != a.to ||

            b->to == a.from ||

            a.rank != b->rank ||

            c.points.size() < 2 ||

            !std::isfinite(c.length) ||

            c.length <= 0 ||

            RoadGraph::norm(
                c.points.front()-a.end
            ) > 1e-7 ||

            RoadGraph::norm(
                c.points.back()-b->start
            ) > 1e-7

        ) {
            return false;
        }

        const double forward =
            RoadGraph::dot(
                a.direction,
                b->direction
            );

        const double side =
            RoadGraph::dot(
                RoadGraph::left(a.direction),
                b->direction
            );

        // Straight: both lane ranks.
        // Left: outer lane.
        // Right: inner lane.

        return

            (
                c.turn == Turn::Straight &&
                forward > 0.5
            ) ||

            (
                c.turn == Turn::Left &&
                a.rank == 1 &&
                side > 0.5
            ) ||

            (
                c.turn == Turn::Right &&
                a.rank == 0 &&
                side < -0.5
            );
    }


public:

    // Graph must outlive this planner
    // and remain unchanged.

    explicit RoutePlanner(
        const RoadGraph::Graph& graph,
        std::uint32_t seed = routeSeed
    )

        : graph_(graph),
          rng_(seed),
          choices_(graph.lanes.size())

    {

        // Precalculate all legal route choices.

        for (const auto& a : graph_.lanes) {

            if (

                !lane(a.id) ||

                (!junction(a.to) && !graph_.loopTerminals) ||

                static_cast<std::size_t>(a.id)
                    >= graph_.outgoing.size()

            ) {
                continue;
            }

            auto& out = choices_[a.id];

            for (int id : graph_.outgoing[a.id]) {

                if (

                    legal(a,id) &&

                    std::find(
                        out.begin(),
                        out.end(),
                        id
                    ) == out.end()

                ) {
                    out.push_back(id);
                }
            }
        }
    }


    // Retrieve available connectors.

    const std::vector<int>& options(
        int laneId
    ) const {

        static const std::vector<int> empty;

        return lane(laneId)
            ? choices_[laneId]
            : empty;
    }


    // Assign a route to an individual NPC.

    RouteStatus assign(
        Fleet& fleet,
        VehicleId id
    ) {

        const auto* v = fleet.find(id);

        if (!v)
            return RouteStatus::UnknownVehicle;

        const auto* a = lane(v->laneId);

        if (

            !a ||

            a->to < 0 ||

            static_cast<std::size_t>(a->to)
                >= graph_.nodes.size() ||

            graph_.nodes[a->to].id != a->to

        ) {
            return RouteStatus::Unavailable;
        }


        // Outbound terminal lane:
        // no intersection connector required.

        if (!junction(a->to) && !graph_.loopTerminals) {

            fleet.setPlannedConnector(id,-1);

            return RouteStatus::Terminal;
        }


        const auto& out = options(a->id);


        // Preserve an existing valid route.

        if (

            std::find(
                out.begin(),
                out.end(),
                v->plannedConnector
            ) != out.end()

        ) {
            return RouteStatus::Ready;
        }


        // No legal connector available.

        if (out.empty()) {

            fleet.setPlannedConnector(id,-1);

            return RouteStatus::Unavailable;
        }


        // Randomly choose a legal connector.

        std::uniform_int_distribution<std::size_t>
            pick(0,out.size()-1);

        return fleet.setPlannedConnector(
            id,
            out[pick(rng_)]
        )
            ? RouteStatus::Ready
            : RouteStatus::Unavailable;
    }


    // Update route decisions for the entire fleet.

    RouteReport update(Fleet& fleet) {

        RouteReport report;

        for (const auto& entry : fleet.vehicles()) {

            switch (assign(fleet,entry.first)) {

                case RouteStatus::Ready:

                    ++report.ready;

                    break;

                case RouteStatus::Terminal:

                    ++report.terminal;

                    break;

                default:

                    ++report.unavailable;

                    break;
            }
        }

        return report;
    }
};

} // namespace NPCTraffic


// =====================================
// COMPONENT: NPCLaneFollower.hpp
// =====================================



// Integrated dependency: NPCTrafficState.hpp
#include "TrafficSignals.hpp"

#include <algorithm>
#include <cmath>

namespace NPCTraffic {


// ==============================================
// LANE FOLLOWING CONFIGURATION
// ==============================================

inline constexpr double laneAcceleration = 2.5;
inline constexpr double laneBraking = 4.0;
inline constexpr double maxLaneStep = 0.1;
inline constexpr double laneEpsilon = 1e-8;


// ==============================================
// AUTONOMOUS LANE FOLLOWER
// ==============================================

class LaneFollower {

    const RoadGraph::Graph& graph_;

public:

    explicit LaneFollower(
        const RoadGraph::Graph& graph
    )
        : graph_(graph)
    {}


    // ==========================================
    // CALCULATE SAFE STOPPING POSITION
    // ==========================================

    double stopProgress(
        const RoadGraph::Lane& lane
    ) const {

        if (graph_.nodes.at(lane.to).junction || graph_.loopTerminals) {

            return std::max(
                0.0,

                lane.length
                - VehiclePhysics::halfLength
                - TrafficStopLines::thickness / 2.0
                - TrafficStopLines::stoppingGap
            );
        }

        return lane.length;
    }


    // ==========================================
    // UPDATE INDIVIDUAL NPC MOVEMENT
    // ==========================================

    // Junctions remain stopping points
    // until intersection traversal is implemented.

    bool step(
        Fleet& fleet,
        VehicleId id,
        double dt
    ) const {

        const auto* v = fleet.find(id);

        if (

            !v ||

            !std::isfinite(dt) ||

            dt <= 0 ||

            dt > maxLaneStep ||

            v->laneId < 0 ||

            static_cast<std::size_t>(v->laneId)
                >= graph_.lanes.size()

        ) {
            return false;
        }


        const auto& lane =
            graph_.lanes[v->laneId];

        const double end =
            stopProgress(lane);

        double s = v->progress;

        double speed = v->speed;

        double remaining = dt;

        Motion mode = Motion::Cruising;


        // Vehicle has reached its stopping point.

        if (s >= end - laneEpsilon) {

            // Never move backwards if externally
            // placed beyond the stopping position.

            return fleet.setMotion(
                id,
                Motion::Stopped,
                0,
                0
            );
        }


        // ======================================
        // EXACT KINEMATIC INTEGRATION
        // ======================================

        auto integrate = [&](
            double a,
            double duration
        ) {

            const double t = std::min(

                remaining,

                std::max(0.0, duration)
            );

            s += speed*t + 0.5*a*t*t;

            speed = std::clamp(

                speed + a*t,

                0.0,

                speedLimit
            );

            remaining -= t;
        };


        const double d = end - s;

        const double a = laneAcceleration;

        const double b = laneBraking;


        // ======================================
        // PROTECTIVE EMERGENCY STOP
        // ======================================

        // Externally supplied excessive speed
        // may require stronger braking.

        if (

            speed*speed >
                2*b*d + laneEpsilon

        ) {

            const double emergency =
                speed*speed/(2*d);

            mode = Motion::Braking;

            integrate(
                -emergency,
                speed/emergency
            );

        } else {


            // ==================================
            // CALCULATE PEAK SAFE SPEED
            // ==================================

            const double peak = std::min(

                speedLimit,

                std::sqrt(

                    (2*a*b*d + b*speed*speed)

                    / (a+b)
                )
            );


            // Acceleration.

            integrate(
                a,
                (peak-speed)/a
            );


            // ==================================
            // CONSTANT SPEED CRUISING
            // ==================================

            if (remaining > laneEpsilon) {

                const double cruiseDistance =
                    std::max(

                        0.0,

                        end-s-speed*speed/(2*b)
                    );

                if (speed > laneEpsilon) {

                    integrate(
                        0,
                        cruiseDistance/speed
                    );
                }
            }


            // ==================================
            // CONTROLLED BRAKING
            // ==================================

            if (remaining > laneEpsilon) {

                mode = Motion::Braking;

                integrate(
                    -b,
                    speed/b
                );
            }
        }


        // ======================================
        // PREVENT STOPPING POINT OVERSHOOT
        // ======================================

        s = std::clamp(
            s,
            v->progress,
            end
        );

        if (end-s <= laneEpsilon) {

            s = end;

            speed = 0;

            mode = Motion::Stopped;
        }


        // ======================================
        // COMMIT VEHICLE STATE
        // ======================================

        if (!fleet.setLaneProgress(id,s))
            return false;

        return fleet.setMotion(

            id,

            mode,

            speed,

            mode == Motion::Cruising
                ? speedLimit
                : 0.0
        );
    }


    // ==========================================
    // UPDATE COMPLETE NPC FLEET
    // ==========================================

    std::size_t update(
        Fleet& fleet,
        double dt
    ) const {

        std::size_t count = 0;

        for (const auto& entry : fleet.vehicles()) {

            if (step(fleet,entry.first,dt)) {

                ++count;
            }
        }

        return count;
    }
};

} // namespace NPCTraffic


// =====================================
// COMPONENT: NPCSignalCompliance.hpp
// =====================================



// Integrated dependency: NPCLaneFollower.hpp
#include "TrafficSignals.hpp"

#include <algorithm>
#include <cmath>

namespace NPCTraffic {

enum class SignalStatus {
    Invalid,
    Approaching,
    WaitingForSignal,
    ReadyForIntersection,
    NoRoute,
    TerminalStopped,
    BeyondStopLine
};


// Graph and signal controller must outlive this object.
// Use the same graph for the fleet and both controllers.

class SignalCompliance {

    const RoadGraph::Graph& graph_;

    const TrafficSignals::Controller& signals_;

    LaneFollower follower_;


    // Validate lane.

    const RoadGraph::Lane* lane(int id) const {

        if (
            id < 0 ||
            static_cast<std::size_t>(id) >=
                graph_.lanes.size()
        )
            return nullptr;

        const auto& l = graph_.lanes[id];

        return l.id == id ? &l : nullptr;
    }


    // Validate selected intersection connector.

    bool validRoute(
        const VehicleState& v,
        const RoadGraph::Lane& l
    ) const {

        const int id = v.plannedConnector;

        if (
            id < 0 ||
            static_cast<std::size_t>(id) >=
                graph_.connectors.size() ||
            static_cast<std::size_t>(l.id) >=
                graph_.outgoing.size()
        )
            return false;

        const auto& c = graph_.connectors[id];

        const auto* next = lane(c.toLane);

        const auto& out = graph_.outgoing[l.id];

        return

            c.id == id &&

            c.fromLane == l.id &&

            c.junction == l.to &&

            next &&

            next->from == l.to &&

            (next->to != l.from || c.turn == RoadGraph::Turn::UTurn) &&

            std::find(
                out.begin(),
                out.end(),
                id
            ) != out.end();
    }


public:

    SignalCompliance(
        const RoadGraph::Graph& graph,
        const TrafficSignals::Controller& signals
    )
        : graph_(graph),
          signals_(signals),
          follower_(graph)
    {}


    // ==========================================
    // READ CURRENT TRAFFIC SIGNAL PERMISSION
    // ==========================================

    // Never cache a green light.

    SignalStatus status(
        const Fleet& fleet,
        VehicleId id
    ) const {

        using TrafficSignals::Aspect;

        const auto* v = fleet.find(id);

        if (!v)
            return SignalStatus::Invalid;

        const auto* l = lane(v->laneId);

        if (
            !l ||
            l->to < 0 ||
            static_cast<std::size_t>(l->to) >=
                graph_.nodes.size()
        )
            return SignalStatus::Invalid;


        const bool junction =
            graph_.nodes[l->to].junction;

        const double stop =
            follower_.stopProgress(*l);


        // Reject vehicles externally placed
        // beyond their safe stopping position.

        if (
            (junction || graph_.loopTerminals) &&
            v->progress > stop+laneEpsilon
        )
            return SignalStatus::BeyondStopLine;


        // Vehicle is still approaching.

        if (
            v->progress < stop-laneEpsilon ||
            v->speed != 0.0
        )
            return SignalStatus::Approaching;


        // Terminal lane has no signal.

        if (!junction) {
            if (!graph_.loopTerminals)
                return SignalStatus::TerminalStopped;

            return validRoute(*v,*l)
                ? SignalStatus::ReadyForIntersection
                : SignalStatus::NoRoute;
        }


        // Red and yellow prohibit entry.

        if (
            signals_.laneAspect(l->id) !=
                Aspect::Green
        )
            return SignalStatus::WaitingForSignal;


        // Green requires a valid connector.

        if (
            !validRoute(*v,*l) ||
            !signals_.mayEnterConnector(
                v->plannedConnector
            )
        )
            return SignalStatus::NoRoute;


        return SignalStatus::ReadyForIntersection;
    }


    // ==========================================
    // CHECK INTERSECTION ENTRY PERMISSION
    // ==========================================

    // Signal permission only.
    // Intersection clearance is checked later.

    bool entryPermitted(
        const Fleet& fleet,
        VehicleId id
    ) const {

        return status(fleet,id) ==
            SignalStatus::ReadyForIntersection;
    }


    // ==========================================
    // UPDATE INDIVIDUAL NPC
    // ==========================================

    // The caller advances the shared signal
    // clock once per frame.

    SignalStatus step(
        Fleet& fleet,
        VehicleId id,
        double dt
    ) const {

        if (
            !std::isfinite(dt) ||
            dt <= 0 ||
            dt > maxLaneStep ||
            status(fleet,id) ==
                SignalStatus::Invalid
        )
            return SignalStatus::Invalid;


        // Apply existing acceleration,
        // braking and stopping logic.

        if (!follower_.step(fleet,id,dt))
            return SignalStatus::Invalid;


        const auto result = status(fleet,id);


        // Mark stationary vehicles waiting
        // at red or yellow signals.

        if (
            result ==
                SignalStatus::WaitingForSignal
        ) {

            fleet.setMotion(
                id,
                Motion::WaitingForSignal,
                0,
                0
            );
        }

        return result;
    }


    // ==========================================
    // UPDATE COMPLETE NPC FLEET
    // ==========================================

    // Does not advance the shared signal clock.

    std::size_t update(
        Fleet& fleet,
        double dt
    ) const {

        std::size_t count = 0;

        for (
            const auto& entry :
            fleet.vehicles()
        ) {

            if (
                step(fleet,entry.first,dt) !=
                    SignalStatus::Invalid
            )
                ++count;
        }

        return count;
    }
};

} // namespace NPCTraffic


// =====================================
// COMPONENT: NPCIntersectionTraversal.hpp
// =====================================



// Integrated dependency: NPCSignalCompliance.hpp
// Integrated dependency: NPCPlayerInteraction.hpp
// Integrated dependency: NPCRoutePlanner.hpp

namespace NPCTraffic {

enum class CrossingStatus {

    Invalid,
    NotReady,
    Reserved,
    Blocked,
    Entered,
    Moving,
    Exited
};


class IntersectionTraversal {

    const RoadGraph::Graph& graph_;

    SignalCompliance signals_;

    RoutePlanner planner_;


    CrossingPath pathFor(
        const VehicleState& v,
        int cid
    ) const {

        const auto& c =
            graph_.connectors.at(cid);

        return {

            graph_.lanes.at(c.fromLane),

            graph_.lanes.at(c.toLane),

            c,

            v.progress,

            exitClearance
        };
    }


    // ==========================================
    // PLAYER-AWARE PATH CLEARANCE
    // ==========================================

    bool clearPath(
        const Fleet& fleet,
        VehicleId id,
        const CrossingPath& path,
        double from,
        double to,
        const PlayerPose* player
    ) const {

        const int n = std::max(

            1,

            static_cast<int>(
                std::ceil((to-from)/0.05)
            )
        );

        for (int i=0; i<=n; ++i) {

            const auto p =
                path.poseAt(
                    from+(to-from)*i/n
                );


            // Check static geometry and player.

            if (

                !VehiclePhysics::clear(
                    p,false,0.05,true
                ) ||

                playerBlocks(p,player)

            )
                return false;


            // Check other NPC vehicles.

            for (const auto& e : fleet.vehicles()) {

                if (

                    e.first != id &&

                    vehicleOverlap(
                        p,
                        e.second.pose,
                        npcPadding+0.05
                    )

                )
                    return false;
            }
        }

        return true;
    }


public:

    IntersectionTraversal(
        const RoadGraph::Graph& graph,
        const TrafficSignals::Controller& signals
    )

        : graph_(graph),

          signals_(graph,signals),

          planner_(graph)

    {}


    // ==========================================
    // INTERSECTION RESERVATION
    // ==========================================

    VehicleId reservation(
        const Fleet& fleet,
        int junction
    ) const {

        for (const auto& e : fleet.vehicles()) {

            const auto& v = e.second;

            if (

                v.crossing() &&

                graph_.connectors.at(
                    v.activeConnector
                ).junction == junction

            )
                return e.first;
        }

        return invalidId;
    }


    // ==========================================
    // REQUEST INTERSECTION ENTRY
    // ==========================================

    CrossingStatus tryEnter(
        Fleet& fleet,
        VehicleId id,
        const PlayerPose* player = nullptr
    ) const {

        const auto* v = fleet.find(id);

        if (
            !v ||
            (player && !finitePose(*player))
        )
            return CrossingStatus::Invalid;

        if (

            v->crossing() ||

            v->changing() ||

            !signals_.entryPermitted(fleet,id)

        )
            return CrossingStatus::NotReady;

        const auto& c =
            graph_.connectors.at(
                v->plannedConnector
            );

        if (
            reservation(fleet,c.junction)
                != invalidId
        )
            return CrossingStatus::Reserved;

        const auto path = pathFor(*v,c.id);


        // Deny admission if the player or another
        // obstacle blocks the crossing or exit.

        if (

            path.out.length < exitClearance ||

            !clearPath(
                fleet,
                id,
                path,
                0,
                path.length(),
                player
            )

        )
            return CrossingStatus::Blocked;

        return fleet.beginCrossing(id)

            ? CrossingStatus::Entered

            : CrossingStatus::Invalid;
    }


    // ==========================================
    // UPDATE ACTIVE CROSSING
    // ==========================================

    CrossingStatus step(
        Fleet& fleet,
        VehicleId id,
        double dt,
        const PlayerPose* player = nullptr
    ) {

        const auto* v = fleet.find(id);

        if (

            !v ||

            (player && !finitePose(*player)) ||

            !std::isfinite(dt) ||

            dt <= 0 ||

            dt > maxLaneStep

        )
            return CrossingStatus::Invalid;

        if (!v->crossing())
            return tryEnter(fleet,id,player);

        const auto path =
            pathFor(*v,v->activeConnector);

        const double t = std::min(

            dt,

            (intersectionSpeed-v->speed)
                /laneAcceleration
        );

        const double speed = std::min(

            intersectionSpeed,

            v->speed+laneAcceleration*t
        );

        const double ds =

            v->speed*t

            + 0.5*laneAcceleration*t*t

            + speed*(dt-t);

        const double s = std::min(

            path.length(),

            v->crossingProgress+ds
        );


        // Stop if the player enters the path.
        // Retain the intersection reservation.

        if (

            !clearPath(
                fleet,
                id,
                path,
                v->crossingProgress,
                s,
                player
            )

        ) {

            fleet.advanceCrossing(

                id,

                v->crossingProgress,

                0
            );

            return CrossingStatus::Blocked;
        }

        if (!fleet.advanceCrossing(id,s,speed))
            return CrossingStatus::Invalid;


        // Complete traversal even if signal
        // has changed since admission.

        if (s == path.length()) {

            if (!fleet.finishCrossing(id))
                return CrossingStatus::Invalid;

            planner_.assign(fleet,id);

            return CrossingStatus::Exited;
        }

        return CrossingStatus::Moving;
    }


    // ==========================================
    // UPDATE ALL CROSSINGS
    // ==========================================

    std::size_t update(
        Fleet& fleet,
        double dt,
        const PlayerPose* player = nullptr
    ) {

        std::size_t count = 0;

        for (const auto& e : fleet.vehicles()) {

            if (

                step(
                    fleet,e.first,dt,player
                ) == CrossingStatus::Exited

            )
                ++count;
        }

        return count;
    }
};

} // namespace NPCTraffic


// =====================================
// COMPONENT: NPCLaneChange.hpp
// =====================================



// Integrated dependency: NPCIntersectionTraversal.hpp

#include <algorithm>
#include <cmath>

namespace NPCTraffic {

inline constexpr double laneChangeGap = 6.0;
inline constexpr double passingLookahead = 42.0;
inline constexpr double passingSpeedDifference = 2.0;


enum class ChangeStatus {

    NotReady,
    Blocked,
    Started,
    Moving,
    Finished
};


class LaneChangeController {

    const RoadGraph::Graph& graph_;

    LaneFollower lanes_;

    RoutePlanner routes_;


    // ==========================================
    // PLAYER-AWARE SWEPT PATH VALIDATION
    // ==========================================

    bool clearPath(
        const Fleet& fleet,
        VehicleId id,
        const LaneChangePath& path,
        double from,
        double to,
        const PlayerPose* player
    ) const {

        const int n = std::max(

            1,

            static_cast<int>(
                std::ceil((to-from)/0.05)
            )
        );

        for (int i=0; i<=n; ++i) {

            const auto p =
                path.poseAt(
                    from+(to-from)*i/n
                );

            if (

                !VehiclePhysics::clear(
                    p,false,0.05,true
                ) ||

                playerBlocks(p,player)

            )
                return false;

            for (const auto& e : fleet.vehicles()) {

                if (

                    e.first != id &&

                    distance(p,e.second.pose) <= 7 &&

                    vehicleOverlap(

                        p,

                        e.second.pose,

                        npcPadding+0.05
                    )

                )
                    return false;
            }
        }

        return true;
    }


public:

    explicit LaneChangeController(
        const RoadGraph::Graph& graph
    )

        : graph_(graph),

          lanes_(graph),

          routes_(graph)

    {}


    // ==========================================
    // REQUEST LANE CHANGE
    // ==========================================

    ChangeStatus tryStart(
        Fleet& fleet,
        VehicleId id,
        const PlayerPose* player = nullptr
    ) const {

        const auto* v = fleet.find(id);

        if (

            !v ||

            (player && !finitePose(*player)) ||

            v->crossing() ||

            v->changing() ||

            v->speed < laneChangeMinSpeed ||

            v->speed > laneChangeMaxSpeed

        )
            return ChangeStatus::NotReady;

        const auto& a =
            graph_.lanes.at(v->laneId);

        if (

            a.neighbor < 0 ||

            v->progress < laneChangeMargin ||

            v->progress+laneChangeLength
                +laneChangeMargin >

                    lanes_.stopProgress(a)

        )
            return ChangeStatus::NotReady;

        const auto& b =
            graph_.lanes.at(a.neighbor);

        int next = -1;


        // Preserve the intended straight route.

        if (graph_.nodes.at(a.to).junction || graph_.loopTerminals) {

            if (v->plannedConnector < 0)
                return ChangeStatus::NotReady;

            const auto& old =
                graph_.connectors.at(
                    v->plannedConnector
                );

            if (old.turn != RoadGraph::Turn::Straight &&
                old.turn != RoadGraph::Turn::UTurn)
                return ChangeStatus::NotReady;

            for (int cid : routes_.options(b.id)) {

                const auto& c =
                    graph_.connectors.at(cid);

                if (

                    c.turn == old.turn &&

                    graph_.lanes.at(c.toLane).to ==

                    graph_.lanes.at(old.toLane).to

                ) {

                    next = cid;

                    break;
                }
            }

            if (next < 0)
                return ChangeStatus::NotReady;
        }


        // Allow only one maneuver per directed
        // road segment.

        const VehicleState* lead = nullptr;

        for (const auto& e : fleet.vehicles()) {

            const auto& o = e.second;

            if (e.first == id)
                continue;

            if (

                o.changing() &&

                (
                    o.laneId == a.id ||
                    o.laneId == b.id
                )

            )
                return ChangeStatus::Blocked;

            if (

                o.laneId == a.id &&

                o.progress > v->progress &&

                (!lead || o.progress < lead->progress)

            )
                lead = &o;
        }

        VehicleId passing = invalidId;


        // Right-side overtaking.

        if (a.rank == 1) {

            if (

                !lead ||

                lead->crossing() ||

                lead->progress-v->progress
                    > passingLookahead ||

                lead->speed+passingSpeedDifference
                    > v->speed

            )
                return ChangeStatus::NotReady;

            passing = lead->id;

        } else {


            // Return to outer lane after passing.

            const auto* passed =
                fleet.find(v->passing);

            if (

                passed &&

                passed->laneId == b.id &&

                v->progress-passed->progress
                    < laneChangeGap

            )
                return ChangeStatus::NotReady;
        }

        const LaneChangePath path{

            a,

            b,

            v->progress
        };


        // Front and rear NPC clearance.

        for (const auto& e : fleet.vehicles()) {

            const auto& o = e.second;

            if (

                e.first == id ||

                o.laneId != b.id

            )
                continue;

            if (o.progress <= v->progress) {

                const double gap =

                    laneChangeGap +

                    std::max(

                        0.0,

                        (
                            o.speed*o.speed

                            - v->speed*v->speed
                        )

                        / (2*laneBraking)
                    );

                if (v->progress-o.progress < gap)
                    return ChangeStatus::Blocked;

            } else if (

                o.progress <

                    path.end()

                    + laneChangeGap

                    + laneChangeMaxSpeed
                    * laneChangeMaxSpeed
                    / (2*laneBraking)

            )
                return ChangeStatus::Blocked;
        }


        // Validate the entire maneuver against
        // static geometry, NPCs and the player.

        if (

            !clearPath(
                fleet,
                id,
                path,
                v->progress,
                path.end(),
                player
            )

        )
            return ChangeStatus::Blocked;

        return fleet.beginLaneChange(

            id,

            b.id,

            next,

            passing

        )

            ? ChangeStatus::Started

            : ChangeStatus::NotReady;
    }


    // ==========================================
    // UPDATE ACTIVE LANE CHANGE
    // ==========================================

    ChangeStatus step(
        Fleet& fleet,
        VehicleId id,
        double dt,
        const PlayerPose* player = nullptr
    ) const {

        const auto* v = fleet.find(id);

        if (

            !v ||

            (player && !finitePose(*player)) ||

            !v->changing() ||

            !std::isfinite(dt) ||

            dt <= 0 ||

            dt > maxLaneStep

        )
            return ChangeStatus::NotReady;

        const LaneChangePath path{

            graph_.lanes.at(v->laneId),

            graph_.lanes.at(v->changeTarget),

            v->changeStart
        };

        const double u =

            v->speed/path.scale(v->progress);

        const double t = std::min(

            dt,

            std::max(

                0.0,

                (laneChangeMaxSpeed-u)
                    /laneAcceleration
            )
        );

        const double next = std::min(

            laneChangeMaxSpeed,

            u+laneAcceleration*t
        );

        const double s = std::min(

            path.end(),

            v->progress

                + u*t

                + 0.5*laneAcceleration*t*t

                + next*(dt-t)
        );


        // Recheck player occupancy every step.

        if (

            !clearPath(
                fleet,
                id,
                path,
                v->progress,
                s,
                player
            )

        ) {

            fleet.advanceLaneChange(

                id,

                v->progress,

                0
            );

            return ChangeStatus::Blocked;
        }

        if (

            !fleet.advanceLaneChange(

                id,

                s,

                next*path.scale(s)
            )

        )
            return ChangeStatus::Blocked;

        if (s == path.end()) {

            return fleet.finishLaneChange(id)

                ? ChangeStatus::Finished

                : ChangeStatus::Blocked;
        }

        return ChangeStatus::Moving;
    }
};

} // namespace NPCTraffic


// =====================================
// COMPONENT: NPCTrafficFlow.hpp
// =====================================



// Integrated dependency: NPCLaneChange.hpp

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace NPCTraffic {

inline constexpr double followingGap = 1.5;

inline constexpr double followingDistance =
    2*VehiclePhysics::halfLength+followingGap;


struct FlowReport {

    bool valid = false;

    std::size_t laneUpdates = 0;

    std::size_t following = 0;

    std::size_t protectiveStops = 0;

    std::size_t entered = 0;

    std::size_t exited = 0;
    std::size_t uTurns = 0;

    std::size_t changesStarted = 0;

    std::size_t changesFinished = 0;

    std::size_t playerLimited = 0;
};


class TrafficFlow {

    const RoadGraph::Graph& graph_;

    LaneFollower lanes_;

    SignalCompliance signals_;

    RoutePlanner routes_;

    IntersectionTraversal crossings_;

    LaneChangeController changes_;


    struct Proposal {

        double progress;

        double speed;
    };


    // ==========================================
    // SAFE LONGITUDINAL MOVEMENT
    // ==========================================

    static Proposal propose(
        const VehicleState& v,
        double end,
        double dt
    ) {

        double s = v.progress;

        double speed = v.speed;

        double remaining = dt;

        const double d = end-s;

        if (d <= laneEpsilon)
            return {s,0};

        auto integrate = [&](
            double a,
            double duration
        ) {

            const double t = std::min(

                remaining,

                std::max(0.0,duration)
            );

            s += speed*t+0.5*a*t*t;

            speed = std::clamp(

                speed+a*t,

                0.0,

                speedLimit
            );

            remaining -= t;
        };

        const double a = laneAcceleration;

        const double b = laneBraking;


        // Protective emergency braking.

        if (

            speed*speed >
                2*b*d+laneEpsilon

        ) {

            const double emergency =
                speed*speed/(2*d);

            integrate(
                -emergency,
                speed/emergency
            );

        } else {

            const double peak = std::min(

                speedLimit,

                std::sqrt(

                    (2*a*b*d+b*speed*speed)

                    / (a+b)
                )
            );

            integrate(
                a,
                (peak-speed)/a
            );

            if (

                remaining > laneEpsilon &&

                speed > laneEpsilon

            ) {

                const double cruise = std::max(

                    0.0,

                    end-s-speed*speed/(2*b)
                );

                integrate(
                    0,
                    cruise/speed
                );
            }

            if (remaining > laneEpsilon)

                integrate(
                    -b,
                    speed/b
                );
        }

        s = std::clamp(
            s,
            v.progress,
            end
        );

        if (end-s <= laneEpsilon)
            return {end,0};

        return {s,speed};
    }


    // ==========================================
    // PLAYER-AWARE MOVEMENT VALIDATION
    // ==========================================

    bool clearMove(
        const Fleet& fleet,
        const VehicleState& v,
        const RoadGraph::Lane& l,
        double end,
        const PlayerPose* player
    ) const {

        const double ds = end-v.progress;

        const int n = std::max(

            1,

            static_cast<int>(
                std::ceil(ds/0.10)
            )
        );

        for (int i=0; i<=n; ++i) {

            const auto p =

                l.start+l.direction*(

                    v.progress+ds*i/n
                );

            const VehiclePhysics::Pose pose{

                p.x,

                p.z,

                v.pose.yaw
            };


            // Check static geometry and player.

            if (

                !VehiclePhysics::clear(
                    pose,false,0.05,true
                ) ||

                playerBlocks(pose,player)

            )
                return false;


            // Check NPC vehicles.

            for (const auto& e : fleet.vehicles()) {

                if (e.first == v.id)
                    continue;

                if (
                    distance(
                        pose,e.second.pose
                    ) > 7.0
                )
                    continue;

                if (

                    vehicleOverlap(

                        pose,

                        e.second.pose,

                        npcPadding+0.05
                    )

                )
                    return false;
            }
        }

        return true;
    }


public:

    TrafficFlow(
        const RoadGraph::Graph& graph,
        const TrafficSignals::Controller& signals
    )

        : graph_(graph),

          lanes_(graph),

          signals_(graph,signals),

          routes_(graph),

          crossings_(graph,signals),

          changes_(graph)

    {}


    // ==========================================
    // FIND NEAREST NPC LEADER
    // ==========================================

    VehicleId leader(
        const Fleet& fleet,
        VehicleId id
    ) const {

        const auto* v = fleet.find(id);

        if (

            !v ||

            v->crossing() ||

            v->changing()

        )
            return invalidId;

        double nearest =
            std::numeric_limits<double>::infinity();

        VehicleId result = invalidId;

        for (const auto& e : fleet.vehicles()) {

            const auto& other = e.second;

            if (

                e.first == id ||

                (

                    other.laneId != v->laneId &&

                    other.changeTarget != v->laneId

                ) ||

                other.progress <= v->progress

            )
                continue;

            if (other.progress < nearest) {

                nearest = other.progress;

                result = e.first;
            }
        }

        return result;
    }


    // ==========================================
    // COMPLETE PLAYER-AWARE TRAFFIC UPDATE
    // ==========================================

    // Pass nullptr to preserve NPC-only simulation.
    // Supply the actual player pose in city mode.

    FlowReport update(
        Fleet& fleet,
        double dt,
        const PlayerPose* player = nullptr
    ) {

        FlowReport report;

        if (

            !std::isfinite(dt) ||

            dt <= 0 ||

            dt > maxLaneStep ||

            (player && !finitePose(*player))

        )
            return report;

        report.valid = true;

        routes_.update(fleet);

        std::vector<VehicleId> active;
        std::vector<VehicleId> changing;
        std::vector<VehicleId> ordinary;

        for (const auto& e : fleet.vehicles()) {

            if (e.second.crossing())

                active.push_back(e.first);

            else if (e.second.changing())

                changing.push_back(e.first);

            else

                ordinary.push_back(e.first);
        }


        // ======================================
        // ACTIVE INTERSECTION CROSSINGS
        // ======================================

        for (auto id : active) {

            const bool uTurn =
                graph_.connectors.at(
                    fleet.find(id)->activeConnector
                ).turn == RoadGraph::Turn::UTurn;

            const auto result =
                crossings_.step(
                    fleet,id,dt,player
                );

            if (
                result == CrossingStatus::Exited
            ) {
                ++report.exited;
                if (uTurn) ++report.uTurns;
            }

            if (
                result == CrossingStatus::Blocked
            )
                ++report.protectiveStops;
        }


        // ======================================
        // ACTIVE LANE CHANGES
        // ======================================

        for (auto id : changing) {

            const auto result =
                changes_.step(
                    fleet,id,dt,player
                );

            if (
                result == ChangeStatus::Finished
            )
                ++report.changesFinished;

            if (
                result == ChangeStatus::Blocked
            )
                ++report.protectiveStops;
        }


        // ======================================
        // FRONT-TO-BACK LANE PROCESSING
        // ======================================

        std::sort(

            ordinary.begin(),

            ordinary.end(),

            [&](auto a,auto b) {

                const auto& x = *fleet.find(a);

                const auto& y = *fleet.find(b);

                if (x.laneId != y.laneId)

                    return x.laneId < y.laneId;

                if (x.progress != y.progress)

                    return x.progress > y.progress;

                return a < b;
            }
        );


        // ======================================
        // PLAYER AND NPC FOLLOWING
        // ======================================

        for (auto id : ordinary) {

            const auto v = *fleet.find(id);

            const auto& l =
                graph_.lanes.at(v.laneId);

            const double stop =
                lanes_.stopProgress(l);

            double end = stop;


            // Maintain gap behind other NPCs.

            const auto lead =
                leader(fleet,id);

            if (lead != invalidId) {

                end = std::min(

                    end,

                    fleet.find(lead)->progress

                    - followingDistance
                );
            }


            // Limit progress behind the player.

            const double playerEnd =

                playerStopProgress(
                    l,
                    v.progress,
                    player
                );

            if (playerEnd < end) {

                end = playerEnd;

                ++report.playerLimited;
            }

            const bool following =
                end < stop-laneEpsilon;

            const auto next =
                propose(v,end,dt);


            // Validate the entire proposed motion.

            if (

                !clearMove(
                    fleet,
                    v,
                    l,
                    next.progress,
                    player
                )

            ) {

                fleet.setMotion(

                    id,

                    Motion::Braking,

                    0,

                    0
                );

                ++report.protectiveStops;

                ++report.laneUpdates;

                continue;
            }

            if (

                v.speed-next.speed >

                    laneBraking*dt+1e-5

            )
                ++report.protectiveStops;

            Motion mode = Motion::Cruising;

            double target = speedLimit;

            if (following) {

                mode = Motion::FollowingVehicle;

                target = std::min(

                    speedLimit,

                    std::sqrt(

                        2*laneBraking*

                        std::max(

                            0.0,

                            end-next.progress
                        )
                    )
                );

                ++report.following;

            } else if (

                next.progress >= stop-laneEpsilon &&

                next.speed == 0

            ) {

                mode = Motion::Stopped;

                target = 0;

            } else if (next.speed < v.speed) {

                mode = Motion::Braking;

                target = 0;
            }

            fleet.setLaneProgress(

                id,

                next.progress
            );

            fleet.setMotion(

                id,

                mode,

                next.speed,

                target
            );


            // Maintain traffic signal compliance.

            if (

                signals_.status(fleet,id) ==

                    SignalStatus::WaitingForSignal

            ) {

                fleet.setMotion(

                    id,

                    Motion::WaitingForSignal,

                    0,

                    0
                );
            }

            ++report.laneUpdates;
        }


        // ======================================
        // NEW MANEUVERS AND JUNCTION ENTRIES
        // ======================================

        std::sort(
            ordinary.begin(),
            ordinary.end()
        );

        for (auto id : ordinary) {

            if (

                changes_.tryStart(

                    fleet,id,player

                ) == ChangeStatus::Started

            ) {

                ++report.changesStarted;

                continue;
            }

            if (!signals_.entryPermitted(fleet,id))
                continue;

            if (

                crossings_.tryEnter(

                    fleet,id,player

                ) == CrossingStatus::Entered

            )
                ++report.entered;
        }

        return report;
    }
};

} // namespace NPCTraffic


// =====================================
// COMPONENT: NPCVehicleVisuals.hpp
// =====================================



// Integrated dependency: NPCLaneFollower.hpp
#include "TrafficSignals.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <vector>

namespace NPCTraffic {

namespace V = TrafficSignalGeometry;


// ==============================================
// VEHICLE VISUAL CONFIGURATION
// ==============================================

inline constexpr double wheelRadius = 0.337;

inline constexpr double wheelTrackHalf = 0.70;

inline constexpr double maxVisualSteer =
    35.0 * RoadGraph::pi / 180.0;

inline constexpr double steerRate =
    150.0 * RoadGraph::pi / 180.0;


// ==============================================
// REUSABLE GEOMETRY GROUPS
// ==============================================

enum class VisualPart {

    Paint,
    Glass,
    Trim,
    Head,
    Tail,
    Tire,
    Rim,
    Count
};

inline constexpr std::size_t visualPartCount =
    static_cast<std::size_t>(VisualPart::Count);

using VisualMeshes =
    std::array<V::MeshData,visualPartCount>;


inline std::size_t partIndex(VisualPart p) {

    return static_cast<std::size_t>(p);
}


// ==============================================
// NPC PAINT COLORS
// ==============================================

inline constexpr std::array<V::Vec3,6> paintColors{{

    {0.055,0.16,0.45},    // Blue

    {0.52,0.045,0.035},   // Red

    {0.65,0.67,0.70},     // Silver

    {0.035,0.045,0.055},  // Black

    {0.11,0.32,0.19},     // Green

    {0.47,0.29,0.08}      // Bronze
}};


// ==============================================
// WHEEL PIVOT POSITIONS
// ==============================================

inline constexpr std::array<V::Vec3,4> wheelCenters{{

    {
        -wheelTrackHalf,
        wheelRadius,
        VehiclePhysics::wheelbase/2
    },

    {
        wheelTrackHalf,
        wheelRadius,
        VehiclePhysics::wheelbase/2
    },

    {
        -wheelTrackHalf,
        wheelRadius,
        -VehiclePhysics::wheelbase/2
    },

    {
        wheelTrackHalf,
        wheelRadius,
        -VehiclePhysics::wheelbase/2
    }
}};


// ==============================================
// MESH MERGING
// ==============================================

inline void appendVisual(
    V::MeshData& dest,
    const V::MeshData& src
) {

    const auto offset =
        static_cast<unsigned int>(
            dest.vertices.size()
        );

    dest.vertices.insert(

        dest.vertices.end(),

        src.vertices.begin(),

        src.vertices.end()
    );

    for (auto i : src.indices)

        dest.indices.push_back(offset+i);
}


// ==============================================
// GENERATE NPC VEHICLE GEOMETRY
// ==============================================

inline VisualMeshes makeVehicleMeshes() {

    VisualMeshes m;

    const V::Vec3 X{1,0,0};
    const V::Vec3 Y{0,1,0};
    const V::Vec3 Z{0,0,1};


    auto part = [&](

        VisualPart kind,

        V::Shape shape,

        V::Vec3 center,

        V::Vec3 half,

        V::Vec3 x,

        V::Vec3 y,

        V::Vec3 z

    ) {

        appendVisual(

            m[partIndex(kind)],

            V::makeMesh({

                V::Surface::Housing,

                shape,

                center,

                x,y,z,

                half
            })
        );
    };


    auto box = [&](

        VisualPart kind,

        V::Vec3 center,

        V::Vec3 half

    ) {

        part(

            kind,

            V::Shape::Box,

            center,

            half,

            X,Y,Z
        );
    };


    // ==========================================
    // VEHICLE BODY
    // ==========================================

    // +Z is forward.
    // Ground level is y=0.
    // All dimensions are in metres.

    box(

        VisualPart::Paint,

        {0,0.61,0},

        {0.82,0.24,2.14}
    );

    // Hood.

    box(

        VisualPart::Paint,

        {0,0.86,1.36},

        {0.81,0.07,0.78}
    );

    // Trunk.

    box(

        VisualPart::Paint,

        {0,0.86,-1.47},

        {0.81,0.07,0.67}
    );

    // Roof.

    box(

        VisualPart::Paint,

        {0,1.44,-0.155},

        {0.64,0.035,0.585}
    );


    // ==========================================
    // TAPERED VEHICLE CABIN
    // ==========================================

    auto& glass =
        m[partIndex(VisualPart::Glass)];


    // Lower cabin corners.

    const V::Vec3 a{-0.79,0.85,0.80};

    const V::Vec3 b{0.79,0.85,0.80};

    const V::Vec3 c{0.79,0.85,-1.07};

    const V::Vec3 d{-0.79,0.85,-1.07};


    // Upper cabin corners.

    const V::Vec3 A{-0.62,1.42,0.43};

    const V::Vec3 B{0.62,1.42,0.43};

    const V::Vec3 C{0.62,1.42,-0.74};

    const V::Vec3 D{-0.62,1.42,-0.74};


    auto quad = [&](

        V::Vec3 p,

        V::Vec3 q,

        V::Vec3 r,

        V::Vec3 s

    ) {

        auto n = V::cross(q-p,r-p);

        n = n*(1/std::sqrt(V::dot(n,n)));

        auto i = static_cast<unsigned int>(

            glass.vertices.size()
        );

        for (auto v : {p,q,r,s})

            glass.vertices.push_back({v,n});

        glass.indices.insert(

            glass.indices.end(),

            {i,i+1,i+2,i,i+2,i+3}
        );
    };


    quad(a,b,B,A);

    quad(b,c,C,B);

    quad(c,d,D,C);

    quad(d,a,A,D);

    quad(A,B,C,D);

    quad(d,c,b,a);


    // ==========================================
    // BUMPERS AND GRILLE
    // ==========================================

    box(

        VisualPart::Trim,

        {0,0.49,2.15},

        {0.88,0.10,0.10}
    );

    box(

        VisualPart::Trim,

        {0,0.49,-2.15},

        {0.88,0.10,0.10}
    );

    box(

        VisualPart::Trim,

        {0,0.72,2.15},

        {0.39,0.075,0.02}
    );


    // ==========================================
    // HEADLIGHTS AND TAILLIGHTS
    // ==========================================

    for (double x : {-0.64,0.64}) {

        box(

            VisualPart::Head,

            {x,0.76,2.15},

            {0.19,0.055,0.025}
        );

        box(

            VisualPart::Tail,

            {x,0.76,-2.15},

            {0.19,0.055,0.025}
        );
    }


    // ==========================================
    // REUSABLE TIRE GEOMETRY
    // ==========================================

    // Wheel origin is at its centre.
    // Axle extends along the X axis.

    part(

        VisualPart::Tire,

        V::Shape::Cylinder,

        {0,0,0},

        {wheelRadius,wheelRadius,0.12},

        Y,Z,X
    );


    // ==========================================
    // WHEEL HUB AND SPOKES
    // ==========================================

    part(

        VisualPart::Rim,

        V::Shape::Cylinder,

        {0,0,0},

        {0.075,0.075,0.135},

        Y,Z,X
    );

    for (double side : {-1.0,1.0}) {

        for (int i=0;i<5;++i) {

            double a =

                2*RoadGraph::pi*i/5;

            V::Vec3 radial{

                0,

                std::cos(a),

                std::sin(a)
            };

            V::Vec3 tangent{

                0,

                -std::sin(a),

                std::cos(a)
            };

            part(

                VisualPart::Rim,

                V::Shape::Box,

                V::Vec3{side*0.123,0,0}
                    +radial*0.13,

                {0.012,0.075,0.022},

                X,

                radial,

                tangent
            );
        }
    }

    return m;
}


// ==============================================
// INDIVIDUAL VEHICLE ANIMATION STATE
// ==============================================

struct VisualFrame {

    VehiclePhysics::Pose pose{};

    double speed = 0;

    double roll = 0;

    double steering = 0;

    bool braking = false;

    std::size_t color = 0;
};


// ==============================================
// CALCULATE FRONT-WHEEL STEERING
// ==============================================

inline double visualSteering(

    double yawChange,

    double distance

) {

    if (distance <= 1e-8)
        return 0;

    return std::clamp(

        std::atan(

            VehiclePhysics::wheelbase
                *yawChange/distance
        ),

        -maxVisualSteer,

        maxVisualSteer
    );
}


// ==============================================
// NPC VEHICLE ANIMATION CONTROLLER
// ==============================================

class VehicleVisuals {

    std::map<VehicleId,VisualFrame> frames_;

public:

    const std::map<VehicleId,VisualFrame>&
    frames() const {

        return frames_;
    }


    bool update(
        const Fleet& fleet,
        double dt
    ) {

        if (

            !std::isfinite(dt) ||

            dt <= 0 ||

            dt > maxLaneStep

        )
            return false;


        // Remove visual states for despawned NPCs.

        for (
            auto it=frames_.begin();

            it!=frames_.end();
        ) {

            if (!fleet.find(it->first))

                it = frames_.erase(it);

            else

                ++it;
        }


        // Synchronize every active vehicle.

        for (const auto& e : fleet.vehicles()) {

            const auto& v = e.second;

            auto [it,created] =
                frames_.try_emplace(e.first);

            auto& f = it->second;


            // Brake-light state.

            f.braking =

                v.motion == Motion::WaitingForSignal ||

                v.motion == Motion::Braking ||

                (
                    !created &&
                    v.speed < f.speed-0.01
                );


            if (created) {

                // Stable color based on unique ID.

                f.color =

                    (e.first-1)%paintColors.size();

            } else {


                // Calculate travelled distance.

                double ds = std::hypot(

                    v.pose.x-f.pose.x,

                    v.pose.z-f.pose.z
                );


                // Handle heading wraparound.

                const double yaw = std::remainder(

                    v.pose.yaw-f.pose.yaw,

                    2*RoadGraph::pi
                );


                // Approximate actual arc distance.

                if (std::abs(yaw)>1e-6)

                    ds *= yaw/(2*std::sin(yaw/2));


                // Ignore discontinuous pose resets.

                if (
                    ds <= speedLimit*dt+0.001
                ) {


                    // Distance-based wheel rotation.

                    f.roll = std::remainder(

                        f.roll+ds/wheelRadius,

                        2*RoadGraph::pi
                    );


                    // Smooth front-wheel steering.

                    const double target =

                        visualSteering(yaw,ds);

                    f.steering += std::clamp(

                        target-f.steering,

                        -steerRate*dt,

                        steerRate*dt
                    );

                } else {

                    f.steering = 0;
                }
            }


            // Synchronize body transformation.

            f.pose = v.pose;

            f.speed = v.speed;
        }

        return true;
    }
};

} // namespace NPCTraffic


// =====================================
// COMPONENT: NPCTrafficSimulation.hpp
// =====================================



// Integrated dependency: NPCTrafficFlow.hpp
// Integrated dependency: NPCVehicleVisuals.hpp

#include <cmath>
#include <cstddef>

namespace NPCTraffic {

struct TrafficTotals {

    std::size_t spawned = 0;
    std::size_t removed = 0;

    std::size_t entered = 0;
    std::size_t exited = 0;
    std::size_t uTurns = 0;

    std::size_t changesStarted = 0;
    std::size_t changesFinished = 0;

    std::size_t playerLimited = 0;
    std::size_t protectiveStops = 0;
};


class TrafficSimulation {

    VehicleLifecycle lifecycle_;

    TrafficFlow flow_;

    VehicleVisuals visuals_;

    TrafficTotals totals_;

    double elapsed_ = 0;


public:

    TrafficSimulation(
        const RoadGraph::Graph& graph,
        const TrafficSignals::Controller& signals,
        std::size_t capacity = defaultCapacity
    )
        : lifecycle_(graph,capacity),
          flow_(graph,signals)
    {}


    const Fleet& fleet() const {

        return lifecycle_.fleet();
    }


    const VehicleVisuals& visuals() const {

        return visuals_;
    }


    const TrafficTotals& totals() const {

        return totals_;
    }


    double elapsed() const {

        return elapsed_;
    }


    // ==========================================
    // PLAYER COLLISION SWEEP
    // ==========================================

    PlayerSweepResult sweep(
        const PlayerPose& from,
        const PlayerPose& to
    ) const {

        return sweepPlayer(
            fleet(),from,to
        );
    }


    // ==========================================
    // COMPLETE NPC SIMULATION UPDATE
    // ==========================================

    bool update(
        double dt,
        const PlayerPose& player
    ) {

        if (
            !std::isfinite(dt) ||
            dt <= 0 ||
            dt > maxLaneStep ||
            !finitePose(player)
        )
            return false;


        // Vehicle lifecycle.

        const auto l =
            lifecycle_.update(dt,player);


        // Autonomous traffic movement.

        const auto f = flow_.update(
            lifecycle_.fleet(),
            dt,
            &player
        );


        // Visual synchronization.

        if (
            !f.valid ||
            !visuals_.update(fleet(),dt)
        )
            return false;


        // Runtime statistics.

        totals_.spawned +=
            l.spawned != invalidId;

        totals_.removed += l.removed;

        totals_.entered += f.entered;

        totals_.exited += f.exited;
        totals_.uTurns += f.uTurns;

        totals_.changesStarted +=
            f.changesStarted;

        totals_.changesFinished +=
            f.changesFinished;

        totals_.playerLimited +=
            f.playerLimited;

        totals_.protectiveStops +=
            f.protectiveStops;

        elapsed_ += dt;

        return true;
    }
};

} // namespace NPCTraffic


// =====================================
// COMPONENT: NPCVehicleRenderer.hpp
// =====================================


#include "Performance.hpp"

// Integrated dependency: NPCVehicleVisuals.hpp

#include "Rendering.hpp"
#include "Rendering.hpp"
#include "Environment.hpp"

#include <glm/gtc/matrix_transform.hpp>

#include <array>
#include <iostream>
#include <memory>
#include <vector>

namespace NPCTraffic {

class VehicleRenderer {

    std::array<

        std::unique_ptr<Mesh>,

        visualPartCount

    > meshes_;


    inline static constexpr unsigned char
        whitePixel[4] = {255,255,255,255};

    Texture white_{1,1,whitePixel,false};

    std::size_t triangles_ = 0;


    // ==========================================
    // VECTOR CONVERSION
    // ==========================================

    static glm::vec3 convert(V::Vec3 v) {

        return glm::vec3(

            v.x,

            v.y,

            v.z
        );
    }


    // ==========================================
    // DRAW INDIVIDUAL GEOMETRY GROUP
    // ==========================================

    void drawPart(

        const Shader& shader,

        VisualPart part,

        const glm::mat4& matrix,

        const glm::vec3& tint,

        float metallic,

        float roughness,

        const glm::vec3& emission =
            glm::vec3(0.0f)

    ) const {

        shader.setMat4("uModel",matrix);

        shader.setVec3("uTint",tint);

        shader.setFloat("uMetallic",metallic);

        shader.setFloat("uRoughness",roughness);

        shader.setVec3(

            "uEmissiveRadiance",

            emission
        );

        meshes_[partIndex(part)]->draw();
    }


public:

    // ==========================================
    // CREATE SHARED GPU GEOMETRY
    // ==========================================

    // Construct only after OpenGL initialization.

    VehicleRenderer() {

        const auto geometry =
            makeVehicleMeshes();

        for (

            std::size_t i=0;

            i<geometry.size();

            ++i

        ) {

            const auto& source = geometry[i];

            std::vector<Vertex> vertices;

            vertices.reserve(
                source.vertices.size()
            );

            for (const auto& src : source.vertices) {

                Vertex v{};

                v.position = convert(src.position);

                v.normal = convert(src.normal);

                v.texCoords = glm::vec2(0.5f);

                v.normalTexCoords = glm::vec2(0.5f);

                v.metallicRoughnessTexCoords =
                    glm::vec2(0.5f);

                v.emissiveTexCoords =
                    glm::vec2(0.5f);

                vertices.push_back(v);
            }

            meshes_[i] = std::make_unique<Mesh>(

                vertices,

                source.indices
            );


            // Tire and rim meshes are reused
            // four times per vehicle.

            const std::size_t multiplier =

                i >= partIndex(VisualPart::Tire)

                ? 4 : 1;

            triangles_ +=

                source.indices.size()/3

                * multiplier;
        }


        std::cout

            << "NPC VEHICLE RENDERER READY"

            << " | shared_meshes="
            << meshes_.size()

            << " | triangles_per_vehicle="
            << triangles_

            << '\n';
    }


    VehicleRenderer(const VehicleRenderer&) = delete;

    VehicleRenderer& operator=(
        const VehicleRenderer&
    ) = delete;


    std::size_t meshCount() const {

        return meshes_.size();
    }


    std::size_t triangleCount() const {

        return triangles_;
    }


    // ==========================================
    // RENDER COMPLETE NPC FLEET
    // ==========================================

    // Rendering does not advance animations.
    // Update VehicleVisuals once per simulation
    // frame, then reuse it for all render passes.

    void draw(

        const Shader& shader,

        const VehicleVisuals& visuals,

        bool night,

        bool shadow=false,

        const NeonPerf::Frustum* frustum=nullptr,

        NeonPerf::Counts* counts=nullptr

    ) const {

        shader.use();


        // ======================================
        // INITIALIZE MATERIAL STATE
        // ======================================

        glDisable(GL_BLEND);

        glDepthMask(GL_TRUE);

        glEnable(GL_CULL_FACE);

        glFrontFace(GL_CCW);


        white_.bind(0);

        white_.bind(1);

        white_.bind(2);


        shader.setInt("uTexture",0);

        shader.setInt(
            "uMetallicRoughnessMap",1
        );

        shader.setInt("uNormalMap",2);

        shader.setInt("uEmissiveMap",0);

        shader.setBool("uHasNormalMap",false);

        shader.setBool(

            "uHasMetallicRoughnessMap",

            false
        );

        shader.setFloat("uNormalScale",1.0f);

        shader.setFloat("uSpecularFactor",1.0f);

        shader.setVec3(

            "uSpecularColor",

            glm::vec3(1.0f)
        );

        shader.setVec3(

            "uLightingVisibility",

            glm::vec3(1.0f)
        );

        shader.setFloat("uAlpha",1.0f);

        shader.setInt("uAlphaMode",0);

        shader.setFloat("uAlphaCutoff",0.5f);

        shader.setBool("uUnlit",false);

        shader.setBool("uContactEnabled",false);

        shader.setBool("uInteriorReceiver",false);


        // ======================================
        // DRAW EACH AUTONOMOUS VEHICLE
        // ======================================

        for (const auto& e : visuals.frames()) {

            const auto& v = e.second;

            if(!NeonPerf::drawVisible(

                frustum,counts,

                v.pose.x,1.0,v.pose.z,

                4.0

            ))

                continue;


            // Body translation.

            glm::mat4 root = glm::translate(

                glm::mat4(1.0f),

                glm::vec3(

                    v.pose.x,

                    0.0f,

                    v.pose.z
                )
            );


            // Body yaw.

            root = glm::rotate(

                root,

                static_cast<float>(v.pose.yaw),

                glm::vec3(0,1,0)
            );


            // ==================================
            // PAINTED VEHICLE BODY
            // ==================================

            drawPart(

                shader,

                VisualPart::Paint,

                root,

                convert(
                    paintColors.at(v.color)
                ),

                0.65f,

                0.30f
            );


            // Tinted opaque glass.

            drawPart(

                shader,

                VisualPart::Glass,

                root,

                glm::vec3(
                    0.025f,0.045f,0.065f
                ),

                0.15f,

                0.16f
            );


            // Plastic trim and bumpers.

            drawPart(

                shader,

                VisualPart::Trim,

                root,

                glm::vec3(0.025f),

                0.0f,

                0.80f
            );


            // ==================================
            // VEHICLE HEADLIGHTS
            // ==================================

            const glm::vec3 headEmission =

                night && !shadow

                ? glm::vec3(4.0f,3.8f,3.2f)

                : glm::vec3(0.0f);


            drawPart(

                shader,

                VisualPart::Head,

                root,

                glm::vec3(0.78f,0.80f,0.83f),

                0.20f,

                0.20f,

                headEmission
            );


            // ==================================
            // TAILLIGHTS AND BRAKE LIGHTS
            // ==================================

            const float rearPower =

                shadow

                ? 0.0f

                : v.braking

                    ? 5.0f

                    : night

                        ? 1.5f

                        : 0.0f;


            drawPart(

                shader,

                VisualPart::Tail,

                root,

                glm::vec3(0.35f,0.015f,0.01f),

                0.0f,

                0.25f,

                glm::vec3(

                    rearPower,

                    rearPower*0.025f,

                    rearPower*0.015f
                )
            );


            // ==================================
            // WHEEL STEERING AND ROTATION
            // ==================================

            for (

                std::size_t i=0;

                i<wheelCenters.size();

                ++i

            ) {


                // Move to individual wheel pivot.

                glm::mat4 wheel = glm::translate(

                    root,

                    convert(wheelCenters[i])
                );


                // Only front wheels steer.

                if (i<2) {

                    wheel = glm::rotate(

                        wheel,

                        static_cast<float>(
                            v.steering
                        ),

                        glm::vec3(0,1,0)
                    );
                }


                // All wheels rotate with travel.

                wheel = glm::rotate(

                    wheel,

                    static_cast<float>(
                        v.roll
                    ),

                    glm::vec3(1,0,0)
                );


                // Rubber tire.

                drawPart(

                    shader,

                    VisualPart::Tire,

                    wheel,

                    glm::vec3(0.018f),

                    0.0f,

                    0.88f
                );


                // Metallic hub and rotating spokes.

                drawPart(

                    shader,

                    VisualPart::Rim,

                    wheel,

                    glm::vec3(
                        0.52f,0.54f,0.56f
                    ),

                    0.90f,

                    0.28f
                );
            }
        }


        // ======================================
        // RESTORE NEUTRAL RENDER STATE
        // ======================================

        shader.setVec3(

            "uEmissiveRadiance",

            glm::vec3(0.0f)
        );

        shader.setVec3(

            "uLightingVisibility",

            glm::vec3(1.0f)
        );

        shader.setBool("uInteriorReceiver",false);

        shader.setBool("uContactEnabled",false);

        shader.setInt("uEmissiveMap",0);

        glActiveTexture(GL_TEXTURE0);
    }
};

} // namespace NPCTraffic


// =====================================
// COMPONENT: NPCTrafficScene.hpp
// =====================================



// Integrated dependency: NPCTrafficSimulation.hpp
// Integrated dependency: NPCVehicleRenderer.hpp

#include <iostream>

namespace NPCTraffic {

class CityTrafficScene {

    TrafficSimulation simulation_;

    VehicleRenderer renderer_;

    double nextReport_ = 0.5;


    // ==========================================
    // RUNTIME TRAFFIC STATISTICS
    // ==========================================

    void report() const {

        const auto& t =
            simulation_.totals();

        std::cout

            << "NPC_TRAFFIC_STATS"

            << " | simulation_s="
            << simulation_.elapsed()

            << " | active="
            << simulation_.fleet().size()

            << " | spawned="
            << t.spawned

            << " | despawned="
            << t.removed

            << " | entered="
            << t.entered

            << " | crossed="
            << t.exited

            << " | u_turns=" << t.uTurns

            << " | lane_changes="
            << t.changesFinished

            << " | player_limited="
            << t.playerLimited

            << " | protective_stops="
            << t.protectiveStops

            << std::endl;
    }


public:

    // Construct after OpenGL initialization.

    CityTrafficScene(

        const RoadGraph::Graph& graph,

        const TrafficSignals::Controller& signals

    )

        : simulation_(graph,signals)

    {

        std::cout

            << "PHASE 12 NPC TRAFFIC: ENABLED"

            << " | capacity="
            << simulation_.fleet().capacity()

            << " | shared_meshes="
            << renderer_.meshCount()

            << " | triangles_per_vehicle="
            << renderer_.triangleCount()

            << std::endl;
    }


    // ==========================================
    // PLAYER COLLISION DETECTION
    // ==========================================

    PlayerSweepResult sweep(

        const PlayerPose& from,

        const PlayerPose& to

    ) const {

        return simulation_.sweep(from,to);
    }


    // ==========================================
    // SIMULATION UPDATE
    // ==========================================

    void update(
        double dt,
        const PlayerPose& player
    ) {

        if (!simulation_.update(dt,player))
            return;

        if (
            simulation_.elapsed() >= nextReport_
        ) {

            report();

            nextReport_ =
                simulation_.elapsed()+5.0;
        }
    }


    // ==========================================
    // NPC RENDERING
    // ==========================================

    void draw(

        const Shader& shader,

        bool night,

        bool shadow=false,

        const NeonPerf::Frustum* frustum=nullptr,

        NeonPerf::Counts* counts=nullptr

    ) const {

        renderer_.draw(

            shader,

            simulation_.visuals(),

            night,

            shadow,frustum,counts
        );
    }


    const TrafficSimulation& simulation() const {

        return simulation_;
    }
};

} // namespace NPCTraffic
