#pragma once

// =====================================
// NEONDRIVE MODULE: TrafficSignals.hpp
// =====================================


// =====================================
// COMPONENT: TrafficSignalController.hpp
// =====================================



#include "RoadGraph.hpp"

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace TrafficSignals {

// ==============================================
// TRAFFIC SIGNAL TYPES
// ==============================================

// Approach names refer to the incoming
// vehicle's direction of travel.

enum class Approach {

    PositiveZ,
    PositiveX,
    NegativeZ,
    NegativeX
};

enum class Aspect {

    Red,
    Yellow,
    Green,
    Uncontrolled
};


// ==============================================
// SIGNAL TIMING CONFIGURATION
// ==============================================

inline constexpr double greenSeconds = 12.0;

inline constexpr double yellowSeconds = 3.0;

inline constexpr double clearanceSeconds = 2.0;

inline constexpr double slotSeconds =
    clearanceSeconds +
    greenSeconds +
    yellowSeconds;

inline constexpr double cycleSeconds =
    2.0 * slotSeconds;


// ==============================================
// ROAD DIRECTION CLASSIFICATION
// ==============================================

inline constexpr int axisSlot(Approach a) {
    return (a == Approach::PositiveX ||
            a == Approach::NegativeX) ? 0 : 1;
}

inline Approach approachFor(RoadGraph::Point d) {

    if (d.x == 0.0 && d.z == 1.0)
        return Approach::PositiveZ;

    if (d.x == 1.0 && d.z == 0.0)
        return Approach::PositiveX;

    if (d.x == 0.0 && d.z == -1.0)
        return Approach::NegativeZ;

    if (d.x == -1.0 && d.z == 0.0)
        return Approach::NegativeX;

    throw std::logic_error(
        "Non-cardinal incoming lane direction"
    );
}


// ==============================================
// CURRENT SIGNAL STATE
// ==============================================

struct State {

    Approach approach = Approach::PositiveX;

    Aspect aspect = Aspect::Red;

    double remaining = clearanceSeconds;
};


// ==============================================
// TRAFFIC SIGNAL CONTROLLER
// ==============================================

class Controller {

private:

    struct LaneControl {

        int junction = -1;

        Approach approach = Approach::PositiveZ;
    };

    std::vector<bool> junctions_;

    std::vector<LaneControl> lanes_;

    std::vector<int> connectorLanes_;

    double elapsed_ = 0.0;


    // Validate intersection identity.

    bool isJunction(int id) const {

        return id >= 0 &&

            static_cast<std::size_t>(id)
                < junctions_.size() &&

            junctions_[id];
    }


public:

    // ==========================================
    // INITIALIZE FROM EXISTING ROAD GRAPH
    // ==========================================

    explicit Controller(
        const RoadGraph::Graph& graph
    )

        : junctions_(graph.nodes.size(), false),

          lanes_(graph.lanes.size()),

          connectorLanes_(
              graph.connectors.size(), -1
          )

    {

        // Register all actual intersections.

        for (const auto& node : graph.nodes) {

            junctions_.at(node.id) =
                node.junction;
        }


        // Register every controlled incoming lane.

        for (const auto& lane : graph.lanes) {

            if (isJunction(lane.to)) {

                lanes_.at(lane.id) = {

                    lane.to,

                    approachFor(lane.direction)
                };
            }
        }


        // Associate every connector with its
        // incoming signal-controlled lane.

        for (
            const auto& connector :
            graph.connectors
        ) {

            if (connector.turn == RoadGraph::Turn::UTurn) {
                connectorLanes_.at(connector.id) = connector.fromLane;
                continue;
            }

            const auto& incoming =
                lanes_.at(connector.fromLane);

            if (

                !isJunction(connector.junction) ||

                incoming.junction
                    != connector.junction

            ) {

                throw std::logic_error(

                    "Invalid connector signal binding"
                );
            }

            connectorLanes_.at(connector.id) =
                connector.fromLane;
        }
    }


    // ==========================================
    // RESET SIGNAL CYCLE
    // ==========================================

    void reset() {

        elapsed_ = 0.0;
    }


    // ==========================================
    // UPDATE USING SIMULATION DELTA TIME
    // ==========================================

    void update(double dt) {

        if (!std::isfinite(dt) || dt <= 0.0)
            return;

        elapsed_ = std::fmod(

            elapsed_ +
            std::fmod(dt, cycleSeconds),

            cycleSeconds
        );
    }


    double elapsed() const {

        return elapsed_;
    }


    // ==========================================
    // CALCULATE CURRENT SIGNAL STAGE
    // ==========================================

    State state() const {

        const int slot =

            static_cast<int>(
                elapsed_ / slotSeconds
            );

        const double t =

            elapsed_ - slot * slotSeconds;

        const auto approach =

            slot == 0 ? Approach::PositiveX : Approach::PositiveZ;


        // All-red clearance interval.

        if (t < clearanceSeconds) {

            return {

                approach,

                Aspect::Red,

                clearanceSeconds - t
            };
        }


        // Green interval.

        if (t < clearanceSeconds + greenSeconds) {

            return {

                approach,

                Aspect::Green,

                clearanceSeconds +
                greenSeconds - t
            };
        }


        // Yellow interval.

        return {

            approach,

            Aspect::Yellow,

            slotSeconds - t
        };
    }


    // ==========================================
    // QUERY INTERSECTION APPROACH SIGNAL
    // ==========================================

    Aspect signal(

        int junction,

        Approach approach

    ) const {

        if (!isJunction(junction) || static_cast<unsigned>(approach) > 3)
            return Aspect::Red;

        const auto s = state();

        return axisSlot(approach) == axisSlot(s.approach)

            ? s.aspect

            : Aspect::Red;
    }


    // ==========================================
    // QUERY ROAD LANE SIGNAL
    // ==========================================

    Aspect laneAspect(int id) const {

        if (

            id < 0 ||

            static_cast<std::size_t>(id)
                >= lanes_.size()

        ) {

            return Aspect::Red;
        }

        const auto& lane = lanes_[id];

        if (lane.junction < 0)
            return Aspect::Uncontrolled;

        return signal(

            lane.junction,

            lane.approach
        );
    }


    // ==========================================
    // QUERY INTERSECTION CONNECTOR SIGNAL
    // ==========================================

    Aspect connectorAspect(int id) const {

        if (

            id < 0 ||

            static_cast<std::size_t>(id)
                >= connectorLanes_.size()

        ) {

            return Aspect::Red;
        }

        return laneAspect(
            connectorLanes_[id]
        );
    }


    // ==========================================
    // ENTRY PERMISSION FOR FUTURE TRAFFIC AI
    // ==========================================

    // This controls entry only.
    // Vehicles already inside the intersection
    // must be allowed to clear it.

    bool mayEnterConnector(int id) const {

        const auto aspect = connectorAspect(id);
        return aspect == Aspect::Green || aspect == Aspect::Uncontrolled;
    }
};

} // namespace TrafficSignals


// =====================================
// COMPONENT: TrafficStopLines.hpp
// =====================================



#include "RoadGraph.hpp"
#include "VehiclePhysics.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace TrafficStopLines {

using RoadGraph::Point;


// ==============================================
// STOP LINE CONFIGURATION
// ==============================================

inline constexpr double thickness = 0.20;

inline constexpr double edgeMargin = 0.15;

inline constexpr double stoppingGap = 0.30;

inline constexpr double tolerance = 1e-7;


// ==============================================
// INDIVIDUAL STOP LINE
// ==============================================

struct StopLine {

    int id;

    int junction;

    std::array<int, 2> incomingLanes;

    Point center;

    Point direction;

    Point first;

    Point last;

    std::array<Point, 2> laneCenters;


    // Generate renderable white road marking.

    CityLayout::Piece renderPiece() const {

        const Point side = last - first;

        return {

            center.x,
            0.008,
            center.z,

            std::abs(side.x) +
                std::abs(direction.x) * thickness,

            0.006,

            std::abs(side.z) +
                std::abs(direction.z) * thickness,

            CityLayout::Material::White
        };
    }


    // Calculate the aligned vehicle center
    // required to stop before this line.

    Point stopCenter(int laneId) const {

        for (
            std::size_t i = 0;
            i < incomingLanes.size();
            ++i
        ) {

            if (incomingLanes[i] == laneId) {

                return laneCenters[i] -

                    direction * (

                        thickness / 2 +

                        stoppingGap +

                        VehiclePhysics::halfLength
                    );
            }
        }

        throw std::invalid_argument(

            "Lane does not belong to stop line"
        );
    }


    // ==========================================
    // COMPLETE VEHICLE FOOTPRINT CLEARANCE
    // ==========================================

    // Positive: vehicle remains before the line.
    // Zero: vehicle footprint touches the line.
    // Negative: vehicle footprint crosses the line.
    //
    // Yaw follows VehiclePhysics::Pose in radians.

    double frontClearance(

        Point vehicle,

        double yawRadians

    ) const {

        if (

            !std::isfinite(vehicle.x) ||

            !std::isfinite(vehicle.z) ||

            !std::isfinite(yawRadians)

        ) {

            return

                -std::numeric_limits<double>::infinity();
        }


        const Point forward{

            std::sin(yawRadians),

            std::cos(yawRadians)
        };


        const Point lateral =

            RoadGraph::left(forward);


        // Project the complete oriented vehicle
        // footprint onto the incoming direction.

        const double extent =

            VehiclePhysics::halfLength *

                std::abs(

                    RoadGraph::dot(
                        forward,
                        direction
                    )
                )

            +

            VehiclePhysics::halfWidth *

                std::abs(

                    RoadGraph::dot(
                        lateral,
                        direction
                    )
                );


        return

            RoadGraph::dot(
                center - vehicle,
                direction
            )

            - thickness / 2

            - extent;
    }
};


// ==============================================
// CITYWIDE STOP LINE LAYOUT
// ==============================================

class Layout {

private:

    std::vector<StopLine> lines_;

    std::vector<int> laneToLine_;


public:

    // ==========================================
    // GENERATE STOP LINES FROM ROAD GRAPH
    // ==========================================

    explicit Layout(

        const RoadGraph::Graph& graph

    )

        : laneToLine_(graph.lanes.size(), -1)

    {

        for (const auto& lane : graph.lanes) {

            // Only generate stop lines for
            // incoming intersection approaches.
            //
            // Rank 0 is the inner lane.
            // Rank 1 is the outer lane.

            if (

                !graph.nodes.at(lane.to).junction ||

                lane.rank != 0

            ) {

                continue;
            }


            const auto& outer =

                graph.lanes.at(lane.neighbor);


            const Point d =

                lane.direction;


            const Point side =

                RoadGraph::left(d);


            const auto& node =

                graph.nodes.at(lane.to);


            // ==================================
            // VALIDATE INCOMING LANE PAIR
            // ==================================

            if (

                outer.rank != 1 ||

                outer.neighbor != lane.id ||

                outer.from != lane.from ||

                outer.to != lane.to ||

                RoadGraph::norm(

                    outer.direction - d

                ) > tolerance ||

                RoadGraph::norm(

                    outer.end -

                    lane.end -

                    side * CityLayout::laneWidth

                ) > tolerance ||

                RoadGraph::norm(

                    lane.end -

                    (

                        node.center -

                        d * RoadGraph::junctionHalf +

                        side * (

                            CityLayout::laneWidth / 2
                        )
                    )

                ) > tolerance ||

                lane.length <=

                    VehiclePhysics::halfLength +

                    stoppingGap +

                    thickness / 2 ||

                outer.length <=

                    VehiclePhysics::halfLength +

                    stoppingGap +

                    thickness / 2

            ) {

                throw std::logic_error(

                    "Invalid incoming lane pair "
                    "or stop-line geometry"
                );
            }


            // ==================================
            // CALCULATE STOP LINE GEOMETRY
            // ==================================

            const Point center =

                (lane.end + outer.end) * 0.5;


            const double halfSpan =

                CityLayout::laneWidth -

                edgeMargin;


            const int id =

                static_cast<int>(lines_.size());


            lines_.push_back({

                id,

                lane.to,

                {lane.id, outer.id},

                center,

                d,

                center - side * halfSpan,

                center + side * halfSpan,

                {lane.end, outer.end}
            });


            // ==================================
            // REGISTER BOTH INCOMING LANES
            // ==================================

            for (

                int laneId :

                {lane.id, outer.id}

            ) {

                if (

                    laneToLine_.at(laneId) != -1

                ) {

                    throw std::logic_error(

                        "Duplicate stop-line lane binding"
                    );
                }


                laneToLine_.at(laneId) = id;
            }
        }


        // ======================================
        // VERIFY COMPLETE LANE COVERAGE
        // ======================================

        for (const auto& lane : graph.lanes) {

            if (

                graph.nodes.at(lane.to).junction

                !=

                (laneToLine_.at(lane.id) >= 0)

            ) {

                throw std::logic_error(

                    "Incomplete stop-line coverage"
                );
            }
        }
    }


    // ==========================================
    // ACCESS ALL GENERATED STOP LINES
    // ==========================================

    const std::vector<StopLine>& lines() const {

        return lines_;
    }


    // ==========================================
    // FIND STOP LINE FOR A DIRECTED LANE
    // ==========================================

    const StopLine* forLane(int laneId) const {

        if (

            laneId < 0 ||

            static_cast<std::size_t>(laneId)

                >= laneToLine_.size()

        ) {

            return nullptr;
        }


        const int id =

            laneToLine_[laneId];


        return

            id < 0

                ? nullptr

                : &lines_[id];
    }
};

} // namespace TrafficStopLines


// =====================================
// COMPONENT: TrafficSignalGeometry.hpp
// =====================================



// Integrated dependency: TrafficStopLines.hpp

#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>


namespace TrafficSignalGeometry {

using RoadGraph::Point;


// ==============================================
// SIGNAL GEOMETRY CONFIGURATION
// ==============================================

inline constexpr double poleOffset = 7.40;
inline constexpr double upstream = 8.0;

inline constexpr double poleRadius = 0.09;
inline constexpr double poleHeight = 2.78;

inline constexpr double headHeight = 3.25;
inline constexpr double lensRadius = 0.135;

inline constexpr int sectors = 24;


// ==============================================
// BASIC THREE-DIMENSIONAL VECTOR
// ==============================================

struct Vec3 {

    double x, y, z;
};


inline Vec3 operator+(Vec3 a, Vec3 b) {

    return {

        a.x + b.x,
        a.y + b.y,
        a.z + b.z
    };
}


inline Vec3 operator-(Vec3 a, Vec3 b) {

    return {

        a.x - b.x,
        a.y - b.y,
        a.z - b.z
    };
}


inline Vec3 operator*(Vec3 a, double s) {

    return {

        a.x * s,
        a.y * s,
        a.z * s
    };
}


inline double dot(Vec3 a, Vec3 b) {

    return a.x*b.x + a.y*b.y + a.z*b.z;
}


inline Vec3 cross(Vec3 a, Vec3 b) {

    return {

        a.y*b.z - a.z*b.y,

        a.z*b.x - a.x*b.z,

        a.x*b.y - a.y*b.x
    };
}


// ==============================================
// MATERIAL AND GEOMETRY TYPES
// ==============================================

enum class Surface {

    Pole,
    Housing,
    Red,
    Yellow,
    Green
};


enum class Shape {

    Box,
    Cylinder
};


struct Vertex {

    Vec3 position;
    Vec3 normal;
};


struct MeshData {

    std::vector<Vertex> vertices;

    std::vector<unsigned int> indices;
};


// ==============================================
// INDIVIDUAL SIGNAL COMPONENT
// ==============================================

// Right-handed local coordinate frame.
// Cylinders use local Z as their axis.

struct Part {

    Surface surface;

    Shape shape;

    Vec3 center;

    Vec3 xAxis;
    Vec3 yAxis;
    Vec3 zAxis;

    Vec3 halfSize;


    // Rotate local geometry into world space.

    Vec3 rotate(Vec3 v) const {

        return

            xAxis * v.x +

            yAxis * v.y +

            zAxis * v.z;
    }


    // Transform local geometry into world space.

    Vec3 transform(Vec3 v) const {

        return center + rotate(v);
    }


    // Conservative horizontal footprint
    // of the complete component.

    CityLayout::Box bounds() const {

        return {

            center.x,

            center.z,

            std::abs(xAxis.x)*halfSize.x +
            std::abs(yAxis.x)*halfSize.y +
            std::abs(zAxis.x)*halfSize.z,

            std::abs(xAxis.z)*halfSize.x +
            std::abs(yAxis.z)*halfSize.y +
            std::abs(zAxis.z)*halfSize.z,

            center.y +
            std::abs(xAxis.y)*halfSize.x +
            std::abs(yAxis.y)*halfSize.y +
            std::abs(zAxis.y)*halfSize.z
        };
    }
};


// ==============================================
// PROCEDURAL MESH GENERATION
// ==============================================

inline MeshData makeMesh(const Part& p) {

    MeshData m;


    // Transform each vertex and normal
    // from local coordinates to world coordinates.

    auto vertex = [&](Vec3 v, Vec3 n) {

        m.vertices.push_back({

            p.transform(v),

            p.rotate(n)
        });

        return static_cast<unsigned int>(

            m.vertices.size() - 1
        );
    };


    // Generate two triangles from a quad.

    auto quad = [&](

        Vec3 a,
        Vec3 b,
        Vec3 c,
        Vec3 d,
        Vec3 n

    ) {

        const auto i = vertex(a, n);

        vertex(b, n);
        vertex(c, n);
        vertex(d, n);

        m.indices.insert(

            m.indices.end(),

            {
                i, i+1, i+2,
                i, i+2, i+3
            }
        );
    };


    const auto h = p.halfSize;


    // ==========================================
    // RECTANGULAR SIGNAL HOUSING
    // ==========================================

    if (p.shape == Shape::Box) {

        auto face = [&](

            Vec3 c,
            Vec3 u,
            Vec3 v,
            Vec3 n

        ) {

            quad(

                c-u-v,

                c+u-v,

                c+u+v,

                c-u+v,

                n
            );
        };


        face(

            {h.x,0,0},
            {0,h.y,0},
            {0,0,h.z},
            {1,0,0}
        );

        face(

            {-h.x,0,0},
            {0,-h.y,0},
            {0,0,h.z},
            {-1,0,0}
        );

        face(

            {0,h.y,0},
            {0,0,h.z},
            {h.x,0,0},
            {0,1,0}
        );

        face(

            {0,-h.y,0},
            {0,0,-h.z},
            {h.x,0,0},
            {0,-1,0}
        );

        face(

            {0,0,h.z},
            {h.x,0,0},
            {0,h.y,0},
            {0,0,1}
        );

        face(

            {0,0,-h.z},
            {-h.x,0,0},
            {0,h.y,0},
            {0,0,-1}
        );

    } else {


        // ======================================
        // CYLINDRICAL POLES AND CIRCULAR LENSES
        // ======================================

        for (int i = 0; i < sectors; ++i) {

            const double a =

                2 * RoadGraph::pi * i / sectors;


            const double b =

                2 * RoadGraph::pi * (i+1) / sectors;


            const Vec3 n0{

                std::cos(a),
                std::sin(a),
                0
            };


            const Vec3 n1{

                std::cos(b),
                std::sin(b),
                0
            };


            const Vec3 r0 = n0 * h.x;

            const Vec3 r1 = n1 * h.x;


            const Vec3 t{

                0, 0, h.z
            };


            // Cylindrical side surface.

            const auto k = vertex(r0-t, n0);

            vertex(r1-t, n1);

            vertex(r1+t, n1);

            vertex(r0+t, n0);


            m.indices.insert(

                m.indices.end(),

                {
                    k, k+1, k+2,
                    k, k+2, k+3
                }
            );


            // Positive-axis end cap.

            const auto top = vertex(

                t,

                {0,0,1}
            );

            vertex(r0+t, {0,0,1});

            vertex(r1+t, {0,0,1});


            m.indices.insert(

                m.indices.end(),

                {
                    top,
                    top+1,
                    top+2
                }
            );


            // Negative-axis end cap.

            const auto bottom = vertex(

                t * -1,

                {0,0,-1}
            );

            vertex(r1-t, {0,0,-1});

            vertex(r0-t, {0,0,-1});


            m.indices.insert(

                m.indices.end(),

                {
                    bottom,
                    bottom+1,
                    bottom+2
                }
            );
        }
    }

    return m;
}


// ==============================================
// COMPLETE TRAFFIC SIGNAL
// ==============================================

struct SignalHead {

    int id;

    int junction;

    int stopLine;

    std::array<int,2> incomingLanes;

    Point direction;

    Point position;


    // Pole, housing and three circular lenses.

    std::array<Part,5> parts;


    // Ground-level physical pole collider.

    CityLayout::Box collider;
};


// ==============================================
// HORIZONTAL BOUNDING BOX INTERSECTION
// ==============================================

inline bool overlaps(

    const CityLayout::Box& a,

    const CityLayout::Box& b

) {

    return

        std::abs(a.x-b.x) <= a.hx+b.hx &&

        std::abs(a.z-b.z) <= a.hz+b.hz;
}


// ==============================================
// CITYWIDE TRAFFIC SIGNAL LAYOUT
// ==============================================

class Layout {

private:

    std::vector<SignalHead> heads_;

    std::vector<int> laneToHead_;


public:

    Layout(

        const RoadGraph::Graph& graph,

        const TrafficStopLines::Layout& stops

    )

        : laneToHead_(graph.lanes.size(), -1)

    {

        // One traffic signal per incoming approach.

        for (const auto& line : stops.lines()) {

            const auto d = line.direction;

            const auto side = RoadGraph::left(d);


            // Place signal outside both road corridors.

            const auto p =

                graph.nodes.at(line.junction).center

                - d * upstream

                + side * poleOffset;


            // Establish right-handed orientation.

            const Vec3 right{

                -side.x,

                0,

                -side.z
            };


            const Vec3 up{

                0, 1, 0
            };


            // The signal faces approaching traffic.

            const Vec3 front{

                -d.x,

                0,

                -d.z
            };


            auto pos = [&](

                double y,

                double f = 0.0

            ) {

                return

                    Vec3{p.x,y,p.z}

                    + front * f;
            };


            // Generate a circular signal lens.

            auto lens = [&](Surface s, double y) {

                return Part{

                    s,

                    Shape::Cylinder,

                    pos(y, 0.148),

                    right,

                    up,

                    front,

                    {
                        lensRadius,
                        lensRadius,
                        0.025
                    }
                };
            };


            // ==================================
            // CONSTRUCT COMPLETE SIGNAL MODEL
            // ==================================

            SignalHead h{

                static_cast<int>(heads_.size()),

                line.junction,

                line.id,

                line.incomingLanes,

                d,

                p,

                {{

                    // Cylindrical metal pole.

                    {
                        Surface::Pole,

                        Shape::Cylinder,

                        pos(poleHeight/2),

                        right,

                        front * -1,

                        up,

                        {
                            poleRadius,
                            poleRadius,
                            poleHeight/2
                        }
                    },


                    // Black rectangular housing.

                    {
                        Surface::Housing,

                        Shape::Box,

                        pos(headHeight),

                        right,

                        up,

                        front,

                        {
                            0.20,
                            0.51,
                            0.13
                        }
                    },


                    // Red lens at the top.

                    lens(

                        Surface::Red,

                        headHeight + 0.32
                    ),


                    // Yellow lens in the middle.

                    lens(

                        Surface::Yellow,

                        headHeight
                    ),


                    // Green lens at the bottom.

                    lens(

                        Surface::Green,

                        headHeight - 0.32
                    )

                }},


                // Physical collision footprint.

                {
                    p.x,

                    p.z,

                    poleRadius,

                    poleRadius,

                    poleHeight
                }
            };


            // ==================================
            // VALIDATE EVERY SIGNAL COMPONENT
            // ==================================

            for (const auto& part : h.parts) {

                const auto b = part.bounds();


                // Check city boundaries.

                if (

                    std::abs(b.x)+b.hx
                        >= CityLayout::limit ||

                    std::abs(b.z)+b.hz
                        >= CityLayout::limit

                ) {

                    throw std::logic_error(

                        "Traffic signal outside city bounds"
                    );
                }


                // Preserve all existing buildings,
                // lamps and roadside signs.

                for (

                    const auto& solid :

                    CityLayout::solids

                ) {

                    if (overlaps(b,solid)) {

                        throw std::logic_error(

                            "Traffic signal overlaps "
                            "existing city object"
                        );
                    }
                }


                // Prevent overlaps between signals.

                for (const auto& old : heads_) {

                    for (const auto& op : old.parts) {

                        if (overlaps(b,op.bounds())) {

                            throw std::logic_error(

                                "Traffic signal overlaps "
                                "another signal"
                            );
                        }
                    }
                }
            }


            // ==================================
            // SYNCHRONIZE INCOMING LANE IDS
            // ==================================

            for (int id : h.incomingLanes) {

                if (

                    laneToHead_.at(id) != -1 ||

                    stops.forLane(id) != &line

                ) {

                    throw std::logic_error(

                        "Invalid or duplicate "
                        "traffic signal lane binding"
                    );
                }

                laneToHead_.at(id) = h.id;
            }


            heads_.push_back(h);
        }


        // ======================================
        // VERIFY COMPLETE SIGNAL COVERAGE
        // ======================================

        for (const auto& lane : graph.lanes) {

            if (

                (laneToHead_.at(lane.id) >= 0)

                !=

                graph.nodes.at(lane.to).junction

            ) {

                throw std::logic_error(

                    "Incomplete traffic signal coverage"
                );
            }
        }
    }


    // ==========================================
    // ACCESS COMPLETE SIGNAL COLLECTION
    // ==========================================

    const std::vector<SignalHead>& heads() const {

        return heads_;
    }


    // ==========================================
    // FIND SIGNAL FOR A DIRECTED ROAD LANE
    // ==========================================

    const SignalHead* forLane(int id) const {

        if (

            id < 0 ||

            static_cast<std::size_t>(id)

                >= laneToHead_.size()

        ) {

            return nullptr;
        }


        const int h = laneToHead_[id];


        return

            h < 0

                ? nullptr

                : &heads_[h];
    }
};

} // namespace TrafficSignalGeometry


// =====================================
// COMPONENT: TrafficSignalIntegration.hpp
// =====================================



// Integrated dependency: TrafficSignalController.hpp
// Integrated dependency: TrafficSignalGeometry.hpp
#include "VehiclePhysics.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

namespace TrafficSignalIntegration {

namespace G = TrafficSignalGeometry;
namespace T = TrafficSignals;
namespace P = TrafficSignalPoleColliders;


// Verify identical visual and physical geometry.

inline bool sameBox(

    const CityLayout::Box& a,

    const CityLayout::Box& b

) {

    return

        std::abs(a.x-b.x) < 1e-7 &&

        std::abs(a.z-b.z) < 1e-7 &&

        std::abs(a.hx-b.hx) < 1e-7 &&

        std::abs(a.hz-b.hz) < 1e-7 &&

        std::abs(a.height-b.height) < 1e-7;
}


// Generate one static mesh for all stop lines.

inline G::MeshData makeStopMesh(

    const TrafficStopLines::Layout& stops

) {

    G::MeshData result;

    for (const auto& line : stops.lines()) {

        const auto p = line.renderPiece();

        const G::Part part{

            G::Surface::Housing,

            G::Shape::Box,

            {p.x, p.y, p.z},

            {1, 0, 0},

            {0, 1, 0},

            {0, 0, 1},

            {
                p.sx/2,
                p.sy/2,
                p.sz/2
            }
        };

        const auto mesh = G::makeMesh(part);

        const auto base =

            static_cast<unsigned int>(
                result.vertices.size()
            );

        result.vertices.insert(

            result.vertices.end(),

            mesh.vertices.begin(),

            mesh.vertices.end()
        );

        for (auto i : mesh.indices) {

            result.indices.push_back(base+i);
        }
    }

    return result;
}


// Complete CPU-side traffic signal system.

class System {

public:

    T::Controller controller;

    TrafficStopLines::Layout stops;

    explicit System(const RoadGraph::Graph& graph)
        : controller(graph), stops(graph) {}

    void update(double dt) {

        controller.update(dt);
    }
};

} // namespace TrafficSignalIntegration


// =====================================
// COMPONENT: TrafficSignalMaterials.hpp
// =====================================



// Integrated dependency: TrafficSignalController.hpp
// Integrated dependency: TrafficSignalGeometry.hpp

#include <array>
#include <cstddef>
#include <stdexcept>


namespace TrafficSignalMaterials {

namespace G = TrafficSignalGeometry;
namespace T = TrafficSignals;

using G::Surface;
using G::Vec3;


// ==============================================
// EMISSION CONFIGURATION
// ==============================================

inline constexpr double dayRadiance = 4.0;

inline constexpr double nightRadiance = 1.6;

inline constexpr std::size_t batchCount = 14;


// ==============================================
// PHYSICALLY BASED MATERIAL
// ==============================================

struct Material {

    Vec3 tint;

    Vec3 emission;

    float metallic;

    float roughness;
};


// ==============================================
// RESOLVE INDIVIDUAL MATERIAL
// ==============================================

inline Material materialFor(

    Surface surface,

    T::Aspect aspect,

    bool night,

    bool shadow = false

) {

    using A = T::Aspect;


    // Metallic signal pole.

    if (surface == Surface::Pole) {

        return {

            {0.23, 0.25, 0.28},

            {0, 0, 0},

            0.65f,

            0.48f
        };
    }


    // Matte black signal housing.

    if (surface == Surface::Housing) {

        return {

            {0.025, 0.028, 0.032},

            {0, 0, 0},

            0.0f,

            0.72f
        };
    }


    // Unknown or uncontrolled signals
    // default to red.

    if (

        aspect != A::Green &&

        aspect != A::Yellow

    ) {

        aspect = A::Red;
    }


    Vec3 hue{};

    bool active = false;


    // ==========================================
    // INDEPENDENT SIGNAL LENS COLORS
    // ==========================================

    switch (surface) {

        case Surface::Red:

            hue = {

                1.0,

                0.012,

                0.006
            };

            active = aspect == A::Red;

            break;


        case Surface::Yellow:

            hue = {

                1.0,

                0.62,

                0.015
            };

            active = aspect == A::Yellow;

            break;


        case Surface::Green:

            hue = {

                0.015,

                1.0,

                0.06
            };

            active = aspect == A::Green;

            break;


        default:

            throw std::logic_error(

                "Unknown signal surface"
            );
    }


    // ==========================================
    // DAYTIME AND NIGHTTIME INTENSITY
    // ==========================================

    const double power =

        night ? nightRadiance : dayRadiance;


    // Inactive lenses retain a dark colored
    // surface without any emission.
    //
    // Emission is disabled in the shadow pass.

    return {

        hue * 0.065,

        hue * (

            (active && !shadow)

                ? power

                : 0.0
        ),

        0.0f,

        0.36f
    };
}


// ==============================================
// STATIC MESH BATCH IDENTIFICATION
// ==============================================

// Batch 0: All poles.
// Batch 1: All housings.
// Batches 2-13: Four directions,
//               three lens colors per direction.

inline std::size_t batchIndex(

    Surface surface,

    T::Approach approach

) {

    if (surface == Surface::Pole)

        return 0;


    if (surface == Surface::Housing)

        return 1;


    const int direction =

        static_cast<int>(approach);


    const int color =

        static_cast<int>(surface) -

        static_cast<int>(Surface::Red);


    if (

        direction < 0 ||

        direction >= 4 ||

        color < 0 ||

        color >= 3

    ) {

        throw std::logic_error(

            "Invalid traffic signal batch"
        );
    }


    return

        2 +

        3 * static_cast<std::size_t>(direction) +

        color;
}


// ==============================================
// RESOLVE COMPLETE BATCH MATERIAL
// ==============================================

inline Material batchMaterial(

    std::size_t index,

    const T::Controller& controller,

    bool night,

    bool shadow = false

) {

    if (index >= batchCount) {

        throw std::out_of_range(

            "Signal batch"
        );
    }


    // Poles and housings are independent
    // of the traffic signal state.

    if (index < 2) {

        return materialFor(

            static_cast<Surface>(index),

            T::Aspect::Red,

            night,

            shadow
        );
    }


    // Recover approach and lens color
    // from the static batch index.

    const auto approach =

        static_cast<T::Approach>(

            (index - 2) / 3
        );


    const auto surface =

        static_cast<Surface>(

            static_cast<int>(Surface::Red) +

            (index - 2) % 3
        );


    // All intersections currently share
    // the same synchronized signal cycle.

    const auto state = controller.state();


    return materialFor(

        surface,

        T::axisSlot(approach) == T::axisSlot(state.approach)

            ? state.aspect

            : T::Aspect::Red,

        night,

        shadow
    );
}


// ==============================================
// GENERATE OPTIMIZED STATIC MESH BATCHES
// ==============================================

inline std::array<G::MeshData, batchCount>

makeBatches(const G::Layout& layout) {

    std::array<G::MeshData, batchCount>

        batches{};


    for (const auto& head : layout.heads()) {

        const auto approach =

            T::approachFor(head.direction);


        for (const auto& part : head.parts) {

            const auto mesh = G::makeMesh(part);


            auto& destination =

                batches.at(

                    batchIndex(

                        part.surface,

                        approach
                    )
                );


            // Offset indices to preserve
            // correct vertex references.

            const auto base =

                static_cast<unsigned int>(

                    destination.vertices.size()
                );


            destination.vertices.insert(

                destination.vertices.end(),

                mesh.vertices.begin(),

                mesh.vertices.end()
            );


            for (auto index : mesh.indices) {

                destination.indices.push_back(

                    base + index
                );
            }
        }
    }


    return batches;
}

} // namespace TrafficSignalMaterials


// =====================================
// COMPONENT: TrafficSignalScene.hpp
// =====================================



// Integrated dependency: TrafficSignalIntegration.hpp
#include "Rendering.hpp"
#include "Rendering.hpp"
#include "Environment.hpp"

#include <iostream>
#include <memory>
#include <vector>

class TrafficSignalScene {

private:

    TrafficSignalIntegration::System system_;


    inline static constexpr unsigned char whitePixel[4] = {
        255, 255, 255, 255
    };

    Texture white_{1, 1, whitePixel, false};

    std::unique_ptr<Mesh> stops_;

    std::size_t stopTriangles_ = 0;


    // Convert signal aspects to diagnostic labels.

    static const char* name(TrafficSignals::Aspect a) {

        switch (a) {

            case TrafficSignals::Aspect::Green:
                return "MOVE";

            case TrafficSignals::Aspect::Yellow:
                return "CLEARANCE";

            default:
                return "ALL_STOP";
        }
    }


    static const char* direction(TrafficSignals::Approach a) {
        return TrafficSignals::axisSlot(a) == 0
            ? "HORIZONTAL_X" : "VERTICAL_Z";
    }

    // Report only coordination-stage changes.

    void report() const {

        const auto state = system_.controller.state();

        std::cout

            << "NPC_INTERSECTION_STATE cycle_s="

            << system_.controller.elapsed()

            << " | approach="

            << direction(state.approach)

            << " | aspect="

            << name(state.aspect)

            << '\n';
    }


    // Render all white stop-line markings.

    void drawStops(
        const Shader& s,
        bool contact
    ) const {

        white_.bind(0);
        white_.bind(1);
        white_.bind(2);

        s.setInt("uTexture", 0);

        s.setInt("uMetallicRoughnessMap", 1);

        s.setInt("uNormalMap", 2);

        s.setInt("uEmissiveMap", 0);

        s.setMat4(
            "uModel",
            glm::mat4(1.0f)
        );

        s.setVec3(
            "uTint",
            glm::vec3(0.85f, 0.86f, 0.83f)
        );

        s.setVec3(
            "uEmissiveRadiance",
            glm::vec3(0.0f)
        );

        s.setFloat("uMetallic", 0.0f);

        s.setFloat("uRoughness", 0.86f);

        s.setFloat("uNormalScale", 1.0f);

        s.setFloat("uSpecularFactor", 1.0f);

        s.setVec3(
            "uSpecularColor",
            glm::vec3(1.0f)
        );

        s.setVec3(
            "uLightingVisibility",
            glm::vec3(1.0f)
        );

        s.setBool("uHasNormalMap", false);

        s.setBool(
            "uHasMetallicRoughnessMap",
            false
        );

        s.setFloat("uAlpha", 1.0f);

        s.setInt("uAlphaMode", 0);

        s.setFloat("uAlphaCutoff", 0.5f);

        s.setBool("uUnlit", false);

        s.setBool("uInteriorReceiver", false);

        s.setBool("uContactEnabled", contact);

        stops_->draw();

        s.setBool("uContactEnabled", false);
    }


public:

    // Initialize citywide traffic signals.

    explicit TrafficSignalScene(
        const RoadGraph::Graph& graph
    )

        : system_(graph)



    {

        auto mesh = TrafficSignalIntegration::makeStopMesh(
            system_.stops
        );

        std::vector<Vertex> vertices;

        vertices.reserve(mesh.vertices.size());


        for (const auto& src : mesh.vertices) {

            Vertex v{};

            v.position = glm::vec3(
                src.position.x,
                src.position.y,
                src.position.z
            );

            v.normal = glm::vec3(
                src.normal.x,
                src.normal.y,
                src.normal.z
            );

            v.texCoords = glm::vec2(0.5f);

            v.normalTexCoords = glm::vec2(0.5f);

            v.metallicRoughnessTexCoords =
                glm::vec2(0.5f);

            v.emissiveTexCoords =
                glm::vec2(0.5f);

            vertices.push_back(v);
        }


        stops_ = std::make_unique<Mesh>(
            vertices,
            mesh.indices
        );

        stopTriangles_ = mesh.indices.size()/3;


        // Startup diagnostics.

        std::cout

            << "HIDDEN INTERSECTION CONTROL: ENABLED"
            << " | heads=0 | signal_batches=0 | signal_triangles=0"
            << " | stop_lines=" << system_.stops.lines().size()
            << " | stop_triangles="
            << stopTriangles_

            << " | pole_colliders="
            << TrafficSignalPoleColliders::poles.size()

            << " | cycle_s="
            << TrafficSignals::cycleSeconds

            << '\n';

        report();
    }


    // Advance the signal cycle once per simulation frame.

    void update(double dt) {

        const auto old = system_.controller.state();

        system_.update(dt);

        const auto now = system_.controller.state();

        if (

            old.aspect != now.aspect ||

            old.approach != now.approach

        ) {

            report();
        }
    }


    // Render signal geometry and stop-line markings.

    void draw(

        const Shader& s,

        bool night,

        bool shadow,

        bool contact

    ) const {

        s.use();

        // Road markings do not cast shadows.

        if (!shadow)
            drawStops(s, contact);


        (void)night;
    }


    // Read-only access for future traffic AI.

    const TrafficSignalIntegration::System&
    system() const {

        return system_;
    }
};
