#pragma once

// =====================================
// NEONDRIVE MODULE: RoadGraph.hpp
// =====================================


// =====================================
// COMPONENT: RoadGraph.hpp
// =====================================

#include "City.hpp"
#include <array>
#include <vector>
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <limits>
#include <utility>

namespace RoadGraph {

constexpr double pi = 3.14159265358979323846;
constexpr double junctionHalf = 10.0;
constexpr double terminal = CityLayout::limit - 5.0;

struct Point { double x = 0; double z = 0; };
inline Point operator+(Point a, Point b) { return {a.x + b.x, a.z + b.z}; }
inline Point operator-(Point a, Point b) { return {a.x - b.x, a.z - b.z}; }
inline Point operator*(Point a, double s) { return {a.x * s, a.z * s}; }
inline double dot(Point a, Point b) { return a.x * b.x + a.z * b.z; }
inline double norm(Point a) { return std::hypot(a.x, a.z); }
inline Point left(Point d) { return {d.z, -d.x}; }

struct Node { int id; Point center; bool junction; };
struct Lane {
    int id, from, to, rank, neighbor;
    Point start, end, direction;
    double length;
};

enum class Turn { Straight, Left, Right, UTurn };
inline const char* name(Turn t) {
    if (t == Turn::UTurn) return "U_TURN";
    return t == Turn::Left ? "LEFT" : t == Turn::Right ? "RIGHT" : "STRAIGHT";
}

struct Connector {
    int id, fromLane, toLane, junction;
    Turn turn;
    double length, radius;
    std::vector<Point> points;
};

struct Match {
    int lane = -1;
    int connector = -1;
    double distance = std::numeric_limits<double>::infinity();
    double progress = 0;
};

class Graph {
public:
    std::vector<Node> nodes;
    std::vector<Lane> lanes;
    std::vector<Connector> connectors;
    std::vector<std::vector<int>> outgoing;

    const bool loopTerminals;

    explicit Graph(bool loop = false) : loopTerminals(loop) {
        for (double x : CityLayout::xRoads)
            for (double z : CityLayout::zRoads)
                nodes.push_back({int(nodes.size()), {x, z}, true});

        for (double x : CityLayout::xRoads) {
            nodes.push_back({int(nodes.size()), {x, -terminal}, false});
            nodes.push_back({int(nodes.size()), {x,  terminal}, false});
        }

        for (double z : CityLayout::zRoads) {
            nodes.push_back({int(nodes.size()), {-terminal, z}, false});
            nodes.push_back({int(nodes.size()), { terminal, z}, false});
        }

        const int nx = int(CityLayout::xRoads.size());
        const int nz = int(CityLayout::zRoads.size());

        for (int axis = 0; axis < 2; ++axis) {
            const int roadCount = axis == 0 ? nx : nz;
            const int segmentCount = axis == 0 ? nz + 1 : nx + 1;

            for (int r = 0; r < roadCount; ++r) {
                for (int segment = 0; segment < segmentCount; ++segment) {
                    for (int sign : {-1, 1}) {
                        int a = nodeId(axis, r, segment);
                        int b = nodeId(axis, r, segment + 1);
                        if (sign < 0) std::swap(a, b);

                        Point d = axis == 0 ? Point{0, double(sign)} : Point{double(sign), 0};

                        for (int rank = 0; rank < 2; ++rank) {
                            Point offset = left(d) * (CityLayout::laneWidth * (rank + 0.5));
                            Point start = nodes[a].center + offset + d * (nodes[a].junction ? junctionHalf : (loopTerminals ? 7.0 : 0.0));
                            Point end   = nodes[b].center + offset - d * (nodes[b].junction ? junctionHalf : (loopTerminals ? 7.0 : 0.0));
                            int id = int(lanes.size());

                            lanes.push_back({
                                id, a, b, rank,
                                id + (rank == 0 ? 1 : -1),
                                start, end, d, norm(end - start)
                            });
                        }
                    }
                }
            }
        }

        outgoing.resize(lanes.size());

        for (const auto& a : lanes) {
            if (!nodes[a.to].junction) {
                if (loopTerminals) {
                    for (const auto& b : lanes)
                        if (b.from == a.to &&
                            b.to == a.from &&
                            b.rank != a.rank)
                            add(a,b,Turn::UTurn);
                }
                continue;
            }

            for (const auto& b : lanes) {
                if (b.from != a.to || a.from == b.to || a.rank != b.rank) continue;

                double alignment = dot(a.direction, b.direction);

                if (alignment > 0.5) {
                    add(a, b, Turn::Straight);
                } else if (dot(left(a.direction), b.direction) > 0.5 && a.rank == 1) {
                    add(a, b, Turn::Left);
                } else if (dot(left(a.direction), b.direction) < -0.5 && a.rank == 0) {
                    add(a, b, Turn::Right);
                }
            }
        }
    }

    Match locate(Point p, double yawDegrees) const {
        Match best;

        if (!std::isfinite(p.x) || !std::isfinite(p.z) || !std::isfinite(yawDegrees))
            return best;

        double yaw = yawDegrees * pi / 180.0;
        Point heading{ std::sin(yaw), std::cos(yaw) };
        double score = std::numeric_limits<double>::infinity();

        auto consider = [&](Point a, Point b, int lane, int connector, double base, double total) {
            Point d = b - a;
            double length = norm(d);
            if (length <= 0) return;

            double alignment = dot(heading, d * (1.0 / length));
            if (alignment < 0.5) return;

            double t = std::clamp(dot(p - a, d) / (length * length), 0.0, 1.0);
            double distance = norm(p - (a + d * t));
            double candidate = distance + 0.5 * (1.0 - alignment);

            if (distance <= CityLayout::laneWidth / 2 && candidate < score) {
                score = candidate;
                best = {lane, connector, distance, (base + t * length) / total};
            }
        };

        for (const auto& l : lanes)
            consider(l.start, l.end, l.id, -1, 0, l.length);

        for (const auto& c : connectors) {
            double total = 0;
            for (std::size_t i = 1; i < c.points.size(); ++i)
                total += norm(c.points[i] - c.points[i - 1]);

            double base = 0;
            for (std::size_t i = 1; i < c.points.size(); ++i) {
                consider(c.points[i - 1], c.points[i], -1, c.id, base, total);
                base += norm(c.points[i] - c.points[i - 1]);
            }
        }

        return best;
    }

private:
    static constexpr int intersectionCount() {
        return int(CityLayout::xRoads.size() * CityLayout::zRoads.size());
    }

    static int nodeId(int axis, int r, int k) {
        const int nx = int(CityLayout::xRoads.size());
        const int nz = int(CityLayout::zRoads.size());
        const int firstTerminals = intersectionCount();
        const int verticalTerminals = 2 * nx;
        const int last = axis == 0 ? nz + 1 : nx + 1;

        if (k == 0 || k == last) {
            if (axis == 0) return firstTerminals + r * 2 + (k == last ? 1 : 0);
            return firstTerminals + verticalTerminals + r * 2 + (k == last ? 1 : 0);
        }

        return axis == 0 ? r * nz + (k - 1) : (k - 1) * nz + r;
    }

    void add(const Lane& a, const Lane& b, Turn turn) {
        Connector c{ int(connectors.size()), a.id, b.id, a.to, turn, 0, 0, {} };

        if (turn == Turn::Straight) {
            c.points = { a.end, b.start };
            c.length = norm(b.start - a.end);
        } else if (turn == Turn::UTurn) {
            c.radius = CityLayout::laneWidth;
            c.length = c.radius * pi;

            for (int k=0;k<=128;++k) {
                const double angle=pi*k/128.0;

                c.points.push_back(
                    a.end
                    +a.direction*(c.radius*std::sin(angle))
                    -left(a.direction)*(c.radius*(1-std::cos(angle)))
                );
            }

            if (norm(c.points.back()-b.start)>1e-8)
                throw std::logic_error(
                    "Terminal return endpoint mismatch"
                );

            c.points.back()=b.start;

        } else {
            double s = turn == Turn::Left ? 1 : -1;
            c.radius = junctionHalf - s * CityLayout::laneWidth * (a.rank + 0.5);
            c.length = c.radius * pi / 2.0;

            for (int k = 0; k <= 64; ++k) {
                double angle = (pi / 2.0) * k / 64.0;
                c.points.push_back(
                    a.end +
                    a.direction * (c.radius * std::sin(angle)) +
                    left(a.direction) * (s * c.radius * (1 - std::cos(angle)))
                );
            }

            if (norm(c.points.back() - b.start) > 1e-8)
                throw std::logic_error("Connector endpoint mismatch");

            c.points.back() = b.start;
        }

        outgoing[a.id].push_back(c.id);
        connectors.push_back(std::move(c));
    }
};

}
