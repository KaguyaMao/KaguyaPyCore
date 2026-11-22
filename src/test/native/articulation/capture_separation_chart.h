#pragma once

#include "implicit_planar.h"

#include <limits>
#include <optional>
#include <utility>

namespace capture_separation {

using Vector = std::vector<double>;
using Arm = std::array<double, 2>;

template<class Scalar> struct Geometry {
    std::vector<Scalar> pose;
    std::vector<Scalar> jacobian;
    std::vector<Scalar> convective;
};

// This chart covers planar free bodies with an acyclic finite-capture graph.
// A prescribed horizontal face fixes height and tilt; a prescribed corner
// fixes only its normal position. The chart does not select the active set.
class Chart {
    static constexpr auto invalid = (std::numeric_limits<std::size_t>::max)();

    struct Root {
        std::size_t body;
        std::size_t firstAxis;
        std::size_t coordinate;
    };

    struct Edge {
        std::size_t parent;
        std::size_t child;
        Arm parentArm;
        Arm childArm;
        std::size_t coordinate;
    };

    struct Corner {
        std::size_t index;
        Arm arm;
    };

    std::size_t support;
    double height;
    std::optional<Corner> contactCorner;
    std::size_t count = 0;
    std::vector<Root> roots;
    std::vector<Edge> edges;
    std::vector<std::size_t> angles;
    std::vector<std::size_t> separations;

    template<class Scalar>
    static std::array<Scalar, 2> armAt(const Scalar& angle, const Arm& arm) {
        using std::cos;
        using std::sin;
        const auto cosine = cos(angle);
        const auto sine = sin(angle);
        return {cosine * arm[0] - sine * arm[1], sine * arm[0] + cosine * arm[1]};
    }

public:
    Chart(const implicit_planar::World& source, std::optional<std::size_t> retainedCorner = std::nullopt)
        : support(source.supportBody), height(source.floor + source.halfExtent),
          angles(source.bodies.size(), invalid) {
        if (!source.support || support >= angles.size() || !std::isfinite(height)) {
            throw std::invalid_argument("A defined horizontal support face is required");
        }
        if (retainedCorner) {
            if (*retainedCorner >= 2 || !(source.halfExtent > 0)) {
                throw std::invalid_argument("A retained lower corner must be 0 or 1");
            }
            contactCorner = Corner{*retainedCorner, source.corner(static_cast<int>(*retainedCorner))};
            height = source.floor;
        }
        struct Neighbor {
            std::size_t edge;
            std::size_t body;
            Arm from;
            Arm to;
        };
        std::vector<std::vector<Neighbor>> graph(angles.size());
        for (std::size_t index = 0; index < source.captures.size(); ++index) {
            const auto& capture = source.captures[index];
            if (static_cast<std::size_t>(capture.a) >= graph.size() ||
                static_cast<std::size_t>(capture.b) >= graph.size()) {
                throw std::invalid_argument("Capture endpoint has no physical body");
            }
            graph[capture.a].push_back({index, static_cast<std::size_t>(capture.b), capture.pa, capture.pb});
            graph[capture.b].push_back({index, static_cast<std::size_t>(capture.a), capture.pb, capture.pa});
        }

        std::vector<bool> visited(angles.size(), false);
        const auto grow = [&](std::size_t root) {
            const std::size_t firstAxis = root == support ? 1 : 0;
            roots.push_back({root, firstAxis, count});
            count += 2 - firstAxis;
            visited[root] = true;
            std::vector<std::pair<std::size_t, std::size_t>> pending{{root, invalid}};
            for (std::size_t index = 0; index < pending.size(); ++index) {
                const auto [parent, incoming] = pending[index];
                if (parent != support || contactCorner) {
                    angles[parent] = count++;
                }
                for (const auto& next : graph[parent]) {
                    if (next.edge == incoming) {
                        continue;
                    }
                    if (visited[next.body]) {
                        throw std::invalid_argument("Capture separation chart requires an acyclic graph");
                    }
                    visited[next.body] = true;
                    edges.push_back({parent, next.body, next.from, next.to, count});
                    separations.push_back(count++);
                    separations.push_back(count++);
                    pending.emplace_back(next.body, next.edge);
                }
            }
        };
        grow(support);
        for (std::size_t body = 0; body < angles.size(); ++body) {
            if (!visited[body]) {
                grow(body);
            }
        }
    }

    std::size_t dimension() const {
        return count;
    }

    bool hasFixedFace() const {
        return !contactCorner;
    }

    std::optional<std::size_t> retainedCornerIndex() const {
        return contactCorner ? std::optional{contactCorner->index} : std::nullopt;
    }

    std::optional<std::size_t> supportTiltIndex() const {
        return contactCorner ? std::optional{angles[support]} : std::nullopt;
    }

    // In free world coordinates, the omitted height row has only one
    // nonzero derivative, with respect to the supported body's world tilt.
    std::optional<std::pair<std::size_t, double>> dependentHeight(const Geometry<double>& geometry) const {
        if (!contactCorner) {
            return std::nullopt;
        }
        return std::pair{3 * support, armAt(geometry.pose[3 * support + 2], contactCorner->arm)[1]};
    }

    const std::vector<std::size_t>& separationIndices() const {
        return separations;
    }

    template<class Visit>
    void visitSupportCaptures(Visit visit) const {
        // The supported body is always the root of its capture component.
        for (const auto& edge : edges) {
            if (edge.parent == support) {
                visit(edge.coordinate, edge.parentArm);
            }
        }
    }

    // H inverts J on the independent world rows; omitted columns are zero.
    template<class Scalar>
    std::vector<Scalar> inverseVelocityJacobian(const Geometry<Scalar>& geometry) const {
        const std::size_t rows = geometry.pose.size();
        std::vector<Scalar> inverse(count * rows);
        for (std::size_t body = 0; body < angles.size(); ++body) {
            if (angles[body] != invalid) {
                inverse[angles[body] * rows + 3 * body + 2] = 1;
            }
        }
        for (const auto& root : roots) {
            for (std::size_t axis = root.firstAxis; axis < 2; ++axis) {
                const auto coordinate = root.coordinate + axis - root.firstAxis;
                inverse[coordinate * rows + 3 * root.body + axis] = 1;
            }
        }
        for (const auto& edge : edges) {
            const auto parentArm = armAt(geometry.pose[3 * edge.parent + 2], edge.parentArm);
            const auto childArm = armAt(geometry.pose[3 * edge.child + 2], edge.childArm);
            const std::array<Scalar, 2> parentDerivative{-parentArm[1], parentArm[0]};
            const std::array<Scalar, 2> childDerivative{-childArm[1], childArm[0]};
            for (std::size_t axis = 0; axis < 2; ++axis) {
                auto* row = inverse.data() + (edge.coordinate + axis) * rows;
                row[3 * edge.child + axis] = 1;
                row[3 * edge.parent + axis] = edge.parent == support && axis == 0 ? 0 : -1;
                if (edge.parent != support) {
                    row[3 * edge.parent + 2] = -parentDerivative[axis];
                } else if (contactCorner) {
                    row[3 * support + 2] = -parentDerivative[axis];
                    if (axis == 0) {
                        row[3 * support + 2] -= armAt(geometry.pose[3 * support + 2], contactCorner->arm)[1];
                    }
                }
                row[3 * edge.child + 2] = childDerivative[axis];
            }
        }
        return inverse;
    }

    template<class Scalar>
    Geometry<Scalar> lift(const std::vector<Scalar>& state) const {
        if (state.size() != 2 * count + 1) {
            throw std::invalid_argument("Capture chart state has incorrect dimensions");
        }
        const std::size_t rows = 3 * angles.size();
        Geometry<Scalar> result{std::vector<Scalar>(rows), std::vector<Scalar>(rows * count),
                                std::vector<Scalar>(rows)};
        result.pose[3 * support] = height;
        for (std::size_t body = 0; body < angles.size(); ++body) {
            if (angles[body] != invalid) {
                result.pose[3 * body + 2] = state[angles[body]];
                result.jacobian[(3 * body + 2) * count + angles[body]] = 1;
            }
        }
        if (contactCorner) {
            const auto angle = angles[support];
            const auto arm = armAt(state[angle], contactCorner->arm);
            const auto omega = state[count + angle];
            result.pose[3 * support] = height - arm[0];
            result.jacobian[3 * support * count + angle] = arm[1];
            result.convective[3 * support] = arm[0] * (omega * omega);
        }
        for (const auto& root : roots) {
            for (std::size_t axis = root.firstAxis; axis < 2; ++axis) {
                const std::size_t row = 3 * root.body + axis;
                const std::size_t column = root.coordinate + axis - root.firstAxis;
                result.pose[row] = state[column];
                result.jacobian[row * count + column] = 1;
            }
        }

        for (const auto& edge : edges) {
            const auto parentArm = armAt(result.pose[3 * edge.parent + 2], edge.parentArm);
            const auto childArm = armAt(result.pose[3 * edge.child + 2], edge.childArm);
            const std::array<Scalar, 2> parentDerivative{-parentArm[1], parentArm[0]};
            const std::array<Scalar, 2> childDerivative{-childArm[1], childArm[0]};
            for (std::size_t axis = 0; axis < 2; ++axis) {
                const std::size_t parent = 3 * edge.parent + axis;
                const std::size_t child = 3 * edge.child + axis;
                result.pose[child] = result.pose[parent] + parentArm[axis] - childArm[axis] +
                                     state[edge.coordinate + axis];
                std::copy_n(result.jacobian.begin() + parent * count, count,
                            result.jacobian.begin() + child * count);
                result.convective[child] = result.convective[parent];
                const auto parentAngle = angles[edge.parent];
                const auto childAngle = angles[edge.child];
                if (parentAngle != invalid) {
                    const auto omega = state[count + parentAngle];
                    result.jacobian[child * count + parentAngle] += parentDerivative[axis];
                    result.convective[child] -= parentArm[axis] * (omega * omega);
                }
                if (childAngle != invalid) {
                    const auto omega = state[count + childAngle];
                    result.jacobian[child * count + childAngle] -= childDerivative[axis];
                    result.convective[child] += childArm[axis] * (omega * omega);
                }
                result.jacobian[child * count + edge.coordinate + axis] += 1;
            }
        }
        return result;
    }

    Vector coordinates(const std::vector<implicit_planar::Body>& bodies) const {
        if (bodies.size() != angles.size()) {
            throw std::invalid_argument("Capture handoff has incorrect body count");
        }
        Vector state(2 * count + 1, 0);
        state.back() = 1;
        for (std::size_t body = 0; body < bodies.size(); ++body) {
            if (angles[body] != invalid) {
                state[angles[body]] = bodies[body].q[2];
                state[count + angles[body]] = bodies[body].v[2];
            }
        }
        for (const auto& root : roots) {
            for (std::size_t axis = root.firstAxis; axis < 2; ++axis) {
                const auto coordinate = root.coordinate + axis - root.firstAxis;
                state[coordinate] = bodies[root.body].q[axis];
                state[count + coordinate] = bodies[root.body].v[axis];
            }
        }
        for (const auto& edge : edges) {
            const auto& parent = bodies[edge.parent];
            const auto& child = bodies[edge.child];
            const auto parentPoint = implicit_planar::point(parent, edge.parentArm);
            const auto childPoint = implicit_planar::point(child, edge.childArm);
            const auto parentSpeed = implicit_planar::speed(parent, parentPoint);
            const auto childSpeed = implicit_planar::speed(child, childPoint);
            // Use the same displacement association as lift; avoid subtracting
            // the difference of two large independently rounded world points.
            state[edge.coordinate] = child.q[0] - (parent.q[0] + parentPoint.ry - childPoint.ry);
            state[edge.coordinate + 1] = child.q[1] - (parent.q[1] + parentPoint.rz - childPoint.rz);
            for (std::size_t axis = 0; axis < 2; ++axis) {
                state[count + edge.coordinate + axis] = childSpeed[axis] - parentSpeed[axis];
            }
        }
        const auto mapped = lift(state);
        for (std::size_t row = 0; row < mapped.pose.size(); ++row) {
            double speed = 0;
            for (std::size_t column = 0; column < count; ++column) {
                speed += mapped.jacobian[row * count + column] * state[count + column];
            }
            if (!(std::abs(mapped.pose[row] - bodies[row / 3].q[row % 3]) <= 1e-10) ||
                !(std::abs(speed - bodies[row / 3].v[row % 3]) <= 1e-10)) {
                throw std::invalid_argument("Capture coordinates would change the physical handoff");
            }
        }
        return state;
    }

    // World centres and velocities at one event. The retained normal is
    // eliminated by its contact equation; all capture separations remain.
    template<class Scalar>
    std::vector<Scalar> eventCoordinates(const std::vector<Scalar>& worldState) const {
        const auto rows = 3 * angles.size();
        if (worldState.size() != 2 * rows) {
            throw std::invalid_argument("Invalid event state dimension");
        }
        std::vector<Scalar> state(2 * count);
        for (std::size_t b = 0; b < angles.size(); ++b) {
            if (angles[b] != invalid) {
                state[angles[b]] = worldState[3 * b + 2];
                state[count + angles[b]] = worldState[rows + 3 * b + 2];
            }
        }
        for (const auto& root : roots) {
            for (std::size_t axis = root.firstAxis; axis < 2; ++axis) {
                const auto column = root.coordinate + axis - root.firstAxis;
                state[column] = worldState[3 * root.body + axis];
                state[count + column] = worldState[rows + 3 * root.body + axis];
            }
        }
        for (const auto& edge : edges) {
            const auto a = 3 * edge.parent;
            const auto b = 3 * edge.child;
            const auto ra = armAt(worldState[a + 2], edge.parentArm);
            const auto rb = armAt(worldState[b + 2], edge.childArm);
            for (std::size_t axis = 0; axis < 2; ++axis) {
                state[edge.coordinate + axis] = worldState[b + axis] - (worldState[a + axis] + ra[axis] - rb[axis]);
                const auto va = worldState[rows + a + axis] + worldState[rows + a + 2] * (axis ? ra[0] : -ra[1]);
                const auto vb = worldState[rows + b + axis] + worldState[rows + b + 2] * (axis ? rb[0] : -rb[1]);
                state[count + edge.coordinate + axis] = vb - va;
            }
        }
        return state;
    }
};

} // namespace capture_separation
