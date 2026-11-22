// Exact planar forest coordinates: one overall angle, relative free-root poses,
// and authored prismatic coordinates. COM translation is a separate symmetry.
// Scalar templates support independent complex-step metric differentiation;
// dot products are bilinear physical expressions, never complex magnitudes.
#pragma once

#include "implicit_planar.h"
#include "planar_prismatic.h"

#include <complex>

namespace reduced_planar {

template<class Scalar>
using Pair = std::array<Scalar, 2>;

template<class Scalar>
inline Pair<Scalar> rotate(const Pair<Scalar>& value, const Scalar& angle) {
    using std::cos;
    using std::sin;
    const auto cosine = cos(angle);
    const auto sine = sin(angle);
    return {cosine * value[0] - sine * value[1], sine * value[0] + cosine * value[1]};
}

template<class Scalar>
inline Scalar dot(const Pair<Scalar>& a, const Pair<Scalar>& b) {
    return a[0] * b[0] + a[1] * b[1];
}

template<class Scalar>
inline Pair<Scalar> perpendicular(const Pair<Scalar>& value) {
    return {-value[1], value[0]};
}

struct BodyCoordinate {
    int parent = -1;
    int root = 0;
    size_t coordinate = 0; // slider or three root-pose coordinates
    Pair<double> axis{};
    Pair<double> offset{};
};

template<class Scalar>
struct Geometry {
    std::vector<Pair<Scalar>> relative;
    std::vector<Scalar> angles;
    std::vector<std::vector<Pair<Scalar>>> linearJacobian;
    std::vector<std::vector<Scalar>> angularJacobian;
};

class Coordinates {
    std::vector<implicit_planar::Body> material;
    std::vector<BodyCoordinate> layout;
    size_t count = 1;
    double totalMass = 0;

public:
    explicit Coordinates(std::vector<implicit_planar::Body> bodies,
                          const std::vector<director_planar::Prismatic>& joints)
        : material(std::move(bodies)), layout(material.size()) {
        if (material.empty()) {
            throw std::invalid_argument("Reduced coordinates require physical bodies");
        }
        for (const auto& body : material) {
            if (!(body.mass > 0) || !std::isfinite(body.mass) ||
                !(body.inertia > 0) || !std::isfinite(body.inertia)) {
                throw std::invalid_argument("Reduced coordinates require finite positive mass/inertia");
            }
            totalMass += body.mass;
        }
        std::vector<int> jointByChild(material.size(), -1);
        for (size_t index = 0; index < joints.size(); ++index) {
            const auto& joint = joints[index];
            if (joint.parent < 0 || joint.child <= joint.parent || size_t(joint.child) >= material.size() ||
                jointByChild[joint.child] >= 0 ||
                !std::isfinite(joint.axis[0]) || !std::isfinite(joint.axis[1]) ||
                std::abs(std::hypot(joint.axis[0], joint.axis[1]) - 1) > 1e-12 ||
                !std::isfinite(joint.offset[0]) || !std::isfinite(joint.offset[1]) ||
                !(joint.stiffness >= 0) || !std::isfinite(joint.stiffness) ||
                !(joint.damping >= 0) || !std::isfinite(joint.damping)) {
                throw std::invalid_argument("Invalid ordered prismatic forest definition");
            }
            jointByChild[joint.child] = index;
        }
        layout[0].root = 0;
        for (size_t body = 1; body < material.size(); ++body) {
            auto& coordinate = layout[body];
            coordinate.coordinate = count;
            if (jointByChild[body] < 0) {
                coordinate.root = body;
                count += 3;
            } else {
                const auto& joint = joints[jointByChild[body]];
                coordinate.parent = joint.parent;
                coordinate.root = layout[joint.parent].root;
                coordinate.axis = joint.axis;
                coordinate.offset = joint.offset;
                ++count;
            }
        }
    }

    size_t dimension() const {
        return count;
    }

    double mass() const {
        return totalMass;
    }

    size_t sliderCoordinate(int child) const {
        if (child < 1 || size_t(child) >= layout.size() || layout[child].parent < 0) {
            throw std::invalid_argument("Body is not a configured slider");
        }
        return layout[child].coordinate;
    }

    std::vector<double> initialPositions() const {
        std::vector<double> result(count, 0);
        result[0] = material[0].q[2];
        for (size_t body = 1; body < material.size(); ++body) {
            const auto& entry = layout[body];
            if (entry.parent < 0) {
                const auto delta = rotate(Pair<double>{material[body].q[0] - material[0].q[0],
                                                       material[body].q[1] - material[0].q[1]}, -result[0]);
                result[entry.coordinate] = delta[0];
                result[entry.coordinate + 1] = delta[1];
                result[entry.coordinate + 2] = material[body].q[2] - result[0];
            } else {
                const auto& parent = material[entry.parent];
                const auto delta = rotate(Pair<double>{material[body].q[0] - parent.q[0],
                                                       material[body].q[1] - parent.q[1]}, -parent.q[2]);
                result[entry.coordinate] =
                    (delta[0] - entry.offset[0]) * entry.axis[0] +
                    (delta[1] - entry.offset[1]) * entry.axis[1];
            }
        }
        return result;
    }

    std::vector<double> initialVelocities() const {
        std::vector<double> result(count, 0);
        result[0] = material[0].v[2];
        for (size_t body = 1; body < material.size(); ++body) {
            const auto& entry = layout[body];
            const int parentIndex = entry.parent < 0 ? 0 : entry.parent;
            const auto& parent = material[parentIndex];
            const auto delta = rotate(Pair<double>{material[body].q[0] - parent.q[0],
                                                   material[body].q[1] - parent.q[1]}, -parent.q[2]);
            auto relativeSpeed = rotate(Pair<double>{material[body].v[0] - parent.v[0],
                                                     material[body].v[1] - parent.v[1]}, -parent.q[2]);
            const auto orbital = perpendicular(delta);
            for (int axis = 0; axis < 2; ++axis) {
                relativeSpeed[axis] -= parent.v[2] * orbital[axis];
            }
            if (entry.parent < 0) {
                result[entry.coordinate] = relativeSpeed[0];
                result[entry.coordinate + 1] = relativeSpeed[1];
                result[entry.coordinate + 2] = material[body].v[2] - parent.v[2];
            } else {
                result[entry.coordinate] = dot(relativeSpeed, entry.axis);
            }
        }
        return result;
    }

    template<class Scalar>
    Geometry<Scalar> geometry(const std::vector<Scalar>& state) const {
        Geometry<Scalar> data;
        data.relative.resize(material.size(), {0, 0});
        data.angles.resize(material.size(), 0);
        data.linearJacobian.resize(material.size(), std::vector<Pair<Scalar>>(count, {0, 0}));
        data.angularJacobian.resize(material.size(), std::vector<Scalar>(count, 0));
        data.angularJacobian[0][0] = 1;
        for (size_t body = 1; body < material.size(); ++body) {
            const auto& entry = layout[body];
            auto& linear = data.linearJacobian[body];
            auto& angular = data.angularJacobian[body];
            if (entry.parent < 0) {
                data.relative[body] = {state[entry.coordinate], state[entry.coordinate + 1]};
                data.angles[body] = state[entry.coordinate + 2];
                linear[entry.coordinate] = {1, 0};
                linear[entry.coordinate + 1] = {0, 1};
                angular[0] = 1;
                angular[entry.coordinate + 2] = 1;
            } else {
                const auto root = entry.root;
                const Pair<Scalar> offset = {
                    Scalar(entry.offset[0]) + state[entry.coordinate] * Scalar(entry.axis[0]),
                    Scalar(entry.offset[1]) + state[entry.coordinate] * Scalar(entry.axis[1])
                };
                const auto rotated = rotate(offset, data.angles[root]);
                const auto axis = rotate(Pair<Scalar>{entry.axis[0], entry.axis[1]}, data.angles[root]);
                data.angles[body] = data.angles[entry.parent];
                linear = data.linearJacobian[entry.parent];
                angular = data.angularJacobian[entry.parent];
                for (int component = 0; component < 2; ++component) {
                    data.relative[body][component] = data.relative[entry.parent][component] + rotated[component];
                    linear[entry.coordinate][component] += axis[component];
                    if (root != 0) {
                        linear[layout[root].coordinate + 2][component] += perpendicular(rotated)[component];
                    }
                }
            }
        }
        Pair<Scalar> center{0, 0};
        std::vector<Pair<Scalar>> centerJacobian(count, {0, 0});
        for (size_t body = 0; body < material.size(); ++body) {
            const Scalar fraction = material[body].mass / totalMass;
            for (int component = 0; component < 2; ++component) {
                center[component] += fraction * data.relative[body][component];
                for (size_t coordinate = 1; coordinate < count; ++coordinate) {
                    centerJacobian[coordinate][component] += fraction * data.linearJacobian[body][coordinate][component];
                }
            }
        }
        for (size_t body = 0; body < material.size(); ++body) {
            for (int component = 0; component < 2; ++component) {
                data.relative[body][component] -= center[component];
                for (size_t coordinate = 1; coordinate < count; ++coordinate) {
                    data.linearJacobian[body][coordinate][component] -= centerJacobian[coordinate][component];
                }
            }
            data.linearJacobian[body][0] = perpendicular(data.relative[body]);
        }
        return data;
    }

    template<class Scalar>
    std::vector<Scalar> inertia(const Geometry<Scalar>& data) const {
        std::vector<Scalar> matrix(count * count, 0);
        for (size_t body = 0; body < material.size(); ++body) {
            for (size_t row = 0; row < count; ++row) {
                for (size_t column = 0; column < count; ++column) {
                    matrix[row * count + column] +=
                        Scalar(material[body].mass) * dot(data.linearJacobian[body][row], data.linearJacobian[body][column]) +
                        Scalar(material[body].inertia) * data.angularJacobian[body][row] * data.angularJacobian[body][column];
                }
            }
        }
        return matrix;
    }

    template<class Scalar>
    Pair<Scalar> localPoint(const Geometry<Scalar>& data, int body, const Pair<double>& local) const {
        const auto arm = rotate(Pair<Scalar>{local[0], local[1]}, data.angles[body]);
        return {data.relative[body][0] + arm[0], data.relative[body][1] + arm[1]};
    }

    template<class Scalar>
    std::vector<Pair<Scalar>> pointJacobian(const Geometry<Scalar>& data, int body, const Pair<double>& local) const {
        const auto arm = rotate(Pair<Scalar>{local[0], local[1]}, data.angles[body]);
        const auto tangent = perpendicular(arm);
        auto result = data.linearJacobian[body];
        for (size_t coordinate = 0; coordinate < count; ++coordinate) {
            for (int component = 0; component < 2; ++component) {
                result[coordinate][component] += tangent[component] * data.angularJacobian[body][coordinate];
            }
        }
        return result;
    }
};

} // namespace reduced_planar
