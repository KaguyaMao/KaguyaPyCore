#pragma once

#include "LinearMath/btTransform.h"
#include <array>
#include <cmath>
#include <stdexcept>

namespace articulation {
// Three consecutive circular sections in a non-spinning frame. Local Y is
// up and local Z is longitudinal. The junction lies in the middle YZ plane.
struct TangentJunction {
    struct Edge {
        btVector3 normal;
        btVector3 tangent;
        btScalar projectedLength;
    };

    std::array<Edge, 2> edges;
    btVector3 point;
    btScalar scale;
    btScalar denominator;

    static Edge edge(btVector3 delta, btScalar radiusDifference) {
        delta.setX(0);
        const auto distance = delta.length();
        if (!(distance > std::abs(radiusDifference) + 1e-8) || !std::isfinite(distance) || delta.z() == 0) {
            throw std::domain_error("Circular sections have no regular external tangent");
        }
        const auto u = delta / distance;
        const auto k = radiusDifference / distance;
        const auto side = u.z() >= 0 ? 1 : -1;
        const btVector3 perpendicular(0, -side * u.z(), side * u.y());
        const auto n = k * u + std::sqrt((1 - k) * (1 + k)) * perpendicular;
        const btVector3 t(0, -n.z(), n.y());
        return {n, t, t.dot(delta)};
    }

    static TangentJunction evaluate(const std::array<btVector3, 3>& centers,
                                    const std::array<btScalar, 3>& radii) {
        for (auto radius : radii) {
            if (!(radius >= 0) || !std::isfinite(radius)) {
                throw std::invalid_argument("Expected finite nonnegative circle radii");
            }
        }
        const auto a = edge(centers[1] - centers[0], radii[0] - radii[1]);
        const auto b = edge(centers[2] - centers[1], radii[1] - radii[2]);
        const auto denominator = 1 + a.normal.dot(b.normal);
        if (!(denominator > 1e-10)) {
            throw std::domain_error("Opposing tangents have no finite junction");
        }
        const auto scale = radii[1] / denominator;
        return {{a, b}, centers[1] + scale * (a.normal + b.normal), scale, denominator};
    }

    // Differentiate n.dot(delta) = r0-r1 and n.dot(n) = 1. Since dn is
    // parallel to t, dn = -t * n.dot(dDelta) / t.dot(delta). Apply the
    // transpose through the normalized intersection of the two tangent lines.
    std::array<btVector3, 3> reaction(const btVector3& impulse) const {
        const auto sum = edges[0].normal + edges[1].normal;
        const auto correction = impulse.dot(sum) / denominator;
        std::array<btVector3, 3> force{btVector3(0, 0, 0), impulse, btVector3(0, 0, 0)};
        for (int i = 0; i < 2; ++i) {
            const auto normalLoad = scale * (impulse - correction * edges[1 - i].normal);
            const auto transfer = edges[i].normal * (normalLoad.dot(edges[i].tangent) / edges[i].projectedLength);
            force[i] += transfer;
            force[i + 1] -= transfer;
        }
        return force;
    }
};
}
