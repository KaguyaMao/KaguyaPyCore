#pragma once

#include "inertia_snapshot.h"
#include "slider_momentum.h"
#include "tangent_anchor.h"

#include <cmath>
#include <vector>

namespace material_surface {

// Angular momentum is about the initial base origin. The first six
// coordinates are the spatial rotation vector and world base displacement.
// Each remaining coordinate is a prismatic displacement in metres.
struct FloatingPrismaticState {
    std::vector<btScalar> coordinates;
    std::vector<btScalar> momentum;

    explicit FloatingPrismaticState(size_t size) : coordinates(size), momentum(size) {}

    void addScaled(const FloatingPrismaticState& rate, btScalar seconds) {
        for (size_t i = 0; i < coordinates.size(); ++i) {
            coordinates[i] += seconds * rate.coordinates[i];
            momentum[i] += seconds * rate.momentum[i];
        }
    }
};

// Momentum coordinates keep the changing world lever arms in the stage
// equations. All calculations operate on a private Bullet tree.
class FloatingPrismaticMotion {
    const btMultiBody& source;
    const btVector3 origin;
    const btVector3 gravity;
    std::unique_ptr<btMultiBody> trial;
    btAlignedObjectArray<btQuaternion> rotations;
    btAlignedObjectArray<btVector3> origins;
    btAlignedObjectArray<btScalar> scalars;
    btAlignedObjectArray<btVector3> vectors;
    btAlignedObjectArray<btMatrix3x3> matrices;
    std::vector<SliderBodyMotion> bodies;

    static btVector3 vector(const std::vector<btScalar>& values, size_t offset) {
        return btVector3(values[offset], values[offset + 1], values[offset + 2]);
    }

    static void put(std::vector<btScalar>& values, size_t offset, const btVector3& value) {
        for (int axis = 0; axis < 3; ++axis) {
            values[offset + axis] = value[axis];
        }
    }

    static btVector3 rotationRate(const btVector3& chart, const btVector3& omega) {
        // Inverse left Jacobian of the exponential coordinates. Its
        // Taylor series avoids subtracting two nearly equal numbers.
        const auto squared = chart.length2();
        btScalar factor;
        if (squared < 1e-4) {
            factor = 1. / 12 + squared / 720 + squared * squared / 30240;
        } else {
            const auto half = btSqrt(squared) / 2;
            factor = (1 - half / btTan(half)) / squared;
        }
        return omega - chart.cross(omega) / 2 + factor * chart.cross(chart.cross(omega));
    }

    void setRates(const std::vector<btScalar>& rates) {
        trial->setBaseOmega(vector(rates, 0));
        trial->setBaseVel(vector(rates, 3));
        for (int i = 0; i < trial->getNumLinks(); ++i) {
            const auto& link = trial->getLink(i);
            if (link.m_dofCount) {
                trial->setJointVel(i, rates[6 + link.m_dofOffset]);
            }
        }
    }

    btVector3 sliderAxis(int link) const {
        return trial->localDirToWorld(link, trial->getLink(link).getAxisBottom(0));
    }

public:
    static bool supports(const btMultiBody& tree) {
        if (tree.hasFixedBase() || tree.getLinearDamping() || tree.getAngularDamping() ||
            !tree.getBaseForce().isZero() || !tree.getBaseTorque().isZero()) {
            return false;
        }
        for (int i = 0; i < tree.getNumLinks(); ++i) {
            const auto& link = tree.getLink(i);
            if (link.m_parent != -1 ||
                (link.m_jointType != btMultibodyLink::eFixed && link.m_jointType != btMultibodyLink::ePrismatic) ||
                !tree.getLinkForce(i).isZero() || !tree.getLinkTorque(i).isZero() ||
                (link.m_dofCount && tree.getJointTorque(i))) {
                return false;
            }
        }
        return true;
    }

    FloatingPrismaticMotion(const btMultiBody& tree, const btVector3& gravity)
        : source(tree), origin(tree.getBasePos()), gravity(gravity), trial(articulation::inertiaSnapshot(tree)) {}

    size_t size() const { return 6 + source.getNumDofs(); }
    const btMultiBody& owner() const { return source; }

    FloatingPrismaticState initial() const {
        FloatingPrismaticState state(size());
        for (int i = 0; i < source.getNumLinks(); ++i) {
            const auto& link = source.getLink(i);
            if (link.m_dofCount) {
                state.coordinates[6 + link.m_dofOffset] = source.getJointPos(i);
            }
        }
        state.momentum = sliderMomentum(source, origin);
        return state;
    }

    void evaluate(const FloatingPrismaticState& state) {
        const auto chart = vector(state.coordinates, 0);
        const auto angle = chart.length();
        if (!std::isfinite(angle) || angle > SIMD_PI / 4) {
            throw std::domain_error("Floating prismatic pose exceeds the single-step rotation range");
        }
        auto rotation = source.getWorldToBaseRot();
        if (angle > 0) {
            rotation *= btQuaternion(chart, -angle);
        }
        trial->setWorldToBaseRot(rotation);
        trial->setBasePos(origin + vector(state.coordinates, 3));
        for (int i = 0; i < trial->getNumLinks(); ++i) {
            const auto& link = trial->getLink(i);
            if (link.m_dofCount) {
                trial->setJointPos(i, state.coordinates[6 + link.m_dofOffset]);
            }
        }
        trial->forwardKinematics(rotations, origins);
        trial->computeAccelerationsArticulatedBodyAlgorithmMultiDof(0, scalars, vectors, matrices,
                                                                    false, false, false);
        // ABA applies the inverse mass in the world angular coordinates at
        // the base. Translate the angular momentum to the current base.
        auto atBase = state.momentum;
        const auto linear = vector(atBase, 3);
        put(atBase, 0, vector(atBase, 0) - (trial->getBasePos() - origin).cross(linear));
        std::vector<btScalar> rates(size());
        trial->calcAccelerationDeltasMultiDof(atBase.data(), rates.data(), scalars, vectors);
        setRates(rates);
        bodies = sliderBodies(*trial);
    }

    btVector3 point(int link, const btVector3& pivot) const {
        return trial->localPosToWorld(link, pivot);
    }

    btVector3 pointVelocity(int link, const btVector3& point) const {
        const auto& body = bodies[link + 1];
        return body.velocity + trial->getBaseOmega().cross(point - body.position);
    }

    articulation::TangentAnchor::State tangentState(const articulation::TangentAnchor& anchor) const {
        return anchor.evaluate(*trial);
    }

    btScalar wrenchPower(int link, const btVector3& at, const btVector3& force, const btVector3& couple) const {
        return pointVelocity(link, at).dot(force) + trial->getBaseOmega().dot(couple);
    }

    size_t sliderCoordinate(int link) const {
        return 6 + trial->getLink(link).m_dofOffset;
    }

    void addForce(FloatingPrismaticState& rate, int link, const btVector3& at, const btVector3& force,
                  const btVector3& couple = btVector3(0, 0, 0)) const {
        // Every admitted link rotates with the base. A pure couple changes
        // spatial angular momentum and does not load a prismatic coordinate.
        const auto torque = (at - origin).cross(force) + couple;
        put(rate.momentum, 0, vector(rate.momentum, 0) + torque);
        put(rate.momentum, 3, vector(rate.momentum, 3) + force);
        if (link >= 0 && trial->getLink(link).m_dofCount) {
            rate.momentum[6 + trial->getLink(link).m_dofOffset] += sliderAxis(link).dot(force);
        }
    }

    FloatingPrismaticState derivative(const FloatingPrismaticState& state) const {
        FloatingPrismaticState rate(size());
        const auto omega = trial->getBaseOmega();
        put(rate.coordinates, 0, rotationRate(vector(state.coordinates, 0), omega));
        put(rate.coordinates, 3, trial->getBaseVel());
        for (int link = -1; link < trial->getNumLinks(); ++link) {
            const auto& body = bodies[link + 1];
            addForce(rate, link, body.position, body.mass * gravity);
            if (link >= 0 && trial->getLink(link).m_dofCount) {
                const auto dof = 6 + trial->getLink(link).m_dofOffset;
                rate.coordinates[dof] = trial->getJointVel(link);
                // The slider's momentum is projected on an axis carried
                // by the floating base. Its derivative includes that axis rate.
                rate.momentum[dof] += omega.cross(sliderAxis(link)).dot(body.mass * body.velocity);
            }
        }
        return rate;
    }

    btScalar mechanicalEnergy() const {
        btScalar energy = 0;
        const auto omega = trial->getBaseOmega();
        for (const auto& body : bodies) {
            energy += body.mass * (body.velocity.length2() / 2 - gravity.dot(body.position - origin));
            energy += omega.dot(body.spin) / 2;
        }
        return energy;
    }

    std::vector<btScalar> momentumAtInitialPose(const FloatingPrismaticState& end) {
        evaluate(end);
        const auto measured = sliderMomentum(*trial, origin);
        const auto* velocity = trial->getVelocityVector();
        const std::vector<btScalar> rates(velocity, velocity + size());
        evaluate(initial());
        setRates(rates);
        auto transported = sliderMomentum(*trial, origin);
        for (size_t i = 0; i < transported.size(); ++i) {
            if (btFabs(measured[i] - end.momentum[i]) > 1e-10) {
                throw std::domain_error("Floating prismatic impulse disagrees with the transported momentum");
            }
            transported[i] += end.momentum[i] - measured[i];
        }
        return transported;
    }
};

} // namespace material_surface
