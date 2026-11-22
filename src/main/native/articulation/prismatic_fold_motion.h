#pragma once

#include "inertia_snapshot.h"
#include "LinearMath/btVector3.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstring>
#include <numeric>
#include <vector>

namespace material_surface {

// A fixed-base tree of prismatic joints has constant orientations, an
// affine point map, and a configuration-independent mass matrix.
class PrismaticFoldMotion {
public:
    using JointVector = std::vector<btScalar>;

    template<class Coordinates>
    struct JointState {
        Coordinates position;
        Coordinates velocity;
    };

    using State = JointState<JointVector>;

    template<size_t Count>
    using FixedState = JointState<std::array<btScalar, Count>>;

    template<size_t Count>
    static FixedState<Count> fixedState(const State& source) {
        assert(source.position.size() == Count && source.velocity.size() == Count);
        FixedState<Count> result;
        std::copy_n(source.position.begin(), Count, result.position.begin());
        std::copy_n(source.velocity.begin(), Count, result.velocity.begin());
        return result;
    }

    static bool supports(const btMultiBody& tree) {
        if (!tree.hasFixedBase() || tree.getLinearDamping() ||
            !tree.getBaseVel().isZero() || !tree.getBaseOmega().isZero()) {
            return false;
        }
        for (int link = 0; link < tree.getNumLinks(); ++link) {
            if (tree.getLink(link).m_jointType != btMultibodyLink::ePrismatic) {
                return false;
            }
        }
        return true;
    }

    PrismaticFoldMotion(const btMultiBody& source, const btVector3& gravity)
        : trial(articulation::inertiaSnapshot(source)),
          worldAxes(source.getNumDofs()),
          mobility(source.getNumDofs() * source.getNumDofs()),
          freeLoad(source.getNumDofs()) {
        const int count = source.getNumDofs();
        trial->forwardKinematics(rotations, origins);
        trial->computeAccelerationsArticulatedBodyAlgorithmMultiDof(
                0, scalars, vectors, matrices, false, false, false);
        for (int link = 0; link < count; ++link) {
            worldAxes[link] = trial->localDirToWorld(link, trial->getLink(link).getAxisBottom(0));
            freeLoad[link] = source.getJointTorque(link);
        }

        JointVector force(6 + count);
        JointVector response(6 + count);
        for (int link = 0; link < count; ++link) {
            const auto forceOnLink = source.getLinkMass(link) * gravity + source.getLinkForce(link);
            for (int ancestor = link; ancestor >= 0; ancestor = trial->getParent(ancestor)) {
                freeLoad[ancestor] += worldAxes[ancestor].dot(forceOnLink);
            }
            force[6 + link] = 1;
            trial->calcAccelerationDeltasMultiDof(force.data(), response.data(), scalars, vectors);
            force[6 + link] = 0;
            for (int row = 0; row < count; ++row) {
                mobility[row * count + link] = response[6 + row];
            }
        }
        freeRateChange = acceleration(freeLoad);
    }

    btMultiBody& posedTree() {
        // A ContactMap can hold a mutable Bullet binding for its reaction path.
        positionsApplied = false;
        return *trial;
    }
    const JointVector& gravityAndForceAcceleration() const { return freeRateChange; }

    State initial() const {
        const int count = trial->getNumDofs();
        State state{JointVector(count), JointVector(count)};
        for (int link = 0; link < count; ++link) {
            state.position[link] = trial->getJointPos(link);
            state.velocity[link] = trial->getJointVel(link);
        }
        return state;
    }

    template<class Coordinates>
    void pose(const JointState<Coordinates>& state) {
        setPositions(state);
        for (int link = 0; link < trial->getNumLinks(); ++link) {
            trial->setJointVel(link, state.velocity[link]);
        }
        trial->forwardKinematics(rotations, origins);
    }

    // Bullet updates each parent-relative transform in setJointPos. Material
    // frames assembled through that chain can query these transforms directly.
    // Consumers of world-transform caches or joint velocities use pose().
    template<class Coordinates>
    const btMultiBody& trialGeometry(const JointState<Coordinates>& state) {
        setPositions(state);
        return *trial;
    }

    const std::vector<btVector3>& axes() const { return worldAxes; }

    template<class Coordinates>
    btVector3 pointRate(int link, const Coordinates& velocity, size_t offset = 0) const {
        btVector3 rate(0, 0, 0);
        for (int ancestor = link; ancestor >= 0; ancestor = trial->getParent(ancestor)) {
            rate += velocity[offset + ancestor] * worldAxes[ancestor];
        }
        return rate;
    }

    JointVector acceleration(const JointVector& force) const {
        const size_t count = force.size();
        JointVector result(count);
        for (size_t link = 0; link < count; ++link) {
            result[link] = std::inner_product(force.begin(), force.end(), mobility.begin() + link * count,
                                             btScalar(0));
        }
        return result;
    }

    template<class Coordinates>
    btScalar kineticEnergy(const Coordinates& velocity) const {
        btScalar energy = 0;
        for (int link = 0; link < trial->getNumLinks(); ++link) {
            energy += trial->getLinkMass(link) * pointRate(link, velocity).length2() / 2;
        }
        return energy;
    }

    template<class Coordinates = JointVector>
    btScalar externalWork(const JointState<Coordinates>& start, const JointState<Coordinates>& end) const {
        btScalar work = 0;
        for (size_t i = 0; i < freeLoad.size(); ++i) {
            work += freeLoad[i] * (end.position[i] - start.position[i]);
        }
        return work;
    }

    template<class Coordinates>
    JointState<Coordinates> freePath(const JointState<Coordinates>& start, btScalar seconds) const {
        return acceleratedPath(start, freeRateChange, seconds);
    }

    template<class Coordinates>
    static JointState<Coordinates> acceleratedPath(const JointState<Coordinates>& start,
            const JointVector& acceleration, btScalar seconds) {
        assert(start.position.size() == acceleration.size() && start.velocity.size() == acceleration.size());
        auto result = start;
        for (size_t i = 0; i < acceleration.size(); ++i) {
            result.position[i] += seconds * (start.velocity[i] + seconds * acceleration[i] / 2);
            result.velocity[i] += seconds * acceleration[i];
        }
        return result;
    }

private:
    template<class Coordinates>
    void setPositions(const JointState<Coordinates>& state) {
        for (int link = 0; link < trial->getNumLinks(); ++link) {
            const auto position = state.position[link];
            const auto previous = trial->getJointPos(link);
            // The parent-relative prismatic transform depends on this coordinate.
            // Refresh the copied cache once and preserve the representation of zero.
            if (!positionsApplied || std::memcmp(&previous, &position, sizeof(position)) != 0) {
                trial->setJointPos(link, position);
            }
        }
        positionsApplied = true;
    }

    std::unique_ptr<btMultiBody> trial;
    bool positionsApplied = false;
    std::vector<btVector3> worldAxes;
    JointVector mobility;
    JointVector freeLoad;
    JointVector freeRateChange;
    btAlignedObjectArray<btQuaternion> rotations;
    btAlignedObjectArray<btVector3> origins;
    btAlignedObjectArray<btScalar> scalars;
    btAlignedObjectArray<btVector3> vectors;
    btAlignedObjectArray<btMatrix3x3> matrices;
};

} // namespace material_surface
