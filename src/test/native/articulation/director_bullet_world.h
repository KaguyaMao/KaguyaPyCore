// Installed-state validation of the director oracle on the same free planar
// mechanism. Unsupported coordinates, external forces and friction still reject
// through the original adapter. This is not a general articulated integrator.
#pragma once

#include "director_planar.h"
#include "implicit_bullet_world.h"

#include <memory>

class DirectorBulletWorld final : public ImplicitBulletWorld {
    std::unique_ptr<director_planar::World> accepted;
    std::unique_ptr<director_planar::World> pendingTrial;

  protected:
    void advanceTrial(implicit_planar::World& trial, double dt) override {
        if (accepted) {
            // Retain the unprojected director state across physical steps. The
            // actual Bullet readback must agree before another trial can begin.
            for (size_t body = 0; body < trial.bodies.size(); ++body) {
                for (int axis = 0; axis < 3; ++axis) {
                    const auto& expected = accepted->model.bodies[body];
                    const double delta = trial.bodies[body].q[axis] - expected.q[axis];
                    const double positionError =
                        axis == 2 ? std::abs(std::remainder(delta, 2 * SIMD_PI)) : std::abs(delta);
                    if (positionError > 1e-10 ||
                        std::abs(trial.bodies[body].v[axis] - expected.v[axis]) > 1e-10) {
                        throw std::invalid_argument(
                            "Director adapter observed external state change");
                    }
                }
            }
            pendingTrial = std::make_unique<director_planar::World>(*accepted);
        } else {
            pendingTrial = std::make_unique<director_planar::World>(
                trial, director_planar::ContactRule::StageVelocity);
        }
        pendingTrial->step(dt);
        if (pendingTrial->directorError > 1e-12) {
            throw std::runtime_error("Director length invariant failed before Bullet installation");
        }
        trial.bodies = pendingTrial->model.bodies;
        trial.captureImpulses = pendingTrial->captureImpulses;
        trial.residual = pendingTrial->residual;
        trial.iterations = pendingTrial->updates;
        trial.normalImpulse = pendingTrial->normalImpulse;
        trial.workBalanceError = pendingTrial->workError;
        trial.angularBalanceError = pendingTrial->angularError;
        trial.endpointAngularImpulse = pendingTrial->captureCoupleImpulse;
        // Require the independent installed momentum gate for this candidate.
        trial.momentum = true;
    }

    void acceptTrial() noexcept override {
        accepted = std::move(pendingTrial);
    }

  public:
    using ImplicitBulletWorld::ImplicitBulletWorld;
};
