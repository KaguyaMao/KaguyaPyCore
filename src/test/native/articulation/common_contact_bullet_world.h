// Explicit opt-in adapter of the common canonical contact trial. The existing
// planar fixture owns Bullet installation, authored bounds and teardown checks.
#pragma once

#include "implicit_bullet_world.h"
#include "reduced_planar_contact.h"

#include <memory>

class CommonContactBulletWorld final : public ImplicitBulletWorld {
    std::unique_ptr<reduced_planar::ContactWorld> accepted;
    std::unique_ptr<reduced_planar::ContactWorld> pending;
    reduced_planar::SupportOnset supportOnset = reduced_planar::SupportOnset::Gauss;

protected:
    void advanceTrial(implicit_planar::World& trial, double dt) override {
        if (std::getenv("SPARK_CANONICAL_TRACE")) {
            for (size_t body = 0; body < trial.bodies.size(); ++body) {
                const auto& value = trial.bodies[body];
                std::fprintf(stderr, "native_common_input body=%zu q=%.17g,%.17g,%.17g "
                                     "v=%.17g,%.17g,%.17g\n", body,
                             value.q[0], value.q[1], value.q[2], value.v[0], value.v[1], value.v[2]);
            }
        }
        if (accepted) {
            const auto expected = accepted->bodies();
            for (size_t body = 0; body < expected.size(); ++body) {
                for (int axis = 0; axis < 3; ++axis) {
                    const double delta = trial.bodies[body].q[axis] - expected[body].q[axis];
                    const double position = axis == 2 ? std::abs(std::remainder(delta, 2 * SIMD_PI))
                                                       : std::abs(delta);
                    if (position > 1e-10 ||
                        std::abs(trial.bodies[body].v[axis] - expected[body].v[axis]) > 1e-10) {
                        throw std::invalid_argument("Common contact adapter observed external state change");
                    }
                }
            }
            pending = std::make_unique<reduced_planar::ContactWorld>(*accepted);
        } else {
            const bool exponential = supportOnset == reduced_planar::SupportOnset::Exponential;
            pending = std::make_unique<reduced_planar::ContactWorld>(
                trial, std::vector<director_planar::Prismatic>{}, true, exponential, exponential,
                reduced_planar::SupportDiagnostic::None, supportOnset);
        }
        pending->step(dt);
        trial.bodies = pending->bodies();
        trial.captureImpulses = pending->captureImpulses;
        trial.residual = pending->residual;
        trial.iterations = pending->updates;
        trial.normalImpulse = pending->normalImpulse;
        trial.workBalanceError = pending->workError;
        trial.angularBalanceError = pending->angularError;
        trial.endpointAngularImpulse = pending->captureCoupleImpulse;
        trial.momentum = true;
    }

    void acceptTrial() noexcept override {
        accepted = std::move(pending);
    }

public:
    using ImplicitBulletWorld::ImplicitBulletWorld;

    void useExponentialOnset() {
        if (accepted || pending) {
            throw std::logic_error("Onset method must be selected before the first trial");
        }
        supportOnset = reduced_planar::SupportOnset::Exponential;
    }
};
