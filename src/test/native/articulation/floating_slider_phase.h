#pragma once

#include <functional>

#include "fold_phase_attachments.h"
#include "implicit_planar.h"
#include "../../../main/native/articulation/slider_momentum.h"

namespace material_surface {
// Captures act on the wheel at its local pivot. The opposite point is on
// the vertically supported guide and is stationary throughout this phase.
struct SliderCapture {
    int link;
    btVector3 pivot;
    btVector3 anchor;
    double stiffness;
    double damping;
    double maxImpulse;
    std::optional<articulation::TangentAnchor> tangent;

    // Evaluate the same transpose for virtual work, physical impulse and
    // independent whole-step accounting. Each application point is in world space.
    template<class Apply>
    void distribute(const btMultiBody& tree, const btVector3& impulse, Apply apply) const {
        if (tangent) {
            tangent->evaluate(tree).transpose(*tangent, impulse, apply);
        } else {
            apply(link, tree.localPosToWorld(link, pivot), impulse, btVector3(0, 0, 0));
        }
    }

    btVector3 point(const btMultiBody& tree) const {
        return tangent ? tangent->evaluate(tree).position() : tree.localPosToWorld(link, pivot);
    }

    btVector3 velocity(const btMultiBody& tree, const std::vector<SliderBodyMotion>& motions) const {
        btVector3 result(0, 0, 0);
        const auto omega = tree.getBaseOmega();
        for (int axis = 0; axis < 3; ++axis) {
            btVector3 unit(0, 0, 0);
            unit[axis] = 1;
            distribute(tree, unit, [&](int owner, const auto& at, const auto& force, const auto& couple) {
                const auto& body = motions[owner + 1];
                result[axis] += force.dot(body.velocity + omega.cross(at - body.position)) + couple.dot(omega);
            });
        }
        return result;
    }
};

struct SliderSpring {
    int link;
    double rest;
    double stiffness;
    double damping;
    double maxForce;
};

struct SlidingArrival {
    double travel;
    double incomingRate;
    double materialMass;
    // Signed integral of the material Jacobian times friction per unit normal load.
    double tractionPerNormal;
    double axialForce = 0; // Generalized force in N during finite travel.
    std::function<double(double)> tractionBeforeArrival{}; // Signed traction per normal N s at a shorter travel.
};

struct SliderPhaseResult {
    PhaseTreeState state;
    double duration;
    double foldRate;
    double normalImpulse;
    std::vector<btVector3> captures;
    std::vector<double> springs;
    int updates;
    bool reachedArrival;
};

class FloatingSliderPhase {
    struct Evaluation {
        std::vector<double> residual;
        SliderPhaseResult result;
    };

    const btMultiBody& source;
    const std::vector<SliderCapture>& captures;
    const std::vector<SliderSpring>& springs;
    const btVector3 gravity;
    const btVector3 normal;
    const double guideWeight;
    const std::vector<SliderBodyMotion> before;

    Evaluation evaluate(const std::vector<double>& rates, double interval,
                        const std::optional<SlidingArrival>& arrival) const {
        const double foldRate = arrival ? rates.back() : 0;
        double h = interval;
        bool reachedArrival = false;
        double traction = 0;
        if (arrival) {
            const double meanRate = (arrival->incomingRate + foldRate) / 2;
            const double eventTime = arrival->travel / meanRate;
            if (eventTime <= interval || !arrival->tractionBeforeArrival) {
                h = eventTime;
                reachedArrival = eventTime <= interval;
                traction = arrival->tractionPerNormal;
            } else {
                traction = arrival->tractionBeforeArrival(interval * meanRate);
            }
        }
        if (!(h > 0) || !std::isfinite(h)) {
            throw std::domain_error("Floating sliders require a finite positive phase");
        }
        auto trial = articulation::inertiaSnapshot(source);
        trial->setBaseOmega(btVector3(rates[0], rates[1], rates[2]));
        trial->setBaseVel(btVector3(rates[3], rates[4], rates[5]));
        for (int link = 0; link < trial->getNumLinks(); ++link) {
            const auto& joint = trial->getLink(link);
            if (joint.m_dofCount) {
                trial->setJointVel(link, rates[6 + joint.m_dofOffset]);
            }
        }
        const auto frozen = sliderBodies(*trial);
        std::vector<btVector3> applied;
        for (const auto& body : before) {
            applied.push_back(h * body.mass * gravity);
        }
        const auto origin = before.front().position;
        btVector3 torque(0, 0, 0);
        double support = guideWeight * h;
        std::vector<btVector3> captureImpulses;
        for (const auto& capture : captures) {
            const auto point = capture.point(*trial);
            const auto velocity = capture.velocity(*trial, frozen);
            const auto force = capture.stiffness * (capture.anchor - point) -
                               (capture.damping + h * capture.stiffness) * velocity;
            auto impulse = h * force;
            for (int axis = 0; axis < 3; ++axis) {
                impulse[axis] = std::clamp(impulse[axis], -capture.maxImpulse, capture.maxImpulse);
            }
            capture.distribute(*trial, impulse, [&](int owner, const auto& at, const auto& load, const auto& couple) {
                applied[owner + 1] += load;
                torque += (at - before[owner + 1].position).cross(load) + couple;
            });
            support += normal.dot(impulse);
            captureImpulses.push_back(impulse);
        }
        trial->stepPositionsMultiDof(h);
        const auto after = sliderBodies(*trial);
        std::vector<double> residual(6 + trial->getNumDofs());
        std::vector<double> springImpulses;
        for (const auto& spring : springs) {
            const auto force = spring.stiffness * (spring.rest - trial->getJointPos(spring.link)) -
                               spring.damping * trial->getJointVel(spring.link);
            const double impulse = h * std::clamp(force, -spring.maxForce, spring.maxForce);
            residual[6 + trial->getLink(spring.link).m_dofOffset] -= impulse;
            springImpulses.push_back(impulse);
        }
        btVector3 linear(0, 0, 0);
        btVector3 angular = -torque;
        for (size_t i = 0; i < before.size(); ++i) {
            const auto initialMomentum = before[i].mass * before[i].velocity;
            const auto finalMomentum = after[i].mass * after[i].velocity;
            const auto remaining = finalMomentum - initialMomentum - applied[i];
            linear += remaining;
            angular += after[i].spin - before[i].spin + (after[i].position - origin).cross(finalMomentum) -
                       (before[i].position - origin).cross(initialMomentum + applied[i]);
            if (i > 0 && source.getLink(int(i) - 1).m_dofCount) {
                const int link = int(i) - 1;
                const auto& slider = source.getLink(link);
                const auto axis = source.localDirToWorld(link, slider.getAxisBottom(0));
                residual[6 + slider.m_dofOffset] += axis.dot(remaining);
            }
        }
        for (int axis = 0; axis < 3; ++axis) {
            residual[axis] = angular[axis];
            residual[3 + axis] = linear[axis];
        }
        if (arrival) {
            residual.push_back(arrival->materialMass * (foldRate - arrival->incomingRate) -
                               traction * support - h * arrival->axialForce);
        }
        const auto* v = trial->getVelocityVector();
        PhaseTreeState state{-1, trial->getBaseWorldTransform(), {}, {v, v + 6 + trial->getNumDofs()}};
        state.positions.resize(trial->getNumPosVars());
        for (int link = 0; link < trial->getNumLinks(); ++link) {
            const auto& joint = trial->getLink(link);
            if (joint.m_posVarCount) {
                state.positions[joint.m_cfgOffset] = trial->getJointPos(link);
            }
        }
        return {std::move(residual), {std::move(state), h, foldRate, support,
                                     std::move(captureImpulses), std::move(springImpulses), 0, reachedArrival}};
    }

public:
    FloatingSliderPhase(const btMultiBody& tree, const std::vector<SliderCapture>& constraints,
                        const std::vector<SliderSpring>& motors, const btVector3& acceleration,
                        const btVector3& supportNormal, double guideNormalForce)
        : source(tree), captures(constraints), springs(motors), gravity(acceleration), normal(supportNormal),
          guideWeight(guideNormalForce), before(sliderBodies(tree)) {
        if (tree.hasFixedBase() || !tree.getBaseForce().isZero() || !tree.getBaseTorque().isZero() ||
            tree.getLinearDamping() || tree.getAngularDamping() || tree.isUsingRK4Integration()) {
            throw std::invalid_argument("Expected an undamped free base driven by gravity and registered rows");
        }
        for (int i = 0; i < tree.getNumLinks(); ++i) {
            const auto& link = tree.getLink(i);
            if (link.m_parent != -1 || (link.m_jointType != btMultibodyLink::ePrismatic &&
                                       link.m_jointType != btMultibodyLink::eFixed) ||
                (link.m_dofCount && tree.getJointTorque(i)) || !tree.getLinkForce(i).isZero() || !tree.getLinkTorque(i).isZero()) {
                throw std::invalid_argument("Expected independent unforced prismatic links");
            }
        }
    }

    SliderPhaseResult solve(double interval, int budget, std::optional<SlidingArrival> arrival) const {
        const auto* v = source.getVelocityVector();
        std::vector<double> rates(v, v + 6 + source.getNumDofs());
        if (arrival) {
            rates.push_back(arrival->incomingRate);
        }
        for (int update = 1; update <= budget; ++update) {
            auto sample = evaluate(rates, interval, arrival);
            if (implicit_planar::norm(sample.residual) <= 1e-13) {
                if (sample.result.duration > interval || sample.result.normalImpulse < 0 ||
                    (arrival && sample.result.foldRate * arrival->incomingRate <= 0)) {
                    throw std::domain_error("Floating phase left the closed, monotone contact interval");
                }
                sample.result.updates = update;
                return std::move(sample.result);
            }
            const size_t count = rates.size();
            std::vector<double> jacobian(count * count);
            for (size_t column = 0; column < count; ++column) {
                const auto delta = std::cbrt(std::numeric_limits<double>::epsilon()) *
                                   std::max(1., std::abs(rates[column]));
                auto probe = rates;
                probe[column] += delta;
                const auto plus = evaluate(probe, interval, arrival).residual;
                probe[column] -= 2 * delta;
                const auto minus = evaluate(probe, interval, arrival).residual;
                for (size_t row = 0; row < count; ++row) {
                    jacobian[row * count + column] = (plus[row] - minus[row]) / (2 * delta);
                }
            }
            const auto correction = implicit_planar::linear(std::move(jacobian), std::move(sample.residual));
            for (size_t i = 0; i < count; ++i) {
                rates[i] -= correction[i];
            }
        }
        throw std::domain_error("Floating slider phase exhausted the shared update budget");
    }
};
} // namespace material_surface
