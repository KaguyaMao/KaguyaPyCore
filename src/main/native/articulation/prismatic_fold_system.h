#pragma once

#include "bounded_spring.h"
#include "finite_capture.h"
#include "floating_prismatic_motion.h"
#include "implicit_spring.h"
#include "prismatic_fold_motion.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"

#include <cmath>

namespace material_surface {

struct FoldPhaseParticipants {
    std::vector<const btMultiBody*> trees;
    std::vector<btMultiBodyConstraint*> constraints;
};

// Fixed-base prismatic trees have constant kinetic response and affine point
// separations. The optional floating owner is evaluated at each stage pose.
class PrismaticFoldSystem {
public:
    using JointVector = PrismaticFoldMotion::JointVector;
    struct State : PrismaticFoldMotion::State {
        std::optional<FloatingPrismaticState> floating;
    };

    struct Force {
        JointVector load;
        JointVector efforts;
        btScalar power = 0; // watts from captures and suspension springs
        std::optional<FloatingPrismaticState> floatingRate;
    };

    struct FreeInterval {
        State end;
        JointVector efforts;
        btScalar work;
    };

    struct Owner {
        const btMultiBody* tree;
        size_t offset;
        size_t count;
    };

    struct FloatingTravel {
        const btMultiBody* owner;
        JointVector momentum;
        JointVector displacement;
    };

    struct RigidTravel {
        const btRigidBody* owner;
        btVector3 impulse;
        btVector3 displacement;
    };

private:
    struct Row {
        JointVector direction; // derivative of separation or spring excursion
        btScalar offset;
        btScalar stiffness;
        btScalar damping;
        btScalar forceLimit; // N for a spring, unbounded for a capture during the trial
        size_t constraint;
        int axis;
        bool capture;
        btScalar floatingSign = 0; // positive for the A side of a point capture
        int floatingLink = -1;
        btVector3 floatingPivot{0, 0, 0};
        std::optional<size_t> tangent;
    };

    struct Body {
        Owner owner;
        PrismaticFoldMotion motion;
    };

    struct RigidAnchor {
        const btRigidBody& body;
        size_t offset;
        btVector3 externalForce;
    };

    std::vector<Body> bodies;
    std::vector<RigidAnchor> rigidAnchors;
    std::unique_ptr<FloatingPrismaticMotion> floating;
    std::vector<articulation::TangentAnchor> tangents;
    std::vector<Row> rows;
    std::vector<const btMultiBodyConstraint*> constraints;
    size_t dofs = 0;
    btScalar stiffnessNorm = 0;
    btScalar dampingNorm = 0;

    static btScalar dot(const JointVector& a, const JointVector& b) {
        return std::inner_product(a.begin(), a.end(), b.begin(), btScalar(0));
    }

    static void add(JointVector& into, const JointVector& from, btScalar scale) {
        for (size_t i = 0; i < into.size(); ++i) {
            into[i] += from[i] * scale;
        }
    }

    static btVector3 components(const JointVector& vector, size_t offset) {
        return btVector3(vector[offset], vector[offset + 1], vector[offset + 2]);
    }

    template<class ProjectTree, class ProjectAnchor>
    JointVector concatenate(ProjectTree projectTree, ProjectAnchor projectAnchor) const {
        JointVector result;
        result.reserve(dofs);
        for (const auto& body : bodies) {
            const auto values = projectTree(body);
            result.insert(result.end(), values.begin(), values.end());
        }
        for (const auto& anchor : rigidAnchors) {
            const auto value = projectAnchor(anchor);
            result.insert(result.end(), {value.x(), value.y(), value.z()});
        }
        return result;
    }

    void addBody(const btMultiBody& tree, const btVector3& gravity) {
        const size_t count = tree.getNumDofs();
        bodies.push_back({{&tree, dofs, count}, PrismaticFoldMotion(tree, gravity)});
        dofs += count;
    }

    const Body& body(const btMultiBody* tree) const {
        const auto match = std::find_if(bodies.begin(), bodies.end(), [tree](const Body& body) {
            return body.owner.tree == tree;
        });
        if (match == bodies.end()) {
            throw std::logic_error("Prismatic fold row has no admitted owner");
        }
        return *match;
    }

    bool floatingOwner(const btMultiBody* tree) const {
        return floating && &floating->owner() == tree;
    }

    auto findRigidAnchor(const btRigidBody* rigid) const {
        return std::find_if(rigidAnchors.begin(), rigidAnchors.end(), [rigid](const RigidAnchor& anchor) {
            return &anchor.body == rigid;
        });
    }

    void addRigidAnchor(const btRigidBody& rigid) {
        if (findRigidAnchor(&rigid) == rigidAnchors.end()) {
            // Pre-tick loads are present. Bullet adds body gravity at the live step.
            rigidAnchors.push_back({rigid, dofs, rigid.getTotalForce() + rigid.getGravity() * rigid.getMass()});
            dofs += 3;
        }
    }

    static bool supportsRigidAnchor(const FiniteCapture& capture) {
        const auto* rigid = capture.rigidB();
        // A centre attachment has an affine separation and generates no torque.
        // Collision isolation is checked by the caller before phase preparation.
        return rigid && capture.getPivotInB().isZero() && !capture.tangentAnchor() &&
               !rigid->isStaticOrKinematicObject() && rigid->isActive() && rigid->getInvMass() > 0 &&
               rigid->getLinearFactor() == btVector3(1, 1, 1) && rigid->getLinearDamping() == 0 &&
               rigid->getCcdSquareMotionThreshold() == 0;
    }

    static void pointRow(const Body& body, int link, int axis, btScalar sign, JointVector& result) {
        const auto& tree = *body.owner.tree;
        for (int i = link; i >= 0; i = tree.getParent(i)) {
            result[body.owner.offset + i] += sign * body.motion.axes()[i][axis];
        }
    }

    void bindCapture(FiniteCapture& capture, size_t index, const State& start) {
        const bool floatingA = floatingOwner(capture.getMultiBodyA());
        const bool floatingB = floatingOwner(capture.getMultiBodyB());
        const auto* rigid = capture.rigidB();
        const auto rigidAnchor = findRigidAnchor(rigid);
        const auto floatingSign = floatingA ? btScalar(1) : floatingB ? btScalar(-1) : btScalar(0);
        const auto floatingLink = floatingA ? capture.getLinkA() : capture.getLinkB();
        const auto floatingPivot = floatingA ? capture.pivotA() : capture.getPivotInB();
        const auto& tangent = capture.tangentAnchor();
        std::optional<size_t> tangentIndex;
        auto separation = capture.separation();
        if (floatingSign != 0) {
            const auto anchor = tangent ? floating->tangentState(*tangent).position() :
                                          floating->point(floatingLink, floatingPivot);
            separation -= floatingSign * anchor;
        }
        if (tangent) {
            tangentIndex = tangents.size();
            tangents.push_back(*tangent);
        }
        for (int axis = 0; axis < 3; ++axis) {
            JointVector direction(dofs);
            if (!floatingA) {
                pointRow(body(capture.getMultiBodyA()), capture.getLinkA(), axis, 1, direction);
            }
            if (rigid) {
                direction[rigidAnchor->offset + axis] = -1;
            } else if (!floatingB) {
                pointRow(body(capture.getMultiBodyB()), capture.getLinkB(), axis, -1, direction);
            }
            const auto offset = separation[axis] - dot(direction, start.position);
            rows.push_back({std::move(direction), offset, capture.stiffness, capture.damping,
                            std::numeric_limits<btScalar>::infinity(), index, axis, true,
                            floatingSign, floatingLink, floatingPivot, tangentIndex});
        }
    }

    void bindSpring(ImplicitSpring& spring, size_t index) {
        JointVector direction(dofs);
        const bool isFloating = floatingOwner(spring.getMultiBodyA());
        if (!isFloating) {
            const auto& owner = body(spring.getMultiBodyA()).owner;
            direction[owner.offset + spring.getLinkA()] = 1;
        }
        rows.push_back({std::move(direction), -*spring.restPosition, spring.stiffness,
                        spring.damping, spring.maxForce, index, 0, false,
                        isFloating ? btScalar(1) : btScalar(0), spring.getLinkA()});
    }

    void boundLinearResponse() {
        JointVector spring(dofs);
        JointVector damper(dofs);
        for (const auto& row : rows) {
            const auto response = acceleration(row.direction);
            btScalar size = 0;
            for (const auto term : row.direction) {
                size += btFabs(term);
            }
            for (size_t i = 0; i < dofs; ++i) {
                spring[i] += size * row.stiffness * btFabs(response[i]);
                damper[i] += size * row.damping * btFabs(response[i]);
            }
        }
        stiffnessNorm = *std::max_element(spring.begin(), spring.end());
        dampingNorm = *std::max_element(damper.begin(), damper.end());
    }

    std::vector<articulation::TangentAnchor::State> tangentStates() const {
        std::vector<articulation::TangentAnchor::State> result;
        result.reserve(tangents.size());
        for (const auto& tangent : tangents) {
            result.push_back(floating->tangentState(tangent));
        }
        return result;
    }

    btScalar excursion(const Row& row, const State& state,
                       const articulation::TangentAnchor::State* tangent) const {
        auto value = dot(row.direction, state.position) + row.offset;
        if (row.floatingSign != 0) {
            if (row.capture) {
                const auto point = tangent ? tangent->position() : floating->point(row.floatingLink, row.floatingPivot);
                value += row.floatingSign * point[row.axis];
            } else {
                value += state.floating->coordinates[floating->sliderCoordinate(row.floatingLink)];
            }
        }
        return value;
    }

public:
    static bool supports(const FoldPhaseParticipants& participants, const btMultiBody& primary) {
        bool hasFloating = false;
        for (const auto* owner : participants.trees) {
            const auto& tree = *owner;
            if (&tree != &primary && !tree.hasFixedBase()) {
                if (hasFloating || !FloatingPrismaticMotion::supports(tree)) {
                    return false;
                }
                hasFloating = true;
                continue;
            }
            if (!PrismaticFoldMotion::supports(tree) || tree.getNumDofs() == 0) {
                return false;
            }
        }
        for (auto* constraint : participants.constraints) {
            if (auto* capture = dynamic_cast<FiniteCapture*>(constraint)) {
                const auto* target = capture->getMultiBodyB();
                if (!capture->compliant) {
                    return false;
                }
                if (!target) {
                    if (!supportsRigidAnchor(*capture)) {
                        return false;
                    }
                } else if ((capture->tangentAnchor() && target->hasFixedBase()) ||
                           (!capture->getMultiBodyA()->hasFixedBase() && !target->hasFixedBase())) {
                    return false;
                }
            } else {
                const auto* spring = dynamic_cast<const ImplicitSpring*>(constraint);
                if (!spring || !spring->restPosition) {
                    return false;
                }
            }
        }
        return true;
    }

    PrismaticFoldSystem(const btVector3& gravity, const FoldPhaseParticipants& participants,
                        const btMultiBody& primary) {
        bodies.reserve(participants.trees.size());
        addBody(primary, gravity);
        for (const auto* tree : participants.trees) {
            if (tree == &primary) {
                continue;
            }
            if (tree->hasFixedBase()) {
                addBody(*tree, gravity);
            } else {
                floating = std::make_unique<FloatingPrismaticMotion>(*tree, gravity);
            }
        }
        for (const auto* constraint : participants.constraints) {
            const auto* capture = dynamic_cast<const FiniteCapture*>(constraint);
            if (capture && capture->rigidB()) {
                addRigidAnchor(*capture->rigidB());
            }
        }
        const auto start = initial();
        if (floating) {
            floating->evaluate(*start.floating);
        }
        for (size_t i = 0; i < participants.constraints.size(); ++i) {
            auto* constraint = participants.constraints[i];
            constraints.push_back(constraint);
            if (auto* capture = dynamic_cast<FiniteCapture*>(constraint)) {
                bindCapture(*capture, i, start);
            } else {
                bindSpring(static_cast<ImplicitSpring&>(*constraint), i);
            }
        }
        if (!floating) {
            boundLinearResponse();
        }
    }

    bool hasAttachments() const { return !rows.empty(); }
    bool hasFloatingOwner() const { return bool(floating); }
    size_t numDofs() const { return dofs; }
    size_t numAttachmentRows() const { return rows.size(); }

    PrismaticFoldMotion& primary() { return bodies.front().motion; }

    std::vector<Owner> owners() const {
        std::vector<Owner> result;
        for (const auto& body : bodies) {
            result.push_back(body.owner);
        }
        return result;
    }

    State initial() const {
        // Rigid anchor positions are measured from their initial centres.
        return {{concatenate([](const Body& body) { return body.motion.initial().position; },
                             [](const RigidAnchor&) { return btVector3(0, 0, 0); }),
                 concatenate([](const Body& body) { return body.motion.initial().velocity; },
                             [](const RigidAnchor& anchor) { return anchor.body.getLinearVelocity(); })},
                floating ? std::optional<FloatingPrismaticState>(floating->initial()) : std::nullopt};
    }

    JointVector acceleration(const JointVector& load) const {
        return concatenate([&load](const Body& body) {
            const auto begin = load.begin() + body.owner.offset;
            return body.motion.acceleration(JointVector(begin, begin + body.owner.count));
        }, [&load](const RigidAnchor& anchor) {
            return components(load, anchor.offset) * anchor.body.getInvMass();
        });
    }

    JointVector externalAcceleration() const {
        return concatenate([](const Body& body) { return body.motion.gravityAndForceAcceleration(); },
                           [](const RigidAnchor& anchor) { return anchor.externalForce * anchor.body.getInvMass(); });
    }

    Force forces(const State& state, bool homogeneous = false, bool finite = true) {
        Force result{JointVector(dofs), JointVector(rows.size())};
        if (floating) {
            floating->evaluate(*state.floating);
            result.floatingRate = floating->derivative(*state.floating);
        }
        const auto anchors = tangentStates();
        for (size_t i = 0; i < rows.size(); ++i) {
            const auto& row = rows[i];
            const auto* tangent = row.tangent ? &anchors[*row.tangent] : nullptr;
            const auto displacement = homogeneous ? dot(row.direction, state.position) : excursion(row, state, tangent);
            auto rate = dot(row.direction, state.velocity);
            btVector3 point(0, 0, 0);
            if (row.floatingSign != 0) {
                if (tangent) {
                    btVector3 axis(0, 0, 0);
                    axis[row.axis] = row.floatingSign;
                    // The directional junction velocity is the virtual
                    // power of the same unit wrench used for the reaction.
                    tangent->transpose(tangents[*row.tangent], axis,
                        [&](int link, const btVector3& at, const btVector3& load, const btVector3& couple) {
                            rate += floating->wrenchPower(link, at, load, couple);
                        });
                } else if (row.capture) {
                    point = floating->point(row.floatingLink, row.floatingPivot);
                    rate += row.floatingSign * floating->pointVelocity(row.floatingLink, point)[row.axis];
                } else {
                    rate += result.floatingRate->coordinates[floating->sliderCoordinate(row.floatingLink)];
                }
            }
            auto force = -row.stiffness * displacement - row.damping * rate;
            if (finite) {
                force = btClamped(force, -row.forceLimit, row.forceLimit);
            }
            result.efforts[i] = force;
            result.power += force * rate;
            add(result.load, row.direction, force);
            if (row.floatingSign != 0) {
                if (row.capture) {
                    btVector3 load(0, 0, 0);
                    load[row.axis] = row.floatingSign * force;
                    if (tangent) {
                        tangent->transpose(tangents[*row.tangent], load,
                            [&](int link, const btVector3& at, const btVector3& force, const btVector3& couple) {
                                floating->addForce(*result.floatingRate, link, at, force, couple);
                            });
                    } else {
                        floating->addForce(*result.floatingRate, row.floatingLink, point, load);
                    }
                } else {
                    result.floatingRate->momentum[floating->sliderCoordinate(row.floatingLink)] += force;
                }
            }
        }
        return result;
    }

    btScalar elasticEnergy(const State& state) {
        if (floating) {
            floating->evaluate(*state.floating);
        }
        const auto anchors = tangentStates();
        btScalar energy = 0;
        for (const auto& row : rows) {
            const auto* tangent = row.tangent ? &anchors[*row.tangent] : nullptr;
            const auto travel = excursion(row, state, tangent);
            energy += row.capture ? row.stiffness * travel * travel / 2 :
                                   articulation::boundedSpringEnergy(travel, row.stiffness, row.forceLimit);
        }
        return energy;
    }

    // Subtract the fixed trees' external work separately. The floating
    // tree's gravity contribution is included as potential energy.
    btScalar mechanicalEnergy(const State& state) {
        btScalar energy = 0;
        for (const auto& body : bodies) {
            const auto begin = state.velocity.begin() + body.owner.offset;
            energy += body.motion.kineticEnergy(JointVector(begin, begin + body.owner.count));
        }
        for (const auto& anchor : rigidAnchors) {
            energy += anchor.body.getMass() * components(state.velocity, anchor.offset).length2() / 2;
        }
        if (floating) {
            floating->evaluate(*state.floating);
            energy += floating->mechanicalEnergy();
        }
        return energy;
    }

    std::optional<FloatingTravel> floatingTravel(const State& initial, const State& end) {
        if (!floating) {
            return std::nullopt;
        }
        auto displacement = end.floating->coordinates;
        add(displacement, initial.floating->coordinates, -1);
        return FloatingTravel{&floating->owner(), floating->momentumAtInitialPose(*end.floating),
                              std::move(displacement)};
    }

    std::vector<RigidTravel> rigidTravel(const State& initial, const State& end, const JointVector& impulse) const {
        std::vector<RigidTravel> travel;
        travel.reserve(rigidAnchors.size());
        for (const auto& anchor : rigidAnchors) {
            const auto start = components(initial.position, anchor.offset);
            const auto displacement = components(end.position, anchor.offset) - start;
            travel.push_back({&anchor.body, components(impulse, anchor.offset), displacement});
        }
        return travel;
    }

    btScalar externalWork(const State& initial, const State& end) const {
        btScalar work = 0;
        for (const auto& body : bodies) {
            const auto from = initial.position.begin() + body.owner.offset;
            const auto to = end.position.begin() + body.owner.offset;
            work += body.motion.externalWork({JointVector(from, from + body.owner.count), {}},
                                             {JointVector(to, to + body.owner.count), {}});
        }
        for (const auto& anchor : rigidAnchors) {
            const auto displacement = components(end.position, anchor.offset) - components(initial.position, anchor.offset);
            work += anchor.externalForce.dot(displacement);
        }
        return work;
    }

    JointVector attachmentImpulse(const JointVector& efforts) const {
        JointVector result(dofs);
        for (size_t i = 0; i < rows.size(); ++i) {
            add(result, rows[i].direction, efforts[i]);
        }
        return result;
    }

    std::vector<std::vector<btScalar>> feedback(const JointVector& efforts) const {
        std::vector<std::vector<btScalar>> result;
        result.reserve(constraints.size());
        for (const auto* constraint : constraints) {
            result.emplace_back(constraint->getNumRows());
        }
        for (size_t i = 0; i < rows.size(); ++i) {
            const auto& row = rows[i];
            if (row.capture && btFabs(efforts[i]) > constraints[row.constraint]->getMaxAppliedImpulse()) {
                throw std::domain_error("Deforming fold exceeds capture impulse bound");
            }
            // FiniteCapture rows use the negative world axes on owner A.
            result[row.constraint][row.axis] = row.capture ? -efforts[i] : efforts[i];
        }
        return result;
    }

    // A linear phase has an affine first-order system. Compute the Taylor
    // coefficients in normalized time s=t/seconds. The tail is bounded by
    // the infinity norm in (position, seconds*velocity) coordinates.
    std::optional<FreeInterval> freePath(const State& initial, btScalar seconds) {
        if (floating) {
            return std::nullopt; // the nonlinear free phase uses stage forces
        }
        if (!hasAttachments()) {
            return FreeInterval{{bodies.front().motion.freePath(initial, seconds), std::nullopt}, {}, 0};
        }
        constexpr int degree = 18;
        const auto ratio = btMax(btScalar(1), seconds * (seconds * stiffnessNorm + dampingNorm)) / (degree + 1);
        if (!(ratio < 1)) {
            return std::nullopt;
        }
        std::vector<State> coefficients{initial};
        std::vector<JointVector> forceCoefficients;
        coefficients.reserve(degree + 1);
        forceCoefficients.reserve(degree + 1);
        const auto external = externalAcceleration();
        State end = initial;
        for (int order = 0; order < degree; ++order) {
            const auto& coefficient = coefficients.back();
            auto force = forces(coefficient, order != 0, false);
            auto rateChange = acceleration(force.load);
            if (order == 0) {
                add(rateChange, external, 1);
            }
            const auto scale = seconds / (order + 1);
            State next{{JointVector(dofs), JointVector(dofs)}, std::nullopt};
            add(next.position, coefficient.velocity, scale);
            add(next.velocity, rateChange, scale);
            add(end.position, next.position, 1);
            add(end.velocity, next.velocity, 1);
            coefficients.push_back(std::move(next));
            forceCoefficients.push_back(std::move(force.efforts));
        }
        btScalar size = 0;
        const auto& last = coefficients.back();
        for (size_t i = 0; i < dofs; ++i) {
            size = btMax(size, btMax(btFabs(last.position[i]), seconds * btFabs(last.velocity[i])));
        }
        const auto remainder = size * ratio / (1 - ratio);
        constexpr btScalar positionRoundoff = 1e-12; // metres
        constexpr btScalar velocityRoundoff = 1e-10; // m/s
        if (!(remainder <= btMin(positionRoundoff, seconds * velocityRoundoff))) {
            return std::nullopt;
        }
        forceCoefficients.push_back(forces(last, true, false).efforts);
        JointVector impulses(rows.size());
        btScalar work = 0;
        for (size_t i = 0; i < rows.size(); ++i) {
            const auto& row = rows[i];
            btScalar forceBound = 0;
            for (int order = 0; order <= degree; ++order) {
                const auto force = forceCoefficients[order][i];
                forceBound += btFabs(force);
                impulses[i] += force * seconds / (order + 1);
                for (int rate = 0; rate <= degree; ++rate) {
                    work += force * dot(row.direction, coefficients[rate].velocity) * seconds / (order + rate + 1);
                }
            }
            btScalar rowNorm = 0;
            for (const auto component : row.direction) {
                rowNorm += btFabs(component);
            }
            forceBound += rowNorm * (row.stiffness + row.damping / seconds) * remainder;
            if (!(forceBound <= row.forceLimit)) {
                return std::nullopt; // the affine phase requires an unchanged spring branch
            }
        }
        return FreeInterval{std::move(end), std::move(impulses), work};
    }
};

} // namespace material_surface
