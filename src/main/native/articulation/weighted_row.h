// Generic single-tree generalized constraint row and stock 1-DOF joint limit for
// articulated vehicles (plan R1, 2026-11-30; revolute support added 2026-12-02 for
// turret/cradle servos).
//
// Two classes live here:
// 1. SimpleJointLimit: stock btMultiBodyJointLimitConstraint on a prismatic (m) or
//    revolute (rad) joint with tree-wide island resolution, without
//    SweptPrismaticLimit's dense coupled-travel hook.
// 2. WeightedRow: one mutable row on a single btMultiBody, updated on the physics
//    thread before a step. Supports either a joint-space linear combination (e.g.
//    belt-length coupling across prismatic wheels) or a point-weighted world-space
//    linear combination (e.g. a terrain crest shared by adjacent wheels or a guide).
#pragma once

#include <cmath>
#include <memory>
#include <algorithm>
#include <stdexcept>
#include <vector>

#include "BulletDynamics/ConstraintSolver/btContactSolverInfo.h"
#include "BulletDynamics/Featherstone/btMultiBody.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraint.h"
#include "BulletDynamics/Featherstone/btMultiBodyJointLimitConstraint.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "tree_island.h"

/**
 * Stock Featherstone limit on one 1-DOF joint. The upstream constraint already handles
 * ePrismatic (axis bottom vector, metres) and eRevolute (axis top vector, radians); this subclass only validates the interval and resolves the whole-tree island.
 * Impulse bounds are N*s for prismatic and N*m*s for revolute joints.
 */
class SimpleJointLimit final : public btMultiBodyJointLimitConstraint {
public:
    SimpleJointLimit(btMultiBody* body, int link, btScalar lower, btScalar upper)
        : btMultiBodyJointLimitConstraint(body, link, lower, upper) {
        if (!body || link < 0 || link >= body->getNumLinks() || !isSupportedJoint(body->getLink(link).m_jointType) ||
            !std::isfinite(double(lower)) || !std::isfinite(double(upper)) || !(lower < upper)) {
            throw std::invalid_argument("Simple joint limit requires an ordered prismatic or revolute interval");
        }
    }

    static bool isSupportedJoint(btMultibodyLink::eFeatherstoneJointType type) {
        return type == btMultibodyLink::ePrismatic || type == btMultibodyLink::eRevolute;
    }

    int getIslandIdA() const override {
        return articulation::treeIsland(btMultiBodyJointLimitConstraint::getIslandIdA(), m_bodyA);
    }

    int getIslandIdB() const override {
        return articulation::treeIsland(btMultiBodyJointLimitConstraint::getIslandIdB(), m_bodyB);
    }
};

// Pre-2026-12-02 name; every existing prismatic call site keeps compiling.
using SimplePrismaticLimit = SimpleJointLimit;

class WeightedRow final : public btMultiBodyConstraint {
public:
    explicit WeightedRow(btMultiBody* body)
        : btMultiBodyConstraint(body, nullptr, -1, -1, 1, true, MULTIBODY_CONSTRAINT_1DOF_JOINT_MOTOR) {
        if (!body) {
            throw std::invalid_argument("WeightedRow requires a live multibody");
        }
        finalizeMultiDof();
        internalSetAppliedImpulse(0, 0);
    }

    void finalizeMultiDof() override {
        allocateJacobiansMultiDof();
        m_numDofsFinalized = m_jacSizeBoth;
    }

    int getIslandIdA() const override {
        const auto* base = m_bodyA ? m_bodyA->getBaseCollider() : nullptr;
        const int baseTag = base ? base->getIslandTag() : -1;
        return articulation::treeIsland(baseTag, m_bodyA);
    }

    int getIslandIdB() const override {
        return -1;
    }

    void debugDraw(class btIDebugDraw*) override {}

    // Rows can be retired independently. A retired group leaves its tangents
    // disabled, and cannot be mistaken for a new group at a recycled address.
    struct Group {
        std::vector<int> links;
        btScalar budget = 0;
        btScalar longitudinal = 0;
        btScalar lateral = 0;
        btVector3 passiveAxle{0, 0, 0};
        btScalar minUp = 0;
        btScalar wallFriction = 0;
        // 0 = bilateral [-bound, +bound]; +1/-1 = active unilateral drive along
        // +/- forward tangent with reverse bound capped at rollingRatio * normal.
        int driveSign = 0;
        btScalar rollingRatio = btScalar(0.03);
    };
    enum class Role { None, Normal, Compliant, Forward, Lateral };
    struct Pair {
        std::weak_ptr<Group> owner;
    };
    std::shared_ptr<Group> group;
    std::shared_ptr<Pair> contact;
    Role role = Role::None;

    void configureGroup(const int* links, int count, double budget, double longitudinal, double lateral) {
        if (active || contact || !std::isfinite(budget) || budget < 0 ||
            !std::isfinite(longitudinal) || longitudinal < 0 || !std::isfinite(lateral) || lateral <= 0) {
            throw std::invalid_argument("Invalid contact group or friction parameters");
        }
        for (int i = 0; i < count; ++i) {
            if (links[i] < 0 || links[i] >= m_bodyA->getNumLinks()) {
                throw std::invalid_argument("Contact group link outside tree");
            }
        }
        if (!group) group = std::make_shared<Group>();
        group->links.clear();
        if (count) group->links.assign(links, links + count);
        group->budget = budget;
        group->longitudinal = longitudinal;
        group->lateral = lateral;
    }

    void setDriveDirection(int sign, double rolling) {
        if (!group || (sign != -1 && sign != 0 && sign != 1) ||
            !std::isfinite(rolling) || rolling < 0.0) {
            throw std::invalid_argument("Invalid contact group drive direction");
        }
        group->driveSign = sign;
        group->rollingRatio = btScalar(rolling);
    }

    void bindPair(WeightedRow& normal, WeightedRow* compliant, WeightedRow& forward, WeightedRow& lateral) {
        if (!group || &normal == &forward || &normal == &lateral || &forward == &lateral ||
            compliant == &normal || compliant == &forward || compliant == &lateral) {
            throw std::invalid_argument("Contact requires a group and distinct rows");
        }
        for (auto* row : {&normal, compliant, &forward, &lateral}) {
            if (row && (row->m_bodyA != m_bodyA || row->contact || row->group)) {
                throw std::invalid_argument("Contact requires unbound rows on one tree");
            }
        }
        auto pair = std::make_shared<Pair>();
        pair->owner = group;
        normal.contact = pair;
        normal.role = Role::Normal;
        if (compliant) {
            compliant->contact = pair;
            compliant->role = Role::Compliant;
        }
        forward.contact = pair;
        forward.role = Role::Forward;
        lateral.contact = pair;
        lateral.role = Role::Lateral;
    }

    void deactivate() {
        active = false;
        internalSetAppliedImpulse(0, 0);
    }

    /**
     * Configure a joint-space row `J[6 + dofOffset(link_k)] = weight_k`.
     * Units: gap in the same units as `J * q`, stiffness in force/unit,
     * damping in force*s/unit, impulse bounds in N*s, desiredVelocity in unit/s.
     */
    void configureJoint(const int* links, const double* weights, int count,
                        double gapValue, double stiffnessValue, double dampingValue,
                        double lowerValue, double upperValue, double velocityValue) {
        validateScalars(gapValue, stiffnessValue, dampingValue, lowerValue, upperValue, velocityValue);
        if (count <= 0) {
            throw std::invalid_argument("Joint weighted row requires at least one entry");
        }
        if (group || contact) throw std::invalid_argument("Contact rows require world points");
        jointLinks.resize(count);
        jointWeights.resize(count);
        for (int i = 0; i < count; ++i) {
            const int link = links[i];
            if (link < 0 || link >= m_bodyA->getNumLinks() || m_bodyA->getLink(link).m_dofCount < 1) {
                throw std::invalid_argument("Joint weighted row link is out of range or has no DOF");
            }
            if (!std::isfinite(weights[i])) {
                throw std::invalid_argument("Nonfinite joint weight");
            }
            jointLinks[i] = link;
            jointWeights[i] = btScalar(weights[i]);
        }
        mode = Mode::Joint;
        gap = btScalar(gapValue);
        stiffness = btScalar(stiffnessValue);
        damping = btScalar(dampingValue);
        lowerImpulse = btScalar(lowerValue);
        upperImpulse = btScalar(upperValue);
        desiredVelocity = btScalar(velocityValue);
        active = true;
    }

    /**
     * Configure a world-space point-weighted row:
     * `J = sum_k weight_k * fillContactJacobianMultiDof(link_k, point_k, direction)`.
     * Link `-1` refers to the floating/fixed base.
     */
    void configurePoints(const int* links, const double* pointsWorld, const double* weights, int count,
                         const btVector3& directionWorld, double gapValue, double stiffnessValue,
                         double dampingValue, double lowerValue, double upperValue, double velocityValue) {
        validateScalars(gapValue, stiffnessValue, dampingValue, lowerValue, upperValue, velocityValue);
        if (count <= 0) {
            throw std::invalid_argument("Point weighted row requires at least one entry");
        }
        if (!std::isfinite(double(directionWorld.x())) || !std::isfinite(double(directionWorld.y())) ||
            !std::isfinite(double(directionWorld.z())) || directionWorld.length2() <= btScalar(1e-18)) {
            throw std::invalid_argument("Point weighted row requires a finite nonzero world direction");
        }
        if (group) throw std::invalid_argument("A contact group cannot emit a point row");
        if ((role == Role::Normal || role == Role::Compliant) && lowerValue < 0) {
            throw std::invalid_argument("Contact normals must be unilateral");
        }
        pointLinks.resize(count);
        pointPositions.resize(count);
        pointWeights.resize(count);
        for (int i = 0; i < count; ++i) {
            const int link = links[i];
            if (link < -1 || link >= m_bodyA->getNumLinks()) {
                throw std::invalid_argument("Point weighted row link is out of range");
            }
            const double px = pointsWorld[i * 3 + 0];
            const double py = pointsWorld[i * 3 + 1];
            const double pz = pointsWorld[i * 3 + 2];
            if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz) || !std::isfinite(weights[i])) {
                throw std::invalid_argument("Nonfinite point weighted row entry");
            }
            pointLinks[i] = link;
            pointPositions[i] = btVector3(btScalar(px), btScalar(py), btScalar(pz));
            pointWeights[i] = btScalar(weights[i]);
        }
        mode = Mode::Points;
        pointDirection = directionWorld;
        gap = btScalar(gapValue);
        stiffness = btScalar(stiffnessValue);
        damping = btScalar(dampingValue);
        lowerImpulse = btScalar(lowerValue);
        upperImpulse = btScalar(upperValue);
        desiredVelocity = btScalar(velocityValue);
        active = true;
    }

    void createConstraintRows(btMultiBodyConstraintArray& rows, btMultiBodyJacobianData& data,
                              const btContactSolverInfo& info) override {
        if (!active || (contact && contact->owner.expired() &&
                (role == Role::Forward || role == Role::Lateral))) {
            internalSetAppliedImpulse(0, 0);
            return;
        }
        if (m_numDofsFinalized != m_jacSizeBoth) {
            finalizeMultiDof();
        }
        const int ndof = m_bodyA->getNumDofs() + 6;
        jacobian.assign(ndof, btScalar(0));
        if (mode == Mode::Joint) {
            for (size_t i = 0; i < jointLinks.size(); ++i) {
                const int dof = 6 + m_bodyA->getLink(jointLinks[i]).m_dofOffset;
                jacobian[dof] += jointWeights[i];
            }
        } else {
            scratchJacobian.resize(ndof);
            for (size_t i = 0; i < pointLinks.size(); ++i) {
                m_bodyA->fillContactJacobianMultiDof(
                    pointLinks[i], pointPositions[i], pointDirection,
                    scratchJacobian.data(), data.scratch_r, data.scratch_v, data.scratch_m);
                const btScalar weight = pointWeights[i];
                for (int dof = 0; dof < ndof; ++dof) {
                    jacobian[dof] += weight * scratchJacobian[dof];
                }
            }
        }
        btScalar norm2 = 0;
        for (int dof = 0; dof < ndof; ++dof) {
            norm2 += jacobian[dof] * jacobian[dof];
        }
        if (!(norm2 > btScalar(1e-24))) {
            internalSetAppliedImpulse(0, 0);
            return;
        }
        const btScalar dt = info.m_timeStep;
        if (!(dt > btScalar(0))) {
            internalSetAppliedImpulse(0, 0);
            return;
        }

        auto& row = rows.expandNonInitializing();
        // Initialize fixed-body slots before fillMultiBodyConstraint reads m_solverBodyIdB.
        row.m_solverBodyIdA = data.m_fixedBodyId;
        row.m_solverBodyIdB = data.m_fixedBodyId;
        row.m_orgConstraint = this;
        row.m_orgDofIndex = 0;
        const btVector3 zero(0, 0, 0);
        const btScalar relVel = fillMultiBodyConstraint(
            row, data, jacobian.data(), nullptr,
            zero, zero, zero, zero, btScalar(0), info,
            lowerImpulse, upperImpulse, false, btScalar(1), false, btScalar(0));

        const btScalar kinetic = row.m_jacDiagABInv > btScalar(0)
            ? btScalar(1) / row.m_jacDiagABInv
            : btScalar(0);
        btScalar compliance = 0;
        btScalar target = desiredVelocity;
        if (stiffness > btScalar(0)) {
            const btScalar denominator = damping + dt * stiffness;
            if (!(denominator > btScalar(0))) {
                rows.pop_back();
                internalSetAppliedImpulse(0, 0);
                return;
            }
            compliance = btScalar(1) / (dt * denominator);
            target = (lowerImpulse >= btScalar(0) && gap >= btScalar(0))
                ? (desiredVelocity - gap / dt)
                : (desiredVelocity - stiffness * gap / denominator);
        } else if (lowerImpulse >= btScalar(0)) {
            target = gap >= btScalar(0)
                ? (desiredVelocity - gap / dt)
                : (desiredVelocity - gap * info.m_erp / dt);
        }
        const btScalar total = kinetic + compliance;
        if (!(total > btScalar(1e-24))) {
            rows.pop_back();
            internalSetAppliedImpulse(0, 0);
            return;
        }
        row.m_jacDiagABInv = btScalar(1) / total;
        row.m_rhs = (target - relVel) * row.m_jacDiagABInv;
        row.m_rhsPenetration = btScalar(0);
        row.m_cfm = compliance * row.m_jacDiagABInv;
    }

private:
    enum class Mode { Joint, Points };

    static void validateScalars(double gapValue, double stiffnessValue, double dampingValue,
                                double lowerValue, double upperValue, double velocityValue) {
        if (!std::isfinite(gapValue) || !std::isfinite(stiffnessValue) || !std::isfinite(dampingValue) ||
            !std::isfinite(lowerValue) || !std::isfinite(upperValue) || !std::isfinite(velocityValue) ||
            stiffnessValue < 0.0 || dampingValue < 0.0 || lowerValue > upperValue) {
            throw std::invalid_argument("Invalid WeightedRow parameters");
        }
    }

    bool active = false;
    Mode mode = Mode::Joint;
    std::vector<int> jointLinks;
    std::vector<btScalar> jointWeights;
    std::vector<int> pointLinks;
    std::vector<btVector3> pointPositions;
    std::vector<btScalar> pointWeights;
    btVector3 pointDirection = btVector3(0, 1, 0);
    btScalar gap = 0;
    btScalar stiffness = 0;
    btScalar damping = 0;
    btScalar lowerImpulse = 0;
    btScalar upperImpulse = 0;
    btScalar desiredVelocity = 0;
    std::vector<btScalar> jacobian;
    std::vector<btScalar> scratchJacobian;
};
