#pragma once

#include "BulletDynamics/Dynamics/btRigidBody.h"
#include "flat_fold_geometry.h"
#include "fold_supported_remainder.h"
#include "material_impulse_history.h"

namespace material_surface {

inline const btBoxShape* frictionlessFoldBox(const btRigidBody& box,
        const std::vector<btMultiBodyLinkCollider*>& carriers) {
    const auto* shape = dynamic_cast<const btBoxShape*>(box.getCollisionShape());
    if (!shape || shape->getMargin() != 0 || !box.isActive() || !(box.getInvMass() > 0) ||
        box.getLinearFactor() != btVector3(1, 1, 1) || box.getLinearDamping() != 0 ||
        box.getCcdSquareMotionThreshold() != 0 ||
        (box.getCollisionFlags() & btCollisionObject::CF_HAS_CONTACT_STIFFNESS_DAMPING)) {
        return nullptr;
    }
    for (const auto* carrier : carriers) {
        if (carrier->getFriction() * box.getFriction() || carrier->getRestitution() * box.getRestitution() ||
            (carrier->getCollisionFlags() & btCollisionObject::CF_HAS_CONTACT_STIFFNESS_DAMPING)) {
            return nullptr;
        }
    }
    return shape;
}

// The outer ends of a straight guided fold have one common normal rate.
// Motion of the internal cut changes the contact patches but leaves the
// union's footprint fixed. Both patches therefore have the same normal row.
class FlatFoldImpact {
public:
    struct Result {
        std::array<btScalar, 2> travel;
        std::array<btScalar, 2> impulse;
        btVector3 rigidDisplacement;
        btVector3 rigidVelocityChange;
        std::vector<MaterialImpulse> witnesses;
        std::vector<const btCollisionObject*> supports;
        btVector3 rigidAngularChange{0, 0, 0};
        std::optional<btQuaternion> rigidEndRotation;
    };

    static std::optional<Result> prepare(const btMultiBody& tree, const btVector3& gravity,
            const std::vector<btMultiBodyLinkCollider*>& carriers, const std::vector<SpanHull*>& hulls,
            const btRigidBody& box, btScalar seconds) {
        if (!FlatFoldFootprint::supports(tree) || !box.getAngularFactor().isZero() ||
            !box.getAngularVelocity().isZero() || !box.getTotalTorque().isZero() ||
            !frictionlessFoldBox(box, carriers)) {
            return std::nullopt;
        }
        FlatFoldImpact step(tree, gravity, carriers, hulls, box);
        return step.solve(seconds);
    }

private:
    using State = PrismaticFoldMotion::State;

    struct Remainder {
        State start;
        std::array<btScalar, 2> acceleration;
        btScalar seconds;
        btScalar normalForce;

        State at(btScalar time) const {
            auto state = start;
            for (size_t axis = 0; axis < acceleration.size(); ++axis) {
                state.position[axis] += time * (start.velocity[axis] + time * acceleration[axis] / 2);
                state.velocity[axis] += time * acceleration[axis];
            }
            return state;
        }
    };

    PrismaticFoldMotion motion;
    const std::vector<btMultiBodyLinkCollider*>& carriers;
    const std::vector<SpanHull*>& hulls;
    const btRigidBody& box;

    FlatFoldImpact(const btMultiBody& tree, const btVector3& gravity,
            const std::vector<btMultiBodyLinkCollider*>& carriers, const std::vector<SpanHull*>& hulls,
            const btRigidBody& box)
        : motion(tree, gravity), carriers(carriers), hulls(hulls), box(box) {}

    void appendWitness(size_t index, const btVector3& witness, const btVector3& normal,
            btScalar impulse, btScalar closingSpeed, Result& result) {
        const auto& map = ContactCollider::installedMap(*carriers[index]);
        const auto frame = map.frame(motion.posedTree(), btTransform::getIdentity());
        result.witnesses.push_back({carriers[index]->m_link, frame.locate(witness), witness, witness,
                normal, impulse * normal, btVector3(0, 0, 0), 0, 0, &box, closingSpeed});
    }

    bool recordImpact(const State& atImpact, const btVector3& boxDisplacement, const btVector3& normal,
            btScalar impulse, btScalar closingSpeed, Result& result) {
        motion.pose(atImpact);
        btCollisionObject detachedBox;
        auto transform = box.getWorldTransform();
        transform.getOrigin() += boxDisplacement;
        detachedBox.setWorldTransform(transform);
        detachedBox.setCollisionShape(const_cast<btCollisionShape*>(box.getCollisionShape()));
        std::array<std::optional<FacePatch>, 2> patches;
        btScalar totalArea = 0;
        for (size_t i = 0; i < hulls.size(); ++i) {
            patches[i] = hulls[i]->faceAt(motion.posedTree(), detachedBox, normal);
            if (patches[i]) {
                totalArea += patches[i]->area;
            }
        }
        if (!(totalArea > 0)) {
            return false;
        }
        for (size_t i = 0; i < carriers.size(); ++i) {
            if (!patches[i]) {
                continue;
            }
            const auto& patch = *patches[i];
            appendWitness(i, patch.center, normal, impulse * patch.area / totalArea, closingSpeed, result);
        }
        result.supports.push_back(&box);
        return true;
    }

    bool recordPressure(const FlatFoldFootprint& strip, const btVertexArray& boxFace, const btVector3& normal,
            const State& initial, const Remainder& remainder, const State& end, Result& result) {
        auto axialMin = boxFace[0].dot(strip.axis);
        auto axialMax = axialMin;
        auto lateralMin = boxFace[0].dot(strip.lateral);
        auto lateralMax = lateralMin;
        for (int i = 0; i < boxFace.size(); ++i) {
            const auto edge = boxFace[(i + 1) % boxFace.size()] - boxFace[i];
            if (!parallelFoldAxis(edge, strip.axis) && !parallelFoldAxis(edge, strip.lateral)) {
                return false;
            }
            const auto x = boxFace[i].dot(strip.axis);
            const auto z = boxFace[i].dot(strip.lateral);
            axialMin = btMin(axialMin, x);
            axialMax = btMax(axialMax, x);
            lateralMin = btMin(lateralMin, z);
            lateralMax = btMax(lateralMax, z);
        }
        const auto halfWidth = hulls[0]->sectionHalfWidth();
        lateralMin = btMax(lateralMin, -halfWidth);
        lateralMax = btMin(lateralMax, halfWidth);
        if (!(lateralMax > lateralMin && btMin(axialMax, strip.length) > btMax(axialMin, btScalar(0)))) {
            return false;
        }

        // The clipped width is constant. Integrate each span's fraction
        // of the total pressure, splitting when the fold crosses a box edge.
        const auto atImpact = strip.fold + strip.orientation * (remainder.start.position[1] - initial.position[1]);
        SupportedRemainder loads{};
        loads.rate = strip.orientation * end.velocity[1];
        integrateStripLoads(loads, 0, strip.length, atImpact, strip.orientation * remainder.start.velocity[1],
                            axialMin, axialMax, 0, remainder.normalForce, 0, remainder.seconds);
        const auto origin = strip.origin - hulls[0]->sectionHalfHeight() * normal
                          + (lateralMin + lateralMax) / 2 * strip.lateral;
        const std::array<size_t, 2> indices{strip.leftCarrier, 1 - strip.leftCarrier};
        for (const auto& sample : loads.samples) {
            const auto state = remainder.at(sample.time);
            motion.pose(state);
            const auto displacedOrigin = origin + (state.position[0] - initial.position[0]) * motion.axes()[0];
            for (size_t i = 0; i < indices.size(); ++i) {
                const auto& load = sample.loads[i];
                if (load.normal > 0) {
                    appendWitness(indices[i], displacedOrigin + load.witness * strip.axis, normal,
                                  load.normal, 0, result);
                }
            }
        }
        return true;
    }

    std::optional<Result> solve(btScalar seconds) {
        const auto initial = motion.initial();
        const auto strip = FlatFoldFootprint::measure(motion, initial, carriers, hulls, seconds);
        if (!strip) {
            return std::nullopt;
        }
        const auto& guideNormal = motion.axes()[0];
        const auto relativeOrigin = strip->origin - box.getWorldTransform().getOrigin();
        const auto sign = relativeOrigin.dot(guideNormal) > 0 ? btScalar(1) : btScalar(-1);
        const auto normal = sign * guideNormal;
        const auto face = contactQuad(box, normal, strip->origin, true);
        const auto boxAcceleration = box.getGravity() + box.getInvMass() * box.getTotalForce();
        const auto& boxVelocity = box.getLinearVelocity();
        if (face.size() != 4 || !parallelFoldAxis(boxVelocity, normal) || !parallelFoldAxis(boxAcceleration, normal)) {
            return std::nullopt;
        }
        const auto gap = -normal.dot(face[0]) - hulls[0]->sectionHalfHeight();
        const auto relativeSpeed = sign * initial.velocity[0] - normal.dot(boxVelocity);
        const auto& stripAcceleration = motion.gravityAndForceAcceleration();
        const auto relativeAcceleration = sign * stripAcceleration[0] - normal.dot(boxAcceleration);
        const auto time = flatFoldImpactTime(gap, relativeSpeed, relativeAcceleration, seconds);
        if (!time) {
            return std::nullopt;
        }
        const auto tail = seconds - *time;

        auto atImpact = motion.freePath(initial, *time);
        const auto boxVelocityAtImpact = boxVelocity + *time * boxAcceleration;
        const auto closingSpeed = normal.dot(boxVelocityAtImpact) - sign * atImpact.velocity[0];
        const auto response = motion.acceleration({sign, 0});
        const auto mobility = sign * response[0] + box.getInvMass();
        if (!(closingSpeed > 0) || !(mobility > 0) || btFabs(response[1]) > contactAxisRoundoff * mobility) {
            return std::nullopt;
        }
        const auto impulse = closingSpeed / mobility;
        atImpact.velocity[0] += impulse * response[0];
        atImpact.velocity[1] += impulse * response[1];
        const auto pressure = btMax(btScalar(0), -relativeAcceleration / mobility);
        const Remainder remainder{atImpact,
                {stripAcceleration[0] + pressure * response[0], stripAcceleration[1] + pressure * response[1]},
                tail, pressure};
        const auto end = remainder.at(tail);
        const auto totalImpulse = impulse + pressure * tail;
        const auto boxResponse = -box.getInvMass() * normal;
        const auto boxVelocityChange = totalImpulse * boxResponse;
        const auto boxDisplacement = seconds * (boxVelocity + seconds * boxAcceleration / 2)
                                   + tail * (impulse + pressure * tail / 2) * boxResponse;
        const auto boxEndVelocity = boxVelocity + seconds * boxAcceleration + boxVelocityChange;
        const auto energyChange = motion.kineticEnergy(end.velocity) - motion.kineticEnergy(initial.velocity)
                                + box.getMass() * (boxEndVelocity.length2() - boxVelocity.length2()) / 2;
        const auto externalWork = motion.externalWork(initial, end) + box.getMass() * boxAcceleration.dot(boxDisplacement);
        const auto impactWork = -closingSpeed * impulse / 2;
        const auto normalTravel = sign * (end.position[0] - initial.position[0]);
        if (!std::isfinite(energyChange) || !std::isfinite(externalWork) ||
            btFabs(energyChange - externalWork - impactWork) > 1e-6 ||
            gap + normalTravel - normal.dot(boxDisplacement) < -contactPlaneRoundoff) {
            return std::nullopt;
        }
        Result result{{end.position[0] - initial.position[0], end.position[1] - initial.position[1]},
                {sign * totalImpulse, 0}, boxDisplacement, boxVelocityChange, {}, {}};
        const auto boxImpactTravel = *time * (boxVelocity + *time * boxAcceleration / 2);
        if (!recordImpact(atImpact, boxImpactTravel, normal, impulse, closingSpeed, result)) {
            return std::nullopt;
        }
        if (pressure > 0 && tail > 0 && !recordPressure(*strip, face, normal, initial, remainder, end, result)) {
            return std::nullopt;
        }
        return result;
    }
};

} // namespace material_surface
