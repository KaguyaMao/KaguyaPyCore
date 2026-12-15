#pragma once

#ifdef ARTICULATION_LEGACY_D7
#include "material_install_scope.h"
#endif

#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraintSolver.h"
#include "coupled_contact_solver.h"
#include "contact_step.h"
#include "deforming_ridge_step.h"
#include "flat_fold_impact.h"
#include "flat_fold_pair_impact.h"
#include "inertia_snapshot.h"
#include "material_impulse_history.h"
#include "material_island_step.h"
#include "material_box_face_contacts.h"
#include "material_contact_prediction.h"
#include "material_witness_normalization.h"
#include "material_span_hull.h"
#include "phase_constraint_copy.h"
#include "rotating_fold_impact.h"
#include "translation_fold_step.h"
#include <cstdlib>
#include <numeric>
#include <unordered_map>
#include <unordered_set>

namespace material_surface {

// Validate all reciprocal fold pairs before stepping the live world. During
// the detached solve all articulated participants share Bullet's contact rows.
// The shapes are borrowed read-only; trial state and manifolds are private.
class FoldPairStep final : private btActionInterface {
    btMultiBodyDynamicsWorld& world;
    btMultiBody& tree;
    std::vector<btMultiBodyLinkCollider*> carriers;
    std::vector<SpanHull*> hulls;
    std::vector<btMultiBodyLinkCollider*> ordinaryColliders;
    std::vector<const btCollisionObject*> terrain;
    std::unordered_set<const btCollisionObject*> independentRigidBodies;
    std::vector<const btRigidBody*> responsiveRigidBodies;
    SpanHull::TransferredSupports phaseSupports;
    std::vector<btMultiBodyConstraint*> constraints;
    std::vector<std::vector<btScalar>> constraintImpulses;
    std::vector<btTypedConstraint*> rigidJoints;
    std::vector<RigidJointResult> rigidJointResults;
    std::vector<MaterialTreeLoad> loads;
    TrialRigidResponses rigidResponses;
    RigidPhaseMotions rigidMotions;
    std::vector<std::vector<MaterialImpulse>> contactImpulses; // same owner order as loads
    struct CachedPoint {
        const btCollisionObject* first;
        const btCollisionObject* second;
        btManifoldPoint witness;
    };
    std::vector<CachedPoint> solvedWitnesses;
    std::vector<InstalledPhaseContacts::View> phaseContacts;
    // Solved contacts of pairs that carry a loaded predicted point, published through the phase
    // channel after the private trial (decision D8-A); one vector per trial tree.
    std::vector<std::vector<MaterialImpulse>> predictedPublications;
    InstalledPhaseContacts installedContacts;
    std::vector<std::pair<SweptPrismaticLimit*, SweptPrismaticLimit::StepState>> travelResults;
    bool hasTravelStop = false;
    bool hasStandaloneSpan = false;
    // An interpolated crease has no owner link; the continuous phase steps assume one.
    bool hasInterpolatedCrease = false;
    bool hasContactMotion = false;
    bool shapesInstalled = false;

    FoldPairStep(btMultiBodyDynamicsWorld& world, btMultiBody& tree) : world(world), tree(tree) {}

    bool mayExchangeContact(const btCollisionObject& first, const btCollisionObject& second) const {
        if (&first == &second || !world.getDispatcher()->needsResponse(&first, &second) ||
            !first.checkCollideWith(&second) || !second.checkCollideWith(&first)) {
            return false;
        }
        auto* a = const_cast<btBroadphaseProxy*>(first.getBroadphaseHandle());
        auto* b = const_cast<btBroadphaseProxy*>(second.getBroadphaseHandle());
        return !a || !b || world.getPairCache()->needsBroadphaseCollision(a, b) ||
                          world.getPairCache()->needsBroadphaseCollision(b, a);
    }

    bool hasResponsivePair(btCollisionObject& body) const {
        for (int i = 0; i < world.getNumCollisionObjects(); ++i) {
            if (mayExchangeContact(body, *world.getCollisionObjectArray()[i])) {
                return true;
            }
        }
        return false;
    }

    bool collectSpans() {
        std::unordered_set<const btMultiBodyLinkCollider*> materialCarriers;
        for (int i = 0; i < world.getNumCollisionObjects(); ++i) {
            auto* object = world.getCollisionObjectArray()[i];
            if (object->getRollingFriction() || object->getSpinningFriction()) {
                return false;
            }
            if (auto* carrier = btMultiBodyLinkCollider::upcast(object)) {
                auto* shape = dynamic_cast<MaterialHullOwner*>(carrier->getCollisionShape());
                if (!shape) {
                    if (carrier->getCollisionShape()->getShapeType() != EMPTY_SHAPE_PROXYTYPE) {
                        ordinaryColliders.push_back(carrier);
                    }
                    continue;
                }
                if (!carrier->isActive() || carrier->isStaticOrKinematicObject()) {
                    return false;
                }
                carriers.push_back(carrier);
                hulls.push_back(&shape->spanHull());
                materialCarriers.insert(carrier);
            } else {
                auto* body = btRigidBody::upcast(object);
                if (!body) {
                    return false;
                }
                if (body->isStaticObject() && !body->isKinematicObject() &&
                    body->getLinearVelocity().isZero() && body->getAngularVelocity().isZero()) {
                    terrain.push_back(body);
                } else if (!body->isStaticOrKinematicObject() && body->getBroadphaseHandle()) {
                    if (hasResponsivePair(*body)) {
                        responsiveRigidBodies.push_back(body);
                    } else {
                        independentRigidBodies.insert(body);
                    }
                } else {
                    return false;
                }
            }
        }
        bool hasFoldPair = false;
        for (const auto* carrier : carriers) {
            auto& owner = *carrier->m_multiBody;
            const auto* map = ContactCollider::lookup(owner, carrier->m_link);
            if (!map) {
                return false;
            }
            hasContactMotion |= map->contactMotion().has_value();
            const auto neighbor = map->neighborLink();
            if (neighbor == -2) {
                hasStandaloneSpan = true;
                continue;
            }
            hasInterpolatedCrease |= map->hasInterpolatedCrease();
            if (neighbor < -1 || neighbor == carrier->m_link) {
                return false;
            }
            const auto* other = neighbor < 0 ? owner.getBaseCollider() : owner.getLinkCollider(neighbor);
            if (!materialCarriers.count(other)) {
                return false;
            }
            const auto* peer = ContactCollider::lookup(*carrier->m_multiBody, neighbor);
            if (!peer || peer->neighborLink() != carrier->m_link) {
                return false;
            }
            hasFoldPair = true;
        }
        return hasFoldPair;
    }

    bool collectParticipants() {
        for (int i = 0; i < world.getNumMultibodies(); ++i) {
            auto& body = *world.getMultiBody(i);
            if (body.getCanSleep() || !body.isAwake() || body.isUsingRK4Integration() ||
                body.isUsingGlobalVelocities() || body.isPosUpdated() || body.internalNeedsJointFeedback()) {
                return false;
            }
            bool admitted = false;
            for (int link = -1; link < body.getNumLinks(); ++link) {
                const auto* collider = link < 0 ? body.getBaseCollider() : body.getLinkCollider(link);
                if (collider) {
                    if (!collider->getBroadphaseHandle() || !collider->isActive()) {
                        return false;
                    }
                    admitted |= !collider->isStaticOrKinematicObject();
                }
            }
            if (!admitted) {
                return false;
            }
            loads.emplace_back(body);
        }
        for (int i = 0; i < world.getNumMultiBodyConstraints(); ++i) {
            auto* constraint = world.getMultiBodyConstraint(i);
            const auto* capture = dynamic_cast<const FiniteCapture*>(constraint);
            const auto* stop = dynamic_cast<const SweptPrismaticLimit*>(constraint);
            hasTravelStop |= stop != nullptr;
            if (!capture && !stop && !dynamic_cast<const ImplicitSpring*>(constraint)) {
                return false;
            }
            if (capture && !constraint->getMultiBodyB()) {
                auto* anchor = capture->rigidB();
                if (!anchor || !anchor->getBroadphaseHandle() ||
                    world.getCollisionObjectArray().findLinearSearch(anchor) == world.getNumCollisionObjects()) {
                    return false;
                }
                if (!anchor->isStaticObject()) {
                    // A finite capture transfers load even with all contact pairs masked.
                    independentRigidBodies.erase(anchor);
                }
            }
            constraints.push_back(constraint);
        }
        return collectRigidJoints();
    }

    bool collectRigidJoints() {
        if (world.getNumConstraints() == 0) {
            return true;
        }
        std::unordered_multimap<const btRigidBody*, btTypedConstraint*> incident;
        std::vector<const btRigidBody*> connectedBodies;
        for (int i = 0; i < world.getNumConstraints(); ++i) {
            auto* joint = world.getConstraint(i);
            if (!joint->isEnabled()) {
                continue;
            }
            for (const auto* body : {&joint->getRigidBodyA(), &joint->getRigidBodyB()}) {
                if (!body->isStaticObject()) {
                    incident.emplace(body, joint);
                    if (!independentRigidBodies.count(body)) {
                        connectedBodies.push_back(body);
                    }
                }
            }
        }
        // A stationary support cannot transmit a change in velocity between
        // its attached bodies. Follow all joints through moving bodies.
        std::unordered_set<btTypedConstraint*> connected;
        for (size_t i = 0; i < connectedBodies.size(); ++i) {
            const auto [begin, end] = incident.equal_range(connectedBodies[i]);
            for (auto it = begin; it != end; ++it) {
                auto* joint = it->second;
                if (connected.insert(joint).second) {
                    for (const auto* body : {&joint->getRigidBodyA(), &joint->getRigidBodyB()}) {
                        if (independentRigidBodies.erase(body)) {
                            connectedBodies.push_back(body);
                        }
                    }
                }
            }
        }
        for (int i = 0; i < world.getNumConstraints(); ++i) {
            auto* joint = world.getConstraint(i);
            if (!connected.count(joint)) {
                continue;
            }
            if (!dynamic_cast<btGeneric6DofSpring2Constraint*>(joint) ||
                !joint->getRigidBodyA().getBroadphaseHandle() || !joint->getRigidBodyB().getBroadphaseHandle() ||
                joint->getOverrideNumSolverIterations() > world.getSolverInfo().m_numIterations) {
                return false;
            }
            rigidJoints.push_back(joint);
        }
        return true;
    }

    struct PhaseIsland {
        FoldPhaseParticipants participants;
        std::vector<size_t> constraintIndices;
        std::vector<btMultiBodyLinkCollider*> carriers;
        std::vector<SpanHull*> hulls;
    };

    std::vector<PhaseIsland> phaseIslands() const {
        std::vector<size_t> parent(loads.size());
        std::iota(parent.begin(), parent.end(), 0);
        const auto root = [&](size_t index) {
            while (parent[index] != index) {
                index = parent[index];
            }
            return index;
        };
        std::unordered_map<const btRigidBody*, size_t> anchorOwner;
        for (auto* constraint : constraints) {
            const auto a = loadIndex(constraint->getMultiBodyA());
            if (const auto* b = constraint->getMultiBodyB()) {
                parent[root(a)] = root(loadIndex(b));
            } else if (const auto* capture = dynamic_cast<const FiniteCapture*>(constraint)) {
                const auto match = anchorOwner.try_emplace(capture->rigidB(), a).first;
                parent[root(a)] = root(match->second);
            }
        }

        std::vector<size_t> carrierRoots;
        carrierRoots.reserve(carriers.size());
        for (const auto* carrier : carriers) {
            carrierRoots.push_back(root(loadIndex(carrier->m_multiBody)));
        }
        for (size_t i = 0; i < carriers.size(); ++i) {
            for (size_t j = 0; j < i; ++j) {
                // Collision filtering proves isolation for the whole step.
                // Currently disjoint broadphase bounds cannot establish it.
                if (carrierRoots[i] != carrierRoots[j] && mayExchangeContact(*carriers[i], *carriers[j])) {
                    return {};
                }
            }
        }

        std::vector<PhaseIsland> islands(loads.size());
        for (size_t i = 0; i < loads.size(); ++i) {
            islands[root(i)].participants.trees.push_back(&loads[i].tree);
        }
        for (size_t i = 0; i < constraints.size(); ++i) {
            auto* row = constraints[i];
            auto& island = islands[root(loadIndex(row->getMultiBodyA()))];
            island.constraintIndices.push_back(i);
            island.participants.constraints.push_back(row);
        }
        for (size_t i = 0; i < carriers.size(); ++i) {
            auto& island = islands[carrierRoots[i]];
            island.carriers.push_back(carriers[i]);
            island.hulls.push_back(hulls[i]);
        }
        islands.erase(std::remove_if(islands.begin(), islands.end(), [](const auto& island) {
            return island.participants.trees.empty();
        }), islands.end());
        for (const auto& island : islands) {
            if (island.carriers.size() != 2 || island.carriers[0]->m_multiBody != island.carriers[1]->m_multiBody) {
                return {};
            }
        }
        return islands;
    }

    static void copyCollisionObject(const btCollisionObject& source, btCollisionObject& target) {
        target.setCollisionShape(const_cast<btCollisionShape*>(source.getCollisionShape()));
        target.setWorldTransform(source.getWorldTransform());
        target.setInterpolationWorldTransform(source.getInterpolationWorldTransform());
        target.setInterpolationLinearVelocity(source.getInterpolationLinearVelocity());
        target.setInterpolationAngularVelocity(source.getInterpolationAngularVelocity());
        target.setFriction(source.getFriction());
        target.setRestitution(source.getRestitution());
        target.setRollingFriction(source.getRollingFriction());
        target.setSpinningFriction(source.getSpinningFriction());
        target.setContactProcessingThreshold(source.getContactProcessingThreshold());
        target.setContactStiffnessAndDamping(source.getContactStiffness(), source.getContactDamping());
        const auto anisotropy = (source.hasAnisotropicFriction() ? btCollisionObject::CF_ANISOTROPIC_FRICTION : 0) |
                (source.hasAnisotropicFriction(btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION) ?
                        btCollisionObject::CF_ANISOTROPIC_ROLLING_FRICTION : 0);
        target.setAnisotropicFriction(source.getAnisotropicFriction(), anisotropy);
        target.setCollisionFlags(source.getCollisionFlags());
        target.forceActivationState(source.getActivationState());
        target.setDeactivationTime(source.getDeactivationTime());
        target.setCcdMotionThreshold(source.getCcdMotionThreshold());
        target.setCcdSweptSphereRadius(source.getCcdSweptSphereRadius());
        target.setHitFraction(source.getHitFraction());
    }

    static std::unique_ptr<btRigidBody> copyRigidBody(const btRigidBody& source) {
        auto copy = std::make_unique<btRigidBody>(source.getMass(), nullptr, nullptr);
        copy->setInvInertiaDiagLocal(source.getInvInertiaDiagLocal());
        copy->setLinearVelocity(source.getLinearVelocity());
        copy->setAngularVelocity(source.getAngularVelocity());
        // These totals already include the source's component factors.
        copy->applyCentralForce(source.getTotalForce());
        copy->applyTorque(source.getTotalTorque());
        copy->setLinearFactor(source.getLinearFactor());
        copy->setAngularFactor(source.getAngularFactor());
        copy->setDamping(source.getLinearDamping(), source.getAngularDamping());
        copy->setSleepingThresholds(source.getLinearSleepingThreshold(), source.getAngularSleepingThreshold());
        copy->setFlags(source.getFlags());
        return copy;
    }

    using TrialObjects = std::vector<std::unique_ptr<btCollisionObject>>;

    static btCollisionObject* sourceObject(const btCollisionObject* trial) {
        return static_cast<btCollisionObject*>(trial->getUserPointer());
    }

    class TrialOverlapFilter final : public btOverlapFilterCallback {
        const btOverlappingPairCache& sourcePairs;

    public:
        explicit TrialOverlapFilter(const btOverlappingPairCache& pairs) : sourcePairs(pairs) {}

        bool needBroadphaseCollision(btBroadphaseProxy* first, btBroadphaseProxy* second) const override {
            auto* a = sourceObject(static_cast<const btCollisionObject*>(first->m_clientObject));
            auto* b = sourceObject(static_cast<const btCollisionObject*>(second->m_clientObject));
            // Bullet's link collider overrides the base ignore-list check.
            // Apply the source pair decisions at broadphase to all trial proxies.
            return a->checkCollideWith(b) && b->checkCollideWith(a) &&
                   sourcePairs.needsBroadphaseCollision(a->getBroadphaseHandle(), b->getBroadphaseHandle());
        }
    };

    static btRigidBody* trialRigidBody(const TrialObjects& copies, const btRigidBody* source) {
        if (!source) {
            return nullptr;
        }
        for (const auto& copy : copies) {
            if (sourceObject(copy.get()) == source) {
                return btRigidBody::upcast(copy.get());
            }
        }
        throw std::domain_error("Material trial requires the rigid anchor in the world");
    }

    static btManifoldPoint detachedPoint(const btManifoldPoint& original, bool reversed) {
        auto point = original;
        point.m_userPersistentData = nullptr;
        if (reversed) {
            std::swap(point.m_localPointA, point.m_localPointB);
            std::swap(point.m_positionWorldOnA, point.m_positionWorldOnB);
            std::swap(point.m_partId0, point.m_partId1);
            std::swap(point.m_index0, point.m_index1);
            point.m_normalWorldOnB = -point.m_normalWorldOnB;
            point.m_lateralFrictionDir1 = -point.m_lateralFrictionDir1;
            point.m_lateralFrictionDir2 = -point.m_lateralFrictionDir2;
        }
        return point;
    }

    // A live manifold without a staged counterpart may be skipped only when it is a retained positive-gap
    // cache that the live world's own next collision would retire as well. For a material carrier, a
    // btCompoundShape built without a child tree (MaterialShape), the staged world's fresh collision of the
    // same pair finds no manifold exactly when the live world's full collision clears the old points
    // (a child tree can retain different points). The pair
    // must exist in the staged broadphase with an algorithm (so the fresh collision really ran), and every
    // live point must be ordinary and apart (positive gap). A stored impulse is last step's history, not a
    // constraint at this pose; if the span approaches the box again within the step, the trial's own
    // prediction gives that pair positive-gap rows, since the staged world holds no ordinary manifold for it.
    // `live` holds the public manifolds; a point's gap is read through the exact box-face rule without
    // changing the public point.
    static bool retiredByColdCollision(const btPersistentManifold& original, btMultiBodyDynamicsWorld& staged,
                                       btDispatcher& live) {
        const btCollisionObject* copies[2] = {nullptr, nullptr};
        const auto& objects = staged.getCollisionObjectArray();
        for (int index = 0; index < objects.size(); ++index) {
            const auto* source = sourceObject(objects[index]);
            if (source == original.getBody0()) {
                copies[0] = objects[index];
            }
            if (source == original.getBody1()) {
                copies[1] = objects[index];
            }
        }
        if (!copies[0] || !copies[1]) {
            return false;
        }
        const auto* pair = staged.getPairCache()->findPair(
            const_cast<btBroadphaseProxy*>(copies[0]->getBroadphaseHandle()),
            const_cast<btBroadphaseProxy*>(copies[1]->getBroadphaseHandle()));
        if (!pair || !pair->m_algorithm) {
            return false;
        }
        bool materialCompound = false;
        for (const auto* object : {original.getBody0(), original.getBody1()}) {
            const auto* compound = dynamic_cast<const btCompoundShape*>(object->getCollisionShape());
            if (compound && btMultiBodyLinkCollider::upcast(object)) {
                if (compound->getDynamicAabbTree()) {
                    return false;
                }
                materialCompound = true;
            }
        }
        if (!materialCompound) {
            return false;
        }
        for (int point = 0; point < original.getNumContacts(); ++point) {
            const auto& contact = original.getContactPoint(point);
            const auto gap = articulation::effectiveDistance(live.getInternalManifoldPointer(), live.getNumManifolds(),
                                                             original, point);
            if ((contact.m_contactPointFlags & BT_CONTACT_FLAG_PREDICTIVE) != 0 || !(gap > 0)) {
                return false;
            }
        }
        return true;
    }

    bool seedManifolds(btMultiBodyDynamicsWorld& staged) const {
        const auto* source = static_cast<const btCollisionDispatcher*>(world.getDispatcher());
        if (source->getNumManifolds() == 0) {
            return true;
        }
        // Allocate the private collision algorithms before seeding their
        // caches. Their next detection refreshes the transported witnesses
        // with the same Bullet logic used when continuing a live contact.
        staged.performDiscreteCollisionDetection();
        auto* target = staged.getDispatcher();
        for (int i = 0; i < target->getNumManifolds(); ++i) {
            target->getManifoldByIndexInternal(i)->clearManifold();
        }
        for (int i = 0; i < source->getNumManifolds(); ++i) {
            const auto* original = source->getManifoldByIndexInternal(i);
            if (original->getNumContacts() == 0) {
                continue;
            }
            btPersistentManifold* match = nullptr;
            bool reversed = false;
            for (int j = 0; j < target->getNumManifolds(); ++j) {
                auto* candidate = target->getManifoldByIndexInternal(j);
                const auto* a = sourceObject(candidate->getBody0());
                const auto* b = sourceObject(candidate->getBody1());
                const bool forward = a == original->getBody0() && b == original->getBody1();
                const bool reverse = a == original->getBody1() && b == original->getBody0();
                if (forward || reverse) {
                    if (match || candidate->getNumContacts() != 0) {
                        return false;
                    }
                    match = candidate;
                    reversed = reverse;
                }
            }
            if (!match) {
                if (retiredByColdCollision(*original, staged, *world.getDispatcher())) {
                    // The live point would be dropped by the live world's next full collision too; the trial
                    // proceeds without it instead of falling back to an ordinary step.
                    continue;
                }
                return false;
            }
            match->setContactBreakingThreshold(original->getContactBreakingThreshold());
            match->setContactProcessingThreshold(original->getContactProcessingThreshold());
            match->setNumContacts(original->getNumContacts());
            for (int point = 0; point < match->getNumContacts(); ++point) {
                match->getContactPoint(point) = detachedPoint(original->getContactPoint(point), reversed);
            }
        }
        return true;
    }

    template<class PhaseResult>
    void acceptTravel(MaterialTreeLoad& load, const PhaseResult& phases, size_t offset, size_t count, btScalar dt) {
        for (size_t link = 0; link < count; ++link) {
            const auto index = 6 + load.tree.getLink(int(link)).m_dofOffset;
            load.impulse[index] = phases.impulse[offset + link];
            load.transportRate[index] = phases.travel[offset + link] / dt;
        }
    }

    template<class PhaseResult>
    void acceptWitnesses(const btMultiBody& owner, PhaseResult& phases, bool publishOnPostTick = true) {
        phaseSupports.emplace(&owner, std::move(phases.supports));
        auto& samples = contactImpulses[loadIndex(&owner)];
        samples = std::move(phases.witnesses);
        if (publishOnPostTick && !samples.empty()) {
            phaseContacts.push_back({&owner, &samples});
        }
    }

    bool prepareContactPhases(btScalar dt) {
        if (auto phases = TranslatingFoldStep::prepare(world, tree, carriers, hulls, terrain, dt)) {
            acceptTravel(loads.front(), *phases, 0, phases->impulse.size(), dt);
            acceptWitnesses(tree, *phases);
            return true;
        }
        return false;
    }

    bool prepareRigidImpact(btScalar dt) {
        if (responsiveRigidBodies.size() != 1 || loads.size() != 1 || carriers.size() != 2 ||
            !constraints.empty() || !ordinaryColliders.empty()) {
            return false;
        }
        const auto* body = responsiveRigidBodies.front();
        if (mayExchangeContact(*carriers[0], *carriers[1]) ||
            !std::all_of(carriers.begin(), carriers.end(), [&](auto* carrier) {
                return mayExchangeContact(*carrier, *body);
            })) {
            return false;
        }
        for (const auto* support : terrain) {
            if (mayExchangeContact(*body, *support) ||
                std::any_of(carriers.begin(), carriers.end(), [&](auto* carrier) {
                    return mayExchangeContact(*carrier, *support);
                })) {
                return false;
            }
        }
        auto result = FlatFoldImpact::prepare(tree, world.getGravity(), carriers, hulls, *body, dt);
        if (!result) {
            result = RotatingFoldImpact::prepare(world, tree, carriers, hulls, *body, dt);
            if (!result) {
                return false;
            }
        }
        acceptTravel(loads.front(), *result, 0, result->impulse.size(), dt);
        acceptWitnesses(tree, *result);
        rigidResponses.emplace(body, RigidSolverResponse(result->rigidVelocityChange, result->rigidAngularChange));
        rigidMotions.emplace(body, RigidPhaseMotion{result->rigidDisplacement, result->rigidEndRotation});
        return true;
    }

    bool preparePairedImpact(btScalar dt) {
        if (loads.size() != 2 || carriers.size() != 4 || !constraints.empty() || !ordinaryColliders.empty()) {
            return false;
        }
        std::array<FlatFoldPairImpact::Binding, 2> folds{{{loads[0].tree, {}, {}}, {loads[1].tree, {}, {}}}};
        for (size_t i = 0; i < carriers.size(); ++i) {
            auto* carrier = carriers[i];
            if (std::any_of(terrain.begin(), terrain.end(), [&](const auto* support) {
                return mayExchangeContact(*carrier, *support);
            })) {
                return false;
            }
            auto& fold = folds[loadIndex(carrier->m_multiBody)];
            fold.carriers.push_back(carrier);
            fold.hulls.push_back(hulls[i]);
        }
        for (const auto& fold : folds) {
            if (fold.carriers.size() != 2 || mayExchangeContact(*fold.carriers[0], *fold.carriers[1])) {
                return false;
            }
        }
        for (const auto* first : folds[0].carriers) {
            for (const auto* second : folds[1].carriers) {
                if (!mayExchangeContact(*first, *second)) {
                    return false;
                }
            }
        }
        auto result = FlatFoldPairImpact::prepare(world, folds, dt);
        if (!result) {
            return false;
        }

        // Keep both material charts for JNI observers. Level sends the
        // reciprocal event from each point in the first view.
        for (size_t i = 0; i < folds.size(); ++i) {
            auto& owner = (*result)[i];
            acceptTravel(loads[i], owner, 0, owner.impulse.size(), dt);
            acceptWitnesses(folds[i].tree, owner, i == 0);
        }
        return true;
    }

    size_t loadIndex(const btMultiBody* owner) const {
        for (size_t i = 0; i < loads.size(); ++i) {
            if (&loads[i].tree == owner) {
                return i;
            }
        }
        throw std::domain_error("Material trial requires both constraint owners in the world");
    }

    bool prepareDeforming(const std::vector<PhaseIsland>& islands, btScalar dt) {
        std::vector<DeformingRidgeStep::Result> results;
        results.reserve(islands.size());
        for (const auto& island : islands) {
            const auto& owner = *island.carriers.front()->m_multiBody;
            auto phases = DeformingRidgeStep::prepare(world, island.participants, owner,
                                                       island.carriers, island.hulls, terrain, dt);
            if (!phases) {
                return false;
            }
            results.push_back(std::move(*phases));
        }

        // Publish nothing until every independent trajectory has passed preflight.
        constraintImpulses.resize(constraints.size());
        for (size_t i = 0; i < islands.size(); ++i) {
            const auto& island = islands[i];
            auto& phases = results[i];
            for (const auto& owner : phases.owners) {
                acceptTravel(loads[loadIndex(owner.tree)], phases, owner.offset, owner.count, dt);
            }
            if (phases.floating) {
                auto& load = loads[loadIndex(phases.floating->owner)];
                load.floatingMomentum = std::move(phases.floating->momentum);
                for (size_t dof = 0; dof < load.transportRate.size(); ++dof) {
                    load.transportRate[dof] = phases.floating->displacement[dof] / dt;
                }
            }
            for (const auto& rigid : phases.rigid) {
                rigidResponses.emplace(rigid.owner, RigidSolverResponse(rigid.impulse * rigid.owner->getInvMass()));
                rigidMotions.emplace(rigid.owner, RigidPhaseMotion{rigid.displacement, std::nullopt});
            }
            for (size_t row = 0; row < island.constraintIndices.size(); ++row) {
                constraintImpulses[island.constraintIndices[row]] = std::move(phases.constraintImpulses[row]);
            }
            acceptWitnesses(*island.carriers.front()->m_multiBody, phases);
        }
        return true;
    }

    class TrialSolver final : public CoupledContactSolver {
        const bool mixedSpans;
        const bool hasTravel;

        static bool hasMixedSpans(btCollisionObject** bodies, int count) {
            bool standalone = false;
            bool paired = false;
            for (int index = 0; index < count; ++index) {
                const auto* collider = btMultiBodyLinkCollider::upcast(bodies[index]);
                if (!collider) {
                    continue;
                }
                const auto* map = ContactCollider::lookup(*collider->m_multiBody, collider->m_link);
                if (!map) {
                    continue;
                }
                standalone |= map->neighborLink() == -2;
                paired |= map->neighborLink() >= -1;
            }
            return standalone && paired;
        }

    public:
        static CoupledSolverOptions diagnosticOptions() {
            CoupledSolverOptions options;
            options.finalMatrixPath = std::getenv("SPARK_ARTICULATION_FAILED_CONTACT_MATRIX");
            return options;
        }

        TrialSolver(bool mixedSpans, bool hasTravel, bool interpolatedCrease = false)
            : CoupledContactSolver(diagnosticOptions()), mixedSpans(mixedSpans), hasTravel(hasTravel) {
            useInteriorContact(interpolatedCrease);
        }

        void solveMultiBodyGroup(btCollisionObject** bodies, int count, btPersistentManifold** manifolds,
                int manifoldCount, btTypedConstraint** constraints, int constraintCount,
                btMultiBodyConstraint** multibodyConstraints, int multibodyCount,
                const btContactSolverInfo& info, btIDebugDraw* debug, btDispatcher* dispatcher) override {
            // The spring and capture rows share the contact response of this
            // island. Other trial groups use Bullet's configured solver.
            bool hasSpring = false;
            for (int index = 0; index < multibodyCount && !hasSpring; ++index) {
                hasSpring = dynamic_cast<ImplicitSpring*>(multibodyConstraints[index]) != nullptr;
            }
            bool hasMaterial = multibodyCount != 0;
            for (int index = 0; index < count && !hasMaterial && constraintCount; ++index) {
                hasMaterial = btMultiBodyLinkCollider::upcast(bodies[index]) != nullptr;
            }

            // Internal-face contacts must not mark an island as contacted (decision D8).
            articulation::removeInternalFaceContacts(manifolds, manifoldCount);
            const auto stops = hasTravel ? articulation::contactedTravelStops(
                    manifolds, manifoldCount, multibodyConstraints, multibodyCount)
                    : std::vector<SweptPrismaticLimit*>{};
            for (auto* stop : stops) {
                stop->useCoupledInterval(true);
            }
            const bool sharedSolve = hasSpring || !stops.empty() || (constraintCount && hasMaterial);
            enabled = sharedSolve;
            stickingFriction = sharedSolve;
            if (sharedSolve) {
                // The mixed topology has several witnesses on the same planar
                // material coordinates. Their contact equations can share a null
                // direction even when each Coulomb disk has rank one.
                boundedRows = mixedSpans && hasMixedSpans(bodies, count) ?
                        BoundedRows::MixedMaterialContact : BoundedRows::SuspensionContact;
            }
            CoupledContactSolver::solveMultiBodyGroup(bodies, count, manifolds, manifoldCount, constraints,
                    constraintCount, multibodyConstraints, multibodyCount, info, debug, dispatcher);
            for (auto* stop : stops) {
                stop->useCoupledInterval(false);
            }
            enabled = false;
            stickingFriction = false;
            boundedRows = BoundedRows::None;
        }
    };

    class TrialWorld final : public btMultiBodyDynamicsWorld {
        const std::vector<std::unique_ptr<btMultiBody>>& trials;
        std::vector<MaterialTreeLoad>& loads;
        const bool recordTransport;
        const bool predictMaterial;
        btScalar predictionSeconds = 0;

    protected:
        void createPredictiveContacts(btScalar seconds) override {
            btMultiBodyDynamicsWorld::createPredictiveContacts(seconds);
            predictionSeconds = predictMaterial ? seconds : 0;
        }

        void integrateTransforms(btScalar dt) override {
            // Capture the same velocity that Bullet uses to integrate each trial,
            // including the position-only correction of a swept stop.
            if (recordTransport) {
                for (size_t i = 0; i < trials.size(); ++i) {
                    const auto* velocity = trials[i]->getVelocityVector();
                    const auto* split = trials[i]->getSplitVelocityVector();
                    auto& load = loads[i];
                    for (size_t dof = 0; dof < load.transportRate.size(); ++dof) {
                        load.transportRate[dof] = velocity[dof] + split[dof];
                    }
                    load.transportsBase = true;
                }
            }
            btMultiBodyDynamicsWorld::integrateTransforms(dt);
        }

    public:
        TrialWorld(btDispatcher& dispatcher, btBroadphaseInterface& broadphase, TrialSolver& solver,
                   btCollisionConfiguration& configuration, const std::vector<std::unique_ptr<btMultiBody>>& trials,
                   std::vector<MaterialTreeLoad>& loads, bool recordTransport, bool predictMaterial)
            : btMultiBodyDynamicsWorld(&dispatcher, &broadphase, &solver, &configuration),
              trials(trials), loads(loads), recordTransport(recordTransport), predictMaterial(predictMaterial) {}

        // Closing speeds of this trial's predicted points, read when the solved contacts are published.
        std::vector<material_surface::PredictedClosing> closings;

        const btAlignedObjectArray<btPersistentManifold*>& predictedManifolds() const {
            return m_predictiveManifolds;
        }

        ~TrialWorld() override {
            releasePredictiveContacts();
        }

        void performDiscreteCollisionDetection() override {
            btMultiBodyDynamicsWorld::performDiscreteCollisionDetection();
            // Normalize ordinary narrow-phase points in their generation frame before
            // reading their distances or adding predicted contacts.
            if (getDispatcher()->getNumManifolds() > 0) {
                normalizeMaterialWitnesses(getDispatcher()->getInternalManifoldPointer(),
                                           getDispatcher()->getNumManifolds(), /*rawBoxContacts=*/true);
                // Then exact face normals for material points on static box faces, in
                // these private points only, before friction clearing reads their distances and prediction
                // checks existing contacts.
                articulation::useExactBoxFaceNormals(getDispatcher()->getInternalManifoldPointer(),
                                                     getDispatcher()->getNumManifolds());
            }
            if (predictionSeconds > 0) {
                clearSeparatedMaterialFriction(*this);
                predictMaterialBoxContacts(*this, predictionSeconds, m_predictiveManifolds, &closings);
                predictionSeconds = 0;
            }
        }
    };

    // Publish the solved response of every pair that carries a loaded predicted point (decision D8-A).
    // Java replaces a covered proxy pair's manifold contacts with the published set, so the whole pair is
    // sent: its ordinary and predicted points with any impulse. Positions are those after the trial step;
    // a predicted point's closing speed is its free closing speed, an ordinary point's is zero.
    // `sources[i]` maps the solved manifold points of `trials[i]` to their records in `contactImpulses[i]`.
    void publishPredictedPairs(TrialWorld& staged, const std::vector<std::unique_ptr<btMultiBody>>& trials,
                               const std::vector<std::vector<MaterialImpulseSource>>& sources) {
        predictedPublications.assign(trials.size(), {});
        struct Pair {
            const btCollisionObject* carrier;
            const btCollisionObject* support;
        };
        std::vector<Pair> pairs;
        const auto& predicted = staged.predictedManifolds();
        for (int index = 0; index < predicted.size(); ++index) {
            const auto* manifold = predicted[index];
            for (int point = 0; point < manifold->getNumContacts(); ++point) {
                if (manifold->getContactPoint(point).getAppliedImpulse() > 0) {
                    // A pair with more than four predicted points owns several manifolds; list it once.
                    const bool listed = std::any_of(pairs.begin(), pairs.end(), [&](const Pair& known) {
                        return known.carrier == manifold->getBody0() && known.support == manifold->getBody1();
                    });
                    if (!listed) {
                        pairs.push_back({manifold->getBody0(), manifold->getBody1()});
                    }
                    break;
                }
            }
        }
        if (pairs.empty()) {
            return;
        }
        const auto closingOf = [&](const btPersistentManifold* manifold, const btManifoldPoint& contact) {
            for (const auto& closing : staged.closings) {
                if (closing.manifold == manifold && closing.localMaterial == contact.m_localPointA) {
                    return closing.speed;
                }
            }
            return btScalar(0);
        };
        auto* dispatcher = staged.getDispatcher();
        std::vector<std::pair<const btCollisionObject*, const btCollisionObject*>> covered;
        for (const auto& pair : pairs) {
            const auto* carrier = btMultiBodyLinkCollider::upcast(pair.carrier);
            const auto tree = std::find_if(trials.begin(), trials.end(), [&](const auto& trial) {
                return carrier && trial.get() == carrier->m_multiBody;
            });
            if (tree == trials.end()) {
                continue;
            }
            const auto owner = size_t(tree - trials.begin());
            auto& samples = predictedPublications[owner];
            auto* partner = sourceObject(pair.support);
            // The installed end pose of the carrier's span (the trial tree after its step), in world coordinates.
            const auto* map = ContactCollider::lookup(*carrier->m_multiBody, carrier->m_link);
            const auto endFrame = map->frame(*carrier->m_multiBody, btTransform::getIdentity());
            const auto solvedCoordinate = [&](const btManifoldPoint& contact) {
                for (const auto& source : sources[owner]) {
                    const auto& record = contactImpulses[owner][source.record];
                    if (source.point == &contact && record.carrier == carrier->m_link) {
                        return record.coordinate;
                    }
                }
                throw std::logic_error("Predicted publication lacks the solved record of its witness");
            };
            for (int index = 0; index < dispatcher->getNumManifolds(); ++index) {
                const auto* manifold = dispatcher->getManifoldByIndexInternal(index);
                const bool first = manifold->getBody0() == pair.carrier && manifold->getBody1() == pair.support;
                const bool second = manifold->getBody1() == pair.carrier && manifold->getBody0() == pair.support;
                if (!first && !second) {
                    continue;
                }
                for (int point = 0; point < manifold->getNumContacts(); ++point) {
                    const auto& contact = manifold->getContactPoint(point);
                    const auto friction = contact.m_lateralFrictionDir1 * contact.m_appliedImpulseLateral1 +
                                          contact.m_lateralFrictionDir2 * contact.m_appliedImpulseLateral2;
                    if (contact.getAppliedImpulse() == 0 && friction.isZero()) {
                        continue;
                    }
                    // The material point is the solved material coordinate at the installed end pose
                    //: the rigid carrier transform of its local point would
                    // miss a span end that moves independently of the carrier. The support is a static box.
                    const auto coordinate = solvedCoordinate(contact);
                    const auto& otherLocal = first ? contact.m_localPointB : contact.m_localPointA;
                    const auto normal = first ? contact.m_normalWorldOnB : -contact.m_normalWorldOnB;
                    const auto materialPoint = endFrame.point(coordinate);
                    samples.push_back({carrier->m_link, coordinate, materialPoint,
                                       pair.support->getWorldTransform() * otherLocal, normal,
                                       normal * contact.getAppliedImpulse(), first ? friction : -friction,
                                       contact.getDistance(), contact.m_combinedFriction, partner,
                                       closingOf(manifold, contact)});
                }
            }
            covered.emplace_back(sourceObject(pair.carrier), partner);
        }
        for (size_t index = 0; index < predictedPublications.size(); ++index) {
            if (!predictedPublications[index].empty()) {
                phaseContacts.push_back({&loads[index].tree, &predictedPublications[index]});
            }
        }
        for (const auto& [carrier, partner] : covered) {
            installedContacts.cover(*carrier, {partner});
        }
    }

    bool prepareTrial(btScalar dt) {
        // Entry order matters to Bullet's cold contact generation. Keep the
        // source ordering and filters but give all proxies new identities.
        std::vector<std::unique_ptr<btMultiBody>> trials;
        std::vector<std::unique_ptr<btMultiBodyConstraint>> trialRows;
        std::vector<std::unique_ptr<PhaseRigidJoint>> trialJoints;
        TrialObjects copies;
        btDefaultCollisionConfiguration configuration;
        btCollisionDispatcher dispatcher(&configuration);
        const auto* sourceDispatcher = static_cast<const btCollisionDispatcher*>(world.getDispatcher());
        dispatcher.setDispatcherFlags(sourceDispatcher->getDispatcherFlags());
        TrialOverlapFilter overlap(*world.getPairCache());
        btDbvtBroadphase broadphase;
        broadphase.getOverlappingPairCache()->setOverlapFilterCallback(&overlap);
        TrialSolver solver(hasStandaloneSpan, hasTravelStop, hasInterpolatedCrease);
        TrialWorld staged(dispatcher, broadphase, solver, configuration, trials, loads, hasTravelStop,
                          hasInterpolatedCrease);
        staged.getDispatchInfo() = world.getDispatchInfo();
        staged.getDispatchInfo().m_debugDraw = nullptr;
        staged.getSolverInfo() = world.getSolverInfo();
        staged.setGravity(world.getGravity());
        const auto trialBody = [&](const btMultiBody* original) {
            return original ? trials[loadIndex(original)].get() : nullptr;
        };
        for (const auto& load : loads) {
            trials.push_back(articulation::dynamicsSnapshot(load.tree));
            staged.addMultiBody(trials.back().get());
        }
        for (int i = 0; i < world.getNumCollisionObjects(); ++i) {
            auto* original = world.getCollisionObjectArray()[i];
            // Bodies without contacts or constraint attachments advance on
            // the live world's free rigid-body path.
            if (independentRigidBodies.count(original)) {
                continue;
            }
            std::unique_ptr<btCollisionObject> copy;
            if (const auto* collider = btMultiBodyLinkCollider::upcast(original)) {
                auto* owner = trialBody(collider->m_multiBody);
                std::unique_ptr<btMultiBodyLinkCollider> chart;
                if (dynamic_cast<const MaterialHullOwner*>(collider->getCollisionShape())) {
                    chart = std::make_unique<ContactCollider>(*owner, *collider);
                } else {
                    chart = std::make_unique<btMultiBodyLinkCollider>(owner, collider->m_link);
                }
                if (collider->m_link < 0) {
                    owner->setBaseCollider(chart.get());
                } else {
                    owner->getLink(collider->m_link).m_collider = chart.get();
                }
                copy = std::move(chart);
            } else {
                copy = copyRigidBody(*btRigidBody::upcast(original));
            }
            copyCollisionObject(*original, *copy);
            copy->setUserPointer(original);
            auto* proxy = original->getBroadphaseHandle();
            if (auto* rigid = btRigidBody::upcast(copy.get()); rigid && !rigid->isStaticObject()) {
                rigid->updateInertiaTensor();
                staged.addRigidBody(rigid, proxy->m_collisionFilterGroup, proxy->m_collisionFilterMask);
                rigid->setGravity(btRigidBody::upcast(original)->getGravity());
            } else {
                staged.addCollisionObject(copy.get(), proxy->m_collisionFilterGroup, proxy->m_collisionFilterMask);
            }
            copies.push_back(std::move(copy));
        }
        staged.forwardKinematics();
        for (auto* joint : rigidJoints) {
            auto* a = trialRigidBody(copies, &joint->getRigidBodyA());
            auto* b = trialRigidBody(copies, &joint->getRigidBodyB());
            auto copy = std::make_unique<PhaseRigidJoint>(static_cast<btGeneric6DofSpring2Constraint&>(*joint), *a, *b);
            staged.addConstraint(copy.get());
            trialJoints.push_back(std::move(copy));
        }
        for (auto* constraint : constraints) {
            const auto* capture = dynamic_cast<const FiniteCapture*>(constraint);
            auto* anchor = capture ? trialRigidBody(copies, capture->rigidB()) : nullptr;
            auto copy = copyPhaseConstraint(*constraint, *trialBody(constraint->getMultiBodyA()),
                                            trialBody(constraint->getMultiBodyB()), anchor);
            staged.addMultiBodyConstraint(copy.get());
            trialRows.push_back(std::move(copy));
        }
        if (!seedManifolds(staged)) {
            return false;
        }

        std::vector<std::vector<MaterialImpulseSource>> solvedSources(trials.size());
        {
            std::vector<MaterialImpulseHistory::Observation> observations;
            observations.reserve(trials.size());
            for (size_t i = 0; i < trials.size(); ++i) {
                observations.push_back({trials[i].get(), &contactImpulses[i], &solvedSources[i]});
            }
            TrialRowImpulses rows(trials, loads, rigidResponses);
            MaterialImpulseHistory observed(observations);
            staged.stepSimulation(dt, 0, dt);
        }
        for (size_t i = 0; i < hulls.size(); ++i) {
            const auto owner = loadIndex(carriers[i]->m_multiBody);
            const auto& samples = contactImpulses[owner];
            if (!hulls[i]->preflight(world, *trials[owner]) &&
                std::any_of(samples.begin(), samples.end(), [&](const auto& contact) {
                    return contact.carrier == carriers[i]->m_link &&
                           (!contact.normalImpulse.isZero() || !contact.frictionImpulse.isZero());
                })) {
                throw std::domain_error("Loaded span collapse requires a coupled load transfer");
            }
        }
        const auto hasContacts = std::any_of(contactImpulses.begin(), contactImpulses.end(),
            [](const auto& samples) { return !samples.empty(); });
        if (!hasContacts && constraints.empty()) {
            return false;
        }
        if (!hasTravelStop) {
            for (size_t i = 0; i < loads.size(); ++i) {
                auto& load = loads[i];
                std::copy_n(trials[i]->getVelocityVector(), load.transportRate.size(), load.transportRate.begin());
            }
        }
        for (size_t i = 0; i < trialRows.size(); ++i) {
            const auto& constraint = trialRows[i];
            if (const auto* trialStop = dynamic_cast<const SweptPrismaticLimit*>(constraint.get())) {
                auto* stop = static_cast<SweptPrismaticLimit*>(constraints[i]);
                travelResults.emplace_back(stop, trialStop->stepState());
            }
            auto& impulses = constraintImpulses.emplace_back();
            for (int row = 0; row < constraint->getNumRows(); ++row) {
                impulses.push_back(constraint->getAppliedImpulse(row));
            }
        }
        for (const auto& joint : trialJoints) {
            rigidJointResults.push_back(joint->result());
        }
        for (int i = 0; i < dispatcher.getNumManifolds(); ++i) {
            const auto* manifold = dispatcher.getManifoldByIndexInternal(i);
            for (int point = 0; point < manifold->getNumContacts(); ++point) {
                solvedWitnesses.push_back({sourceObject(manifold->getBody0()),
                                           sourceObject(manifold->getBody1()),
                                           manifold->getContactPoint(point)});
            }
        }
        publishPredictedPairs(staged, trials, solvedSources);
        return true;
    }

    void debugDraw(btIDebugDraw*) override {}

    void restoreSolvedImpulses() const {
        auto* dispatcher = world.getDispatcher();
        std::vector<const btCollisionObject*> neighbours;
        for (int i = 0; i < dispatcher->getNumManifolds(); ++i) {
            auto* manifold = dispatcher->getManifoldByIndexInternal(i);
            // Pairs covered by the exact box-face rule; only their solved face normals are written back.
            const btCollisionObject* material = nullptr;
            const btCollisionObject* box = nullptr;
            bool boxSecond = false;
            const bool facePair = articulation::box_face::materialBoxPair(*manifold, material, box, boxSecond);
            if (facePair) {
                articulation::box_face::touchedBoxes(dispatcher->getInternalManifoldPointer(),
                                                     dispatcher->getNumManifolds(), material, box, neighbours);
            }
            for (const auto& cached : solvedWitnesses) {
                const bool reversed = cached.first == manifold->getBody1() && cached.second == manifold->getBody0();
                if (!reversed && (cached.first != manifold->getBody0() || cached.second != manifold->getBody1())) {
                    continue;
                }
                const auto& solved = cached.witness;
                const auto& localA = reversed ? solved.m_localPointB : solved.m_localPointA;
                const auto& localB = reversed ? solved.m_localPointA : solved.m_localPointB;
                const auto sign = reversed ? -1 : 1;
                constexpr double witnessRoundoffSquared = 1e-24; // squared metres
                for (int j = 0; j < manifold->getNumContacts(); ++j) {
                    auto& point = manifold->getContactPoint(j);
                    if ((point.m_localPointA - localA).length2() > witnessRoundoffSquared ||
                        (point.m_localPointB - localB).length2() > witnessRoundoffSquared) {
                        continue;
                    }
                    // An exact box-face normal the trial solved with goes with its impulse: a public reader
                    // composes the impulse as normal * scalar, and Bullet's next refresh measures along it
                    //. Written only when the same rule, checked read-only on this public
                    // point's current A and B, gives that normal; the distance is that check's face distance.
                    // Every other point keeps its own geometry.
                    const auto solvedNormal = sign * solved.m_normalWorldOnB;
                    bool basisReplaced = false;
                    btVector3 faceNormal;
                    btScalar faceDistance;
                    if (facePair && solvedNormal != point.m_normalWorldOnB &&
                        articulation::box_face::pointGeometry(*manifold, point, neighbours, *box, boxSecond,
                                                              faceNormal, faceDistance) &&
                        faceNormal == solvedNormal) {
                        point.m_normalWorldOnB = faceNormal;
                        point.m_distance1 = faceDistance;
                        basisReplaced = true;
                    }
                    point.m_appliedImpulse = solved.m_appliedImpulse;
                    point.m_prevRHS = solved.m_prevRHS;
                    point.m_appliedImpulseLateral1 = solved.m_appliedImpulseLateral1;
                    point.m_appliedImpulseLateral2 = solved.m_appliedImpulseLateral2;
                    point.m_lateralFrictionDir1 = sign * solved.m_lateralFrictionDir1;
                    point.m_lateralFrictionDir2 = sign * solved.m_lateralFrictionDir2;
                    if (basisReplaced) {
                        // A basis cached for the old normal is void: the bit follows the solved point exactly.
                        point.m_contactPointFlags &= ~BT_CONTACT_FLAG_LATERAL_FRICTION_INITIALIZED;
                    }
                    point.m_contactPointFlags |= solved.m_contactPointFlags & BT_CONTACT_FLAG_LATERAL_FRICTION_INITIALIZED;
                    break;
                }
            }
        }
    }

    void updateAction(btCollisionWorld*, btScalar) override {
        // The public manifolds keep Bullet's persistent points, which the private trial
        // filtered before solving; drop the same internal-face points here so that no
        // reader sees them (decision D8). Then match contacts in their solve frames before
        // material witness transport. The persistent ground witness keeps its solved load.
        auto* publicDispatcher = world.getDispatcher();
        if (publicDispatcher->getNumManifolds() > 0) {
            articulation::removeInternalFaceContacts(publicDispatcher->getInternalManifoldPointer(),
                                       publicDispatcher->getNumManifolds());
            normalizeMaterialWitnesses(publicDispatcher->getInternalManifoldPointer(),
                                       publicDispatcher->getNumManifolds());
        }
        restoreSolvedImpulses();
        SpanHull::refreshAll(world, hulls, phaseSupports);
        if (!phaseSupports.empty()) {
            world.performDiscreteCollisionDetection();
            for (const auto* carrier : carriers) {
                const auto supports = phaseSupports.find(carrier->m_multiBody);
                if (supports != phaseSupports.end()) {
                    installedContacts.cover(*carrier, supports->second);
                }
            }
        }
        for (size_t i = 0; i < constraints.size(); ++i) {
            for (size_t row = 0; row < constraintImpulses[i].size(); ++row) {
                constraints[i]->internalSetAppliedImpulse(int(row), constraintImpulses[i][row]);
            }
        }
        for (const auto& result : rigidJointResults) {
            result.install();
        }
        for (const auto& [stop, state] : travelResults) {
            stop->installStepState(state);
        }
        installedContacts.publish(world, phaseContacts.data(), phaseContacts.size());
        shapesInstalled = true;
    }

    template<class Installation>
    void installStep(btScalar dt, const Installation& installation) {
        for (size_t i = 0; i < loads.size(); ++i) {
            MaterialImpulseHistory::reserve(loads[i].tree, contactImpulses[i].size());
        }
#ifdef ARTICULATION_LEGACY_D7
        const articulation::MaterialInstallScope installScope;
#endif
        world.addAction(this);
        try {
            if (world.btMultiBodyDynamicsWorld::stepSimulation(dt, 0, dt) != 1 ||
                !installation.applied() || !shapesInstalled) {
                throw std::logic_error("Prepared material contacts did not install");
            }
        } catch (...) {
            world.removeAction(this);
            throw;
        }
        world.removeAction(this);
        for (size_t i = 0; i < loads.size(); ++i) {
            MaterialImpulseHistory::publish(loads[i].tree, contactImpulses[i]);
        }
    }

    bool advance(btScalar dt) {
        // Generation boundary for the live world: every detection since the last step
        // (the installing step's own and the post-install refresh) has written its narrow-phase points
        // before this transaction copies, transports or solves any of them.
        if (world.getDispatcher()->getNumManifolds() > 0) {
            normalizeMaterialWitnesses(world.getDispatcher()->getInternalManifoldPointer(),
                                       world.getDispatcher()->getNumManifolds());
        }
        if (!collectSpans() || !collectParticipants()) {
            return false;
        }
        contactImpulses.resize(loads.size());
        // The standalone span and generic travel intervals participate in
        // the same detached solve. The guided continuous limit case is
        // dispatched by stepMaterialWorld before entering this transaction.
        const bool canStagePhases = !hasStandaloneSpan && !hasTravelStop && rigidJoints.empty() &&
                                    !hasInterpolatedCrease && !hasContactMotion;
        const bool continuous = canStagePhases && responsiveRigidBodies.empty() &&
            std::none_of(ordinaryColliders.begin(), ordinaryColliders.end(),
                         [&](auto* collider) { return hasResponsivePair(*collider); });
        const auto islands = continuous ? phaseIslands() : std::vector<PhaseIsland>{};
        if (islands.size() == 1 && prepareContactPhases(dt)) {
            MaterialIslandStep island(tree, terrain, loads, constraints);
            installStep(dt, island);
            return true;
        }
        const bool preparedPhases = canStagePhases && (continuous ?
                (islands.empty() ? preparePairedImpact(dt) : prepareDeforming(islands, dt)) :
                prepareRigidImpact(dt));
        if (!preparedPhases && !prepareTrial(dt)) {
            return false;
        }
        MaterialTrialInstall installation(world, loads, constraints, rigidJoints,
                                          std::move(rigidResponses), std::move(rigidMotions));
        installStep(dt, installation);
        return true;
    }

public:
    static bool tryAdvance(btMultiBodyDynamicsWorld& world, btScalar dt) {
        for (int i = 0; i < world.getNumCollisionObjects(); ++i) {
            auto* collider = btMultiBodyLinkCollider::upcast(world.getCollisionObjectArray()[i]);
            if (collider && dynamic_cast<MaterialHullOwner*>(collider->getCollisionShape())) {
                return FoldPairStep(world, *collider->m_multiBody).advance(dt);
            }
        }
        return false;
    }
};

} // namespace material_surface
