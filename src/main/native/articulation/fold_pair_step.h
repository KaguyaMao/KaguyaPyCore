#pragma once

#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraintSolver.h"
#include "coupled_contact_solver.h"
#include "deforming_ridge_step.h"
#include "flat_fold_impact.h"
#include "flat_fold_pair_impact.h"
#include "inertia_snapshot.h"
#include "material_impulse_history.h"
#include "material_island_step.h"
#include "material_span_hull.h"
#include "phase_constraint_copy.h"
#include "rotating_fold_impact.h"
#include "translation_fold_step.h"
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
    InstalledPhaseContacts installedContacts;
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

    bool collectFoldPairs() {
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
        for (const auto* carrier : carriers) {
            const auto& owner = *carrier->m_multiBody;
            const auto* map = ContactCollider::lookup(*carrier->m_multiBody, carrier->m_link);
            const auto neighbor = map ? map->neighborLink() : -2;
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
        }
        return !carriers.empty();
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
            if (!capture && !dynamic_cast<const ImplicitSpring*>(constraint)) {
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
    public:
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
            enabled = hasSpring;
            stickingFriction = hasSpring;
            boundedRows = hasSpring ? BoundedRows::SuspensionContact : BoundedRows::None;
            CoupledContactSolver::solveMultiBodyGroup(bodies, count, manifolds, manifoldCount, constraints,
                    constraintCount, multibodyConstraints, multibodyCount, info, debug, dispatcher);
            enabled = false;
            stickingFriction = false;
            boundedRows = BoundedRows::None;
        }
    };

    bool prepareTrial(btScalar dt) {
        // Entry order matters to Bullet's cold contact generation. Keep the
        // source ordering and filters but give all proxies new identities.
        std::vector<std::unique_ptr<btMultiBody>> trials;
        std::vector<std::unique_ptr<btMultiBodyConstraint>> trialRows;
        TrialObjects copies;
        btDefaultCollisionConfiguration configuration;
        btCollisionDispatcher dispatcher(&configuration);
        const auto* sourceDispatcher = static_cast<const btCollisionDispatcher*>(world.getDispatcher());
        dispatcher.setDispatcherFlags(sourceDispatcher->getDispatcherFlags());
        TrialOverlapFilter overlap(*world.getPairCache());
        btDbvtBroadphase broadphase;
        broadphase.getOverlappingPairCache()->setOverlapFilterCallback(&overlap);
        TrialSolver solver;
        btMultiBodyDynamicsWorld staged(&dispatcher, &broadphase, &solver, &configuration);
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

        {
            std::vector<MaterialImpulseHistory::Observation> observations;
            observations.reserve(trials.size());
            for (size_t i = 0; i < trials.size(); ++i) {
                observations.push_back({trials[i].get(), &contactImpulses[i]});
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
        for (size_t i = 0; i < loads.size(); ++i) {
            auto& load = loads[i];
            std::copy_n(trials[i]->getVelocityVector(), load.transportRate.size(), load.transportRate.begin());
        }
        for (const auto& constraint : trialRows) {
            auto& impulses = constraintImpulses.emplace_back();
            for (int row = 0; row < constraint->getNumRows(); ++row) {
                impulses.push_back(constraint->getAppliedImpulse(row));
            }
        }
        for (int i = 0; i < dispatcher.getNumManifolds(); ++i) {
            const auto* manifold = dispatcher.getManifoldByIndexInternal(i);
            for (int point = 0; point < manifold->getNumContacts(); ++point) {
                solvedWitnesses.push_back({sourceObject(manifold->getBody0()),
                                           sourceObject(manifold->getBody1()),
                                           manifold->getContactPoint(point)});
            }
        }
        return true;
    }

    void debugDraw(btIDebugDraw*) override {}

    void restoreSolvedImpulses() const {
        auto* dispatcher = world.getDispatcher();
        for (int i = 0; i < dispatcher->getNumManifolds(); ++i) {
            auto* manifold = dispatcher->getManifoldByIndexInternal(i);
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
                    point.m_appliedImpulse = solved.m_appliedImpulse;
                    point.m_prevRHS = solved.m_prevRHS;
                    point.m_appliedImpulseLateral1 = solved.m_appliedImpulseLateral1;
                    point.m_appliedImpulseLateral2 = solved.m_appliedImpulseLateral2;
                    point.m_lateralFrictionDir1 = sign * solved.m_lateralFrictionDir1;
                    point.m_lateralFrictionDir2 = sign * solved.m_lateralFrictionDir2;
                    point.m_contactPointFlags |= solved.m_contactPointFlags & BT_CONTACT_FLAG_LATERAL_FRICTION_INITIALIZED;
                    break;
                }
            }
        }
    }

    void updateAction(btCollisionWorld*, btScalar) override {
        // Match contacts in their solve frames before material witness
        // transport. The persistent ground witness keeps its solved load.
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
        installedContacts.publish(world, phaseContacts.data(), phaseContacts.size());
        shapesInstalled = true;
    }

    template<class Installation>
    void installStep(btScalar dt, const Installation& installation) {
        for (size_t i = 0; i < loads.size(); ++i) {
            MaterialImpulseHistory::reserve(loads[i].tree, contactImpulses[i].size());
        }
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
        if (!collectFoldPairs() || !collectParticipants()) {
            return false;
        }
        contactImpulses.resize(loads.size());
        const bool continuous = responsiveRigidBodies.empty() &&
            std::none_of(ordinaryColliders.begin(), ordinaryColliders.end(),
                         [&](auto* collider) { return hasResponsivePair(*collider); });
        const auto islands = continuous ? phaseIslands() : std::vector<PhaseIsland>{};
        if (islands.size() == 1 && prepareContactPhases(dt)) {
            MaterialIslandStep island(tree, terrain, loads, constraints);
            installStep(dt, island);
            return true;
        }
        const bool preparedPhases = continuous ?
                (islands.empty() ? preparePairedImpact(dt) : prepareDeforming(islands, dt)) :
                prepareRigidImpact(dt);
        if (!preparedPhases && !prepareTrial(dt)) {
            return false;
        }
        MaterialTrialInstall installation(world, loads, constraints,
                                          std::move(rigidResponses), std::move(rigidMotions));
        installStep(dt, installation);
        return true;
    }

public:
    static bool tryAdvance(btMultiBodyDynamicsWorld& world, btScalar dt) {
        if (world.getNumConstraints()) {
            return false;
        }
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
