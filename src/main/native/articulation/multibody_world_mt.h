#pragma once

// Stage W5 (P2): Native C++ multithreaded narrowphase & independent-island Featherstone
// multibody dynamics world for double-precision BT_THREADSAFE builds.
//
// Thread-safety invariants verified against pinned Bullet 3 (Libbulletjme 23.2.0):
// 1. No JNI calls ever occur on OpenMP worker threads: SparkCollisionDispatcherMt temporarily
//    detaches btContactCallbacks during parallel narrowphase and replays conceived/processed
//    callbacks on the main physics thread before solveConstraints().
// 2. Static/kinematic bodies are never mutated in btSequentialImpulseConstraintSolver::
//    getOrInitSolverBody(); dynamic bodies and btMultiBody trees belong to a single island.
//    Each worker thread solves islands using its own dedicated btMultiBodyConstraintSolver
//    (or TravelContactSolver) instance, eliminating all solver-state races.
// 3. Single-vehicle / single-island scenes bypass OpenMP regions completely (zero barrier
//    overhead, zero single-vehicle regression).

#ifdef ARTICULATION_LEGACY_D7
#include "material_install_scope.h"
#endif

#include "BulletCollision/CollisionDispatch/btCollisionDispatcherMt.h"
#include "BulletCollision/CollisionDispatch/btSimulationIslandManager.h"
#include "BulletCollision/CollisionShapes/btCollisionShape.h"
#include "BulletCollision/BroadphaseCollision/btOverlappingPairCache.h"
#include "BulletCollision/NarrowPhaseCollision/btPersistentManifold.h"
#include "BulletDynamics/Featherstone/btMultiBody.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraint.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraintSolver.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "LinearMath/btPoolAllocator.h"
#include "LinearMath/btQuickprof.h"
#include "LinearMath/btThreads.h"

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <exception>
#include <memory>
#include <mutex>
#include <typeinfo>
#include <vector>

#if BT_USE_OPENMP && BT_THREADSAFE
#include <omp.h>
#endif

namespace articulation {

inline int resolvePhysicsThreadCount() {
#if BT_USE_OPENMP && BT_THREADSAFE
    static const int resolved = []() {
        if (const char* env = std::getenv("SPARK_PHYSICS_THREADS")) {
            char* end = nullptr;
            const long parsed = std::strtol(env, &end, 10);
            if (end != env && parsed >= 1) {
                const int capped = static_cast<int>(
                        std::min<long>(parsed, static_cast<long>(BT_MAX_THREAD_COUNT)));
                return std::max(1, capped);
            }
        }
        const int maxThreads = omp_get_max_threads();
        if (maxThreads <= 1) {
            return 1;
        }
        // Calibrated against 1/2/4/6/8 thread scaling on 8C/16T: 4 workers matches/beats
        // 6-8 workers on 64/100-vehicle wall time while cutting worker CPU by 42-57% and
        // leaving cores free for MC main/render/terrain threads.
        if (maxThreads >= 8) {
            return std::clamp(maxThreads / 4, 4, 6);
        }
        return std::clamp(maxThreads / 2, 1, 4);
    }();
    return resolved;
#else
    return 1;
#endif
}

inline void configureSchedulerThreads() {
#if BT_THREADSAFE
    btITaskScheduler* pScheduler = btGetOpenMPTaskScheduler();
    if (pScheduler) {
        pScheduler->setNumThreads(resolvePhysicsThreadCount());
        btSetTaskScheduler(pScheduler);
    }
#endif
}

inline int currentOmpThreadSlot() {
#if BT_USE_OPENMP && BT_THREADSAFE
    return omp_get_thread_num();
#else
    return 0;
#endif
}

inline bool isMultiBodySleeping(const btMultiBody* bod) {
    if (!bod) {
        return true;
    }
    if (bod->getBaseCollider() && bod->getBaseCollider()->getActivationState() == ISLAND_SLEEPING) {
        return true;
    }
    const int numLinks = bod->getNumLinks();
    for (int i = 0; i < numLinks; ++i) {
        const btMultiBodyLinkCollider* col = bod->getLink(i).m_collider;
        if (col && col->getActivationState() == ISLAND_SLEEPING) {
            return true;
        }
    }
    return false;
}

inline bool resolveMtNarrowphaseEnabled() {
#if BT_USE_OPENMP && BT_THREADSAFE
    static const bool enabled = []() {
        if (const char* env = std::getenv("SPARK_PHYSICS_MT_NARROWPHASE")) {
            return env[0] != '0' && env[0] != 'f' && env[0] != 'F';
        }
        return true;
    }();
    return enabled;
#else
    return false;
#endif
}

class SparkCollisionDispatcherMt : public btCollisionDispatcherMt {
public:
    static constexpr int kParallelNarrowphasePairThreshold = 64;

    explicit SparkCollisionDispatcherMt(btCollisionConfiguration* config, int grainSize = 16)
        : btCollisionDispatcherMt(config, grainSize) {
        ensureBatchCapacity(BT_MAX_THREAD_COUNT);
    }

    btPersistentManifold* getNewManifold(
            const btCollisionObject* body0, const btCollisionObject* body1) BT_OVERRIDE {
        if (!m_batchUpdating) {
            return btCollisionDispatcherMt::getNewManifold(body0, body1);
        }
        const btScalar contactBreakingThreshold =
                (m_dispatcherFlags & btCollisionDispatcher::CD_USE_RELATIVE_CONTACT_BREAKING_THRESHOLD)
                        ? btMin(body0->getCollisionShape()->getContactBreakingThreshold(gContactBreakingThreshold),
                                body1->getCollisionShape()->getContactBreakingThreshold(gContactBreakingThreshold))
                        : gContactBreakingThreshold;
        const btScalar contactProcessingThreshold =
                btMin(body0->getContactProcessingThreshold(), body1->getContactProcessingThreshold());

        void* mem = m_persistentManifoldPoolAllocator->allocate(sizeof(btPersistentManifold));
        if (mem == nullptr) {
            if ((m_dispatcherFlags & CD_DISABLE_CONTACTPOOL_DYNAMIC_ALLOCATION) == 0) {
                mem = btAlignedAlloc(sizeof(btPersistentManifold), 16);
            } else {
                btAssert(0);
                return nullptr;
            }
        }
        btPersistentManifold* manifold = new (mem) btPersistentManifold(
                &m_callbacks, body0, body1, 0, contactBreakingThreshold, contactProcessingThreshold);
        const int slot = currentOmpThreadSlot();
        btAssert(slot >= 0 && slot < m_batchManifoldsPtr.size());
        m_batchManifoldsPtr[slot].push_back(manifold);
        return manifold;
    }

    void releaseManifold(btPersistentManifold* manifold) BT_OVERRIDE {
        if (!m_batchUpdating) {
            btCollisionDispatcherMt::releaseManifold(manifold);
            return;
        }
        const int slot = currentOmpThreadSlot();
        btAssert(slot >= 0 && slot < m_batchReleasePtr.size());
        m_batchReleasePtr[slot].push_back(manifold);
    }

    void dispatchAllCollisionPairs(
            btOverlappingPairCache* pairCache,
            const btDispatcherInfo& info,
            btDispatcher* dispatcher) BT_OVERRIDE {
        const int pairCount = pairCache->getNumOverlappingPairs();
        if (pairCount == 0) {
            return;
        }

        const int workers = resolvePhysicsThreadCount();
        // Fast single-threaded path for small scenes, deterministic mode, disabled flag, or started/ended callbacks.
        if (!resolveMtNarrowphaseEnabled() ||
            workers <= 1 ||
            pairCount < kParallelNarrowphasePairThreshold ||
            info.m_deterministicOverlappingPairs ||
            m_callbacks.m_contactStartedCallback != nullptr ||
            m_callbacks.m_contactEndedCallback != nullptr) {
            btCollisionDispatcher::dispatchAllCollisionPairs(pairCache, info, dispatcher);
            return;
        }

        const auto isDynamicActive = [](const btCollisionObject* obj) -> bool {
            return obj != nullptr && !obj->isStaticOrKinematicObject() && obj->isActive();
        };

        // Collect only pairs with at least one active non-static/non-kinematic body so
        // sleeping fleets (whose static terrain partner reports isActive()==true) never
        // wake OpenMP or burn narrowphase cycles.
        btBroadphasePair* pairArray = pairCache->getOverlappingPairArrayPtr();
        m_activePairIndices.clear();
        m_activePairIndices.reserve(static_cast<size_t>(pairCount));
        for (int i = 0; i < pairCount; ++i) {
            const auto* obj0 = static_cast<const btCollisionObject*>(pairArray[i].m_pProxy0->m_clientObject);
            const auto* obj1 = static_cast<const btCollisionObject*>(pairArray[i].m_pProxy1->m_clientObject);
            if (isDynamicActive(obj0) || isDynamicActive(obj1)) {
                m_activePairIndices.push_back(i);
            }
        }
        const int activeCount = static_cast<int>(m_activePairIndices.size());
        if (activeCount == 0) {
            return;
        }
        if (activeCount < kParallelNarrowphasePairThreshold) {
            btNearCallback nearCallback = getNearCallback();
            for (int k = 0; k < activeCount; ++k) {
                nearCallback(pairArray[m_activePairIndices[k]], *this, info);
            }
            return;
        }

#if BT_USE_OPENMP && BT_THREADSAFE
        const int workerCount = std::min(workers, int(BT_MAX_THREAD_COUNT));
        ensureBatchCapacity(workerCount);

        // Detach JNI contact callbacks so worker threads execute pure C++ narrowphase only.
        const ContactConceivedCallback savedConceived = m_callbacks.m_contactConceivedCallback;
        const ContactProcessedCallback savedProcessed = m_callbacks.m_contactProcessedCallback;
        m_callbacks.m_contactConceivedCallback = nullptr;
        m_callbacks.m_contactProcessedCallback = nullptr;

        btNearCallback nearCallback = getNearCallback();

        m_batchUpdating = true;
        std::exception_ptr firstException = nullptr;
        std::mutex exceptionMutex;

        #pragma omp parallel for schedule(dynamic, 16) num_threads(workerCount)
        for (int k = 0; k < activeCount; ++k) {
            try {
                nearCallback(pairArray[m_activePairIndices[k]], *this, info);
            } catch (...) {
                std::lock_guard<std::mutex> lock(exceptionMutex);
                if (!firstException) {
                    firstException = std::current_exception();
                }
            }
        }
        m_batchUpdating = false;

        // Merge newly allocated manifolds on the main physics thread.
        for (int s = 0; s < workerCount; ++s) {
            btAlignedObjectArray<btPersistentManifold*>& created = m_batchManifoldsPtr[s];
            for (int j = 0; j < created.size(); ++j) {
                btPersistentManifold* manifold = created[j];
                manifold->m_index1a = m_manifoldsPtr.size();
                m_manifoldsPtr.push_back(manifold);
            }
            created.resizeNoInitialize(0);
        }

        // Release queued manifolds on the main physics thread.
        for (int s = 0; s < workerCount; ++s) {
            btAlignedObjectArray<btPersistentManifold*>& released = m_batchReleasePtr[s];
            for (int j = 0; j < released.size(); ++j) {
                releaseManifold(released[j]);
            }
            released.resizeNoInitialize(0);
        }

        for (int i = 0; i < m_manifoldsPtr.size(); ++i) {
            m_manifoldsPtr[i]->m_index1a = i;
        }

        // Restore JNI callbacks before replaying or rethrowing.
        m_callbacks.m_contactConceivedCallback = savedConceived;
        m_callbacks.m_contactProcessedCallback = savedProcessed;

        if (firstException) {
            std::rethrow_exception(firstException);
        }

        // Replay contactConceived (filterable) and contactProcessed on the main physics thread before solve.
        if (savedProcessed != nullptr || savedConceived != nullptr) {
            const int manifoldCount = m_manifoldsPtr.size();
            for (int i = 0; i < manifoldCount; ++i) {
                btPersistentManifold* manifold = m_manifoldsPtr[i];
                const int numContacts = manifold->getNumContacts();
                if (numContacts <= 0) {
                    continue;
                }
                const btCollisionObject* body0 = manifold->getBody0();
                const btCollisionObject* body1 = manifold->getBody1();
                if ((!isDynamicActive(body0) && !isDynamicActive(body1)) || !needsCollision(body0, body1)) {
                    continue;
                }
                if (savedConceived != nullptr) {
                    for (int j = manifold->getNumContacts() - 1; j >= 0; --j) {
                        btManifoldPoint& pt = manifold->getContactPoint(j);
                        if (!savedConceived(pt, manifold, body0, body1)) {
                            manifold->removeContactPoint(j);
                        }
                    }
                }
                if (savedProcessed != nullptr) {
                    const int remainingContacts = manifold->getNumContacts();
                    for (int j = 0; j < remainingContacts; ++j) {
                        btManifoldPoint& pt = manifold->getContactPoint(j);
                        if (pt.m_lifeTime >= 1) {
                            savedProcessed(
                                    pt,
                                    const_cast<btCollisionObject*>(body0),
                                    const_cast<btCollisionObject*>(body1));
                        }
                    }
                }
            }
        }
#else
        btCollisionDispatcher::dispatchAllCollisionPairs(pairCache, info, dispatcher);
#endif
    }

private:
    std::vector<int> m_activePairIndices;

    void ensureBatchCapacity(int required) {
        if (m_batchManifoldsPtr.size() < required) {
            m_batchManifoldsPtr.resize(required);
        }
        if (m_batchReleasePtr.size() < required) {
            m_batchReleasePtr.resize(required);
        }
    }
};

class SparkMultiBodyDynamicsWorldMt : public btMultiBodyDynamicsWorld {
public:
    SparkMultiBodyDynamicsWorldMt(
            btDispatcher* dispatcher,
            btBroadphaseInterface* pairCache,
            btMultiBodyConstraintSolver* constraintSolver,
            btCollisionConfiguration* collisionConfiguration)
        : btMultiBodyDynamicsWorld(dispatcher, pairCache, constraintSolver, collisionConfiguration),
          m_defaultSolver(constraintSolver),
          m_collector(dispatcher) {}

    ~SparkMultiBodyDynamicsWorldMt() override = default;

    // Ensures a persistent pool of custom solvers (e.g., TravelContactSolver) owned by this world,
    // avoiding per-step heap allocations and enabling multi-island parallel solving with them.
    template <typename SolverT>
    SolverT* ensureCustomSolverPool(int requiredCount) {
        const int count = std::max(1, requiredCount);
        const std::type_info* typeId = &typeid(SolverT);
        if (m_customSolverPoolType != typeId) {
            m_customSolverPool.clear();
            m_customSolverPoolType = typeId;
        }
        while (static_cast<int>(m_customSolverPool.size()) < count) {
            m_customSolverPool.push_back(std::make_unique<SolverT>());
        }
        return static_cast<SolverT*>(m_customSolverPool[0].get());
    }

    class ScopedCustomSolverPool {
    public:
        ScopedCustomSolverPool(
                SparkMultiBodyDynamicsWorldMt& world,
                btMultiBodyConstraintSolver* primaryPoolSolver)
            : m_world(world),
              m_previousSolver(world.m_multiBodyConstraintSolver),
              m_previousUseCustom(world.m_useCustomSolverPool) {
            m_world.setMultiBodyConstraintSolver(primaryPoolSolver);
            m_world.m_useCustomSolverPool = true;
        }

        ~ScopedCustomSolverPool() {
            m_world.m_useCustomSolverPool = m_previousUseCustom;
            m_world.setMultiBodyConstraintSolver(m_previousSolver);
        }

        ScopedCustomSolverPool(const ScopedCustomSolverPool&) = delete;
        ScopedCustomSolverPool& operator=(const ScopedCustomSolverPool&) = delete;

    private:
        SparkMultiBodyDynamicsWorldMt& m_world;
        btMultiBodyConstraintSolver* m_previousSolver;
        bool m_previousUseCustom;
    };

    void solveConstraints(btContactSolverInfo& solverInfo) override {
        solveExternalForces(solverInfo);
        solveIslandsAndPostStep(solverInfo);
    }

    void solveExternalForces(btContactSolverInfo& solverInfo) override {
        BT_PROFILE("SparkMt::solveExternalForces");

        const int numMultiBodies = m_multiBodies.size();
        const int workers = resolvePhysicsThreadCount();
        const bool jointFeedbackWorld = getSolverInfo().m_jointFeedbackInWorldSpace;
        const bool jointFeedbackFrame = getSolverInfo().m_jointFeedbackInJointFrame;

        // Sort rigid and multibody constraints by island id.
        m_sortedConstraints.resize(m_constraints.size());
        for (int i = 0; i < getNumConstraints(); ++i) {
            m_sortedConstraints[i] = m_constraints[i];
        }
        m_sortedConstraints.quickSort(btSortConstraintOnIslandPredicate2());

        m_sortedMultiBodyConstraints.resize(m_multiBodyConstraints.size());
        for (int i = 0; i < m_multiBodyConstraints.size(); ++i) {
            m_sortedMultiBodyConstraints[i] = m_multiBodyConstraints[i];
        }
        m_sortedMultiBodyConstraints.quickSort(btSortMultiBodyConstraintOnIslandPredicate());

        // Single fused pass per multibody: forwardKinematics + clearConstraintForces + non-RK4 ABA.
        bool hasRk4Body = false;
        int activeNonRk4Count = 0;
        for (int i = 0; i < numMultiBodies; ++i) {
            btMultiBody* bod = m_multiBodies[i];
            if (!bod) {
                continue;
            }
            if (bod->isUsingRK4Integration()) {
                hasRk4Body = true;
            } else if (!isMultiBodySleeping(bod)) {
                ++activeNonRk4Count;
            }
        }

        if (hasRk4Body) {
            // Preserve exact upstream RK4 path if any multibody opts into RK4.
            btMultiBodyDynamicsWorld::solveExternalForces(solverInfo);
            return;
        }

#if BT_USE_OPENMP && BT_THREADSAFE
        if (activeNonRk4Count == 0) {
            return;
        }
        if (workers > 1 && activeNonRk4Count >= 2) {
            const int workerCount = std::min(workers, activeNonRk4Count);
            ensureThreadScratch(workerCount);
            std::exception_ptr firstException = nullptr;
            std::mutex exceptionMutex;

            #pragma omp parallel for schedule(dynamic, 1) num_threads(workerCount)
            for (int i = 0; i < numMultiBodies; ++i) {
                try {
                    btMultiBody* bod = m_multiBodies[i];
                    if (!bod || isMultiBodySleeping(bod)) {
                        continue;
                    }
                    ThreadScratch& scratch = m_threadScratch[currentOmpThreadSlot()];
                    bod->forwardKinematics(scratch.worldToLocal, scratch.localOrigin);
                    bod->clearConstraintForces();
                    const int n = bod->getNumLinks() + 1;
                    scratch.r.resize(n);
                    scratch.v.resize(n);
                    scratch.m.resize(n);
                    bod->computeAccelerationsArticulatedBodyAlgorithmMultiDof(
                            solverInfo.m_timeStep,
                            scratch.r,
                            scratch.v,
                            scratch.m,
                            false,
                            jointFeedbackWorld,
                            jointFeedbackFrame);
                } catch (...) {
                    std::lock_guard<std::mutex> lock(exceptionMutex);
                    if (!firstException) {
                        firstException = std::current_exception();
                    }
                }
            }
            if (firstException) {
                std::rethrow_exception(firstException);
            }
            return;
        }
#endif

        // Single-body / single-thread fast path (zero OpenMP overhead).
        for (int i = 0; i < numMultiBodies; ++i) {
            btMultiBody* bod = m_multiBodies[i];
            if (!bod || isMultiBodySleeping(bod)) {
                continue;
            }
            bod->forwardKinematics(m_scratch_world_to_local, m_scratch_local_origin);
            bod->clearConstraintForces();
            const int n = bod->getNumLinks() + 1;
            m_scratch_r.resize(n);
            m_scratch_v.resize(n);
            m_scratch_m.resize(n);
            bod->computeAccelerationsArticulatedBodyAlgorithmMultiDof(
                    solverInfo.m_timeStep,
                    m_scratch_r,
                    m_scratch_v,
                    m_scratch_m,
                    false,
                    jointFeedbackWorld,
                    jointFeedbackFrame);
        }
    }

    void integrateTransforms(btScalar timeStep) override {
        btDiscreteDynamicsWorld::integrateTransforms(timeStep);
        integrateMultiBodyTransformsMt(timeStep);
    }

    void predictUnconstraintMotion(btScalar timeStep) override {
        btDiscreteDynamicsWorld::predictUnconstraintMotion(timeStep);
        predictMultiBodyTransformsMt(timeStep);
    }

private:
    struct alignas(64) ThreadScratch {
        btAlignedObjectArray<btQuaternion> worldToLocal;
        btAlignedObjectArray<btVector3> localOrigin;
        btAlignedObjectArray<btScalar> r;
        btAlignedObjectArray<btVector3> v;
        btAlignedObjectArray<btMatrix3x3> m;
    };

    struct IslandSlice {
        int islandId;
        int bodyOffset;
        int bodyCount;
        btPersistentManifold** manifolds;
        int manifoldCount;
        btTypedConstraint** constraints;
        int constraintCount;
        btMultiBodyConstraint** multiBodyConstraints;
        int multiBodyConstraintCount;
        int weight;
    };

    class ParallelIslandCollector : public btSimulationIslandManager::IslandCallback {
    public:
        explicit ParallelIslandCollector(btDispatcher* dispatcher)
            : m_dispatcher(dispatcher) {}

        void setup(
                btContactSolverInfo* solverInfo,
                btMultiBodyConstraintSolver* fallbackSolver,
                btTypedConstraint** sortedConstraints,
                int numConstraints,
                btMultiBodyConstraint** sortedMultiBodyConstraints,
                int numMultiBodyConstraints,
                btIDebugDraw* debugDrawer) {
            m_solverInfo = solverInfo;
            m_fallbackSolver = fallbackSolver;
            m_sortedConstraints = sortedConstraints;
            m_numConstraints = numConstraints;
            m_sortedMultiBodyConstraints = sortedMultiBodyConstraints;
            m_numMultiBodyConstraints = numMultiBodyConstraints;
            m_debugDrawer = debugDrawer;
            m_allBodies.clear();
            m_islands.clear();
            m_unsplitSolved = false;
        }

        void processIsland(
                btCollisionObject** bodies,
                int numBodies,
                btPersistentManifold** manifolds,
                int numManifolds,
                int islandId) override {
            if (islandId < 0) {
                m_unsplitSolved = true;
                m_fallbackSolver->solveMultiBodyGroup(
                        bodies,
                        numBodies,
                        manifolds,
                        numManifolds,
                        m_sortedConstraints,
                        m_numConstraints,
                        m_sortedMultiBodyConstraints,
                        m_numMultiBodyConstraints,
                        *m_solverInfo,
                        m_debugDrawer,
                        m_dispatcher);
                return;
            }

            // O(log C) range lookup on island-sorted constraints (replaces Bullet's O(I*C) scan).
            btTypedConstraint** startConstraint = nullptr;
            int numCurConstraints = 0;
            if (m_numConstraints > 0) {
                btTypedConstraint** begin = m_sortedConstraints;
                btTypedConstraint** end = m_sortedConstraints + m_numConstraints;
                btTypedConstraint** first = std::lower_bound(
                        begin, end, islandId,
                        [](const btTypedConstraint* c, int id) {
                            return btGetConstraintIslandId2(c) < id;
                        });
                if (first != end && btGetConstraintIslandId2(*first) == islandId) {
                    startConstraint = first;
                    btTypedConstraint** it = first;
                    while (it != end && btGetConstraintIslandId2(*it) == islandId) {
                        ++it;
                    }
                    numCurConstraints = static_cast<int>(it - first);
                }
            }

            btMultiBodyConstraint** startMultiBodyConstraint = nullptr;
            int numCurMultiBodyConstraints = 0;
            if (m_numMultiBodyConstraints > 0) {
                btMultiBodyConstraint** begin = m_sortedMultiBodyConstraints;
                btMultiBodyConstraint** end = m_sortedMultiBodyConstraints + m_numMultiBodyConstraints;
                btMultiBodyConstraint** first = std::lower_bound(
                        begin, end, islandId,
                        [](const btMultiBodyConstraint* c, int id) {
                            return btGetMultiBodyConstraintIslandId(c) < id;
                        });
                if (first != end && btGetMultiBodyConstraintIslandId(*first) == islandId) {
                    startMultiBodyConstraint = first;
                    btMultiBodyConstraint** it = first;
                    while (it != end && btGetMultiBodyConstraintIslandId(*it) == islandId) {
                        ++it;
                    }
                    numCurMultiBodyConstraints = static_cast<int>(it - first);
                }
            }

            const int bodyOffset = static_cast<int>(m_allBodies.size());
            for (int i = 0; i < numBodies; ++i) {
                if ((bodies[i]->getInternalType() & btCollisionObject::CO_SOFT_BODY) == 0) {
                    m_allBodies.push_back(bodies[i]);
                }
            }
            const int bodyCount = static_cast<int>(m_allBodies.size()) - bodyOffset;

            if (bodyCount == 0 && numManifolds == 0 && numCurConstraints == 0 && numCurMultiBodyConstraints == 0) {
                return;
            }

            const int weight = numManifolds * 6 + numCurMultiBodyConstraints * 3 + numCurConstraints * 2 + bodyCount;
            m_islands.push_back(IslandSlice{
                    islandId,
                    bodyOffset,
                    bodyCount,
                    manifolds,
                    numManifolds,
                    startConstraint,
                    numCurConstraints,
                    startMultiBodyConstraint,
                    numCurMultiBodyConstraints,
                    weight
            });
        }

        std::vector<btCollisionObject*> m_allBodies;
        std::vector<IslandSlice> m_islands;
        bool m_unsplitSolved = false;

    private:
        btDispatcher* m_dispatcher;
        btContactSolverInfo* m_solverInfo = nullptr;
        btMultiBodyConstraintSolver* m_fallbackSolver = nullptr;
        btTypedConstraint** m_sortedConstraints = nullptr;
        int m_numConstraints = 0;
        btMultiBodyConstraint** m_sortedMultiBodyConstraints = nullptr;
        int m_numMultiBodyConstraints = 0;
        btIDebugDraw* m_debugDrawer = nullptr;
    };

    void ensureThreadScratch(int required) {
        if (static_cast<int>(m_threadScratch.size()) < required) {
            m_threadScratch.resize(required);
        }
    }

    void ensureDefaultSolverPool(int required) {
        const int extraNeeded = std::max(0, required - 1);
        while (static_cast<int>(m_extraDefaultSolvers.size()) < extraNeeded) {
            m_extraDefaultSolvers.push_back(std::make_unique<btMultiBodyConstraintSolver>());
        }
    }

    void solveIslandsAndPostStep(btContactSolverInfo& solverInfo) {
        BT_PROFILE("SparkMt::solveIslands");

        btTypedConstraint** constraintsPtr = getNumConstraints() ? &m_sortedConstraints[0] : nullptr;
        btMultiBodyConstraint** sortedMbConstraints =
                m_sortedMultiBodyConstraints.size() ? &m_sortedMultiBodyConstraints[0] : nullptr;

        m_collector.setup(
                &solverInfo,
                m_multiBodyConstraintSolver,
                constraintsPtr,
                m_sortedConstraints.size(),
                sortedMbConstraints,
                m_sortedMultiBodyConstraints.size(),
                getDebugDrawer());

        m_islandManager->buildAndProcessIslands(
                getCollisionWorld()->getDispatcher(), getCollisionWorld(), &m_collector);

        if (!m_collector.m_unsplitSolved && !m_collector.m_islands.empty()) {
            const int islandCount = static_cast<int>(m_collector.m_islands.size());
            const int workers = resolvePhysicsThreadCount();
            const bool analyticsEnabled = (solverInfo.m_reportSolverAnalytics & 1) != 0;

            const bool useCustomPool =
                    m_useCustomSolverPool &&
                    !m_customSolverPool.empty() &&
                    m_multiBodyConstraintSolver == m_customSolverPool[0].get();
            const bool useDefaultPool =
                    !useCustomPool &&
                    m_multiBodyConstraintSolver == m_defaultSolver;

            const bool canParallelSolve =
#if BT_USE_OPENMP && BT_THREADSAFE
#ifdef ARTICULATION_LEGACY_D7
                    !MaterialInstallScope::active() &&
#endif
                    workers > 1 &&
                    islandCount >= 2 &&
                    m_debugDrawer == nullptr &&
                    !analyticsEnabled &&
                    (useDefaultPool || useCustomPool);
#else
                    false;
#endif

            const int numCollisionObjects = getCollisionWorld()->getNumCollisionObjects();
            const int numManifolds = getCollisionWorld()->getDispatcher()->getNumManifolds();
            btDispatcher* dispatcher = getCollisionWorld()->getDispatcher();

            if (!canParallelSolve) {
                m_constraintSolver->prepareSolve(numCollisionObjects, numManifolds);
                for (int i = 0; i < islandCount; ++i) {
                    const IslandSlice& s = m_collector.m_islands[i];
                    btCollisionObject** bodies =
                            s.bodyCount ? &m_collector.m_allBodies[s.bodyOffset] : nullptr;
                    m_multiBodyConstraintSolver->solveMultiBodyGroup(
                            bodies,
                            s.bodyCount,
                            s.manifolds,
                            s.manifoldCount,
                            s.constraints,
                            s.constraintCount,
                            s.multiBodyConstraints,
                            s.multiBodyConstraintCount,
                            solverInfo,
                            m_debugDrawer,
                            dispatcher);
                    if (analyticsEnabled && s.bodyCount > 0) {
                        m_multiBodyConstraintSolver->m_analyticsData.m_islandId = s.islandId;
                        m_solverMultiBodyIslandCallback->m_islandAnalyticsData.push_back(
                                m_multiBodyConstraintSolver->m_analyticsData);
                    }
                }
                m_constraintSolver->allSolved(solverInfo, m_debugDrawer);
            } else {
#if BT_USE_OPENMP && BT_THREADSAFE
                // LPT 重岛优先排序 + 轻岛批量打包，兼顾大载具尾延迟与大量小岛原子争抢开销。
                std::sort(
                        m_collector.m_islands.begin(),
                        m_collector.m_islands.end(),
                        [](const IslandSlice& a, const IslandSlice& b) {
                            return a.weight > b.weight;
                        });

                m_islandBatches.clear();
                static constexpr int kLightIslandWeight = 48;
                static constexpr int kMaxLightIslandsPerBatch = 4;
                int cursor = 0;
                while (cursor < islandCount) {
                    if (m_collector.m_islands[cursor].weight > kLightIslandWeight) {
                        m_islandBatches.push_back({cursor, cursor + 1});
                        ++cursor;
                    } else {
                        const int end = std::min(islandCount, cursor + kMaxLightIslandsPerBatch);
                        m_islandBatches.push_back({cursor, end});
                        cursor = end;
                    }
                }
                const int batchCount = static_cast<int>(m_islandBatches.size());

                int workerCount = std::min(workers, batchCount);
                if (useCustomPool) {
                    workerCount = std::min(workerCount, static_cast<int>(m_customSolverPool.size()));
                } else {
                    ensureDefaultSolverPool(workerCount);
                }

                m_activeSolverSlots.resize(workerCount);
                if (useCustomPool) {
                    for (int w = 0; w < workerCount; ++w) {
                        m_activeSolverSlots[w] = m_customSolverPool[w].get();
                    }
                } else {
                    m_activeSolverSlots[0] = m_defaultSolver;
                    for (int w = 1; w < workerCount; ++w) {
                        m_activeSolverSlots[w] = m_extraDefaultSolvers[w - 1].get();
                    }
                }

                for (int w = 0; w < workerCount; ++w) {
                    m_activeSolverSlots[w]->prepareSolve(numCollisionObjects, numManifolds);
                }

                std::atomic<int> nextBatch{0};
                std::exception_ptr firstException = nullptr;
                std::mutex exceptionMutex;

                #pragma omp parallel num_threads(workerCount)
                {
                    const int slot = omp_get_thread_num();
                    btMultiBodyConstraintSolver* solver = m_activeSolverSlots[slot];
                    while (true) {
                        const int bIdx = nextBatch.fetch_add(1, std::memory_order_relaxed);
                        if (bIdx >= batchCount) {
                            break;
                        }
                        const IslandBatch& batch = m_islandBatches[bIdx];
                        for (int idx = batch.begin; idx < batch.end; ++idx) {
                            const IslandSlice& s = m_collector.m_islands[idx];
                            btCollisionObject** bodies =
                                    s.bodyCount ? &m_collector.m_allBodies[s.bodyOffset] : nullptr;
                            try {
                                solver->solveMultiBodyGroup(
                                        bodies,
                                        s.bodyCount,
                                        s.manifolds,
                                        s.manifoldCount,
                                        s.constraints,
                                        s.constraintCount,
                                        s.multiBodyConstraints,
                                        s.multiBodyConstraintCount,
                                        solverInfo,
                                        nullptr,
                                        dispatcher);
                            } catch (...) {
                                std::lock_guard<std::mutex> lock(exceptionMutex);
                                if (!firstException) {
                                    firstException = std::current_exception();
                                }
                            }
                        }
                    }
                }

                for (int w = 0; w < workerCount; ++w) {
                    m_activeSolverSlots[w]->allSolved(solverInfo, m_debugDrawer);
                }

                if (firstException) {
                    std::rethrow_exception(firstException);
                }
#endif
            }
        } else if (m_collector.m_unsplitSolved) {
            m_constraintSolver->allSolved(solverInfo, m_debugDrawer);
        }

        // Optional joint feedback constraint pass + deltaV commit (skip sleeping multibodies).
        const int numMultiBodies = m_multiBodies.size();
        const bool jointFeedbackWorld = getSolverInfo().m_jointFeedbackInWorldSpace;
        const bool jointFeedbackFrame = getSolverInfo().m_jointFeedbackInJointFrame;
        for (int i = 0; i < numMultiBodies; ++i) {
            btMultiBody* bod = m_multiBodies[i];
            if (!bod || isMultiBodySleeping(bod)) {
                continue;
            }
            if (bod->internalNeedsJointFeedback() && !bod->isUsingRK4Integration()) {
                const int n = bod->getNumLinks() + 1;
                m_scratch_r.resize(n);
                m_scratch_v.resize(n);
                m_scratch_m.resize(n);
                bod->computeAccelerationsArticulatedBodyAlgorithmMultiDof(
                        solverInfo.m_timeStep,
                        m_scratch_r,
                        m_scratch_v,
                        m_scratch_m,
                        true,
                        jointFeedbackWorld,
                        jointFeedbackFrame);
            }
            bod->processDeltaVeeMultiDof2();
        }
    }

    void integrateMultiBodyTransformsMt(btScalar timeStep) {
        BT_PROFILE("SparkMt::integrateMultiBodyTransforms");
        const int numMultiBodies = m_multiBodies.size();
        if (numMultiBodies == 0) {
            return;
        }
        const int workers = resolvePhysicsThreadCount();
        int activeCount = 0;
        for (int i = 0; i < numMultiBodies; ++i) {
            if (m_multiBodies[i] && !isMultiBodySleeping(m_multiBodies[i])) {
                ++activeCount;
            }
        }
        if (activeCount == 0) {
            // Preserve upstream btMultiBodyDynamicsWorld::integrateMultiBodyTransforms semantics:
            // bodies that transitioned from WANTS_DEACTIVATION -> ISLAND_SLEEPING during this step's
            // buildAndProcessIslands() already received gravity acceleration in solveExternalForces()
            // without a contact solve, so their velocities must still be cleared when no body is active.
            for (int i = 0; i < numMultiBodies; ++i) {
                if (m_multiBodies[i]) {
                    m_multiBodies[i]->clearVelocities();
                }
            }
            return;
        }

#if BT_USE_OPENMP && BT_THREADSAFE
        if (workers > 1 && activeCount >= 2) {
            const int workerCount = std::min(workers, numMultiBodies);
            ensureThreadScratch(workerCount);
            #pragma omp parallel for schedule(dynamic, 1) num_threads(workerCount)
            for (int b = 0; b < numMultiBodies; ++b) {
                btMultiBody* bod = m_multiBodies[b];
                if (!bod) {
                    continue;
                }
                if (!isMultiBodySleeping(bod)) {
                    bod->addSplitV();
                    const int nLinks = bod->getNumLinks();
                    if (!bod->isPosUpdated()) {
                        bod->stepPositionsMultiDof(timeStep);
                    } else {
                        btScalar* pRealBuf = const_cast<btScalar*>(bod->getVelocityVector());
                        pRealBuf += 6 + bod->getNumDofs() + bod->getNumDofs() * bod->getNumDofs();
                        bod->stepPositionsMultiDof(1, 0, pRealBuf);
                        bod->setPosUpdated(false);
                    }
                    ThreadScratch& scratch = m_threadScratch[currentOmpThreadSlot()];
                    scratch.worldToLocal.resize(nLinks + 1);
                    scratch.localOrigin.resize(nLinks + 1);
                    bod->updateCollisionObjectWorldTransforms(scratch.worldToLocal, scratch.localOrigin);
                    bod->substractSplitV();
                } else {
                    bod->clearVelocities();
                }
            }
            return;
        }
#endif

        integrateMultiBodyTransforms(timeStep);
    }

    void predictMultiBodyTransformsMt(btScalar timeStep) {
        const int numMultiBodies = m_multiBodies.size();
        if (numMultiBodies == 0) {
            return;
        }
        const int workers = resolvePhysicsThreadCount();
        int activeCount = 0;
        for (int i = 0; i < numMultiBodies; ++i) {
            if (m_multiBodies[i] && !isMultiBodySleeping(m_multiBodies[i])) {
                ++activeCount;
            }
        }
        if (activeCount == 0) {
            // Preserve upstream btMultiBodyDynamicsWorld::integrateMultiBodyTransforms semantics:
            // bodies that transitioned from WANTS_DEACTIVATION -> ISLAND_SLEEPING during this step's
            // buildAndProcessIslands() already received gravity acceleration in solveExternalForces()
            // without a contact solve, so their velocities must still be cleared when no body is active.
            for (int i = 0; i < numMultiBodies; ++i) {
                if (m_multiBodies[i]) {
                    m_multiBodies[i]->clearVelocities();
                }
            }
            return;
        }

#if BT_USE_OPENMP && BT_THREADSAFE
        if (workers > 1 && activeCount >= 2) {
            const int workerCount = std::min(workers, numMultiBodies);
            ensureThreadScratch(workerCount);
            #pragma omp parallel for schedule(dynamic, 1) num_threads(workerCount)
            for (int b = 0; b < numMultiBodies; ++b) {
                btMultiBody* bod = m_multiBodies[b];
                if (!bod) {
                    continue;
                }
                if (!isMultiBodySleeping(bod)) {
                    const int nLinks = bod->getNumLinks();
                    bod->predictPositionsMultiDof(timeStep);
                    ThreadScratch& scratch = m_threadScratch[currentOmpThreadSlot()];
                    scratch.worldToLocal.resize(nLinks + 1);
                    scratch.localOrigin.resize(nLinks + 1);
                    bod->updateCollisionObjectInterpolationWorldTransforms(
                            scratch.worldToLocal, scratch.localOrigin);
                } else {
                    bod->clearVelocities();
                }
            }
            return;
        }
#endif

        predictMultiBodyTransforms(timeStep);
    }

    struct IslandBatch {
        int begin;
        int end;
    };

    btMultiBodyConstraintSolver* m_defaultSolver = nullptr;
    std::vector<std::unique_ptr<btMultiBodyConstraintSolver>> m_extraDefaultSolvers;
    std::vector<std::unique_ptr<btMultiBodyConstraintSolver>> m_customSolverPool;
    const std::type_info* m_customSolverPoolType = nullptr;
    bool m_useCustomSolverPool = false;
    std::vector<btMultiBodyConstraintSolver*> m_activeSolverSlots;
    std::vector<IslandBatch> m_islandBatches;
    std::vector<ThreadScratch> m_threadScratch;
    ParallelIslandCollector m_collector;
};

}  // namespace articulation
