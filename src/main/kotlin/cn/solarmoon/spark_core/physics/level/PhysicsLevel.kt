package cn.solarmoon.spark_core.physics.level

import cn.solarmoon.spark_core.SparkCore
import cn.solarmoon.spark_core.event.PhysicsEntityTickEvent
import cn.solarmoon.spark_core.event.PhysicsLevelInitEvent
import cn.solarmoon.spark_core.event.PhysicsLevelTickEvent
import cn.solarmoon.spark_core.physics.SparkPhysics
import cn.solarmoon.spark_core.physics.PhysicsVehicle
import cn.solarmoon.spark_core.physics.articulation.MultiBodyQueries
import cn.solarmoon.spark_core.physics.articulation.MultiBodySteps
import cn.solarmoon.spark_core.physics.body.*
import cn.solarmoon.spark_core.physics.terrain.PhysicsChunkManager
import cn.solarmoon.spark_core.physics.terrain.BlockShapeManager
import cn.solarmoon.spark_core.physics.query.TerrainRayHit
import cn.solarmoon.spark_core.physics.query.PhysicsThreadGuard
import cn.solarmoon.spark_core.physics.query.TerrainRayMath
import cn.solarmoon.spark_core.physics.query.TerrainRayQuery
import cn.solarmoon.spark_core.physics.toBullet
import cn.solarmoon.spark_core.util.PPhase
import cn.solarmoon.spark_core.util.Subscription
import cn.solarmoon.spark_core.util.TaskSubmitOffice
import com.jme3.bullet.MultiBodySpace
import com.jme3.bullet.PhysicsSpace
import com.jme3.bullet.PhysicsTickListener
import com.jme3.bullet.StepFlag
import com.jme3.bullet.collision.PhysicsCollisionObject
import com.jme3.bullet.collision.PhysicsRayTestResult
import com.jme3.bullet.collision.shapes.BoxCollisionShape
import com.jme3.bullet.joints.PhysicsJoint
import com.jme3.bullet.objects.MultiBodyCollider
import com.jme3.bullet.objects.PhysicsRigidBody
import com.jme3.math.Vector3f
import net.minecraft.world.entity.Entity
import net.minecraft.world.level.Level
import net.minecraft.world.phys.Vec3
import net.minecraftforge.common.MinecraftForge
import java.util.concurrent.*
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.atomic.AtomicLong
import java.util.concurrent.atomic.AtomicReference
import kotlin.math.abs

open class PhysicsLevel(
    val name: String,
    open val mcLevel: Level
) : AutoCloseable, TaskSubmitOffice, PhysicsTickListener {
    companion object {
        /** Base rate used by the rigid-body backend. */
        const val TPS = 60
        private const val MULTIBODY_ITERATIONS = 20
        /** Safety bound so a task that keeps enqueueing work cannot hang shutdown. */
        private const val MAX_DRAIN_ROUNDS = 64
        private const val CLOSE_TIMEOUT_SECONDS = 10L
    }

    private val executor: ExecutorService = Executors.newSingleThreadExecutor { runnable ->
        Thread(runnable, name).apply { isDaemon = true }
    }
    private val stateRef = AtomicReference(PhysicsLevelState.NEW)
    /**
     * Single admission/close protocol. Keeping it in its own class lets the
     * race-sensitive parts be unit tested without a Minecraft level.
     */
    private val lifecycle = PhysicsLifecycleGate(object : PhysicsLifecycleHost {
        override val levelName: String get() = name
        override val lifecycleState: PhysicsLevelState get() = stateRef.get()
        override fun transitionTo(state: PhysicsLevelState) {
            stateRef.set(state)
        }

        override fun enqueue(phase: PPhase, task: () -> Unit) {
            immediateTasks.computeIfAbsent(phase) { ConcurrentLinkedQueue() }.add(task)
        }

        override fun enqueueDeduplicated(phase: PPhase, key: String, task: () -> Unit) {
            deduplicatedTasks.computeIfAbsent(phase) { ConcurrentHashMap() }[key] = task
        }
    })
    private val cleanupScheduled = AtomicBoolean(false)
    private val stepQueued = AtomicBoolean(false)
    private val articulated = System.getProperty("spark.physics.articulation.level") != "false"
    private val baseStepsPerSecond = if (articulated) MultiBodySteps.levelStepHz() else TPS
    val baseStepSeconds: Double = 1.0 / baseStepsPerSecond
    private val stepBacklog = PhysicsStepBacklog(baseStepsPerSecond)
    val stepProgress: PhysicsStepProgress get() = stepBacklog.progress
    private val requestedPoses = AtomicReference<Map<Entity, EntityPose>>(emptyMap())
    private val restartCount = AtomicInteger(0)
    private val physicsTick = AtomicLong(0)
    private val droppedFrames = AtomicLong(0)
    /** Main-thread terrain scheduling cost accumulated across rejected frame requests. */
    private val pendingTerrainRequestNanos = AtomicLong(0)
    private val pendingTerrainRequestCalls = AtomicInteger(0)
    private val pendingDroppedFrameRequests = AtomicInteger(0)
    /** Changes when the native world is recreated; interpolation must not cross it. */
    private val worldEpoch = AtomicLong(0)
    private val trackedEntities = ConcurrentHashMap.newKeySet<Entity>()
    private val registeredBodies = ConcurrentHashMap.newKeySet<PhysicsCollisionObject>()
    private val registeredJoints = ConcurrentHashMap.newKeySet<PhysicsJoint>()
    private val immediateTasks = ConcurrentHashMap<PPhase, ConcurrentLinkedQueue<() -> Unit>>()
    private val deduplicatedTasks = ConcurrentHashMap<PPhase, ConcurrentHashMap<String, () -> Unit>>()
    /**
     * Run on the physics thread after every completed substep. Used by generic
     * runtimes that must publish a fresh snapshot per substep; exceptions are
     * logged and never abort the step.
     */
    private val postStepListeners = CopyOnWriteArrayList<() -> Unit>()
    interface WorldRebuildParticipant {
        /** Release native sessions while the old world is still alive. */
        fun beforeWorldDestroy()
        /** Bodies/joints/terrain have been restored; no solve has begun. */
        fun afterWorldRebuild(world: PhysicsWorld)
    }
    private class SpaceRebuildParticipant(
        val beforeDestroy: () -> Unit,
        val afterRebuild: (PhysicsSpace) -> Unit,
    )
    private val worldRebuildParticipants = CopyOnWriteArrayList<SpaceRebuildParticipant>()
    /**
     * Ordered native cleanup. Runs on the physics thread after admission stops
     * and before close listeners and [teardownNative].
     */
    private val shutdownParticipants = CopyOnWriteArrayList<() -> Unit>()
    private val shutdownParticipantsRan = AtomicBoolean(false)
    private val shutdownParticipantLock = Any()
    private val frameRef = AtomicReference(PhysicsFrameSnapshot.EMPTY)
    /** Only read or written by [physicsThread] while a frame is executing. */
    private var activeStepTiming: StepTimingAccumulator? = null
    /** Scratch state is confined to [physicsThread]. */
    private val terrainRayResults = ArrayList<PhysicsRayTestResult>(8)
    private val terrainRayFrom = Vector3f()
    private val terrainRayTo = Vector3f()
    private val terrainRayNormal = Vector3f()
    /** 物理线程私有的休眠碰撞体不可变帧缓存与 scratch 缓冲（P4a 休眠车辆零 JNI 采集）。 */
    private val captureScratch = FrameCaptureScratch()
    private val sleepingBodyFrames = java.util.IdentityHashMap<PhysicsCollisionObject, BodyFrame>()
    /** 物理线程私有的求解前速度缓存（零堆分配复用，供 ResolvedContact 精确计算多体/刚体闭合速度）。 */
    private val preStepMotions = HashMap<Long, PreStepBodyMotion>(32)
    private val preStepMotionPool = ArrayList<PreStepBodyMotion>(32)
    private val preStepScratch9 = DoubleArray(9)
    private val preStepOriginDp = com.simsilica.mathd.Vec3d()
    private val preStepLinearDp = com.simsilica.mathd.Vec3d()
    private val preStepAngularDp = com.simsilica.mathd.Vec3d()
    private val preStepOriginSp = Vector3f()
    private val preStepLinearSp = Vector3f()
    private val preStepAngularSp = Vector3f()
    /** 惰性创建的只读查询快照世界（对齐 SparkCore 1.0.1051；无人访问时零内存零 CPU 开销）。 */
    private val worldSnapshotLazy = lazy(LazyThreadSafetyMode.SYNCHRONIZED) { WorldSnapshot() }
    val worldSnapshot: WorldSnapshot by worldSnapshotLazy
    internal val isWorldSnapshotInitialized: Boolean get() = worldSnapshotLazy.isInitialized()
    @Volatile private var physicsThread: Thread? = null

    internal fun activePreStepMotions(): Map<Long, PreStepBodyMotion>? =
        if (preStepMotions.isEmpty()) null else preStepMotions

    internal fun contactMotionScratch9(): DoubleArray = preStepScratch9

    private fun capturePreStepMotions(activeSpace: PhysicsSpace, activeBodies: Collection<PhysicsCollisionObject>) {
        preStepMotions.clear()
        var anyResolvedListener = false
        for (body in activeBodies) {
            if (!body.isStatic && body.isActive && body.hasBodyEventListeners<PhysicsBodyEvent.ResolvedContact>()) {
                anyResolvedListener = true
                break
            }
        }
        if (!anyResolvedListener) return
        val dp = activeSpace is MultiBodySpace
        var poolIndex = 0
        for (body in activeBodies) {
            if (body.isStatic || !body.isActive) continue
            val slot = if (poolIndex < preStepMotionPool.size) {
                preStepMotionPool[poolIndex]
            } else {
                PreStepBodyMotion().also { preStepMotionPool.add(it) }
            }
            if (capturePreStepBodyMotion(
                    body, dp, slot, preStepScratch9,
                    preStepOriginDp, preStepLinearDp, preStepAngularDp,
                    preStepOriginSp, preStepLinearSp, preStepAngularSp,
                )
            ) {
                val nativeId = body.nativeId()
                if (nativeId != 0L) {
                    preStepMotions[nativeId] = slot
                    poolIndex++
                }
            }
        }
    }

    private lateinit var space: PhysicsSpace

    /** The default Level backend used by existing rigid and soft body integrations. */
    val world: PhysicsWorld
        get() = space as? PhysicsWorld ?: error("This Level uses a MultiBodySpace")

    /** Access the current epoch's native space from the Level's worker. */
    fun physicsSpace(): PhysicsSpace {
        assertPhysicsThread()
        return space
    }

    private fun createWorld(): PhysicsSpace =
        if (articulated) MultiBodyPhysicsWorld(this) else PhysicsWorld(this)
    // The concrete ServerPhysicsLevel/ClientPhysicsLevel overrides mcLevel.  Do
    // not construct managers while the base constructor is still running:
    // Kotlin dispatches the open property to the not-yet-initialized override,
    // which would hand the managers a null Level during world startup.
    private val terrainManagerLazy = lazy(LazyThreadSafetyMode.NONE) { PhysicsChunkManager(this) }
    private val blockShapeManagerLazy = lazy(LazyThreadSafetyMode.NONE) { BlockShapeManager(this) }
    val terrainManager: PhysicsChunkManager by terrainManagerLazy
    val blockShapeManager: BlockShapeManager by blockShapeManagerLazy
    internal val isTerrainManagerInitialized: Boolean get() = terrainManagerLazy.isInitialized()
    val state: PhysicsLevelState get() = stateRef.get()
    val latestFrame: PhysicsFrameSnapshot get() = frameRef.get()
    val tickCount: Long get() = physicsTick.get()
    val droppedFrameCount: Long get() = droppedFrames.get()

    val solverSubsteps = if (articulated) SolverSubstepRequests(1, 1) else SolverSubstepRequests()
    val solverIterations = if (articulated) {
        SolverIterationRequests(MULTIBODY_ITERATIONS, MULTIBODY_ITERATIONS)
    } else {
        SolverIterationRequests()
    }
    private val substepClock = PhysicsSubstepClock()
    /** Null before the first native solve; stable throughout all callbacks of a solve. */
    @Volatile var substepStamp: SubstepStamp? = null
        private set

    /** Actual Bullet dt, set before each update and stable throughout its Pre/contact/Post callbacks. */
    @Volatile var stepSeconds: Float = baseStepSeconds.toFloat()
        private set

    fun start() {
        if (!lifecycle.beginStart()) return
        try {
            executor.submit {
                physicsThread = Thread.currentThread()
                // Shutdown may have begun while this initializer was queued.
                // The unified cleanup owns teardown in that case.
                if (!lifecycle.isAccepting) return@submit
                try {
                    space = createWorld()
                    if (!lifecycle.completeStart()) {
                        // A close/failure won the race after the world was
                        // constructed. Do not publish a successful init event;
                        // the queued cleanup will destroy the world.
                        return@submit
                    }
                    MinecraftForge.EVENT_BUS.post(PhysicsLevelInitEvent(this))
                    SparkCore.LOGGER.info("Started {}", name)
                } catch (error: Throwable) {
                    fail(error)
                }
            }
        } catch (error: RejectedExecutionException) {
            fail(error)
        }
    }

    fun trackEntity(entity: Entity) {
        if (entity is PhysicsVehicle) trackedEntities.add(entity)
    }

    fun untrackEntity(entity: Entity) {
        trackedEntities.remove(entity)
    }

    fun isTracked(entity: Entity): Boolean = trackedEntities.contains(entity)

    /**
     * Return the closest Spark terrain hit for [query]. This API may only be
     * used from PRE/POST callbacks on the physics thread.
     *
     * [groups] selects which terrain collision groups count as a hit. The
     * default is the drivable terrain mask, which is exactly the Minecraft
     * block collision geometry.
     */
    fun raycastClosestTerrain(query: TerrainRayQuery): TerrainRayHit? =
        raycastClosestTerrain(query, CollisionGroups.DRIVABLE)

    fun raycastClosestTerrain(query: TerrainRayQuery, groups: Int): TerrainRayHit? {
        assertPhysicsThread()
        if (!::space.isInitialized || !query.isFinite()) return null

        terrainRayFrom.set(query.fromX, query.fromY, query.fromZ)
        terrainRayTo.set(query.toX, query.toY, query.toZ)
        terrainRayResults.clear()
        space.rayTest(terrainRayFrom, terrainRayTo, terrainRayResults)

        var hit: PhysicsRayTestResult? = null
        var closestFraction = Float.POSITIVE_INFINITY
        for (candidate in terrainRayResults) {
            if (TerrainRayMath.shouldReplaceClosest(
                    candidate.hitFraction,
                    candidate.collisionObject.collisionGroup,
                    groups,
                    closestFraction,
                )
            ) {
                hit = candidate
                closestFraction = candidate.hitFraction
            }
        }
        val closest = hit ?: return null

        val normal = closest.getHitNormalLocal(terrainRayNormal)
        if (!normal.x.isFinite() || !normal.y.isFinite() || !normal.z.isFinite() || normal.lengthSquared() < 1.0e-10f) {
            return null
        }
        val unitNormal = normal.normalize()
        val fraction = closest.hitFraction
        return TerrainRayHit(
            hitFraction = fraction,
            pointX = TerrainRayMath.interpolate(query.fromX, query.toX, fraction),
            pointY = TerrainRayMath.interpolate(query.fromY, query.toY, fraction),
            pointZ = TerrainRayMath.interpolate(query.fromZ, query.toZ, fraction),
            normalX = unitNormal.x,
            normalY = unitNormal.y,
            normalZ = unitNormal.z,
        )
    }

    internal fun spaceOrNull(): PhysicsSpace? = if (::space.isInitialized) space else null

    fun removeAttachedBodies(entity: Entity) {
        // Removing a tree closes its spans and attachments, which unregister tick listeners. PhysicsSpace
        // iterates those listeners while it calls prePhysicsTick/physicsTick, where ALL tasks also run, so
        // this structural change waits for FRAME_PRE, drained before the native step (exchange 0189).
        submitImmediateTask(PPhase.FRAME_PRE) {
            registeredBodies.filter { it.attachedEntity === entity }.toList().forEach(::removeBodyNow)
            val current = spaceOrNull() as? MultiBodySpace
            if (current != null) {
                val attached = current.multiBodyList.filter { tree ->
                    tree.listColliders().any { it.attachedEntity === entity || it.owner === entity }
                }
                attached.forEach { tree ->
                    tree.listColliders().forEach(sleepingBodyFrames::remove)
                    current.removeMultiBody(tree)
                }
            }
        }
    }

    protected open fun requestEntities(): List<Entity> = trackedEntities.toList()

    /** True when the level holds registered bodies, admitted multibodies, or queued worker tasks. */
    protected fun hasLiveSimulationOrTasks(): Boolean {
        if (registeredBodies.isNotEmpty() || registeredJoints.isNotEmpty()) return true
        val managed = spaceOrNull() as? ManagedPhysicsSpace
        if (managed != null && (managed.liveMultiBodyCount > 0 || managed.nonTerrainObjectCount > 0)) return true
        for (q in immediateTasks.values) {
            if (q.isNotEmpty()) return true
        }
        for (m in deduplicatedTasks.values) {
            if (m.isNotEmpty()) return true
        }
        return false
    }

    /** Subclasses (such as [ClientPhysicsLevel]) may skip idle ticks when no local physics exist. */
    protected open fun shouldSkipIdleStep(): Boolean = false

    fun requestStep() {
        if (!isAcceptingTasks() || !::space.isInitialized) return
        if (shouldSkipIdleStep()) return
        val terrainStarted = System.nanoTime()
        terrainManager.tickMainThread(latestFrame.terrainActivationBoxes)
        val requestTerrainNanos = System.nanoTime() - terrainStarted
        pendingTerrainRequestNanos.addAndGet(requestTerrainNanos)
        pendingTerrainRequestCalls.incrementAndGet()
        val poseCaptureStarted = System.nanoTime()
        requestedPoses.set(requestEntities().associateWith { entity ->
            val box = entity.boundingBox
            EntityPose(box.center, Vector3f(
                (box.xsize / 2).toFloat().coerceAtLeast(.01f),
                (box.ysize / 2).toFloat().coerceAtLeast(.01f),
                (box.zsize / 2).toFloat().coerceAtLeast(.01f),
            ))
        })
        val requestPoseCaptureNanos = System.nanoTime() - poseCaptureStarted
        stepBacklog.requestGameTick()
        queueStepWorker(requestPoseCaptureNanos)
    }

    private fun queueStepWorker(requestPoseCaptureNanos: Long = 0L) {
        if (!stepQueued.compareAndSet(false, true)) {
            droppedFrames.incrementAndGet()
            pendingDroppedFrameRequests.incrementAndGet()
            return
        }
        val accumulatedTerrainRequestNanos = pendingTerrainRequestNanos.getAndSet(0)
        val accumulatedTerrainRequestCalls = pendingTerrainRequestCalls.getAndSet(0)
        val accumulatedDroppedFrameRequests = pendingDroppedFrameRequests.getAndSet(0)
        try {
            val submittedAt = System.nanoTime()
            executor.submit {
                try {
                    performStep(
                        requestedPoses.get(),
                        accumulatedTerrainRequestNanos,
                        accumulatedTerrainRequestCalls,
                        requestPoseCaptureNanos,
                        accumulatedDroppedFrameRequests,
                        System.nanoTime() - submittedAt,
                    )
                } catch (error: Throwable) {
                    recover(error)
                } finally {
                    stepQueued.set(false)
                    // A request arriving during this frame must run even if no
                    // subsequent game tick arrives (pause/shutdown boundaries).
                    if (isAcceptingTasks() && stepBacklog.size > 0) queueStepWorker()
                }
            }
        } catch (error: RejectedExecutionException) {
            stepQueued.set(false)
            droppedFrames.incrementAndGet()
            pendingTerrainRequestNanos.addAndGet(accumulatedTerrainRequestNanos)
            pendingTerrainRequestCalls.addAndGet(accumulatedTerrainRequestCalls)
            pendingDroppedFrameRequests.addAndGet(accumulatedDroppedFrameRequests + 1)
        } catch (error: Throwable) {
            stepQueued.set(false)
            throw error
        }
    }

    private fun performStep(
        poses: Map<Entity, EntityPose>,
        requestTerrainNanos: Long,
        requestTerrainCalls: Int,
        requestPoseCaptureNanos: Long,
        droppedFrameRequests: Int,
        requestQueueWaitNanos: Long,
    ) {
        assertPhysicsThread()
        if (!isAcceptingTasks()) return
        val started = System.nanoTime()
        val timing = StepTimingAccumulator(
            requestTerrainNanos,
            requestTerrainCalls,
            requestPoseCaptureNanos,
            droppedFrameRequests,
            requestQueueWaitNanos,
        )
        activeStepTiming = timing
        try {
            val taskStarted = System.nanoTime()
            processTasks(PPhase.FRAME_PRE)
            processTasks(PPhase.ALL)
            timing.taskNanos = System.nanoTime() - taskStarted
            // A task may have requested shutdown; never touch a torn-down world.
            if (!isAcceptingTasks()) return
            val attachedStarted = System.nanoTime()
            applyAttachedEntityPoses(poses)
            timing.attachedPoseNanos = System.nanoTime() - attachedStarted
            val terrainStarted = System.nanoTime()
            if (terrainManagerLazy.isInitialized()) {
                terrainManager.stepCollisionSpace(space)
            }
            timing.terrainApplyNanos = System.nanoTime() - terrainStarted

            val bulletStarted = System.nanoTime()
            // Busy admission coalesces work, never discards simulation time.
            // Keep the fixed dt; enlarging it would destabilize articulated bodies.
            stepBacklog.runBatch {
                if (!isAcceptingTasks()) return
                physicsTick.incrementAndGet()
                // Sample requests once per base step, never halfway through an update.
                // tickCount counts base steps even when the rigid backend subdivides one.
                val subdivisions = solverSubsteps.current
                val scheduledSeconds = baseStepSeconds / subdivisions
                stepSeconds = baseStepSeconds.toFloat() / subdivisions
                space.solverInfo.setNumIterations(solverIterations.current)
                val seconds = if (articulated) scheduledSeconds else stepSeconds.toDouble()
                repeat(subdivisions) { subdivision ->
                    if (!isAcceptingTasks()) return
                    val stepSpace = space
                    substepStamp = substepClock.begin(worldEpoch.get(), physicsTick.get(), subdivision,
                        subdivisions, seconds)
                    // New contacts need their target before their very first solve.
                    val flags = StepFlag.contactProcessed or StepFlag.contactConceived
                    timing.reachedPostTick = false
                    var returned = false
                    try {
                        if (stepSpace is MultiBodySpace) {
                            MultiBodySteps.stepLevel(stepSpace, flags)
                        } else {
                            stepSpace.update(stepSeconds, 0, flags)
                        }
                        returned = true
                    } finally {
                        // Bullet calls Post after integration and installation. A JVM
                        // exception during publication can still escape the native call.
                        val integrated = returned || timing.reachedPostTick
                        substepClock.finish(integrated)
                        if (integrated) {
                            stepBacklog.completeSubstep(scheduledSeconds)
                            timing.substepCount++
                        }
                    }
                }
            }
            timing.bulletUpdateNanos = System.nanoTime() - bulletStarted

            val captureStarted = System.nanoTime()
            val managed = space as? ManagedPhysicsSpace
            val collisionObjects = managed?.nonTerrainObjects ?: space.pcoList
            val skippedTerrainCount = managed?.terrainObjectCount ?: 0
            val bodyCapacity = collisionObjects.size
            val articulatedSpace = space as? MultiBodySpace
            val activeTrees = when (articulatedSpace) {
                is MultiBodyPhysicsWorld -> articulatedSpace.activeMultiBodies()
                null -> emptyList()
                else -> articulatedSpace.multiBodyList
            }
            // P4a: 原生休眠的多体树跳过 linkMotions JNI，彻底消除休眠百车每帧冗余查询。
            val linkMotions = if (articulatedSpace != null && activeTrees.isNotEmpty()) {
                var map: java.util.IdentityHashMap<com.jme3.bullet.MultiBody, List<MultiBodyQueries.LinkMotion>>? = null
                for (tree in activeTrees) {
                    val baseCol = tree.baseCollider
                    if (baseCol != null && !baseCol.isActive) continue
                    val target = map ?: java.util.IdentityHashMap<com.jme3.bullet.MultiBody, List<MultiBodyQueries.LinkMotion>>(activeTrees.size).also { map = it }
                    target[tree] = MultiBodyQueries.linkMotions(articulatedSpace, tree)
                }
                map
            } else {
                null
            }
            val bodies = LinkedHashMap<PhysicsCollisionObject, BodyFrame>(bodyCapacity)
            val byId = LinkedHashMap<Long, BodyFrame>(bodyCapacity)
            val activation = ArrayList<net.minecraft.world.phys.AABB>(bodyCapacity.coerceAtMost(64))
            timing.bodyCount += skippedTerrainCount
            timing.staticBodyCount += skippedTerrainCount
            timing.terrainBodyCount += skippedTerrainCount
            collisionObjects.forEach { body ->
                val isDynamicSleeping = !body.isStatic && !body.isActive
                val frame = if (isDynamicSleeping) {
                    val cached = sleepingBodyFrames[body]
                    if (cached != null && !cached.active && cached.colliding == body.isColliding &&
                        cached.activationState == body.activationState
                    ) {
                        cached
                    } else {
                        val captured = body.captureFrame(articulatedSpace != null, null, captureScratch)
                        sleepingBodyFrames[body] = captured
                        captured
                    }
                } else {
                    sleepingBodyFrames.remove(body)
                    val linkMotion = if (linkMotions != null && body is MultiBodyCollider) {
                        linkMotions[body.multiBody]?.get(body.linkIndex() + 1)
                    } else {
                        null
                    }
                    body.captureFrame(articulatedSpace != null, linkMotion, captureScratch)
                }
                bodies[body] = frame
                byId[frame.bodyId] = frame
                timing.bodyCount++
                if (body is PhysicsRigidBody && body.isDynamic) timing.dynamicBodyCount++
                if (body.isStatic) timing.staticBodyCount++
                if (body is PhysicsRigidBody && body.isKinematic) timing.kinematicBodyCount++
                if (body.collisionGroup and CollisionGroups.TERRAIN != 0) timing.terrainBodyCount++
                // 仅当碰撞体确实需要原生 TERRAIN/DRIVABLE 方块刚体时才激活原生方块碰撞区段；
                // 使用局部 TERRAIN_MESH 的履带/轮式载具已通过 requestRegion(..., requireCollisionBodies = false)
                // 维持区段几何快照，不再重复激活无消费者的原生方块刚体。
                val requestsTerrain = body.collideWithGroups and CollisionGroups.DRIVABLE != 0
                if ((!body.isStatic || (body is PhysicsRigidBody && body.isKinematic)) && requestsTerrain) {
                    activation.add(frame.boundingBox.expandTowards(frame.linearVelocity.scale(0.5)))
                }
            }
            timing.activationBoxCount = activation.size
            timing.bodyCaptureNanos = System.nanoTime() - captureStarted
            val completed = System.nanoTime()
            frameRef.set(
                PhysicsFrameSnapshot(
                    physicsTick.get(),
                    bodies,
                    activation,
                    completed - started,
                    completed,
                    byId,
                    worldEpoch.get(),
                    timing.toImmutable(),
                )
            )
        } finally {
            activeStepTiming = null
        }
    }

    private fun applyAttachedEntityPoses(poses: Map<Entity, EntityPose>) {
        registeredBodies.forEach { body ->
            val attached = body.attachedEntity ?: return@forEach
            val pose = poses[attached] ?: return@forEach
            body.setSparkLocation(pose.center.toBullet())
            val rigid = body as? PhysicsRigidBody ?: return@forEach
            val box = rigid.collisionShape as? BoxCollisionShape ?: return@forEach
            val current = box.getHalfExtents(null)
            if (abs(current.x - pose.halfExtents.x) > .01f ||
                abs(current.y - pose.halfExtents.y) > .01f ||
                abs(current.z - pose.halfExtents.z) > .01f
            ) {
                rigid.collisionShape = BoxCollisionShape(pose.halfExtents)
            }
        }
    }

    /**
     * Register a body with this level.
     *
     * On the physics thread the call is synchronous and a native failure is
     * thrown to the caller. Off the physics thread it is queued through the
     * admission gate; the returned future fails instead of silently dropping
     * the registration during shutdown. Callers that do not need the future may
     * ignore it.
     */
    fun addBody(body: PhysicsCollisionObject): CompletableFuture<Void> {
        if (Thread.currentThread() === physicsThread && ::space.isInitialized) {
            addBodyNow(body)
            return CompletableFuture.completedFuture(null)
        }
        return submitGuarded("add body", PPhase.ALL) { addBodyNow(body) }
    }

    /** See [addBody] for threading and completion semantics. */
    fun removeBody(body: PhysicsCollisionObject): CompletableFuture<Void> {
        if (Thread.currentThread() === physicsThread && ::space.isInitialized) {
            removeBodyNow(body)
            return CompletableFuture.completedFuture(null)
        }
        return submitGuarded("remove body", PPhase.ALL) { removeBodyNow(body) }
    }

    /** See [addBody] for threading and completion semantics. */
    fun addJoint(joint: PhysicsJoint): CompletableFuture<Void> {
        if (Thread.currentThread() === physicsThread && ::space.isInitialized) {
            addJointNow(joint)
            return CompletableFuture.completedFuture(null)
        }
        return submitGuarded("add joint", PPhase.ALL) { addJointNow(joint) }
    }

    /** See [addBody] for threading and completion semantics. */
    fun removeJoint(joint: PhysicsJoint): CompletableFuture<Void> {
        if (Thread.currentThread() === physicsThread && ::space.isInitialized) {
            removeJointNow(joint)
            return CompletableFuture.completedFuture(null)
        }
        return submitGuarded("remove joint", PPhase.ALL) { removeJointNow(joint) }
    }

    private fun addBodyNow(body: PhysicsCollisionObject) {
        assertPhysicsThread()
        requireVehicleOwner(body)
        if (registeredBodies.add(body) && !body.isInWorld) {
            space.addCollisionObject(body)
            if (isWorldSnapshotInitialized && body is PhysicsRigidBody) {
                worldSnapshot.markAdd(body)
            }
        }
    }

    private fun removeBodyNow(body: PhysicsCollisionObject) {
        assertPhysicsThread()
        // Remove from the native world first. If that throws, keep the
        // registration so teardown can retry instead of forgetting the object.
        if (body.isInWorld) space.removeCollisionObject(body)
        if (isWorldSnapshotInitialized && body is PhysicsRigidBody) {
            worldSnapshot.markRemove(body)
        }
        sleepingBodyFrames.remove(body)
        registeredBodies.remove(body)
        body.owner = null
        body.clearSparkRuntime()
    }

    private fun addJointNow(joint: PhysicsJoint) {
        assertPhysicsThread()
        if (registeredJoints.add(joint) && !space.contains(joint)) space.addJoint(joint)
    }

    private fun removeJointNow(joint: PhysicsJoint) {
        assertPhysicsThread()
        if (space.contains(joint)) space.removeJoint(joint)
        joint.destroy()
        registeredJoints.remove(joint)
    }

    fun submitImmediateTask(task: () -> Unit) = submitImmediateTask(PPhase.ALL, task)

    override fun submitImmediateTask(phase: PPhase, task: () -> Unit) {
        if (!lifecycle.enqueue(phase, task)) {
            SparkCore.LOGGER.debug("{} dropped a task submitted while {}", name, state)
        }
    }

    fun submitDeduplicatedTask(key: String, task: () -> Unit) = submitDeduplicatedTask(key, PPhase.ALL, task)

    override fun submitDeduplicatedTask(key: String, phase: PPhase, task: () -> Unit) {
        if (!lifecycle.enqueueDeduplicated(phase, key, task)) {
            SparkCore.LOGGER.debug("{} dropped deduplicated task '{}' while {}", name, key, state)
        }
    }

    /**
     * Public, Java-friendly guarded submission.
     *
     * This is the only entry point that both queues work and guarantees a
     * returned future reaches a terminal state. It must be used instead of a
     * state check followed by [submitImmediateTask], which can silently drop
     * the work during a close race.
     */
    fun <T> submitTask(description: String, phase: PPhase, task: () -> T): CompletableFuture<T> =
        lifecycle.submitTask(description, phase, task)

    fun <T> submitTask(description: String, task: () -> T): CompletableFuture<T> =
        submitTask(description, PPhase.ALL, task)

    /**
     * Submit a task that must run on the physics thread and report its own
     * outcome.
     *
     * Admission is atomic with shutdown: either the task is registered and will
     * run (or fail) during teardown, or the future fails immediately with
     * [PhysicsLevelNotRunningException]. A returned future never stays pending
     * because the level stopped.
     */
    internal fun submitGuarded(
        description: String,
        phase: PPhase = PPhase.ALL,
        task: () -> Unit,
    ): CompletableFuture<Void> = lifecycle.submitGuarded(description, phase) {
        try {
            task()
        } catch (error: PhysicsLevelNotRunningException) {
            // A queued operation rejected because shutdown won is an expected
            // race, not a failure of the physics step. The future still carries
            // the exception to its caller.
            SparkCore.LOGGER.debug("{} guarded task '{}' rejected during shutdown", name, description)
            throw error
        } catch (error: Throwable) {
            SparkCore.LOGGER.error("{} guarded task '{}' failed", name, description, error)
            throw error
        }
    }

    private fun processTasks(phase: PPhase) {
        // A failing legacy task must not take the rest of its phase with it.
        // Guarded tasks already complete their own future; this catch is for
        // fire-and-forget work.
        deduplicatedTasks.remove(phase)?.forEach { (key, task) ->
            try {
                task()
            } catch (error: Throwable) {
                SparkCore.LOGGER.error("{} deduplicated task '{}' failed", name, key, error)
            }
        }
        val queue = immediateTasks[phase] ?: return
        while (true) {
            val task = queue.poll() ?: break
            try {
                task()
            } catch (error: Throwable) {
                SparkCore.LOGGER.error("{} immediate task failed in phase {}", name, phase, error)
            }
        }
    }

    /**
     * Drain every queue, including tasks that enqueue more work while running.
     * New submissions are already rejected, so this terminates.
     */
    private fun drainTasks() {
        var rounds = 0
        while (rounds++ < MAX_DRAIN_ROUNDS) {
            val before = immediateTasks.values.sumOf { it.size } + deduplicatedTasks.values.sumOf { it.size }
            for (phase in PPhase.values()) {
                try {
                    processTasks(phase)
                } catch (error: Throwable) {
                    SparkCore.LOGGER.error("{} task failed during shutdown", name, error)
                }
            }
            val after = immediateTasks.values.sumOf { it.size } + deduplicatedTasks.values.sumOf { it.size }
            if (before == 0 && after == 0) return
            if (after == 0) return
        }
        SparkCore.LOGGER.warn("{} stopped draining tasks after {} rounds", name, MAX_DRAIN_ROUNDS)
    }

    override fun prePhysicsTick(space: PhysicsSpace, timeStep: Float) {
        val timing = activeStepTiming
        val started = if (timing == null) 0L else System.nanoTime()
        try {
            val activeBodies = (space as? ManagedPhysicsSpace)?.nonTerrainObjects?.toList() ?: space.pcoList
            activeBodies.forEach { body ->
                body.isColliding = false
                body.triggerBodyEvent(PhysicsBodyEvent.Tick)
                body.triggerBodyEvent(PhysicsBodyEvent.PhysicsTick.Pre)
                if (timing != null) timing.preCallbackBodyVisits++
            }
            processTasks(PPhase.ALL)
            processTasks(PPhase.PRE)
            MinecraftForge.EVENT_BUS.post(PhysicsLevelTickEvent.Pre(this))
            requestEntities().forEach { MinecraftForge.EVENT_BUS.post(PhysicsEntityTickEvent(it)) }
            val postTaskBodies = (space as? ManagedPhysicsSpace)?.nonTerrainObjects?.toList() ?: space.pcoList
            capturePreStepMotions(space, postTaskBodies)
        } finally {
            if (timing != null) timing.preCallbackNanos += System.nanoTime() - started
        }
    }

    override fun physicsTick(space: PhysicsSpace, timeStep: Float) {
        val timing = activeStepTiming
        if (timing != null) timing.reachedPostTick = true
        val started = if (timing == null) 0L else System.nanoTime()
        try {
            try {
                space.publishResolvedContacts(this)
            } finally {
                preStepMotions.clear()
            }
            val activeBodies = (space as? ManagedPhysicsSpace)?.nonTerrainObjects?.toList() ?: space.pcoList
            activeBodies.forEach {
                it.triggerBodyEvent(PhysicsBodyEvent.PhysicsTick.Post)
                if (timing != null) timing.postCallbackBodyVisits++
            }
            processTasks(PPhase.ALL)
            processTasks(PPhase.POST)
            MinecraftForge.EVENT_BUS.post(PhysicsLevelTickEvent.Post(this))
            postStepListeners.forEach { listener ->
                try {
                    listener()
                } catch (error: Throwable) {
                    SparkCore.LOGGER.error("{} post-step listener failed", name, error)
                }
            }
        } finally {
            if (timing != null) timing.postCallbackNanos += System.nanoTime() - started
        }
    }

    private class StepTimingAccumulator(
        private val requestTerrainNanos: Long,
        private val requestTerrainCalls: Int,
        private val requestPoseCaptureNanos: Long,
        private val droppedFrameRequests: Int,
        private val requestQueueWaitNanos: Long,
    ) {
        var taskNanos = 0L
        var attachedPoseNanos = 0L
        var terrainApplyNanos = 0L
        var bulletUpdateNanos = 0L
        var preCallbackNanos = 0L
        var postCallbackNanos = 0L
        var bodyCaptureNanos = 0L
        var reachedPostTick = false
        var substepCount = 0
        var bodyCount = 0
        var dynamicBodyCount = 0
        var staticBodyCount = 0
        var kinematicBodyCount = 0
        var terrainBodyCount = 0
        var activationBoxCount = 0
        var preCallbackBodyVisits = 0L
        var postCallbackBodyVisits = 0L

        fun toImmutable() = PhysicsStepMetrics(
            requestTerrainNanos = requestTerrainNanos,
            requestTerrainCalls = requestTerrainCalls,
            requestPoseCaptureNanos = requestPoseCaptureNanos,
            droppedFrameRequests = droppedFrameRequests,
            requestQueueWaitNanos = requestQueueWaitNanos,
            taskNanos = taskNanos,
            attachedPoseNanos = attachedPoseNanos,
            terrainApplyNanos = terrainApplyNanos,
            bulletUpdateNanos = bulletUpdateNanos,
            preCallbackNanos = preCallbackNanos,
            postCallbackNanos = postCallbackNanos,
            bodyCaptureNanos = bodyCaptureNanos,
            substepCount = substepCount,
            bodyCount = bodyCount,
            dynamicBodyCount = dynamicBodyCount,
            staticBodyCount = staticBodyCount,
            kinematicBodyCount = kinematicBodyCount,
            terrainBodyCount = terrainBodyCount,
            activationBoxCount = activationBoxCount,
            preCallbackBodyVisits = preCallbackBodyVisits,
            postCallbackBodyVisits = postCallbackBodyVisits,
        )
    }

    private fun recover(error: Throwable) {
        SparkCore.LOGGER.error("{} physics step failed", name, error)
        if (restartCount.incrementAndGet() >= 3) {
            fail(error)
            return
        }
        if (!isAcceptingTasks()) {
            fail(error)
            return
        }
        try {
            worldRebuildParticipants.forEach { it.beforeDestroy() }
            val trees = (spaceOrNull() as? MultiBodySpace)?.multiBodyList?.toList().orEmpty()
            sleepingBodyFrames.clear()
            if (::space.isInitialized) space.destroy()
            worldEpoch.incrementAndGet()
            space = createWorld()
            registeredBodies.forEach { if (!it.isInWorld) space.addCollisionObject(it) }
            registeredJoints.forEach { if (!space.contains(it)) space.addJoint(it) }
            val articulatedSpace = space as? MultiBodySpace
            if (articulatedSpace != null) {
                trees.forEach(articulatedSpace::addMultiBody)
            }
            terrainManager.rebindCollisionSpace(space)
            worldRebuildParticipants.forEach { it.afterRebuild(space) }
            SparkCore.LOGGER.warn("Recovered {} physics world, attempt {}/3", name, restartCount.get())
        } catch (recoveryError: Throwable) {
            error.addSuppressed(recoveryError)
            fail(error)
        }
    }

    private fun fail(error: Throwable) {
        SparkCore.LOGGER.error("Disabled {} after unrecoverable physics error", name, error)
        val (future, isFirst) = lifecycle.beginShutdown(PhysicsLevelState.FAILED, error)
        if (isFirst) scheduleCleanup(future)
    }

    /**
     * True while the worker accepts and steps native mutation tasks.
     *
     * NEW/STARTING are accepted and queued: entities can join before the world
     * exists. Shutdown is one-way, so this never becomes true again after a
     * close or failure transition.
     */
    private val acceptingTasks: Boolean
        get() = lifecycle.isAccepting

    /** Public mirror of [acceptingTasks] for callers that gate their own work. */
    fun isAcceptingTasks(): Boolean = lifecycle.isAccepting

    fun assertPhysicsThread() {
        PhysicsThreadGuard.assertCurrent(physicsThread, name)
    }

    /** True when the caller is the physics worker that owns this level. */
    fun isPhysicsThread(): Boolean = Thread.currentThread() === physicsThread

    /** True while the worker is accepting and stepping tasks. */
    val isRunning: Boolean get() = state == PhysicsLevelState.RUNNING

    /**
     * Register work that runs on the physics thread after each completed
     * substep. The listener must not block or touch mutable Minecraft state.
     */
    internal fun addPostStepListener(listener: () -> Unit): Subscription {
        postStepListeners.add(listener)
        return Subscription { postStepListeners.remove(listener) }
    }

    /**
     * Register one-shot work for level shutdown or unrecoverable failure. It
     * runs before native bodies and joints are destroyed, so listeners must
     * only release references and complete pending futures.
     *
     * Ordered native cleanup belongs in [addShutdownParticipant], which runs
     * earlier and may call [removeBody] / [removeJoint]. A close listener must
     * not create objects or submit tasks.
     *
     * Registration is atomic with the shutdown transition: a listener added
     * after shutdown started is invoked immediately instead of being stored, so
     * a runtime constructed during teardown still observes the close.
     */
    fun addCloseListener(listener: () -> Unit): Subscription = lifecycle.addCloseListener(listener)

    /** Register on the physics thread, dispose before releasing participants.
     * Exceptions reject recovery rather than stepping stale native references. */
    fun addWorldRebuildParticipant(participant: WorldRebuildParticipant): Subscription {
        check(!articulated) { "Use addPhysicsSpaceRebuildParticipant for a multibody world" }
        return addPhysicsSpaceRebuildParticipant(
            participant::beforeWorldDestroy,
            { participant.afterWorldRebuild(it as PhysicsWorld) },
        )
    }

    /** Retire native bindings before rebuild, then rebind to the replacement space. */
    fun addPhysicsSpaceRebuildParticipant(
        beforeDestroy: () -> Unit,
        afterRebuild: (PhysicsSpace) -> Unit,
    ): Subscription {
        assertPhysicsThread()
        check(isAcceptingTasks()) { "Cannot register world rebuild work during shutdown" }
        val participant = SpaceRebuildParticipant(beforeDestroy, afterRebuild)
        worldRebuildParticipants.add(participant)
        return Subscription { worldRebuildParticipants.remove(participant) }
    }

    /**
     * Register ordered cleanup for level shutdown.
     *
     * The participant runs on the physics thread after this level has stopped
     * accepting tasks and before close listeners and native teardown. It may
     * call [removeBody] and [removeJoint] directly. It must not call
     * [submitTask] or [submitImmediateTask]: those are already rejected. It
     * must not block. A thrown exception fails the close instead of being
     * reported as a successful teardown.
     *
     * Register this while the level is still accepting work. A participant
     * added after this phase has already run is not stored.
     */
    fun addShutdownParticipant(participant: () -> Unit): Subscription {
        synchronized(shutdownParticipantLock) {
            if (shutdownParticipantsRan.get()) return Subscription {}
            shutdownParticipants.add(participant)
        }
        return Subscription {
            synchronized(shutdownParticipantLock) { shutdownParticipants.remove(participant) }
        }
    }

    private fun runShutdownParticipants() {
        val participants = synchronized(shutdownParticipantLock) {
            if (!shutdownParticipantsRan.compareAndSet(false, true)) return
            val copy = shutdownParticipants.toList()
            shutdownParticipants.clear()
            copy
        }
        val failures = ArrayList<Throwable>()
        for (participant in participants) {
            try {
                participant()
            } catch (error: Throwable) {
                SparkCore.LOGGER.error("{} shutdown participant failed", name, error)
                failures += error
            }
        }
        if (failures.isNotEmpty()) {
            val primary = failures.first()
            failures.drop(1).forEach { primary.addSuppressed(it) }
            throw primary
        }
    }

    private fun notifyCloseListeners() = lifecycle.notifyCloseListeners()

    /**
     * Begin shutdown and return a future that completes after every admitted
     * task has finished and native objects are gone.
     *
     * Idempotent: repeated calls return the same future.
     */
    fun closeAsync(): CompletableFuture<Void> {
        val (future, isFirst) = lifecycle.beginShutdown(PhysicsLevelState.STOPPING, null)
        if (isFirst) scheduleCleanup(future)
        return future
    }

    private fun scheduleCleanup(future: CompletableFuture<Void>) {
        if (cleanupScheduled.compareAndSet(false, true)) {
            try {
                executor.submit { runShutdownCleanup(future) }
            } catch (error: RejectedExecutionException) {
                // The worker is already gone; teardown must still finish.
                runShutdownCleanup(future)
            }
        }
    }

    /**
     * Single teardown path for normal close, failure and rejected submissions.
     * Runs on the physics worker when possible because every native mutation
     * below must be thread-confined.
     */
    private fun runShutdownCleanup(future: CompletableFuture<Void>) {
        var cleanupError: Throwable? = null
        try {
            val worker = physicsThread
            // Before the worker exists there is no native state to protect, so
            // cleanup may run on the caller's thread.
            if (worker != null && Thread.currentThread() !== worker) {
                cleanupError = IllegalStateException(
                    "PhysicsLevel '$name' cleanup ran off the physics thread",
                )
            } else {
                // A participant failure must not skip native teardown. The close
                // future still fails, so the caller cannot treat it as success.
                try {
                    runShutdownParticipants()
                    notifyCloseListeners()
                    if (::space.isInitialized) {
                        drainTasks()
                    } else {
                        immediateTasks.clear()
                        deduplicatedTasks.clear()
                    }
                    lifecycle.failRemainingTasks()
                } catch (error: Throwable) {
                    cleanupError = error
                    SparkCore.LOGGER.error("{} shutdown participant or drain failed", name, error)
                }
                try {
                    teardownNative()
                } catch (error: Throwable) {
                    if (cleanupError == null) cleanupError = error else cleanupError.addSuppressed(error)
                }
            }
        } catch (error: Throwable) {
            cleanupError = error
            SparkCore.LOGGER.error("{} shutdown cleanup failed", name, error)
        } finally {
            solverSubsteps.close()
            solverIterations.close()
            stepSeconds = baseStepSeconds.toFloat()
            postStepListeners.clear()
            worldRebuildParticipants.clear()
            immediateTasks.clear()
            deduplicatedTasks.clear()
            if (cleanupError == null && lifecycle.terminalState != PhysicsLevelState.FAILED) {
                // Preserve FAILED so callers can still observe the cause;
                // a normal close ends in STOPPED.
                stateRef.set(PhysicsLevelState.STOPPED)
            }
            lifecycle.completeShutdown(cleanupError)
            executor.shutdown()
        }
    }

    /**
     * Best-effort native teardown with aggregated failures.
     *
     * Every independent item is attempted even when an earlier one throws, and
     * the first failure is rethrown with the rest attached as suppressed
     * exceptions. A shutdown that could not destroy native state must not be
     * reported as a successful STOPPED close.
     */
    private fun teardownNative() {
        val failures = ArrayList<Throwable>()

        fun attempt(label: String, block: () -> Unit) {
            try {
                block()
            } catch (error: Throwable) {
                SparkCore.LOGGER.error("{} {} teardown failed", name, label, error)
                failures += error
            }
        }

        val currentWorld = spaceOrNull()
        if (currentWorld != null && terrainManagerLazy.isInitialized()) {
            attempt("terrain") { terrainManager.destroyCollisionSpace(currentWorld) }
        }
        registeredJoints.toList().forEach { joint ->
            attempt("joint") {
                if (currentWorld != null && currentWorld.contains(joint)) currentWorld.removeJoint(joint)
                joint.destroy()
            }
        }
        registeredJoints.clear()
        registeredBodies.toList().forEach { body ->
            attempt("body") {
                if (currentWorld != null && body.isInWorld) currentWorld.removeCollisionObject(body)
            }
            attempt("body metadata") {
                body.owner = null
                body.clearSparkRuntime()
            }
        }
        registeredBodies.clear()
        if (currentWorld != null) {
            attempt("world") { currentWorld.destroy() }
        }
        if (blockShapeManagerLazy.isInitialized()) {
            attempt("block shape") { blockShapeManager.clear() }
        }
        if (worldSnapshotLazy.isInitialized()) {
            attempt("world snapshot") { worldSnapshot.reset() }
        }

        if (failures.isNotEmpty()) {
            val primary = failures.first()
            failures.drop(1).forEach { primary.addSuppressed(it) }
            throw primary
        }
    }

    override fun close() {
        val future = closeAsync()
        if (Thread.currentThread() === physicsThread) {
            // Waiting here would deadlock the worker that must run the cleanup.
            return
        }
        try {
            future.get(CLOSE_TIMEOUT_SECONDS, TimeUnit.SECONDS)
        } catch (timeout: TimeoutException) {
            // Do not cancel the only queued cleanup. Report the unfinished
            // close and leave the worker to finish; callers can still observe
            // the future.
            SparkCore.LOGGER.error("Timed out waiting for {} to close; cleanup is still queued", name, timeout)
        } catch (error: Exception) {
            SparkCore.LOGGER.error("Error while closing {}", name, error)
        } finally {
            // shutdown() stops new submissions but lets the queued cleanup run.
            // shutdownNow() could remove the one task that releases native state.
            executor.shutdown()
        }
    }

    private data class EntityPose(val center: Vec3, val halfExtents: Vector3f)
}
