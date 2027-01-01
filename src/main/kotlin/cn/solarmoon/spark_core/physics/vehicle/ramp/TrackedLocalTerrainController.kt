package cn.solarmoon.spark_core.physics.vehicle.ramp

import cn.solarmoon.spark_core.physics.SparkPhysics
import cn.solarmoon.spark_core.physics.api.Quatd
import cn.solarmoon.spark_core.physics.api.Vec3d
import net.minecraft.server.level.ServerLevel
import org.slf4j.LoggerFactory
import cn.solarmoon.spark_core.physics.level.PhysicsLevel
import cn.solarmoon.spark_core.physics.level.SubstepStamp
import cn.solarmoon.spark_core.physics.terrain.TerrainRegionSnapshotResult
import net.minecraft.world.level.Level
import net.minecraft.world.phys.AABB
import net.minecraft.world.phys.Vec3
import org.joml.Quaternionf
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicLong
import java.util.concurrent.atomic.AtomicReference
import kotlin.math.abs
import kotlin.math.hypot

/** 局部地形刷新的紧急分级（数值越小优先级越高）。 */
enum class TerrainRefreshUrgency(val rank: Int) {
    /** 首次无网待建，或载具即将越出已安装窗口覆盖边界。 */
    CRITICAL_BOUNDARY(0),
    /** 已安装覆盖窗口内发生方块编辑（地形版本变化）。 */
    LOCAL_BLOCK_EDIT(1),
    /** 高速载具逼近换窗边缘（需提前准备新窗口）。 */
    HIGH_SPEED_APPROACH(2),
    /** 普通移动换窗。 */
    NORMAL_SHIFT(3),
    /** 低优先级预热。 */
    LOW_PREWARM(4),
}

data class TerrainRefreshPriority(
    val urgency: TerrainRefreshUrgency,
    /** 预计到达已安装覆盖边界的剩余安全时间（秒，越小越紧急）。 */
    val timeToBoundarySeconds: Double,
)

/**
 * Game-thread contract for any tracked vehicle runtime that maintains a private
 * local triangle mesh through [TrackedTerrainAutoSampler].
 */
internal interface TrackedLocalTerrainParticipant {
    fun belongsTo(world: Level): Boolean
    fun maintainTerrainRequest()
    fun terrainReady(): Boolean
    /** Seconds to the installed coverage boundary. Null when no refresh is needed or one is in flight. */
    fun refreshDeadlineSeconds(): Double? = 1.0
    /** Graded refresh priority used by [TrackedTerrainAutoSampler]; null means no rebuild needed right now. */
    fun refreshPriority(): TerrainRefreshPriority? {
        if (!terrainReady()) return TerrainRefreshPriority(TerrainRefreshUrgency.CRITICAL_BOUNDARY, 0.0)
        val deadline = refreshDeadlineSeconds() ?: return null
        val urgency = when {
            deadline <= 0.25 -> TerrainRefreshUrgency.CRITICAL_BOUNDARY
            deadline <= 0.85 -> TerrainRefreshUrgency.HIGH_SPEED_APPROACH
            else -> TerrainRefreshUrgency.NORMAL_SHIFT
        }
        return TerrainRefreshPriority(urgency, deadline.coerceAtLeast(0.0))
    }
    fun samplePublishedTerrain(world: Level, force: Boolean = false)
}

/** SBW uses the level physics clock, not wall time or the number of builds. */
internal class TerrainSpeedBands {
    var current = 0
        private set
    private var lastChange = Long.MIN_VALUE

    fun update(tick: Long, vx: Double, vy: Double, vz: Double): Int {
        // Count only ascent. Free fall must never lengthen the next approach ramp.
        val climbing = if (vy.isFinite() && vy > 0.0) vy else 0.0
        val speed = hypot(hypot(vx, vz), climbing)
        val desired = RampGate.speedBandFor(speed, current)
        if (desired != current && (lastChange == Long.MIN_VALUE || tick - lastChange >= COOLDOWN_TICKS)) {
            current = desired
            lastChange = tick
        }
        return current
    }

    private companion object {
        const val COOLDOWN_TICKS = 4L
    }
}

/** Only diagnostics and immutable mesh builds run off the owning Rapier server thread. */
class TrackedLocalTerrainController @JvmOverloads constructor(
    world: ServerLevel,
    private val vehicleId: String,
    private val envelope: TerrainEnvelope,
    private val pool: TrackedTerrainTilePool,
    private val treeHandle: Long,
    private val terrain: CompiledTerrain = CompiledTerrain().forVehicle(null, tracked = true),
) : TrackedLocalTerrainParticipant, AutoCloseable {
    private val regionRequestId = TrackedTerrainSampler.allocateRegionRequestId()
    private val level: PhysicsLevel = SparkPhysics.get(world)
    private val logger = LoggerFactory.getLogger(TrackedLocalTerrainController::class.java)

    private data class TerrainPose(
        val center: Vec3,
        val forwardX: Double,
        val forwardZ: Double,
        val velX: Double,
        val velZ: Double,
        val velY: Double,
        val driveInput: Double,
        val pivotDirection: Int,
        val up: Vec3,
        val stamp: SubstepStamp?,
    )

    private val active = AtomicBoolean(true)
    private val generation = AtomicLong(1L)
    private val requestId = AtomicLong(0L)
    private val buildQueued = AtomicBoolean(false)
    private val rebuildRequested = AtomicBoolean(false)
    private val terrainEditPending = AtomicBoolean(false)
    private val pendingPlan = AtomicReference<TerrainMeshPlan?>(null)
    private val requestStartedNanos = ConcurrentHashMap<Long, Long>()
    private val poseAxis = org.joml.Vector3f()

    @Volatile private var publishedPose: TerrainPose? = null
    @Volatile private var windowCenter: Vec3? = null
    @Volatile private var installedWindow: AABB? = null
    @Volatile private var installedPlan: TerrainMeshPlan? = null
    @Volatile var planEpoch: Long = 0L
        private set
    private val speedBands = TerrainSpeedBands()
    private val currentSpeedBand get() = speedBands.current
    @Volatile private var appliedRequestId: Long = -1L
    @Volatile private var ready: Boolean = false
    @Volatile private var retryAtTick: Long = Long.MIN_VALUE
    @Volatile private var buildLatencySeconds = 0.05
    private val maxPreviewShiftM = TrackedTerrainSampler.maxPreviewShift(envelope, terrain)
    @Volatile private var missingReason: String? = null
    private val traceRequests = Integer.getInteger("superbwarfare.physics.traceSteps", 0).coerceIn(0, 3600)
    private var waitingWindow: AABB? = null
    private var waitStartedNanos = 0L
    private var refreshDueNanos = 0L
    private var meshInstalledAtNanos = 0L

    private fun tracing(request: Long) = traceRequests > 0 && request in 0L..traceRequests.toLong()

    private fun traceInstall(plan: TerrainMeshPlan, result: String) {
        if (tracing(plan.requestId)) {
            val pose = publishedPose
            logger.info("[ground-mesh] region={} request={} stage={} atNs={} stamp={} hash={} ramps={} poseStamp={} center={}",
                regionRequestId, plan.requestId, result, System.nanoTime(), level.substepStamp,
                plan.contentHash, plan.rampCount, pose?.stamp, pose?.center)
        }
    }
    override fun belongsTo(world: Level): Boolean = level.mcLevel === world
    override fun terrainReady(): Boolean = ready && active.get()

    init {
        TrackedTerrainSampler.window(Vec3.ZERO, envelope, terrain)
        TrackedTerrainAutoSampler.ensureRegistered()
        TrackedTerrainAutoSampler.register(this)
    }

    val currentSurface: TerrainSurfaceQuery? get() = installedPlan?.surface
    val currentInstalledPlan: TerrainMeshPlan? get() = installedPlan
    val terrainMissingReason: String? get() = missingReason

    /** Publish the latest solved pose and commit only covered, current meshes before the next step. */
    fun prepare(center: Vec3d, rotation: Quatd, velocity: Vec3d, drive: Double, pivot: Int): Boolean {
        val position = Vec3(center.x, center.y, center.z)
        publishSolvedPose(position, Quaternionf(rotation.x.toFloat(), rotation.y.toFloat(),
            rotation.z.toFloat(), rotation.w.toFloat()), Vec3(velocity.x, velocity.y, velocity.z), drive, pivot)
        applyPending()
        val window = installedWindow ?: return false
        return terrainReady() && TrackedTerrainSampler.coversAssembly(window, position, envelope)
    }

    /** 60 Hz 子步热路径零阻塞检查：异步建网一完成立即在下一 16.7 ms 子步安装，消除额外 50 ms 等待。 */
    fun tryApplyPending(): Boolean {
        if (pendingPlan.get() == null) return false
        val prevEpoch = planEpoch
        applyPending()
        return planEpoch != prevEpoch
    }

    /** The sampler runs at level END, after the owning world has integrated its three substeps. */
    fun publishIntegratedPose(center: Vec3d, rotation: Quatd, velocity: Vec3d) {
        val previous = publishedPose ?: return
        publishSolvedPose(center.toMcVec3(), Quaternionf(rotation.x.toFloat(), rotation.y.toFloat(),
            rotation.z.toFloat(), rotation.w.toFloat()), velocity.toMcVec3(), previous.driveInput, previous.pivotDirection)
    }

    private fun publishSolvedPose(center: Vec3, rotation: Quaternionf, velocity: Vec3, driveInput: Double, pivotDirection: Int) {
        val previous = publishedPose
        val pose = terrainPose(center, rotation, velocity, driveInput, pivotDirection)
        publishedPose = pose
        if (previous != null && meshInstalledAtNanos != 0L && tracing(appliedRequestId)) {
            traceRampArrival(previous, pose)
        }
    }

    /** Trace the first wheel envelope crossing the toe, using the installed geometry and solved poses. */
    private fun traceRampArrival(previous: TerrainPose, pose: TerrainPose) {
        if (hypot(pose.velX, pose.velZ) <= 0.05) return
        for (ramp in installedPlan?.ramps.orEmpty()) {
            val alongX = ramp.direction == RampDirection.EAST || ramp.direction == RampDirection.WEST
            val sign = if (ramp.direction == RampDirection.EAST || ramp.direction == RampDirection.SOUTH) 1.0 else -1.0
            if (sign * (if (alongX) pose.velX else pose.velZ) <= 0.05) continue
            fun extent(state: TerrainPose, xAxis: Boolean, side: Double): Double {
                val z = side * (if (xAxis) state.forwardX else state.forwardZ)
                val x = side * (if (xAxis) state.forwardZ else -state.forwardX)
                val center = if (xAxis) state.center.x else state.center.z
                return side * center + maxOf(z * envelope.minZ, z * envelope.maxZ) +
                    maxOf(x * envelope.minX, x * envelope.maxX)
            }
            val toe = sign * (if (alongX) ramp.lowX else ramp.lowZ)
            if (extent(previous, alongX, sign) >= toe || extent(pose, alongX, sign) < toe) continue
            if (extent(pose, !alongX, 1.0) < ramp.lateralMin || -extent(pose, !alongX, -1.0) > ramp.lateralMax) continue
            val now = System.nanoTime()
            logger.info("[ground-mesh] region={} request={} stage=ramp-arrival atNs={} leadNs={} stamp={} toe={} direction={}",
                regionRequestId, appliedRequestId, now, now - meshInstalledAtNanos, pose.stamp, toe * sign, ramp.direction)
        }
    }

    private fun terrainPose(center: Vec3, rotation: Quaternionf, velocity: Vec3, driveInput: Double, pivotDirection: Int): TerrainPose {
        rotation.transformPositiveZ(poseAxis)
        val forwardX = poseAxis.x.toDouble()
        val forwardZ = poseAxis.z.toDouble()
        rotation.transformPositiveY(poseAxis)
        val up = Vec3(poseAxis.x.toDouble(), poseAxis.y.toDouble(), poseAxis.z.toDouble())
        return TerrainPose(center, forwardX, forwardZ, velocity.x, velocity.z, velocity.y, driveInput, pivotDirection, up, level.substepStamp)
    }

    override fun refreshDeadlineSeconds(): Double? {
        return refreshPriority()?.timeToBoundarySeconds
    }

    override fun refreshPriority(): TerrainRefreshPriority? {
        if (!active.get() || buildQueued.get()) return null
        val pose = publishedPose ?: return null
        val window = installedWindow ?: return TerrainRefreshPriority(TerrainRefreshUrgency.CRITICAL_BOUNDARY, 0.0)
        val installed = installedPlan
        if (!ready || installed == null) return TerrainRefreshPriority(TerrainRefreshUrgency.CRITICAL_BOUNDARY, 0.0)

        val candidateWindow = peekSamplingWindow(pose)
        if (!hasPendingRefreshReason(pose, window, installed, candidateWindow)) {
            return null
        }

        val speed = hypot(pose.velX, pose.velZ)
        val radius = hypot(envelope.halfX, envelope.halfZ) + terrain.stepM
        val dx = if (pose.velX >= 0.0) window.maxX - pose.center.x else pose.center.x - window.minX
        val dz = if (pose.velZ >= 0.0) window.maxZ - pose.center.z else pose.center.z - window.minZ
        val tx = if (abs(pose.velX) < 1.0e-4) Double.POSITIVE_INFINITY else (dx - radius) / abs(pose.velX)
        val tz = if (abs(pose.velZ) < 1.0e-4) Double.POSITIVE_INFINITY else (dz - radius) / abs(pose.velZ)
        val rawTtc = minOf(tx, tz) - buildLatencySeconds
        val ttc = if (rawTtc.isFinite()) rawTtc.coerceAtLeast(0.0) else 2.0

        if (!TrackedTerrainSampler.coversAssembly(window, pose.center, envelope)) {
            return TerrainRefreshPriority(TerrainRefreshUrgency.CRITICAL_BOUNDARY, 0.0)
        }
        if (terrainEditPending.get()) {
            return TerrainRefreshPriority(TerrainRefreshUrgency.LOCAL_BLOCK_EDIT, ttc.coerceAtMost(0.25))
        }
        if (speed >= 0.05 && ttc <= 0.25) {
            return TerrainRefreshPriority(TerrainRefreshUrgency.CRITICAL_BOUNDARY, ttc)
        }
        if (speed >= 6.0 && ttc <= 0.90) {
            return TerrainRefreshPriority(TerrainRefreshUrgency.HIGH_SPEED_APPROACH, ttc)
        }
        return TerrainRefreshPriority(TerrainRefreshUrgency.NORMAL_SHIFT, ttc.coerceAtMost(1.5))
    }

    private fun clearanceGate(window: AABB, pose: TerrainPose, installed: TerrainMeshPlan?): RampGate {
        val band = if (terrain.speedGraded) currentSpeedBand else 0
        val gate = rampGateForMotion(
            window, pose.center, pose.forwardX, pose.forwardZ, pose.velX, pose.velZ,
            envelope, driveInput = pose.driveInput, pivotDirection = pose.pivotDirection, up = pose.up,
            installedRamps = installed?.ramps.orEmpty(), previousSpeedBand = band,
        ).copy(speedBand = band)
        if (installed == null) return gate
        return gate.copy(installedCorners = installed.corners, installedJoins = installed.joins,
            installedBlends = installed.blends, installedPanels = installed.panels)
    }

    /** Game thread: keep the sampling region alive and flag rebuilds when needed. */
    override fun maintainTerrainRequest() {
        if (!active.get()) return
        val pose = publishedPose ?: return
        val window = samplingWindow(pose) ?: return
        level.terrainManager.requestRegion(regionRequestId, window, requireCollisionBodies = false)
        if (terrain.speedGraded) {
            speedBands.update(level.tickCount, pose.velX, pose.velY, pose.velZ)
        }
        // The queued plan already supersedes the installed revision. Once it
        // finishes, compare against the result and detect any later edits.
        if (!ready || buildQueued.get()) return
        val installed = installedWindow
        if (installed == null || !TrackedTerrainSampler.coversAssembly(installed, pose.center, envelope)) {
            rebuildRequested.set(true)
            if (refreshDueNanos == 0L) refreshDueNanos = System.nanoTime()
            return
        }
        val revisionChanged = installedPlan?.terrainRevision != level.terrainManager.revisionTokenAt(window)
        val speedBandChanged = terrain.speedGraded && installedPlan?.rampSpeedBand != currentSpeedBand
        if (revisionChanged) {
            terrainEditPending.set(true)
            rebuildRequested.set(true)
            if (refreshDueNanos == 0L) refreshDueNanos = System.nanoTime()
        } else if (speedBandChanged || !TrackedTerrainSampler.sameWindow(installed, window)) {
            rebuildRequested.set(true)
            if (refreshDueNanos == 0L) refreshDueNanos = System.nanoTime()
        }
    }

    /** Game thread: sample the cached terrain region and queue an async mesh rebuild. */
    override fun samplePublishedTerrain(world: Level, force: Boolean) {
        if (!active.get() || !belongsTo(world)) return
        val pose = publishedPose ?: return
        val now = level.tickCount
        val previous = installedWindow
        val installed = installedPlan
        if (force) rebuildRequested.set(true)
        if (buildQueued.get()) return
        if (!force && now < retryAtTick) return
        if (force) retryAtTick = Long.MIN_VALUE
        if (!force && previous != null && installed != null &&
            !hasPendingRefreshReason(pose, previous, installed, peekSamplingWindow(pose))
        ) {
            level.terrainManager.requestRegion(regionRequestId, previous, requireCollisionBodies = false)
            return
        }
        val window = samplingWindow(pose) ?: return
        level.terrainManager.requestRegion(regionRequestId, window, requireCollisionBodies = false)

        when (val result = level.terrainManager.snapshotRegion(window)) {
            is TerrainRegionSnapshotResult.Missing -> {
                if (waitStartedNanos == 0L) waitStartedNanos = System.nanoTime()
                if (tracing(requestId.get() + 1) && waitingWindow != window) {
                    waitingWindow = window
                    logger.info("[ground-mesh] region={} stage=waiting atNs={} window={} reason={}",
                        regionRequestId, waitStartedNanos, window, result.reason)
                }
                missingReason = result.reason
                retryAtTick = now + 1L
                if (ready) rebuildRequested.set(true)
            }
            is TerrainRegionSnapshotResult.Ready -> {
                val buildPriority = refreshPriority()
                    ?: TerrainRefreshPriority(TerrainRefreshUrgency.NORMAL_SHIFT, 1.0)
                if (!buildQueued.compareAndSet(false, true)) return
                rebuildRequested.set(false)
                terrainEditPending.set(false)
                val nextRequestId = requestId.incrementAndGet()
                val buildGen = generation.get()
                val submitted = System.nanoTime()
                val started = when {
                    refreshDueNanos > 0L -> refreshDueNanos
                    waitStartedNanos > 0L -> waitStartedNanos
                    else -> submitted
                }
                val trace = tracing(nextRequestId)
                if (trace) {
                    val wait = if (waitStartedNanos > 0L) submitted - waitStartedNanos else 0L
                    logger.info("[ground-mesh] region={} request={} stage=submitted atNs={} sectionWaitNs={} window={}",
                        regionRequestId, nextRequestId, submitted, wait, window)
                }
                waitingWindow = null
                waitStartedNanos = 0L
                refreshDueNanos = 0L
                missingReason = null
                // An edited riser may have disappeared while its old toe still
                // has a solid floor. Recompute occupied panels on such edits.
                // A window shift alone adds and removes sections without editing them.
                val revisions = result.snapshot.revision.sectionRevisions
                val edited = installed?.terrainRevision?.sectionRevisions?.any { (section, old) ->
                    val current = revisions[section]
                    current != null && current != old
                } == true
                val gate = clearanceGate(window, pose, installed)
                TrackedTerrainAutoSampler.buildAsync(
                    level = level,
                    snapshot = result.snapshot,
                    terrain = terrain,
                    requestId = nextRequestId,
                    runtimeGeneration = buildGen,
                    rampGate = if (edited) gate.copy(retainOccupiedPanels = false) else gate,
                    traceRegionId = if (trace) regionRequestId else null,
                    priority = buildPriority,
                    isStillValid = {
                        active.get() && generation.get() == buildGen && requestId.get() == nextRequestId
                    },
                ) { built ->
                    if (built is TrackedTerrainSampleResult.Ready) {
                        if (active.get() && generation.get() == buildGen) {
                            requestStartedNanos[nextRequestId] = started
                            submitPlan(built.plan)
                        } else {
                            buildQueued.set(false)
                        }
                    } else {
                        missingReason = (built as TrackedTerrainSampleResult.Missing).reason
                        retryAtTick = level.tickCount + RETRY_BACKOFF_TICKS
                        buildQueued.set(false)
                    }
                }
            }
        }
    }

    private fun submitPlan(plan: TerrainMeshPlan) {
        if (!active.get() || plan.runtimeGeneration != generation.get() || plan.requestId <= appliedRequestId) {
            requestStartedNanos.remove(plan.requestId)
            buildQueued.set(false)
            return
        }
        pendingPlan.getAndUpdate { current ->
            if (current == null || current.isSupersededBy(plan)) plan else current
        }
    }

    // The Rapier world is owned by the server tick. Never mutate it from the builder or Bullet worker.
    private fun applyPending() {
        val next = pendingPlan.getAndSet(null) ?: return
        val started = requestStartedNanos.remove(next.requestId)
        try {
            val window = next.region.let { AABB(it.minX, it.minY, it.minZ, it.maxX, it.maxY, it.maxZ) }
            val revision = next.terrainRevision
            fun valid() = next.complete && active.get() && next.runtimeGeneration == generation.get() &&
                next.requestId == requestId.get() && next.requestId > appliedRequestId && publishedPose?.let {
                    TrackedTerrainSampler.coversAssembly(window, it.center, envelope)
                } == true
            if (!valid() || revision == null) {
                traceInstall(next, "rejected-coverage-or-token")
                missingReason = "stale terrain plan: ${next.requestId}"
                rebuildRequested.set(true)
                return
            }
            traceInstall(next, "install-start")
            val committed = level.terrainManager.withRevisionToken(window, revision) {
                if (!valid()) return@withRevisionToken false
                val changed = installedPlan?.contentHash != next.contentHash
                if (changed) {
                    pool.install(treeHandle, next)
                    planEpoch++
                }
                appliedRequestId = next.requestId
                installedWindow = window
                installedPlan = next
                if (started != null) {
                    val seconds = (System.nanoTime() - started) / 1.0e9
                    buildLatencySeconds = maxOf(seconds, buildLatencySeconds * 0.90)
                }
                ready = true
                missingReason = null
                if (tracing(appliedRequestId)) meshInstalledAtNanos = System.nanoTime()
                traceInstall(next, if (changed) "REPLACED" else "REUSED")
                true
            }
            if (committed != true) {
                traceInstall(next, "rejected-revision")
                rebuildRequested.set(true)
            }
        } catch (error: Exception) {
            missingReason = "terrain install failed: ${error.message}"
            logger.error("Cannot install terrain for {}", vehicleId, error)
            rebuildRequested.set(true)
            retryAtTick = level.tickCount + RETRY_BACKOFF_TICKS
        } finally {
            buildQueued.set(false)
        }
    }

    override fun close() {
        if (!active.getAndSet(false)) return
        generation.incrementAndGet()
        ready = false
        TrackedTerrainAutoSampler.unregister(this)
        level.terrainManager.releaseRegion(regionRequestId)
        pendingPlan.set(null)
        requestStartedNanos.clear()
        installedPlan = null
        pool.release(treeHandle)
    }

    private fun hasPendingRefreshReason(
        pose: TerrainPose,
        installedWin: AABB,
        installed: TerrainMeshPlan?,
        candidateWindow: AABB?,
    ): Boolean {
        if (!ready || installed == null) return true
        if (rebuildRequested.get() || terrainEditPending.get()) return true
        if (!TrackedTerrainSampler.coversAssembly(installedWin, pose.center, envelope)) return true
        if (terrain.speedGraded && installed.rampSpeedBand != currentSpeedBand) return true
        if (installed.terrainRevision != level.terrainManager.revisionTokenAt(installedWin)) return true
        if (candidateWindow != null && !TrackedTerrainSampler.sameWindow(installedWin, candidateWindow)) return true
        return false
    }

    private fun peekWindowCenterFor(center: Vec3): Vec3 {
        val current = windowCenter
        if (current != null && !TrackedTerrainSampler.wantsRebuild(current, center)) return current
        return TrackedTerrainSampler.snap(center)
    }

    private fun peekSamplingWindow(pose: TerrainPose): AABB? = try {
        val target = TrackedTerrainSampler.predictedCenter(
            pose.center, pose.velX, pose.velZ, buildLatencySeconds, maxPreviewShiftM,
        )
        val proposed = TrackedTerrainSampler.window(peekWindowCenterFor(target), envelope, terrain)
        if (TrackedTerrainSampler.coversAssembly(proposed, pose.center, envelope)) proposed else {
            TrackedTerrainSampler.window(TrackedTerrainSampler.snap(pose.center), envelope, terrain)
        }
    } catch (_: IllegalArgumentException) {
        null
    }

    private fun windowCenterFor(center: Vec3): Vec3 {
        val current = windowCenter
        // 按 REBUILD_DISTANCE (2.0 m) 提前移动采样窗，保留到 COVER_DISTANCE (3.0 m) 的缓冲余量，
        // 避免高速轮式载具（20-30 m/s）在异步重建完成前撞入旧窗边界外的未建坡台阶。
        if (current != null && !TrackedTerrainSampler.wantsRebuild(current, center)) return current
        val next = TrackedTerrainSampler.snap(center)
        windowCenter = next
        return next
    }

    private fun samplingWindow(pose: TerrainPose): AABB? = try {
        val target = TrackedTerrainSampler.predictedCenter(
            pose.center, pose.velX, pose.velZ, buildLatencySeconds, maxPreviewShiftM,
        )
        val proposed = TrackedTerrainSampler.window(windowCenterFor(target), envelope, terrain)
        if (TrackedTerrainSampler.coversAssembly(proposed, pose.center, envelope)) proposed else {
            windowCenter = TrackedTerrainSampler.snap(pose.center)
            TrackedTerrainSampler.window(requireNotNull(windowCenter), envelope, terrain)
        }
    } catch (error: IllegalArgumentException) {
        missingReason = error.message
        null
    }

    companion object {
        private const val RETRY_BACKOFF_TICKS = 4L
        fun rampGateFor(
            window: AABB,
            forwardX: Double,
            forwardZ: Double,
            envelope: TerrainEnvelope,
            previousBucket: Int = Int.MIN_VALUE,
        ): RampGate {
            val lateral = maxOf(envelope.halfX, 1.0) + 1.0 + TrackedTerrainSampler.COVER_DISTANCE
            return RampGate.forVehicle(
                originX = (window.minX + window.maxX) * 0.5,
                originZ = (window.minZ + window.maxZ) * 0.5,
                forwardX = forwardX,
                forwardZ = forwardZ,
                lateralHalfWidthM = lateral,
                previousBucket = previousBucket.takeIf { it != Int.MIN_VALUE },
            )
        }

        fun rampGateForMotion(
            window: AABB,
            center: Vec3,
            forwardX: Double,
            forwardZ: Double,
            velX: Double,
            velZ: Double,
            envelope: TerrainEnvelope,
            previousBucket: Int = Int.MIN_VALUE,
            driveInput: Double = 0.0,
            up: Vec3 = Vec3.ZERO,
            installedRamps: List<TerrainRampPlan> = emptyList(),
            previousSpeedBand: Int = 0,
            pivotDirection: Int = 0,
        ): RampGate {
            val lateral = maxOf(envelope.halfX, 1.0) + 1.0
            return RampGate.forVehicleMotion(
                windowOriginX = (window.minX + window.maxX) * 0.5,
                windowOriginZ = (window.minZ + window.maxZ) * 0.5,
                centerX = center.x,
                centerZ = center.z,
                forwardX = forwardX,
                forwardZ = forwardZ,
                velX = velX,
                velZ = velZ,
                envelope = envelope,
                lateralHalfWidthM = lateral,
                previousBucket = previousBucket.takeIf { it != Int.MIN_VALUE },
                driveInput = driveInput,
                centerY = center.y,
                up = up,
                installedRamps = installedRamps,
                previousSpeedBand = previousSpeedBand,
                pivotDirection = pivotDirection,
            )
        }
    }
}
