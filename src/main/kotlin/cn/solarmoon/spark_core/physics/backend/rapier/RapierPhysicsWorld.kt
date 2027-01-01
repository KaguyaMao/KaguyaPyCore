package cn.solarmoon.spark_core.physics.backend.rapier

import cn.solarmoon.spark_core.physics.api.*
import cn.solarmoon.spark_core.physics.spi.PhysicsBackendProvider
import cn.solarmoon.spark_core.physics.spi.PhysicsBackendRegistry
import cn.solarmoon.spark_core.physics.spi.PhysicsWorldConfig
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.concurrent.ConcurrentHashMap

class RapierBackendProvider : PhysicsBackendProvider {
    override val id: String = PhysicsBackendRegistry.BACKEND_RAPIER
    override val displayName: String = "Rust Rapier 0.36.1 (f32 SIMD + f64 Origin Shifting)"
    override val priority: Int = 100

    override fun isAvailable(): Boolean = RapierNativeLoader.isAvailable()

    override fun createWorld(config: PhysicsWorldConfig): SparkPhysicsBackendWorld {
        RapierNativeLoader.load()
        return RapierPhysicsWorld(config)
    }
}

/**
 * 基于零拷贝 DirectByteBuffer 批处理协议的 Rust Rapier 物理世界实现。
 * 线程契约：所有写命令和 stepBatch 均由拥有该世界的物理线程串行调用，读取位姿通过不可变索引安全访问。
 */
class RapierPhysicsWorld(config: PhysicsWorldConfig) : SparkPhysicsBackendWorld, StaticMeshOwners {
    override val backendId: String = PhysicsBackendRegistry.BACKEND_RAPIER

    private var worldHandle: Long = RapierJniBridge.nativeCreateWorld(
        config.gravity.x,
        config.gravity.y,
        config.gravity.z,
        config.workerThreads,
        config.solverIterations,
        config.impactEventThresholdNs
    ).also {
        if (it == 0L) error("Failed to create native Rapier physics world")
    }

    private var closed = false
    private var cmdBuf: ByteBuffer = allocDirect(64 * 1024)
    private var specBuf: ByteBuffer = allocDirect(32 * 1024)
    private var poseBuf: ByteBuffer = allocDirect(4096 * RapierJniBridge.POSE_RECORD_STRIDE_BYTES)
    private var eventBuf: ByteBuffer = allocDirect(512 * RapierJniBridge.EVENT_RECORD_STRIDE_BYTES)
    private val statsScratch = LongArray(6)
    private val rayHitScratch = DoubleArray(8)
    private val pendingEvents = ArrayList<PhysicsStepEvent>(64)

    /** 树句柄 -> (链接数量, 在 outPoseBuf 中的记录起始索引)。 */
    private class TreeSlot(val treeHandle: Long, val linkCount: Int) {
        @Volatile var poseBaseIndex: Int = -1
    }

    private val trees = ConcurrentHashMap<Long, TreeSlot>()
    private val treeOrder = ArrayList<TreeSlot>(64)

    private fun allocDirect(bytes: Int): ByteBuffer =
        ByteBuffer.allocateDirect(bytes).order(ByteOrder.nativeOrder())

    private fun ensureCmdCapacity(additionalBytes: Int) {
        if (cmdBuf.remaining() < additionalBytes) {
            val newCap = maxOf(cmdBuf.capacity() * 2, cmdBuf.position() + additionalBytes + 4096)
            val grown = allocDirect(newCap)
            cmdBuf.flip()
            grown.put(cmdBuf)
            cmdBuf = grown
        }
    }

    private fun ensureSpecCapacity(requiredBytes: Int) {
        if (specBuf.capacity() < requiredBytes) {
            specBuf = allocDirect(maxOf(specBuf.capacity() * 2, requiredBytes + 4096))
        }
        specBuf.clear()
    }

    private fun ensurePoseCapacity(requiredRecords: Int) {
        val neededBytes = requiredRecords * RapierJniBridge.POSE_RECORD_STRIDE_BYTES
        if (poseBuf.capacity() < neededBytes) {
            poseBuf = allocDirect(maxOf(poseBuf.capacity() * 2, neededBytes + 1024 * RapierJniBridge.POSE_RECORD_STRIDE_BYTES))
        }
    }

    private fun requireOpen() {
        check(!closed && worldHandle != 0L) { "RapierPhysicsWorld is already closed" }
    }

    override fun setGravity(gravity: Vec3d) {
        requireOpen()
        ensureCmdCapacity(4 + 24)
        cmdBuf.putInt(RapierJniBridge.CMD_SET_GRAVITY)
        cmdBuf.putDouble(gravity.x).putDouble(gravity.y).putDouble(gravity.z)
    }

    override fun createStaticMesh(mesh: SparkShape.TriMesh, transform: Transformd, friction: Double): Long {
        requireOpen()
        return RapierJniBridge.nativeCreateStaticTriMesh(
            worldHandle,
            mesh.vertices,
            mesh.indices,
            mesh.fixInternalEdges,
            transform.position.x, transform.position.y, transform.position.z,
            transform.rotation.x, transform.rotation.y, transform.rotation.z, transform.rotation.w,
            friction
        )
    }

    override fun updateStaticMesh(handle: Long, mesh: SparkShape.TriMesh, transform: Transformd, friction: Double) {
        requireOpen()
        RapierJniBridge.nativeUpdateStaticTriMesh(
            worldHandle,
            handle,
            mesh.vertices,
            mesh.indices,
            mesh.fixInternalEdges,
            transform.position.x, transform.position.y, transform.position.z,
            transform.rotation.x, transform.rotation.y, transform.rotation.z, transform.rotation.w,
            friction
        )
    }

    override fun createStaticBox(center: Vec3d, halfExtents: Vec3d, friction: Double): Long {
        requireOpen()
        return RapierJniBridge.nativeCreateStaticBox(
            worldHandle,
            center.x, center.y, center.z,
            halfExtents.x, halfExtents.y, halfExtents.z,
            friction
        )
    }

    // ABI 1 without the extension must keep the original friction command size.
    private val trackedDriveAvailable = try {
        RapierJniBridge.nativeSupportsTrackedDrive()
    } catch (_: UnsatisfiedLinkError) {
        false
    }
    private var ridgeFiltersAvailable = true
    private var ownerFiltersAvailable = true

    override fun setTerrainRidges(tree: Long, coordinates: DoubleArray) {
        requireOpen()
        if (!ridgeFiltersAvailable) return
        try {
            check(RapierJniBridge.nativeSetTerrainRidges(worldHandle, tree, coordinates)) {
                "Invalid terrain ridges or missing vehicle"
            }
        } catch (_: UnsatisfiedLinkError) {
            ridgeFiltersAvailable = false
            org.slf4j.LoggerFactory.getLogger(javaClass).warn(
                "Rapier library lacks per-tree convex ridge support. Only native mesh edge correction is available."
            )
        }
    }

    override fun setStaticOwners(handle: Long, trees: LongArray) {
        requireOpen()
        if (!ownerFiltersAvailable) return
        try {
            check(RapierJniBridge.nativeSetStaticOwners(worldHandle, handle, trees)) {
                "Unknown static collider or vehicle in terrain filter"
            }
        } catch (_: UnsatisfiedLinkError) {
            ownerFiltersAvailable = false
            org.slf4j.LoggerFactory.getLogger(javaClass).warn(
                "Rapier library lacks static owner filters. Overlapping vehicle slope variants will collide."
            )
        }
    }

    override fun removeStaticCollider(handle: Long) {
        if (closed || handle == 0L) return
        RapierJniBridge.nativeRemoveStaticCollider(worldHandle, handle)
    }

    override fun createMultiBody(spec: MultiBodySpec): Long {
        requireOpen()
        val estimatedBytes = 512 + spec.links.size * 512
        ensureSpecCapacity(estimatedBytes)
        encodeMultiBodySpec(specBuf, spec)
        val specLen = specBuf.position()
        val handle = RapierJniBridge.nativeCreateMultiBody(worldHandle, specBuf, specLen)
        if (handle == 0L) error("Failed to create native Rapier MultiBody '${spec.debugName}'")
        val slot = TreeSlot(handle, spec.links.size)
        trees[handle] = slot
        treeOrder.add(slot)
        return handle
    }

    override fun removeMultiBody(treeHandle: Long) {
        if (closed || treeHandle == 0L) return
        trees.remove(treeHandle)?.let { treeOrder.remove(it) }
        RapierJniBridge.nativeRemoveMultiBody(worldHandle, treeHandle)
    }

    override fun configureLinkSuspension(
        treeHandle: Long,
        linkIndex: Int,
        stiffness: Double,
        damping: Double,
        restPosition: Double,
        lowerLimit: Double,
        upperLimit: Double,
        maxForce: Double
    ) {
        requireOpen()
        ensureCmdCapacity(4 + 8 + 4 + 48)
        cmdBuf.putInt(RapierJniBridge.CMD_CONFIGURE_SUSPENSION)
        cmdBuf.putLong(treeHandle)
        cmdBuf.putInt(linkIndex)
        cmdBuf.putDouble(stiffness).putDouble(damping).putDouble(restPosition)
        cmdBuf.putDouble(lowerLimit).putDouble(upperLimit).putDouble(maxForce)
    }

    override fun setRevoluteServo(
        treeHandle: Long,
        linkIndex: Int,
        targetAngleRad: Double,
        targetVelocityRadPerSec: Double,
        stiffness: Double,
        damping: Double,
        maxTorqueNm: Double
    ) {
        requireOpen()
        ensureCmdCapacity(4 + 8 + 4 + 40)
        cmdBuf.putInt(RapierJniBridge.CMD_SET_REVOLUTE_SERVO)
        cmdBuf.putLong(treeHandle)
        cmdBuf.putInt(linkIndex)
        cmdBuf.putDouble(targetAngleRad).putDouble(targetVelocityRadPerSec)
        cmdBuf.putDouble(stiffness).putDouble(damping).putDouble(maxTorqueNm)
    }

    override fun setLinkShape(treeHandle: Long, linkIndex: Int, shape: SparkShape) {
        requireOpen()
        ensureCmdCapacity(4 + 8 + 4 + 512)
        cmdBuf.putInt(RapierJniBridge.CMD_SET_LINK_SHAPE)
        cmdBuf.putLong(treeHandle)
        cmdBuf.putInt(linkIndex)
        encodeShape(cmdBuf, shape)
    }

    override fun upsertWeightedRow(treeHandle: Long, row: WeightedRowSpec) {
        requireOpen()
        require(row.linkIndices.size == row.weights.size) { "WeightedRow linkIndices/weights size mismatch" }
        val count = row.linkIndices.size
        ensureCmdCapacity(4 + 8 + 4 + 4 + count * 12 + 40)
        cmdBuf.putInt(RapierJniBridge.CMD_UPSERT_WEIGHTED_ROW)
        cmdBuf.putLong(treeHandle)
        cmdBuf.putInt(row.rowKey)
        cmdBuf.putInt(count)
        for (i in 0 until count) {
            cmdBuf.putInt(row.linkIndices[i])
            cmdBuf.putDouble(row.weights[i])
        }
        cmdBuf.putDouble(row.targetOffset)
        cmdBuf.putDouble(row.minImpulse)
        cmdBuf.putDouble(row.maxImpulse)
        cmdBuf.putDouble(row.erp)
        cmdBuf.putDouble(row.cfm)
    }

    override fun upsertPointWeightedRow(treeHandle: Long, row: PointWeightedRowSpec) {
        requireOpen()
        require(row.linkIndices.size == row.weights.size) { "PointWeightedRow linkIndices/weights size mismatch" }
        val count = row.linkIndices.size
        ensureCmdCapacity(4 + 8 + 4 + 48 + 4 + count * 12 + 64)
        cmdBuf.putInt(RapierJniBridge.CMD_UPSERT_POINT_WEIGHTED_ROW)
        cmdBuf.putLong(treeHandle)
        cmdBuf.putInt(row.rowKey)
        cmdBuf.putDouble(row.worldPoint.x).putDouble(row.worldPoint.y).putDouble(row.worldPoint.z)
        cmdBuf.putDouble(row.linDir.x).putDouble(row.linDir.y).putDouble(row.linDir.z)
        cmdBuf.putInt(count)
        for (i in 0 until count) {
            cmdBuf.putInt(row.linkIndices[i])
            cmdBuf.putDouble(row.weights[i])
        }
        cmdBuf.putDouble(row.posError)
        cmdBuf.putDouble(row.targetVel)
        cmdBuf.putDouble(row.springStiffness)
        cmdBuf.putDouble(row.springDamping)
        cmdBuf.putDouble(row.minForceN)
        cmdBuf.putDouble(row.maxForceN)
        cmdBuf.putDouble(row.erp)
        cmdBuf.putDouble(row.cfm)
    }

    override fun configureFrictionGroup(treeHandle: Long, config: FrictionGroupConfig) {
        requireOpen()
        val steady = if (config.steadySurfaceSpeed.isFinite()) config.steadySurfaceSpeed else 0.0
        val passive = config.passive
        ensureCmdCapacity(4 + 8 + 4 + 48 + 4 + 8 + 4)
        cmdBuf.putInt(RapierJniBridge.CMD_CONFIGURE_TRACKED_DRIVE_V2)
        cmdBuf.putLong(treeHandle)
        cmdBuf.putInt(config.groupId)
        cmdBuf.putDouble(config.targetSurfaceSpeed)
        cmdBuf.putDouble(steady)
        cmdBuf.putDouble(config.maxTotalDriveForceN)
        cmdBuf.putDouble(config.longitudinalFriction)
        cmdBuf.putDouble(config.lateralFriction)
        cmdBuf.putInt(config.driveSign.coerceIn(-1, 1))
        cmdBuf.putDouble(config.rollingRatio.coerceIn(0.0, 1.0))
        cmdBuf.putInt(if (passive) 1 else 0)
    }

    private var contactBuf: ByteBuffer = ByteBuffer.allocateDirect(128 * RapierJniBridge.WHEEL_CONTACT_STRIDE_BYTES)
        .order(ByteOrder.nativeOrder())

    override fun readWheelContacts(treeHandle: Long, out: MutableList<WheelContactData>): Int {
        requireOpen()
        val maxRecords = contactBuf.capacity() / RapierJniBridge.WHEEL_CONTACT_STRIDE_BYTES
        val count = RapierJniBridge.nativeReadWheelContacts(worldHandle, treeHandle, contactBuf, maxRecords)
        if (count <= 0) return 0
        for (i in 0 until count) {
            val base = i * RapierJniBridge.WHEEL_CONTACT_STRIDE_BYTES
            val rec = if (i < out.size) out[i] else WheelContactData().also { out.add(it) }
            rec.linkIndex = contactBuf.getDouble(base).toInt()
            rec.pointX = contactBuf.getDouble(base + 8)
            rec.pointY = contactBuf.getDouble(base + 16)
            rec.pointZ = contactBuf.getDouble(base + 24)
            rec.normalX = contactBuf.getDouble(base + 32)
            rec.normalY = contactBuf.getDouble(base + 40)
            rec.normalZ = contactBuf.getDouble(base + 48)
            rec.normalImpulseNs = contactBuf.getDouble(base + 56)
            rec.longImpulseNs = contactBuf.getDouble(base + 64)
            rec.latImpulseNs = contactBuf.getDouble(base + 72)
            rec.supported = contactBuf.getDouble(base + 80) > 0.5
        }
        return count
    }

    override fun addExternalForceAndTorque(treeHandle: Long, linkIndex: Int, forceWorld: Vec3d, torqueWorld: Vec3d) {
        requireOpen()
        ensureCmdCapacity(4 + 8 + 4 + 48)
        cmdBuf.putInt(RapierJniBridge.CMD_ADD_EXTERNAL_FORCE_TORQUE)
        cmdBuf.putLong(treeHandle)
        cmdBuf.putInt(linkIndex)
        cmdBuf.putDouble(forceWorld.x).putDouble(forceWorld.y).putDouble(forceWorld.z)
        cmdBuf.putDouble(torqueWorld.x).putDouble(torqueWorld.y).putDouble(torqueWorld.z)
    }

    override fun applyPointImpulse(treeHandle: Long, linkIndex: Int, impulseWorld: Vec3d, pointWorld: Vec3d) {
        requireOpen()
        ensureCmdCapacity(4 + 8 + 4 + 48)
        cmdBuf.putInt(RapierJniBridge.CMD_APPLY_POINT_IMPULSE)
        cmdBuf.putLong(treeHandle)
        cmdBuf.putInt(linkIndex)
        cmdBuf.putDouble(impulseWorld.x).putDouble(impulseWorld.y).putDouble(impulseWorld.z)
        cmdBuf.putDouble(pointWorld.x).putDouble(pointWorld.y).putDouble(pointWorld.z)
    }

    override fun applyJointImpulse(treeHandle: Long, linkIndex: Int, impulse: Double) {
        requireOpen()
        ensureCmdCapacity(4 + 8 + 4 + 8)
        cmdBuf.putInt(RapierJniBridge.CMD_APPLY_JOINT_IMPULSE)
        cmdBuf.putLong(treeHandle)
        cmdBuf.putInt(linkIndex)
        cmdBuf.putDouble(impulse)
    }

    override fun teleportMultiBody(treeHandle: Long, transform: Transformd, clearVelocities: Boolean) {
        requireOpen()
        ensureCmdCapacity(4 + 8 + 56 + 4)
        cmdBuf.putInt(RapierJniBridge.CMD_TELEPORT_MULTIBODY)
        cmdBuf.putLong(treeHandle)
        cmdBuf.putDouble(transform.position.x).putDouble(transform.position.y).putDouble(transform.position.z)
        cmdBuf.putDouble(transform.rotation.x).putDouble(transform.rotation.y)
            .putDouble(transform.rotation.z).putDouble(transform.rotation.w)
        cmdBuf.putInt(if (clearVelocities) 1 else 0)
    }

    override fun stepBatch(fixedDtSeconds: Double, substeps: Int): StepBatchStats {
        requireOpen()
        var totalRecordsNeeded = 0
        for (slot in treeOrder) {
            slot.poseBaseIndex = totalRecordsNeeded
            totalRecordsNeeded += 1 + slot.linkCount
        }
        ensurePoseCapacity(maxOf(1, totalRecordsNeeded))

        val cmdBytes = cmdBuf.position()
        val maxPoseRecords = minOf(
            maxOf(1, totalRecordsNeeded),
            poseBuf.capacity() / RapierJniBridge.POSE_RECORD_STRIDE_BYTES
        )
        val maxEventRecords = eventBuf.capacity() / RapierJniBridge.EVENT_RECORD_STRIDE_BYTES

        val rc = RapierJniBridge.nativeStepBatch(
            worldHandle,
            fixedDtSeconds,
            substeps,
            cmdBuf,
            cmdBytes,
            poseBuf,
            maxPoseRecords,
            eventBuf,
            maxEventRecords,
            statsScratch
        )
        cmdBuf.clear()
        if (rc < 0) {
            error("Native Rapier stepBatch failed with code $rc")
        }

        // 解码高价值事件摘要
        val eventCount = statsScratch[4].toInt().coerceAtMost(maxEventRecords)
        for (i in 0 until eventCount) {
            val base = i * RapierJniBridge.EVENT_RECORD_STRIDE_BYTES
            pendingEvents.add(
                PhysicsStepEvent(
                    kind = eventBuf.getDouble(base).toInt(),
                    bodyIdA = java.lang.Double.doubleToRawLongBits(eventBuf.getDouble(base + 8)),
                    bodyIdB = java.lang.Double.doubleToRawLongBits(eventBuf.getDouble(base + 16)),
                    linkIndexA = eventBuf.getDouble(base + 24).toInt(),
                    worldX = eventBuf.getDouble(base + 32),
                    worldY = eventBuf.getDouble(base + 40),
                    worldZ = eventBuf.getDouble(base + 48),
                    normalX = eventBuf.getDouble(base + 56),
                    normalY = eventBuf.getDouble(base + 64),
                    normalZ = eventBuf.getDouble(base + 72),
                    normalImpulse = eventBuf.getDouble(base + 80),
                )
            )
        }

        return StepBatchStats(
            substepsExecuted = statsScratch[0].toInt(),
            nativeStepNanos = statsScratch[1],
            activeMultiBodies = statsScratch[2].toInt(),
            quarantinedCount = statsScratch[5].toInt(),
        )
    }

    override fun readLinkState(treeHandle: Long, linkIndex: Int, out: LinkPoseState): Boolean {
        val slot = trees[treeHandle] ?: return false
        val baseRec = slot.poseBaseIndex
        if (baseRec < 0) return false
        val offset = if (linkIndex < 0) 0 else (1 + linkIndex)
        if (offset < 0 || offset > slot.linkCount) return false
        val byteBase = (baseRec + offset) * RapierJniBridge.POSE_RECORD_STRIDE_BYTES
        if (byteBase + RapierJniBridge.POSE_RECORD_STRIDE_BYTES > poseBuf.capacity()) return false

        out.posX = poseBuf.getDouble(byteBase)
        out.posY = poseBuf.getDouble(byteBase + 8)
        out.posZ = poseBuf.getDouble(byteBase + 16)
        out.quatX = poseBuf.getDouble(byteBase + 24)
        out.quatY = poseBuf.getDouble(byteBase + 32)
        out.quatZ = poseBuf.getDouble(byteBase + 40)
        out.quatW = poseBuf.getDouble(byteBase + 48)
        out.linVelX = poseBuf.getDouble(byteBase + 56)
        out.linVelY = poseBuf.getDouble(byteBase + 64)
        out.linVelZ = poseBuf.getDouble(byteBase + 72)
        out.angVelX = poseBuf.getDouble(byteBase + 80)
        out.angVelY = poseBuf.getDouble(byteBase + 88)
        out.angVelZ = poseBuf.getDouble(byteBase + 96)
        out.jointCoord = poseBuf.getDouble(byteBase + 104)
        out.flags = java.lang.Double.doubleToRawLongBits(poseBuf.getDouble(byteBase + 112)).toInt()
        return true
    }

    override fun raycast(origin: Vec3d, direction: Vec3d, maxDistance: Double, collisionMask: Int): RaycastHit? {
        requireOpen()
        val hit = RapierJniBridge.nativeRaycast(
            worldHandle,
            origin.x, origin.y, origin.z,
            direction.x, direction.y, direction.z,
            maxDistance,
            collisionMask,
            rayHitScratch
        )
        if (!hit) return null
        return RaycastHit(
            hitHandle = java.lang.Double.doubleToRawLongBits(rayHitScratch[0]),
            distance = rayHitScratch[1],
            point = Vec3d(rayHitScratch[2], rayHitScratch[3], rayHitScratch[4]),
            normal = Vec3d(rayHitScratch[5], rayHitScratch[6], rayHitScratch[7]),
        )
    }

    override fun drainEvents(out: MutableList<PhysicsStepEvent>) {
        if (pendingEvents.isEmpty()) return
        out.addAll(pendingEvents)
        pendingEvents.clear()
    }

    override fun close() {
        if (closed) return
        closed = true
        trees.clear()
        treeOrder.clear()
        pendingEvents.clear()
        if (worldHandle != 0L) {
            RapierJniBridge.nativeDestroyWorld(worldHandle)
            worldHandle = 0L
        }
    }

    private fun encodeMultiBodySpec(buf: ByteBuffer, spec: MultiBodySpec) {
        buf.putDouble(spec.initialTransform.position.x)
            .putDouble(spec.initialTransform.position.y)
            .putDouble(spec.initialTransform.position.z)
        buf.putDouble(spec.initialTransform.rotation.x)
            .putDouble(spec.initialTransform.rotation.y)
            .putDouble(spec.initialTransform.rotation.z)
            .putDouble(spec.initialTransform.rotation.w)
        buf.putDouble(spec.baseMassKg)
        val baseInertia = spec.baseInertiaDiag
        buf.putInt(if (baseInertia != null) 1 else 0)
        if (baseInertia != null) {
            buf.putDouble(baseInertia.x).putDouble(baseInertia.y).putDouble(baseInertia.z)
        }
        buf.putDouble(spec.baseFriction).putDouble(spec.baseRestitution)
        buf.putDouble(spec.linearDamping).putDouble(spec.angularDamping)
        buf.putInt(if (spec.selfContactsEnabled) 1 else 0)
        encodeShape(buf, spec.baseShape)
        buf.putInt(spec.links.size)
        for (link in spec.links) {
            buf.putInt(link.parentIndex)
            buf.putInt(link.jointKind.code)
            buf.putDouble(link.localAnchorOnParent.x)
                .putDouble(link.localAnchorOnParent.y)
                .putDouble(link.localAnchorOnParent.z)
            buf.putDouble(link.localAnchorOnChild.x)
                .putDouble(link.localAnchorOnChild.y)
                .putDouble(link.localAnchorOnChild.z)
            buf.putDouble(link.jointAxis.x)
                .putDouble(link.jointAxis.y)
                .putDouble(link.jointAxis.z)
            buf.putDouble(link.massKg)
            val inertia = link.localInertiaDiag
            buf.putInt(if (inertia != null) 1 else 0)
            if (inertia != null) {
                buf.putDouble(inertia.x).putDouble(inertia.y).putDouble(inertia.z)
            }
            buf.putDouble(link.friction).putDouble(link.restitution)
            buf.putDouble(link.lowerLimit).putDouble(link.upperLimit)
            buf.putDouble(link.springStiffness).putDouble(link.springDamping).putDouble(link.restPosition)
            buf.putDouble(link.maxMotorForce).putDouble(link.armature)
            buf.putInt(link.collisionGroup).putInt(link.collisionMask)
            buf.putInt(link.frictionGroupId)
            buf.putInt(if (link.driveEnabled) 1 else 0)
            encodeShape(buf, link.shape)
        }
    }

    private fun encodeShape(buf: ByteBuffer, shape: SparkShape) {
        when (shape) {
            is SparkShape.Box -> {
                buf.putInt(1)
                buf.putDouble(shape.halfExtents.x).putDouble(shape.halfExtents.y).putDouble(shape.halfExtents.z)
            }
            is SparkShape.Sphere -> {
                buf.putInt(2)
                buf.putDouble(shape.radius)
            }
            is SparkShape.CapsuleY -> {
                buf.putInt(3)
                buf.putDouble(shape.radius).putDouble(shape.halfHeight)
            }
            is SparkShape.CylinderX -> {
                buf.putInt(4)
                buf.putDouble(shape.radius).putDouble(shape.halfWidth)
            }
            is SparkShape.Compound -> {
                buf.putInt(5)
                buf.putInt(shape.children.size)
                for (child in shape.children) {
                    buf.putDouble(child.localTransform.position.x)
                        .putDouble(child.localTransform.position.y)
                        .putDouble(child.localTransform.position.z)
                    buf.putDouble(child.localTransform.rotation.x)
                        .putDouble(child.localTransform.rotation.y)
                        .putDouble(child.localTransform.rotation.z)
                        .putDouble(child.localTransform.rotation.w)
                    encodeShape(buf, child.shape)
                }
            }
            is SparkShape.ConvexHull -> {
                buf.putInt(6)
                buf.putInt(shape.vertices.size / 3)
                for (v in shape.vertices) buf.putDouble(v)
            }
            is SparkShape.TriMesh -> {
                throw IllegalArgumentException("Dynamic link cannot use TriMesh directly; use Box/Cylinder/Capsule/Compound/ConvexHull")
            }
        }
    }
}
