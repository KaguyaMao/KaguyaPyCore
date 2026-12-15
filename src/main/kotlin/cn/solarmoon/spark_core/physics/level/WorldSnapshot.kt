package cn.solarmoon.spark_core.physics.level

import cn.solarmoon.spark_core.physics.body.CollisionGroups
import cn.solarmoon.spark_core.physics.query.QueryBroadphase
import cn.solarmoon.spark_core.physics.query.QueryIndexMode
import com.jme3.bullet.PhysicsSpace
import com.jme3.bullet.collision.PhysicsCollisionObject
import com.jme3.bullet.collision.PhysicsRayTestResult
import com.jme3.bullet.collision.PhysicsSweepTestResult
import com.jme3.bullet.collision.shapes.ConvexShape
import com.jme3.bullet.objects.PhysicsRigidBody
import com.jme3.math.Transform
import com.jme3.math.Vector3f
import com.simsilica.mathd.Quatd
import com.simsilica.mathd.Vec3d
import net.minecraft.world.phys.AABB
import java.util.concurrent.ConcurrentHashMap

/**
 * 只读物理快照世界（对齐 SparkCore 1.0.1051 API，兼容 1.20.1 Libbulletjme）。
 */
class WorldSnapshot internal constructor() : PhysicsSpace(
    PhysicsSpaceBounds.min(),
    PhysicsSpaceBounds.max(),
    BroadphaseType.DBVT,
    1,
) {
    constructor(@Suppress("UNUSED_PARAMETER") world: PhysicsWorld) : this()

    private val queryBroadphase = QueryBroadphase().apply {
        setIndexMode(CollisionGroups.PHYSICS_BODY, QueryIndexMode.ARRAY)
    }

    fun setQueryIndexMode(group: Int, mode: QueryIndexMode) {
        queryBroadphase.setIndexMode(group, mode)
    }

    fun canSkip(bounds: AABB, includeGroups: Int): Boolean = queryBroadphase.canSkip(bounds, includeGroups)

    override fun destroy() {
        reset()
    }

    internal fun reset() {
        queryBroadphase.clear()
        snapshotMap.clear()
        trackedBodies.clear()
        structureDirty = false
        super.destroy()
    }

    fun rayTest(
        from: Vector3f,
        to: Vector3f,
        includeGroups: Int,
        results: MutableList<PhysicsRayTestResult>,
    ): MutableList<PhysicsRayTestResult> {
        if (queryBroadphase.canSkipRay(from, to, includeGroups)) {
            results.clear()
            return results
        }
        val hits = super.rayTest(from, to, results)
        hits.removeIf { (it.collisionObject.collisionGroup and includeGroups) == 0 }
        return hits
    }

    fun sweepTest(
        shape: ConvexShape,
        start: Transform,
        end: Transform,
        includeGroups: Int,
        results: MutableList<PhysicsSweepTestResult>,
        allowedCcdPenetration: Float,
    ): MutableList<PhysicsSweepTestResult> {
        if (queryBroadphase.canSkipSweep(shape, start, end, includeGroups, allowedCcdPenetration)) {
            results.clear()
            return results
        }
        val hits = super.sweepTest(shape, start, end, results, allowedCcdPenetration)
        hits.removeIf { (it.collisionObject.collisionGroup and includeGroups) == 0 }
        return hits
    }

    override fun update(timeInterval: Float, maxSteps: Int, stepFlags: Int) {
        queryBroadphase.publishAfter { super.update(timeInterval, maxSteps, stepFlags) }
    }

    private val snapshotMap = ConcurrentHashMap<PhysicsRigidBody, PhysicsRigidBody>()
    private val trackedBodies = HashSet<PhysicsRigidBody>()

    @Volatile
    var structureDirty = false
        private set

    fun markAdd(pco: PhysicsRigidBody) {
        if (pco.collisionGroup in CollisionGroups.SNAPSHOT_TRACKED) {
            trackedBodies.add(pco)
            structureDirty = true
        }
    }

    fun markRemove(pco: PhysicsRigidBody) {
        trackedBodies.remove(pco)
        structureDirty = true
    }

    fun collectBodiesInAabb(min: Vector3f, max: Vector3f, out: MutableList<PhysicsRigidBody>) {
        out.clear()
        val tmpMin = Vector3f()
        val tmpMax = Vector3f()
        for (snap in snapshotMap.values) {
            val bb = snap.boundingBox(null)
            bb.getMin(tmpMin)
            bb.getMax(tmpMax)
            if (tmpMax.x >= min.x && tmpMin.x <= max.x &&
                tmpMax.y >= min.y && tmpMin.y <= max.y &&
                tmpMax.z >= min.z && tmpMin.z <= max.z
            ) {
                out.add(snap)
            }
        }
    }

    fun syncStructure() {
        if (!structureDirty) return
        queryBroadphase.invalidate()
        val iterator = snapshotMap.entries.iterator()
        while (iterator.hasNext()) {
            val (main, snap) = iterator.next()
            if (!trackedBodies.contains(main)) {
                removeCollisionObject(snap)
                iterator.remove()
            }
        }
        for (main in trackedBodies) {
            if (!snapshotMap.containsKey(main)) {
                val snap = createSnapshotObject(main)
                snapshotMap[main] = snap
                addCollisionObject(snap)
            }
        }
        structureDirty = false
    }

    fun syncTransform() = queryBroadphase.prepare {
        for ((main, snap) in snapshotMap) {
            if (snap.collisionShape !== main.collisionShape) {
                snap.collisionShape = main.collisionShape
            }
            val syncedOrigin = if (main.isStatic) null else syncPose(main, snap)
            queryBroadphase.add(snap, syncedOrigin)
        }
    }

    private val poseLocationScratch = Vec3d()
    private val poseRotationScratch = Quatd()
    private val poseScaleScratch = Vector3f()

    private fun syncPose(main: PhysicsRigidBody, snap: PhysicsRigidBody): Vec3d {
        main.getPhysicsLocationDp(poseLocationScratch)
        main.getPhysicsRotationDp(poseRotationScratch)
        main.getScale(poseScaleScratch)
        snap.setPhysicsLocationDp(poseLocationScratch)
        snap.setPhysicsRotationDp(poseRotationScratch)
        snap.setPhysicsScale(poseScaleScratch)
        return poseLocationScratch
    }

    private fun createSnapshotObject(main: PhysicsRigidBody): PhysicsRigidBody {
        val snap = PhysicsRigidBody(main.collisionShape)
        snap.isKinematic = true
        snap.userObject = main.userObject
        snap.collisionGroup = main.collisionGroup
        snap.collideWithGroups = main.collideWithGroups
        syncPose(main, snap)
        return snap
    }

    override fun needsCollision(pcoA: PhysicsCollisionObject?, pcoB: PhysicsCollisionObject?): Boolean = false
}
