package cn.solarmoon.spark_core.physics.body

import cn.solarmoon.spark_core.physics.level.SubstepStamp
import com.jme3.bullet.MultiBodySpace
import com.jme3.bullet.PhysicsSpace
import com.jme3.bullet.collision.ManifoldPoints
import com.jme3.bullet.collision.PhysicsCollisionObject
import com.jme3.bullet.objects.MultiBodyCollider
import com.jme3.bullet.objects.PhysicsRigidBody
import com.jme3.math.Vector3f
import com.simsilica.mathd.Vec3d
import net.minecraft.world.phys.Vec3

/**
 * Detached values only: a native manifold point is valid only inside its
 * callback.
 *
 * [selfId] and [otherId] are stable Spark body ids, so a consumer can associate
 * the sample after leaving the physics thread without retaining a native
 * pointer. [physicsFrame] is the 60 Hz base-step counter for compatibility;
 * [substepStamp] uniquely identifies the native solve within that base step.
 * [impulse] is the total applied impulse (normal plus both friction
 * directions), in N*s, expressed as the reaction on [selfId].
 * [normalImpulse] retains its legacy Float representation.
 */
data class ContactSnapshot(
    val point: Vec3,
    val normal: Vec3,
    val impulse: Vec3,
    val closingSpeed: Double,
    val normalImpulse: Float,
    val selfId: Long = 0L,
    val otherId: Long = 0L,
    val physicsFrame: Long = 0L,
    val substepStamp: SubstepStamp? = null,
)

/**
 * 物理线程私有的求解前刚体/多体运动学缓存条目（零堆分配复用）。
 * 用于在 Bullet 求解把法向撞击速度清零之前，保留真实的碰撞瞬间速度以计算 `closingSpeed`。
 */
internal class PreStepBodyMotion {
    var ox = 0.0
    var oy = 0.0
    var oz = 0.0
    var vx = 0.0
    var vy = 0.0
    var vz = 0.0
    var wx = 0.0
    var wy = 0.0
    var wz = 0.0

    fun set(ox: Double, oy: Double, oz: Double, vx: Double, vy: Double, vz: Double, wx: Double, wy: Double, wz: Double) {
        this.ox = ox
        this.oy = oy
        this.oz = oz
        this.vx = vx
        this.vy = vy
        this.vz = vz
        this.wx = wx
        this.wy = wy
        this.wz = wz
    }

    fun pointVelocity(point: Vec3): Vec3 {
        val rx = point.x - ox
        val ry = point.y - oy
        val rz = point.z - oz
        return Vec3(
            vx + (wy * rz - wz * ry),
            vy + (wz * rx - wx * rz),
            vz + (wx * ry - wy * rx),
        )
    }
}

/**
 * Loads and initializes this file's class (the contact snapshot functions) when a world is created, so the first
 * contact of a physics step does not load it (SBW 99A: 96.2 ms inside the first loaded 60 Hz step, physics thread
 * sleeping while the class loaded; Cage exchange 0460).
 */
internal fun preloadContactSnapshots() = Unit

/**
 * 在 Bullet 求解前采集活跃动态体（含 [PhysicsRigidBody] 与 [MultiBodyCollider]）的世界质心与线/角速度。
 */
internal fun capturePreStepBodyMotion(
    body: PhysicsCollisionObject,
    doublePrecision: Boolean,
    target: PreStepBodyMotion,
    scratch9: DoubleArray,
    vec3dOrigin: Vec3d,
    vec3dLinear: Vec3d,
    vec3dAngular: Vec3d,
    vec3fOrigin: Vector3f,
    vec3fLinear: Vector3f,
    vec3fAngular: Vector3f,
): Boolean {
    if (body.isStatic || !body.isActive) return false
    if (body is PhysicsRigidBody) {
        if (!body.isDynamic) return false
        if (doublePrecision) {
            body.getPhysicsLocationDp(vec3dOrigin)
            body.getLinearVelocityDp(vec3dLinear)
            body.getAngularVelocityDp(vec3dAngular)
            target.set(
                vec3dOrigin.x, vec3dOrigin.y, vec3dOrigin.z,
                vec3dLinear.x, vec3dLinear.y, vec3dLinear.z,
                vec3dAngular.x, vec3dAngular.y, vec3dAngular.z,
            )
        } else {
            body.getPhysicsLocation(vec3fOrigin)
            body.getLinearVelocity(vec3fLinear)
            body.getAngularVelocity(vec3fAngular)
            target.set(
                vec3fOrigin.x.toDouble(), vec3fOrigin.y.toDouble(), vec3fOrigin.z.toDouble(),
                vec3fLinear.x.toDouble(), vec3fLinear.y.toDouble(), vec3fLinear.z.toDouble(),
                vec3fAngular.x.toDouble(), vec3fAngular.y.toDouble(), vec3fAngular.z.toDouble(),
            )
        }
        return true
    }
    if (doublePrecision && body is MultiBodyCollider) {
        val id = body.nativeId()
        if (id != 0L && readMultiBodyColliderMotion(id, scratch9)) {
            target.set(
                scratch9[0], scratch9[1], scratch9[2],
                scratch9[3], scratch9[4], scratch9[5],
                scratch9[6], scratch9[7], scratch9[8],
            )
            return true
        }
    }
    return false
}

internal fun snapshotContact(
    space: PhysicsSpace,
    id: Long,
    index: Int,
    self: PhysicsCollisionObject,
    other: PhysicsCollisionObject,
    physicsFrame: Long = 0L,
    substepStamp: SubstepStamp? = null,
    preStepMotions: Map<Long, PreStepBodyMotion>? = null,
): ContactSnapshot {
    if (space is MultiBodySpace) {
        val values = readDoubleManifoldPoint(id, index == 0)
        val point = Vec3(values[0], values[1], values[2])
        val normal = Vec3(values[3], values[4], values[5])
        val impulse = Vec3(values[6], values[7], values[8])
        val scratch = DoubleArray(9)
        val closing = computeClosingSpeedDp(self, other, point, normal, preStepMotions, scratch)
        return ContactSnapshot(
            point, normal, impulse, closing, values[9].toFloat(),
            self.bodyId, other.bodyId, physicsFrame, substepStamp,
        )
    }
    val p = Vector3f()
    if (index == 0) ManifoldPoints.getPositionWorldOnA(id, p) else ManifoldPoints.getPositionWorldOnB(id, p)
    // Bullet's normal points from B to A; this is the reaction on self.
    val sign = if (index == 0) 1f else -1f
    val n = Vector3f().also { ManifoldPoints.getNormalWorldOnB(id, it) }.multLocal(sign)
    val j = ManifoldPoints.getAppliedImpulse(id)
    val impulse = n.mult(j)
    val lateral = Vector3f()
    ManifoldPoints.getLateralFrictionDir1(id, lateral)
    impulse.addLocal(lateral.mult(sign * ManifoldPoints.getAppliedImpulseLateral1(id)))
    ManifoldPoints.getLateralFrictionDir2(id, lateral)
    impulse.addLocal(lateral.mult(sign * ManifoldPoints.getAppliedImpulseLateral2(id)))
    fun Vector3f.vec() = Vec3(x.toDouble(), y.toDouble(), z.toDouble())
    val pointVec = p.vec()
    val normalVec = n.vec()
    fun postVelocity(body: PhysicsCollisionObject): Vec3 {
        if (body !is PhysicsRigidBody || !body.isDynamic) return Vec3.ZERO
        val v = body.getLinearVelocity(null).addLocal(body.getAngularVelocity(null).cross(p.subtract(body.getPhysicsLocation(null))))
        return v.vec()
    }
    fun preOrPostVelocity(body: PhysicsCollisionObject): Vec3 {
        val cached = preStepMotions?.get(body.nativeId())
        return cached?.pointVelocity(pointVec) ?: postVelocity(body)
    }
    // Closing speed is positive when the bodies approach along n:
    // n points from other to self, so (vOther - vSelf) . n > 0 means closing.
    val preClosing = preOrPostVelocity(other).subtract(preOrPostVelocity(self)).dot(normalVec).coerceAtLeast(0.0)
    val postClosing = postVelocity(other).subtract(postVelocity(self)).dot(normalVec).coerceAtLeast(0.0)
    return ContactSnapshot(
        point = pointVec,
        normal = normalVec,
        impulse = impulse.vec(),
        closingSpeed = maxOf(preClosing, postClosing),
        normalImpulse = j,
        selfId = self.bodyId,
        otherId = other.bodyId,
        physicsFrame = physicsFrame,
        substepStamp = substepStamp,
    )
}

/**
 * Publish resolved contact events to [bodyA] and/or [bodyB] with a single double-precision
 * JNI read on [MultiBodySpace] (instead of 2x readDoubleManifoldPoint + 2x getPositionWorldOn*Dp).
 */
internal fun dispatchResolvedContactPoint(
    space: PhysicsSpace,
    pointId: Long,
    bodyA: PhysicsCollisionObject,
    bodyB: PhysicsCollisionObject,
    wantsA: Boolean,
    wantsB: Boolean,
    physicsFrame: Long,
    substepStamp: SubstepStamp?,
    preStepMotions: Map<Long, PreStepBodyMotion>? = null,
    scratch9: DoubleArray = DoubleArray(9),
) {
    if (space is MultiBodySpace) {
        val values = readDoubleManifoldPointBoth(pointId)
        val posA = Vec3(values[0], values[1], values[2])
        val posB = Vec3(values[3], values[4], values[5])
        val normalOnA = Vec3(values[6], values[7], values[8])
        val impulseOnA = Vec3(values[9], values[10], values[11])
        val normalImpulse = values[12].toFloat()
        val idA = bodyA.bodyId
        val idB = bodyB.bodyId
        if (wantsA) {
            val closingA = computeClosingSpeedDp(bodyA, bodyB, posA, normalOnA, preStepMotions, scratch9)
            val snapA = ContactSnapshot(
                posA, normalOnA, impulseOnA, closingA, normalImpulse,
                idA, idB, physicsFrame, substepStamp,
            )
            bodyA.triggerBodyEvent(PhysicsBodyEvent.ResolvedContact(bodyA, bodyB, snapA, posB))
        }
        if (wantsB) {
            val normalOnB = normalOnA.scale(-1.0)
            val impulseOnB = impulseOnA.scale(-1.0)
            val closingB = computeClosingSpeedDp(bodyB, bodyA, posB, normalOnB, preStepMotions, scratch9)
            val snapB = ContactSnapshot(
                posB, normalOnB, impulseOnB, closingB, normalImpulse,
                idB, idA, physicsFrame, substepStamp,
            )
            bodyB.triggerBodyEvent(PhysicsBodyEvent.ResolvedContact(bodyB, bodyA, snapB, posA))
        }
        return
    }
    if (wantsA) {
        bodyA.triggerBodyEvent(snapshotResolvedContact(space, pointId, 0, bodyA, bodyB, physicsFrame, substepStamp, preStepMotions))
    }
    if (wantsB) {
        bodyB.triggerBodyEvent(snapshotResolvedContact(space, pointId, 1, bodyB, bodyA, physicsFrame, substepStamp, preStepMotions))
    }
}

/** Copy both witnesses while the solved manifold point is valid on the physics thread. */
internal fun snapshotResolvedContact(
    space: PhysicsSpace,
    id: Long,
    index: Int,
    self: PhysicsCollisionObject,
    other: PhysicsCollisionObject,
    physicsFrame: Long,
    substepStamp: SubstepStamp?,
    preStepMotions: Map<Long, PreStepBodyMotion>? = null,
): PhysicsBodyEvent.ResolvedContact {
    val snapshot = snapshotContact(space, id, index, self, other, physicsFrame, substepStamp, preStepMotions)
    val otherPoint = if (space is MultiBodySpace) {
        val point = Vec3d()
        if (index == 0) {
            ManifoldPoints.getPositionWorldOnBDp(id, point)
        } else {
            ManifoldPoints.getPositionWorldOnADp(id, point)
        }
        Vec3(point.x, point.y, point.z)
    } else {
        val point = ManifoldPoint(id, 1 - index).positionWorld()
        Vec3(point.x.toDouble(), point.y.toDouble(), point.z.toDouble())
    }
    return PhysicsBodyEvent.ResolvedContact(self, other, snapshot, otherPoint)
}

private fun computeClosingSpeedDp(
    self: PhysicsCollisionObject,
    other: PhysicsCollisionObject,
    point: Vec3,
    normalOnSelf: Vec3,
    preStepMotions: Map<Long, PreStepBodyMotion>?,
    scratch9: DoubleArray,
): Double {
    val preSelf = preStepMotions?.get(self.nativeId())
    val preOther = preStepMotions?.get(other.nativeId())
    if (preSelf != null || preOther != null) {
        val vSelfPre = preSelf?.pointVelocity(point) ?: livePointVelocityDp(self, point, scratch9)
        val vOtherPre = preOther?.pointVelocity(point) ?: livePointVelocityDp(other, point, scratch9)
        val preClosing = vOtherPre.subtract(vSelfPre).dot(normalOnSelf).coerceAtLeast(0.0)
        // 若 preStep 已采样到正闭合速度直接采用；否则再与当前速度取大值兜底（如 step 中间被外力加速或新生物体）。
        if (preClosing > 1.0e-6) return preClosing
    }
    val vSelf = livePointVelocityDp(self, point, scratch9)
    val vOther = livePointVelocityDp(other, point, scratch9)
    return vOther.subtract(vSelf).dot(normalOnSelf).coerceAtLeast(0.0)
}

private fun livePointVelocityDp(body: PhysicsCollisionObject, point: Vec3, scratch9: DoubleArray): Vec3 {
    if (body.isStatic) return Vec3.ZERO
    if (body is PhysicsRigidBody) {
        if (!body.isDynamic) return Vec3.ZERO
        val origin = body.getPhysicsLocationDp(null)
        val linear = body.getLinearVelocityDp(null)
        val angular = body.getAngularVelocityDp(null)
        val offset = point.subtract(origin.x, origin.y, origin.z)
        return Vec3(linear.x, linear.y, linear.z).add(Vec3(angular.x, angular.y, angular.z).cross(offset))
    }
    if (body is MultiBodyCollider) {
        val id = body.nativeId()
        if (id != 0L && readMultiBodyColliderMotion(id, scratch9)) {
            val rx = point.x - scratch9[0]
            val ry = point.y - scratch9[1]
            val rz = point.z - scratch9[2]
            val wx = scratch9[6]
            val wy = scratch9[7]
            val wz = scratch9[8]
            return Vec3(
                scratch9[3] + (wy * rz - wz * ry),
                scratch9[4] + (wz * rx - wx * rz),
                scratch9[5] + (wx * ry - wy * rx),
            )
        }
    }
    return Vec3.ZERO
}

/** Borrowed callback point. The opt-in Level has already loaded the double query library. */
private external fun readDoubleManifoldPoint(id: Long, first: Boolean): DoubleArray
private external fun readDoubleManifoldPointBoth(id: Long): DoubleArray
private external fun readMultiBodyColliderMotion(colliderId: Long, out9: DoubleArray): Boolean
