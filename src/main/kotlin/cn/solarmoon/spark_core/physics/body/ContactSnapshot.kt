package cn.solarmoon.spark_core.physics.body

import cn.solarmoon.spark_core.physics.level.SubstepStamp
import com.jme3.bullet.MultiBodySpace
import com.jme3.bullet.PhysicsSpace
import com.jme3.bullet.collision.ManifoldPoints
import com.jme3.bullet.collision.PhysicsCollisionObject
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
 * Loads and initializes this file's class (the contact snapshot functions) when a world is created, so the first
 * contact of a physics step does not load it (SBW 99A: 96.2 ms inside the first loaded 60 Hz step, physics thread
 * sleeping while the class loaded; Cage exchange 0460).
 */
internal fun preloadContactSnapshots() = Unit

internal fun snapshotContact(
    space: PhysicsSpace,
    id: Long,
    index: Int,
    self: PhysicsCollisionObject,
    other: PhysicsCollisionObject,
    physicsFrame: Long = 0L,
    substepStamp: SubstepStamp? = null,
): ContactSnapshot {
    if (space is MultiBodySpace) {
        val values = readDoubleManifoldPoint(id, index == 0)
        val point = Vec3(values[0], values[1], values[2])
        val normal = Vec3(values[3], values[4], values[5])
        val impulse = Vec3(values[6], values[7], values[8])
        val relative = rigidPointVelocityDp(other, point).subtract(rigidPointVelocityDp(self, point))
        return ContactSnapshot(
            point, normal, impulse, relative.dot(normal).coerceAtLeast(0.0), values[9].toFloat(),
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
    fun velocity(body: PhysicsCollisionObject): Vector3f {
        if (body !is PhysicsRigidBody) return Vector3f()
        // Static bodies (terrain) have no velocity, and Libbulletjme asserts if
        // the getter is called on them.
        if (!body.isDynamic) return Vector3f()
        return body.getLinearVelocity(null).addLocal(body.getAngularVelocity(null).cross(p.subtract(body.getPhysicsLocation(null))))
    }
    fun Vector3f.vec() = Vec3(x.toDouble(), y.toDouble(), z.toDouble())
    // Closing speed is positive when the bodies approach along n:
    // n points from other to self, so (vOther - vSelf) . n > 0 means closing.
    val relative = velocity(other).subtractLocal(velocity(self))
    return ContactSnapshot(
        point = p.vec(),
        normal = n.vec(),
        impulse = impulse.vec(),
        closingSpeed = relative.dot(n).toDouble().coerceAtLeast(0.0),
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
            val relativeA = rigidPointVelocityDp(bodyB, posA).subtract(rigidPointVelocityDp(bodyA, posA))
            val snapA = ContactSnapshot(
                posA, normalOnA, impulseOnA, relativeA.dot(normalOnA).coerceAtLeast(0.0), normalImpulse,
                idA, idB, physicsFrame, substepStamp,
            )
            bodyA.triggerBodyEvent(PhysicsBodyEvent.ResolvedContact(bodyA, bodyB, snapA, posB))
        }
        if (wantsB) {
            val normalOnB = normalOnA.scale(-1.0)
            val impulseOnB = impulseOnA.scale(-1.0)
            val relativeB = rigidPointVelocityDp(bodyA, posB).subtract(rigidPointVelocityDp(bodyB, posB))
            val snapB = ContactSnapshot(
                posB, normalOnB, impulseOnB, relativeB.dot(normalOnB).coerceAtLeast(0.0), normalImpulse,
                idB, idA, physicsFrame, substepStamp,
            )
            bodyB.triggerBodyEvent(PhysicsBodyEvent.ResolvedContact(bodyB, bodyA, snapB, posA))
        }
        return
    }
    if (wantsA) {
        bodyA.triggerBodyEvent(snapshotResolvedContact(space, pointId, 0, bodyA, bodyB, physicsFrame, substepStamp))
    }
    if (wantsB) {
        bodyB.triggerBodyEvent(snapshotResolvedContact(space, pointId, 1, bodyB, bodyA, physicsFrame, substepStamp))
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
): PhysicsBodyEvent.ResolvedContact {
    val snapshot = snapshotContact(space, id, index, self, other, physicsFrame, substepStamp)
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

private fun rigidPointVelocityDp(body: PhysicsCollisionObject, point: Vec3): Vec3 {
    if (body !is PhysicsRigidBody || !body.isDynamic) return Vec3.ZERO
    val origin = body.getPhysicsLocationDp(null)
    val linear = body.getLinearVelocityDp(null)
    val angular = body.getAngularVelocityDp(null)
    val offset = point.subtract(origin.x, origin.y, origin.z)
    return Vec3(linear.x, linear.y, linear.z).add(Vec3(angular.x, angular.y, angular.z).cross(offset))
}

/** Borrowed callback point. The opt-in Level has already loaded the double query library. */
private external fun readDoubleManifoldPoint(id: Long, first: Boolean): DoubleArray
private external fun readDoubleManifoldPointBoth(id: Long): DoubleArray
