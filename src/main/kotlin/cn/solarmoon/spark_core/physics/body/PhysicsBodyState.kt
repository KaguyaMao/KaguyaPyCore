package cn.solarmoon.spark_core.physics.body

import cn.solarmoon.spark_core.physics.articulation.MultiBodyQueries
import cn.solarmoon.spark_core.physics.toMinecraft
import cn.solarmoon.spark_core.physics.toMinecraftAabb
import com.jme3.bounding.BoundingBox
import com.jme3.bullet.collision.PhysicsCollisionObject
import com.jme3.bullet.objects.PhysicsRigidBody
import com.jme3.math.Quaternion
import com.jme3.math.Vector3f
import com.simsilica.mathd.Vec3d
import net.minecraft.world.phys.AABB
import net.minecraft.world.phys.Vec3
import org.joml.Quaternionf

/**
 * Immutable state of one physics body after a step.
 *
 * Rotation is stored as four scalars rather than a shared JOML
 * [Quaternionf]: a published frame must not be mutable through a reference the
 * producer also holds. [rotation] returns a fresh copy on every read.
 *
 * [bodyId] is the stable identity of the body. Consumers that need to look a
 * body up across threads should use this value, not the native object.
 */
data class BodyFrame(
    val bodyId: Long,
    val position: Vec3,
    val rotationX: Float,
    val rotationY: Float,
    val rotationZ: Float,
    val rotationW: Float,
    val boundingBox: AABB,
    val active: Boolean,
    val colliding: Boolean,
    val contactResponse: Boolean,
    val activationState: Int,
    val linearVelocity: Vec3,
    val angularVelocity: Vec3
) {
    /** A defensive copy; mutating the result never changes this frame. */
    val rotation: Quaternionf
        get() = Quaternionf(rotationX, rotationY, rotationZ, rotationW)

    constructor(
        bodyId: Long,
        position: Vec3,
        rotation: Quaternionf,
        boundingBox: AABB,
        active: Boolean,
        colliding: Boolean,
        contactResponse: Boolean,
        activationState: Int,
        linearVelocity: Vec3,
        angularVelocity: Vec3,
    ) : this(
        bodyId,
        position,
        rotation.x,
        rotation.y,
        rotation.z,
        rotation.w,
        boundingBox,
        active,
        colliding,
        contactResponse,
        activationState,
        linearVelocity,
        angularVelocity,
    )
}

/** 物理线程复用的可写暂存缓冲，消除每物体每步 captureFrame 的临时 JME 包装对象分配。 */
internal class FrameCaptureScratch {
    val posDp = Vec3d()
    val posSp = Vector3f()
    val rot = Quaternion()
    val linDp = Vec3d()
    val angDp = Vec3d()
    val linSp = Vector3f()
    val angSp = Vector3f()
    val bbox = BoundingBox()
}

internal fun PhysicsCollisionObject.captureFrame(
    doublePrecision: Boolean,
    linkMotion: MultiBodyQueries.LinkMotion?,
    scratch: FrameCaptureScratch? = null,
): BodyFrame {
    val position = if (doublePrecision) {
        val p = getPhysicsLocationDp(scratch?.posDp)
        Vec3(p.x, p.y, p.z)
    } else {
        getPhysicsLocation(scratch?.posSp).toMinecraft()
    }
    val rotation = getPhysicsRotation(scratch?.rot)
    val rigid = this as? PhysicsRigidBody
    // Libbulletjme asserts when velocity is read from a static body; terrain and
    // pinned rigid bodies have no sampled motion.
    val linear: Vec3
    val angular: Vec3
    when {
        linkMotion != null -> {
            val lv = linkMotion.linear()
            val av = linkMotion.angular()
            linear = Vec3(lv.x(), lv.y(), lv.z())
            angular = Vec3(av.x(), av.y(), av.z())
        }
        rigid != null && rigid.isDynamic -> {
            if (doublePrecision) {
                val lv = rigid.getLinearVelocityDp(scratch?.linDp)
                val av = rigid.getAngularVelocityDp(scratch?.angDp)
                linear = Vec3(lv.x, lv.y, lv.z)
                angular = Vec3(av.x, av.y, av.z)
            } else {
                linear = rigid.getLinearVelocity(scratch?.linSp).toMinecraft()
                angular = rigid.getAngularVelocity(scratch?.angSp).toMinecraft()
            }
        }
        else -> {
            linear = Vec3.ZERO
            angular = Vec3.ZERO
        }
    }
    return BodyFrame(
        bodyId = bodyId,
        position = position,
        rotationX = rotation.x,
        rotationY = rotation.y,
        rotationZ = rotation.z,
        rotationW = rotation.w,
        boundingBox = boundingBox(scratch?.bbox).toMinecraftAabb(),
        active = isActive,
        colliding = isColliding,
        contactResponse = isContactResponse,
        activationState = activationState,
        linearVelocity = linear,
        angularVelocity = angular,
    )
}
