package cn.solarmoon.spark_core.physics.level

import cn.solarmoon.spark_core.physics.NativePhysicsLoader
import com.jme3.bullet.PhysicsSpace
import com.jme3.bullet.SolverMode
import com.jme3.bullet.StepFlag
import com.jme3.bullet.collision.ContactPointFlag
import com.jme3.bullet.collision.ManifoldPoints
import com.jme3.bullet.collision.PhysicsCollisionObject
import com.jme3.bullet.collision.shapes.BoxCollisionShape
import com.jme3.bullet.objects.PhysicsRigidBody
import com.jme3.math.Vector3f
import org.junit.jupiter.api.Assertions.*
import org.junit.jupiter.api.Test

/** Uses production solver defaults, with a single-bit negative control. */
class ContactSolverNativeTest {
    init { NativePhysicsLoader.load() }

    @Test
    fun bothTangentsRespondWithEitherSignAndObjectOrder() {
        for (axis in 1..2) for (target in listOf(-0.5f, 0.5f)) for (reverse in listOf(false, true)) {
            val result = run(axis, target, reverse)
            assertTrue(result.firstChanceWrites > 0, "fresh contacts must be configured")
            assertEquals(target, result.velocity, .02f, "axis=$axis target=$target reverse=$reverse")
            assertEquals(0f, result.clearedMotion, 0f, "clearing the target must reach the live point")
            assertEquals(0f, result.stoppedVelocity, .02f, "zero target must stop driving the plate")
        }
    }

    @Test
    fun disablingSecondFrictionRowIgnoresItsTarget() {
        val enabled = run(2, .5f, false)
        val disabled = run(2, .5f, false, twoDirections = false)
        assertTrue(enabled.velocity > .4f)
        assertEquals(0f, disabled.velocity, .01f)
    }

    private data class Result(val velocity: Float, val firstChanceWrites: Int, val clearedMotion: Float, val stoppedVelocity: Float)

    private fun run(axis: Int, target: Float, reverse: Boolean, twoDirections: Boolean = true): Result {
        val space = object : PhysicsSpace(BroadphaseType.DBVT) {
            var desired = target
            var firstChanceWrites = 0
            var lastMotion = Float.NaN

            fun configure(point: Long, a: PhysicsCollisionObject, b: PhysicsCollisionObject) {
                val plateA = (a as? PhysicsRigidBody)?.isDynamic == true
                if (!plateA && (b as? PhysicsRigidBody)?.isDynamic != true) return
                val motion = desired * if (plateA) 1f else -1f
                ManifoldPoints.setCombinedFriction(point, 1f)
                ManifoldPoints.setLateralFrictionDir1(point, Vector3f(0f, 0f, 1f))
                ManifoldPoints.setLateralFrictionDir2(point, Vector3f(1f, 0f, 0f))
                ManifoldPoints.setContactMotion1(point, if (axis == 1) motion else 0f)
                ManifoldPoints.setContactMotion2(point, if (axis == 2) motion else 0f)
                ManifoldPoints.setFlags(point, ManifoldPoints.getFlags(point) or ContactPointFlag.LATERAL_FRICTION)
                lastMotion = if (axis == 1) ManifoldPoints.getContactMotion1(point) else ManifoldPoints.getContactMotion2(point)
            }

            override fun onContactConceived(point: Long, manifold: Long, a: PhysicsCollisionObject, b: PhysicsCollisionObject): Boolean {
                configure(point, a, b)
                firstChanceWrites++
                return true
            }

            override fun onContactProcessed(a: PhysicsCollisionObject, b: PhysicsCollisionObject, point: Long) = configure(point, a, b)
        }
        try {
            PhysicsSolverDefaults.configure(space, SolverIterationRequests.DEFAULT)
            if (!twoDirections) space.solverInfo.setMode(PhysicsSolverDefaults.mode and SolverMode.Use2Directions.inv())
            space.setGravity(Vector3f(0f, -9.81f, 0f))
            val floor = PhysicsRigidBody(BoxCollisionShape(Vector3f(10f, .5f, 10f)), 0f)
            floor.setPhysicsLocation(Vector3f(0f, -.5f, 0f))
            floor.friction = 1f
            val plate = PhysicsRigidBody(BoxCollisionShape(Vector3f(.5f, .1f, .5f)), 20f)
            plate.setPhysicsLocation(Vector3f(0f, .1f, 0f))
            plate.setSleepingThresholds(0f, 0f)
            plate.friction = 1f
            if (reverse) { space.add(plate); space.add(floor) } else { space.add(floor); space.add(plate) }
            repeat(90) { space.update(1f / 60f, 0, StepFlag.contactConceived or StepFlag.contactProcessed) }
            val velocity = plate.getLinearVelocity(null).let { if (axis == 1) it.z else it.x }
            space.desired = 0f
            repeat(30) { space.update(1f / 60f, 0, StepFlag.contactConceived or StepFlag.contactProcessed) }
            val stopped = plate.getLinearVelocity(null).let { if (axis == 1) it.z else it.x }
            return Result(velocity, space.firstChanceWrites, space.lastMotion, stopped)
        } finally {
            space.destroy()
        }
    }
}
