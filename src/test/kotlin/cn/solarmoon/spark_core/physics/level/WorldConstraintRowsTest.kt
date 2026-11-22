package cn.solarmoon.spark_core.physics.level

import cn.solarmoon.spark_core.physics.NativePhysicsLoader
import cn.solarmoon.spark_core.physics.constraint.WorldConstraintRows
import com.jme3.bullet.PhysicsSoftSpace
import com.jme3.bullet.PhysicsSpace
import com.jme3.bullet.collision.shapes.BoxCollisionShape
import com.jme3.bullet.objects.PhysicsRigidBody
import com.jme3.math.Vector3f
import org.junit.jupiter.api.Assertions.*
import org.junit.jupiter.api.Test
import kotlin.math.abs

class WorldConstraintRowsTest {
    init { NativePhysicsLoader.load() }
    private fun body(space: PhysicsSoftSpace, x: Float, y: Float, contact: Boolean) =
        PhysicsRigidBody(BoxCollisionShape(.25f), 100f).also {
            it.setPhysicsLocation(Vector3f(x, y, 0f)); it.setEnableSleep(false)
            it.setCollideWithGroups(if (contact) 1 else 0); space.addCollisionObject(it)
        }
    private fun couple(block: WorldConstraintRows) {
        val coefficients = FloatArray(36)
        for (axis in 0..2) { coefficients[axis*12+axis] = 1f; coefficients[axis*12+6+axis] = -1f }
        block.update(coefficients, FloatArray(9) { when (it%3) { 1 -> -Float.MAX_VALUE; 2 -> Float.MAX_VALUE; else -> 0f } })
        block.setCompliance(FloatArray(3)); block.commit()
    }

    @Test fun doubleRowsRetainPrecisionAcrossMixedOwnersRollbackAndDetach() {
        val space=PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT)
        space.setGravity(Vector3f())
        try {
            val a=listOf(body(space,-2f,2f,false),body(space,-2f,3f,false))
            val b=listOf(body(space,2f,2f,false),body(space,2f,3f,false))
            WorldConstraintRows.attach(space,a).use { first ->
                val j=doubleArrayOf(0.0,1.00000003,0.0,0.0,0.0,0.0,0.0,-1.00000003,0.0,0.0,0.0,0.0)
                if(!com.jme3.bullet.util.NativeLibrary.isDoublePrecision()) {
                    assertThrows(IllegalArgumentException::class.java) {first.updateDouble(j,doubleArrayOf(.200000005,-Double.MAX_VALUE,Double.MAX_VALUE))}
                    return
                }
                val target=.200000005;val softness=.00000001000000003
                first.updateDouble(j,doubleArrayOf(target,-Double.MAX_VALUE,Double.MAX_VALUE))
                first.setComplianceDouble(doubleArrayOf(softness));first.commit()
                j.fill(0.0) // caller arrays cannot mutate committed equations
                WorldConstraintRows.attach(space,b).use { second ->
                    couple(second)
                    repeat(2) {
                        space.update(1f/60,0)
                        val velocity=a[0].getLinearVelocityDp(null).y-a[1].getLinearVelocityDp(null).y
                        val impulse=first.impulsesDouble().last()
                        assertEquals(target,1.00000003*velocity+softness*impulse,1e-12)
                        assertEquals(0L,first.blockStats()[1])
                    }
                    first.setStationNormals(floatArrayOf(0f,0f,0f,0f,0f,1f))
                    assertThrows(IllegalArgumentException::class.java) {first.commit()}
                    second.close()
                    space.update(1f/60,0)
                    val velocity=a[0].getLinearVelocityDp(null).y-a[1].getLinearVelocityDp(null).y
                    assertEquals(target,1.00000003*velocity+softness*first.impulsesDouble().last(),1e-12)
                    assertTrue(abs(first.preciseWork()[4])<.001)
                }
            }
            assertTrue(space.jointList.isEmpty())
            space.update(1f/60,0)
        } finally {space.destroy()}
    }

    @Test fun surfaceQueriesUseCommittedOwnerLocalSourcesAfterAnotherOwnerDetaches() {
        val space = PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT)
        try {
            val owners = listOf(-2f, 2f).map { x -> listOf(body(space, x, 2f, false), body(space, x, 2f, false)) }
            owners.forEachIndexed { index, bodies ->
                bodies[1].setPhysicsLocation(Vector3f(bodies[1].getPhysicsLocation(null).x, 2f, 1f))
                bodies[0].setLinearVelocity(Vector3f(0f, 0f, .4f + index))
                bodies[1].setLinearVelocity(Vector3f(0f, 0f, .8f + index))
            }
            val first = WorldConstraintRows.attach(space, owners[0])
            val second = WorldConstraintRows.attach(space, owners[1])
            try {
                val geometry = floatArrayOf(0f,0f,0f, 0f,0f,1f, 0f,1f,0f, 1f,1f,
                    0f,0f,0f, 0f,0f,1f, 0f,1f,0f, 0f,0f)
                for (block in listOf(first, second)) {
                    block.update(floatArrayOf(), floatArrayOf())
                    block.setExtensibleContacts(geometry)
                    block.setMovingStations(intArrayOf(1,-1), FloatArray(6))
                    block.commit()
                }
                val point = Vector3f(2f, 2f, 1f)
                assertEquals(1.8f, second.surfaceVelocity(0, point).z, 1e-6f)
                second.setExtensibleContacts(FloatArray(22))
                assertEquals(1.8f, second.surfaceVelocity(0, point).z, 1e-6f, "pending geometry cannot change a query")
                first.close()
                assertEquals(1.8f, second.surfaceVelocity(0, point).z, 1e-6f, "source indices must rebase with surviving owner")
                assertThrows(IllegalStateException::class.java) { first.surfaceVelocity(0, point) }
                assertThrows(IllegalArgumentException::class.java) { second.surfaceVelocity(2, point) }
                second.commit()
                assertEquals(1.4f, second.surfaceVelocity(0, point).z, 1e-6f, "zero extension has only material rigid-point motion")
            } finally { first.close(); second.close() }
        } finally { space.destroy() }
    }

    @Test fun disjointOwnersKeepTheirRowsAndSurviveEitherDetachOrderAndRejectedCandidate() {
        for (reverse in listOf(false, true)) {
            val space = PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT)
            space.setGravity(Vector3f())
            try {
                val a = listOf(body(space, -2f, 2f, false), body(space, -2f, 3f, false))
                val b = listOf(body(space, 2f, 2f, false), body(space, 2f, 3f, false))
                val first = WorldConstraintRows.attach(space, a); couple(first)
                val second = WorldConstraintRows.attach(space, b); couple(second)
                try {
                    assertThrows(IllegalArgumentException::class.java) { WorldConstraintRows.attach(space, a) }
                    a[0].applyCentralImpulse(Vector3f(1f, 2f, 3f)); b[0].applyCentralImpulse(Vector3f(-2f, 1f, 4f))
                    space.update(1f/240, 0)
                    assertTrue(a[0].getLinearVelocity(null).distance(a[1].getLinearVelocity(null)) < 1e-5f)
                    assertTrue(b[0].getLinearVelocity(null).distance(b[1].getLinearVelocity(null)) < 1e-5f)
                    assertEquals(15, first.impulses().size); assertEquals(15, second.impulses().size)
                    assertTrue(abs(first.preciseWork()[4]) < .001)
                    first.setStationNormals(floatArrayOf(0f, 0f, 0f, 0f, 0f, 1f))
                    assertThrows(IllegalArgumentException::class.java) { first.commit() }
                    space.update(1f/240, 0)
                    assertTrue(a[0].getLinearVelocity(null).distance(a[1].getLinearVelocity(null)) < 1e-5f)
                    val survivor = if (reverse) first else second
                    val survivorBodies = if (reverse) a else b
                    (if (reverse) second else first).close()
                    survivorBodies[0].applyCentralImpulse(Vector3f(0f, 20f, 0f))
                    space.update(1f/240, 0)
                    assertTrue(survivorBodies[0].getLinearVelocity(null).distance(survivorBodies[1].getLinearVelocity(null)) < 1e-5f)
                    assertEquals(1, space.jointList.size)
                    survivor.close(); assertTrue(space.jointList.isEmpty())
                } finally { first.close(); second.close() }
            } finally { space.destroy() }
        }
    }

    @Test fun contactBetweenTwoOwnersReturnsBothMechanismReactionsInTheSameSolve() {
        val space = PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT)
        space.setGravity(Vector3f()); space.solverInfo.setNumIterations(20)
        try {
            val a = listOf(body(space, -.25f, 0f, true), body(space, -1f, 0f, false))
            val b = listOf(body(space, .25f, 0f, true), body(space, 1f, 0f, false))
            a.forEach { it.setLinearVelocity(Vector3f(1f, 0f, 0f)) }
            b.forEach { it.setLinearVelocity(Vector3f(-1f, 0f, 0f)) }
            WorldConstraintRows.attach(space, a).use { first ->
                couple(first)
                WorldConstraintRows.attach(space, b).use { second ->
                    couple(second)
                    val before = (a+b).sumOf { it.kineticEnergy() }
                    repeat(4) { space.update(1f/240, 0) }
                    for (pair in listOf(a, b)) assertTrue(pair[0].getLinearVelocity(null).distance(pair[1].getLinearVelocity(null)) < 1e-5f)
                    assertTrue(a[0].getLinearVelocity(null).x < .1f && b[0].getLinearVelocity(null).x > -.1f)
                    val momentum = (a+b).fold(Vector3f()) { sum, body -> sum.addLocal(body.getLinearVelocity(null).mult(body.mass)) }
                    assertTrue(momentum.length() < .001f)
                    assertTrue((a+b).sumOf { it.kineticEnergy() } <= before + .001)
                    assertTrue(first.momentumAudit().take(3).all { it < .001 })
                    assertTrue(abs(first.preciseWork()[4]) < .001)
                    assertEquals(0L, first.blockStats()[1])
                }
            }
        } finally { space.destroy() }
    }
}
