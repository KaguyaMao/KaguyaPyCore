package cn.solarmoon.spark_core.physics.level

import cn.solarmoon.spark_core.physics.NativePhysicsLoader
import cn.solarmoon.spark_core.physics.constraint.NativeConstraintRows
import com.jme3.bullet.PhysicsSoftSpace
import com.jme3.bullet.PhysicsSpace
import com.jme3.bullet.StepFlag
import com.jme3.bullet.collision.shapes.EmptyShape
import com.jme3.bullet.collision.shapes.HullCollisionShape
import com.jme3.bullet.objects.PhysicsRigidBody
import com.jme3.math.Vector3f
import org.junit.jupiter.api.Assertions.*
import org.junit.jupiter.api.Test

/** Exercises the shipped Java/JNI names and resource extraction, without the experiment loader. */
class NativeConstraintRowsTest {
    init { NativePhysicsLoader.load() }

    @Test fun duplicateSessionRollsBackItsLinksAndOriginalSolverReturnsAfterClose() {
        val space = PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT)
        try {
            val bodies = listOf(20f, 30f).map { mass ->
                PhysicsRigidBody(EmptyShape(false), mass).also {
                    it.setPhysicsLocation(Vector3f(0f, 10f, 0f))
                    it.setInverseInertiaLocal(Vector3f(1f, 1f, 1f))
                    it.setEnableSleep(false); space.addCollisionObject(it)
                }
            }
            NativeConstraintRows(space, bodies).use { rows ->
                rows.setEqualityBlock(true)
                val coefficients = FloatArray(12).also { it[1] = 1f; it[7] = -1f }
                rows.update(coefficients, floatArrayOf(0f, -Float.MAX_VALUE, Float.MAX_VALUE))
                assertEquals(1, space.jointList.size)
                val failure = assertThrows(IllegalArgumentException::class.java) { NativeConstraintRows(space, bodies) }
                assertTrue(failure.message!!.contains("already owns"))
                assertEquals(1, space.jointList.size, "failed admission removes only its private links")
                bodies[0].applyCentralImpulse(Vector3f(0f, 10f, 0f))
                space.update(1f / 240, 0, StepFlag.contactProcessed)
                assertEquals(bodies[0].getLinearVelocity(null).y, bodies[1].getLinearVelocity(null).y, 1e-5f)
                assertTrue(rows.blockStats()[0] > 0)
                assertTrue(rows.momentumAudit().all { it.isFinite() })
                val contacts = rows.contactImpulses()
                assertEquals(bodies.size * 6 + 4, contacts.size)
                assertTrue(contacts.all { it == 0f }, "empty bodies have no solved contact wrench")
                val work = rows.preciseWork()
                assertEquals(5, work.size)
                assertTrue(kotlin.math.abs(work[4]) < 1e-5)
            }
            assertTrue(space.jointList.isEmpty())
            val before = bodies[0].getLinearVelocity(null).y
            space.update(1f / 240, 0, StepFlag.contactProcessed)
            assertEquals(before - 9.81f / 240, bodies[0].getLinearVelocity(null).y, 1e-5f)
            NativeConstraintRows(space, bodies).close()
            assertTrue(space.jointList.isEmpty())
        } finally { space.destroy() }
    }

    @Test fun shippedHullBridgeRetainsTheActualShortCollisionBoundary() {
        val vertices = ArrayList<Vector3f>()
        for (x in listOf(-.32f, .32f)) for (y in listOf(-.025f, .025f)) for (z in listOf(-.0002f, .0002f)) {
            vertices += Vector3f(x, y, z)
        }
        val shape = HullCollisionShape(vertices)
        val exact = FloatArray(vertices.size * 3) { vertices[it / 3][it % 3] }
        NativeConstraintRows.preserveClippedHullVertices(shape, exact)
        val installed = shape.copyHullVertices()
        assertEquals(exact.size, installed.size)
        for (vertex in vertices) assertTrue(installed.toList().chunked(3).any {
            it[0] == vertex.x && it[1] == vertex.y && it[2] == vertex.z
        })
    }

    @Test fun actualStateAndImpulseReadsRetainTheLoadedScalarPrecision() {
        val space = PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT)
        try {
            space.setGravity(Vector3f())
            val bodies = listOf(55000f, 100f).map { mass ->
                PhysicsRigidBody(EmptyShape(false), mass).also {
                    it.setInverseInertiaLocal(Vector3f(1f,1f,1f)); it.setEnableSleep(false)
                    it.setCollideWithGroups(0); space.addCollisionObject(it)
                }
            }
            bodies[0].setLinearVelocity(Vector3f(0f,-1.3f,0f))
            NativeConstraintRows(space,bodies).use { rows ->
                rows.setEqualityBlock(true); rows.setProjectedBounds(true)
                val j=FloatArray(12).also { it[1]=1f; it[7]=-1f }
                rows.update(j,floatArrayOf(0f,-Float.MAX_VALUE,Float.MAX_VALUE))
                if (!com.jme3.bullet.util.NativeLibrary.isDoublePrecision())
                    assertThrows(IllegalArgumentException::class.java) {
                        rows.updateDouble(j.map { it.toDouble() }.toDoubleArray(),doubleArrayOf(0.0,-1e12,1e12))
                    }
                val before=bodies.map { NativeConstraintRows.bodyState(it) }
                space.update(1f/60,0)
                val actual=bodies.map { NativeConstraintRows.bodyState(it) }
                val impulses=rows.impulsesDouble(); val contacts=rows.contactImpulsesDouble()
                assertEquals(0,rows.contactSolveState().size,"empty colliders have no contact equations")
                assertEquals(20,actual[0].size)
                assertEquals(16,contacts.size)
                assertTrue(contacts.all { it==0.0 })
                for (i in bodies.indices) {
                    assertEquals(bodies[i].getLinearVelocityDp(null).y,actual[i][8],0.0)
                    val expectedInverse = if (com.jme3.bullet.util.NativeLibrary.isDoublePrecision())
                        1.0/bodies[i].mass else (1f/bodies[i].mass).toDouble()
                    assertEquals(expectedInverse,actual[i][13],0.0)
                    if (com.jme3.bullet.util.NativeLibrary.isDoublePrecision())
                        assertEquals(impulses[i*6+1],(actual[i][8]-before[i][8])/actual[i][13],1e-8)
                    else {
                        // Verify the actual scalar writeback operation. Dividing
                        // rounded velocity by inverse mass amplifies one float
                        // ULP to millinewton-seconds for a 55-tonne body.
                        val delta=(impulses[i*6+1]*before[i][13]).toFloat()
                        assertEquals((before[i][8].toFloat()+delta).toDouble(),actual[i][8],0.0)
                    }
                }
                assertEquals(actual[0][8],actual[1][8],1e-6)
                assertEquals(0L,rows.blockStats()[1])
            }
        } finally { space.destroy() }
    }

    @Test fun aLargeCoupledBlockRetainsItsEquationsAcrossReorderingAndDependentFallback() {
        val space = PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT)
        try {
            space.setGravity(Vector3f())
            val bodies = List(24) { index ->
                PhysicsRigidBody(EmptyShape(false), 2f).also {
                    it.setInverseInertiaLocal(Vector3f(1f, 1f, 1f))
                    it.setLinearVelocity(Vector3f(index * .01f, (index % 5) * .02f, -.03f * index))
                    it.setEnableSleep(false); space.addCollisionObject(it)
                }
            }
            val momentum = bodies.fold(Vector3f()) { sum, body -> sum.addLocal(body.getLinearVelocity(null).mult(body.mass)) }
            NativeConstraintRows(space, bodies).use { rows ->
                rows.setEqualityBlock(true)
                val rowCount = bodies.size * 3
                val bounds = FloatArray(rowCount * 3) { when (it % 3) { 1 -> -Float.MAX_VALUE; 2 -> Float.MAX_VALUE; else -> 0f } }
                for (phase in 0..2) {
                    val coefficients = FloatArray(rowCount * bodies.size * 6)
                    for (r in 0 until rowCount) {
                        val edge = if (phase == 0) r / 3 else bodies.lastIndex - r / 3
                        val axis = r % 3
                        coefficients[(r * bodies.size + edge) * 6 + axis] = 1f
                        coefficients[(r * bodies.size + (edge + 1) % bodies.size) * 6 + axis] = -1f
                    }
                    val compliance = if (phase < 2) .1f else 0f
                    rows.update(coefficients, bounds)
                    rows.setCompliance(FloatArray(rowCount) { compliance })
                    val before = bodies.sumOf { it.getLinearVelocity(null).lengthSquared().toDouble() }
                    space.update(1f / 240, 0, StepFlag.contactProcessed)
                    val impulse = rows.impulses()
                    for (r in 0 until rowCount) {
                        val speed = bodies.indices.sumOf { i -> (0..2).sumOf { axis ->
                            coefficients[(r * bodies.size + i) * 6 + axis].toDouble() * bodies[i].getLinearVelocity(null)[axis]
                        } }
                        assertEquals(0.0, speed + compliance * impulse[bodies.size * 6 + r], 1e-5,
                            "phase $phase row $r retains the coupled equation")
                    }
                    val afterMomentum = bodies.fold(Vector3f()) { sum, body -> sum.addLocal(body.getLinearVelocity(null).mult(body.mass)) }
                    assertTrue(momentum.distance(afterMomentum) < 1e-5f)
                    assertTrue(bodies.sumOf { it.getLinearVelocity(null).lengthSquared().toDouble() } <= before + 1e-5)
                    assertTrue(kotlin.math.abs(rows.preciseWork()[4]) < 1e-5)
                }
                assertEquals(0L, rows.blockStats()[1], "compatible dependent rows must retain block solving")
            }
        } finally { space.destroy() }
    }
}
