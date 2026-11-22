package cn.solarmoon.spark_core.physics.level

import cn.solarmoon.spark_core.physics.NativePhysicsLoader
import cn.solarmoon.spark_core.physics.constraint.NativeConstraintRows
import cn.solarmoon.spark_core.physics.constraint.WorldConstraintRows
import com.jme3.bullet.PhysicsSoftSpace
import com.jme3.bullet.PhysicsSpace
import com.jme3.bullet.collision.shapes.BoxCollisionShape
import com.jme3.bullet.collision.shapes.CompoundCollisionShape
import com.jme3.bullet.collision.shapes.EmptyShape
import com.jme3.bullet.collision.shapes.HullCollisionShape
import com.jme3.bullet.objects.PhysicsRigidBody
import com.jme3.math.Quaternion
import com.jme3.math.Transform
import com.jme3.math.Vector3f
import org.junit.jupiter.api.Assertions.*
import org.junit.jupiter.api.Test

/** Independent analytic distances to actual installed surfaces, with no solve,
 * collision-probe body, row/chart update or rigid-body state correction. */
class InstalledPointSeparationTest {
    init { NativePhysicsLoader.load() }
    private fun body(space: PhysicsSoftSpace) = PhysicsRigidBody(EmptyShape(false), 10f).also {
        it.setInverseInertiaLocal(Vector3f(1f, 1f, 1f)); it.setEnableSleep(false)
        space.addCollisionObject(it)
    }

    @Test fun rotatedCompoundClippedThinAndEmptyShapesUseTheirActualInstalledBoundaries() {
        val space = PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT)
        try {
            val a = body(space); val b = body(space)
            val position = Vector3f(.2f, .7f, -.3f)
            val rotation = Quaternion().fromAngles(.2f, -.3f, .4f)
            a.setPhysicsLocation(position); a.setPhysicsRotation(rotation)
            a.setLinearVelocity(Vector3f(.1f, .2f, -.3f)); a.setAngularVelocity(Vector3f(.2f, -.4f, .1f))
            val childPosition = Vector3f(.13f, -.17f, .21f)
            val childRotation = Quaternion().fromAngles(-.1f, .2f, .3f)
            fun world(point: Vector3f): Vector3f = position.add(rotation.toRotationMatrix().mult(
                childPosition.add(childRotation.toRotationMatrix().mult(point, Vector3f())), Vector3f()))
            NativeConstraintRows(space, listOf(a, b)).use { rows ->
                val beforeVelocity = a.getLinearVelocity(null); val beforeSpin = a.getAngularVelocity(null)
                val count = space.pcoList.size
                for (length in listOf(.8f, .0004f)) {
                    val vertices = arrayListOf<Vector3f>()
                    for (x in listOf(-.3f, .3f)) for (y in listOf(-.05f, .05f)) {
                        vertices += Vector3f(x, y, -length / 2 - .2f * y)
                        vertices += Vector3f(x, y, length / 2 + .3f * y)
                    }
                    // The very thin fixture uses parallel cuts so it remains a
                    // true volume at every transverse coordinate.
                    if (length < .001f) vertices.forEachIndexed { i, v -> v.z = if (i % 2 == 0) -length / 2 else length / 2 }
                    val hull = HullCollisionShape(vertices)
                    NativeConstraintRows.preserveClippedHullVertices(hull, FloatArray(vertices.size * 3) { vertices[it / 3][it % 3] })
                    hull.margin = .0001f
                    val compound = CompoundCollisionShape(2)
                    compound.addChildShape(EmptyShape(false))
                    compound.addChildShape(hull, Transform(childPosition, childRotation))
                    a.collisionShape = compound
                    for (gap in listOf(-.002f, 0f, .003f, .009f, .015f)) {
                        val point = world(Vector3f(.02f, -.05f - hull.margin - gap, 0f))
                        val expected = if (length < .001f && gap < 0f) maxOf(gap, -length / 2 - hull.margin) else gap
                        assertEquals(expected, rows.pointSeparation(0, point, 0f), 4e-5f,
                            "length=$length gap=$gap uses the rotated installed lower face")
                        assertEquals(expected - .02f, rows.pointSeparation(0, point, .02f), 4e-5f,
                            "point radius accounts for the other collision margin exactly once")
                    }
                    if (length > .001f) {
                        val endNormal = Vector3f(0f, -.3f, 1f).normalize()
                        for (gap in listOf(-.002f, .003f, .015f)) {
                            val p = Vector3f(.02f, 0f, length / 2).add(endNormal.mult(hull.margin + gap))
                            assertEquals(gap, rows.pointSeparation(0, world(p), 0f), 4e-5f,
                                "distance follows the real oblique end cut")
                        }
                        val corner = Vector3f(.3f, .05f, length / 2 + .3f * .05f)
                        val direction = Vector3f(1f, 1f, 1f).normalize()
                        assertEquals(.006f - hull.margin, rows.pointSeparation(0, world(corner.add(direction.mult(.006f))), 0f), 4e-5f,
                            "outside the face polygons use the actual rounded vertex, not the maximum plane distance")
                        hull.setScale(Vector3f(1.3f, .7f, 1.2f))
                        assertEquals(.009f, rows.pointSeparation(0, world(Vector3f(0f, -.035f - hull.margin - .009f, 0f)), 0f), 4e-5f,
                            "a scaled retained hull uses the installed face, without scaling its collision margin")
                        hull.setScale(Vector3f(1f, 1f, 1f))
                    }
                    assertEquals(position, a.getPhysicsLocation(null)); assertEquals(beforeVelocity, a.getLinearVelocity(null))
                    assertEquals(beforeSpin, a.getAngularVelocity(null)); assertEquals(count, space.pcoList.size)
                    assertEquals(1, space.jointList.size)
                    a.collisionShape = CompoundCollisionShape(1).apply { addChildShape(EmptyShape(false)) }
                    assertEquals(Float.POSITIVE_INFINITY, rows.pointSeparation(0, position, .02f))
                }
                a.collisionShape = BoxCollisionShape(Vector3f(.4f, .2f, .3f)).apply { margin = .01f }
                val point = position.add(rotation.toRotationMatrix().mult(Vector3f(0f, -.207f, 0f), Vector3f()))
                assertEquals(.007f, rows.pointSeparation(0, point, 0f), 4e-5f)
                assertThrows(IllegalArgumentException::class.java) { rows.pointSeparation(-1, position, 0f) }
                assertThrows(IllegalArgumentException::class.java) { rows.pointSeparation(2, position, 0f) }
                assertThrows(IllegalArgumentException::class.java) { rows.pointSeparation(0, Vector3f(Float.NaN, 0f, 0f), 0f) }
                assertThrows(IllegalArgumentException::class.java) { rows.pointSeparation(0, position, -.1f) }
            }
        } finally { space.destroy() }
    }

    @Test fun ownerLocalQueryTracksInstalledShapeReplacementAndSurvivesAnotherOwnersDetach() {
        val space = PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT)
        try {
            val bodies = List(4) { body(space) }
            bodies[2].collisionShape = BoxCollisionShape(.25f)
            WorldConstraintRows.attach(space, bodies.take(2)).use { first ->
                WorldConstraintRows.attach(space, bodies.drop(2)).use { second ->
                    val point = Vector3f(0f, -.26f, 0f)
                    assertEquals(.01f, second.pointSeparation(0, point, 0f), 4e-5f)
                    first.close()
                    assertEquals(.01f, second.pointSeparation(0, point, 0f), 4e-5f)
                    bodies[2].collisionShape = CompoundCollisionShape(1).apply { addChildShape(EmptyShape(false)) }
                    assertEquals(Float.POSITIVE_INFINITY, second.pointSeparation(0, point, 0f))
                    second.close()
                    assertThrows(IllegalStateException::class.java) { second.pointSeparation(0, point, 0f) }
                }
            }
        } finally { space.destroy() }
    }
}
