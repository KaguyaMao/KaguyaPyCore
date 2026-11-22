package cn.solarmoon.spark_core.physics.terrain

import cn.solarmoon.spark_core.physics.articulation.ExactBoxShape
import cn.solarmoon.spark_core.physics.articulation.Vector3d
import com.jme3.bullet.collision.shapes.BoxCollisionShape
import com.jme3.bullet.objects.PhysicsRigidBody
import com.jme3.math.Vector3f
import com.simsilica.mathd.Vec3d

/** Exact, non-overlapping merged boxes, each dispatched as a convex object.
 * Bullet's compound child AABB culling deletes a resting box manifold on a
 * micrometre separation, before its contact-breaking threshold is reached.
 * With a heavily preloaded suspension that skips a whole solver step. Using
 * top-level boxes preserves native near-contact generation without extending
 * geometry, retaining old contacts ourselves, or adding artificial support.
 */
internal object TerrainBoxBodies {
    fun create(box: ExactTerrainBox, doublePrecision: Boolean): PhysicsRigidBody {
        if (doublePrecision) {
            val halfX = (box.maxX - box.minX) * .5
            val halfY = (box.maxY - box.minY) * .5
            val halfZ = (box.maxZ - box.minZ) * .5
            val shape = ExactBoxShape(Vector3d(halfX, halfY, halfZ))
            return PhysicsRigidBody(shape, 0f).apply {
                setPhysicsLocationDp(Vec3d(box.minX + halfX, box.minY + halfY, box.minZ + halfZ))
            }
        }

        // Subtract a nearby origin before converting the local bounds.
        val origin = Vector3f(((box.minX + box.maxX) * .5).toFloat(),
            ((box.minY + box.maxY) * .5).toFloat(), ((box.minZ + box.maxZ) * .5).toFloat())
        val local = box.translated(-origin.x.toDouble(), -origin.y.toDouble(), -origin.z.toDouble())
        return create(listOf(local.shapeBox()), origin).single()
    }

    fun create(boxes: List<TerrainShapePlan.ShapeBox>, origin: Vector3f): List<PhysicsRigidBody> =
        boxes.filter { it.halfX > 0f && it.halfY > 0f && it.halfZ > 0f }.map { box ->
            PhysicsRigidBody(BoxCollisionShape(Vector3f(box.halfX, box.halfY, box.halfZ)).apply {
                margin = PhysicsChunkManager.TERRAIN_BOX_MARGIN
            }, 0f).apply {
                setPhysicsLocation(origin.add(box.centerX, box.centerY, box.centerZ))
            }
        }
}
