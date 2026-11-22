package cn.solarmoon.spark_core.physics.terrain

import cn.solarmoon.spark_core.physics.NativePhysicsLoader
import com.jme3.bullet.PhysicsSpace
import com.jme3.bullet.RayTestFlag
import com.jme3.bullet.collision.PhysicsSweepTestResult
import com.jme3.bullet.collision.shapes.BoxCollisionShape
import com.jme3.bullet.collision.shapes.SphereCollisionShape
import com.jme3.bullet.objects.PhysicsRigidBody
import com.jme3.math.Quaternion
import com.jme3.math.Transform
import com.jme3.math.Vector3f
import net.minecraft.core.SectionPos
import net.minecraft.world.phys.AABB
import org.junit.jupiter.api.Assertions.*
import org.junit.jupiter.api.Test
import kotlin.random.Random

class TerrainBoxUnionTest {
    private fun assertExactUnion(source: List<ExactTerrainBox>, result: List<ExactTerrainBox>) {
        fun bounds(axis: Int) = (source + result).flatMap { b -> when (axis) {
            0 -> listOf(b.minX, b.maxX); 1 -> listOf(b.minY, b.maxY); else -> listOf(b.minZ, b.maxZ)
        } }.distinct().sorted()
        val xs = bounds(0); val ys = bounds(1); val zs = bounds(2)
        fun contains(b: ExactTerrainBox, x: Double, y: Double, z: Double) =
            x > b.minX && x < b.maxX && y > b.minY && y < b.maxY && z > b.minZ && z < b.maxZ
        for (xi in 0 until xs.lastIndex) for (yi in 0 until ys.lastIndex) for (zi in 0 until zs.lastIndex) {
            val x = (xs[xi] + xs[xi + 1]) * .5
            val y = (ys[yi] + ys[yi + 1]) * .5
            val z = (zs[zi] + zs[zi + 1]) * .5
            val expected = source.any { contains(it, x, y, z) }
            assertEquals(if (expected) 1 else 0, result.count { contains(it, x, y, z) }, "cell $x,$y,$z")
        }
    }

    @Test fun mergesPartialSlabsAndMismatchedFacePartitions() {
        val source = listOf(
            ExactTerrainBox(0.0, 0.0, 0.0, 1.0, .5, 1.0),
            ExactTerrainBox(1.0, 0.0, 0.0, 2.0, .5, .25),
            ExactTerrainBox(1.0, 0.0, .25, 2.0, .5, 1.0),
        )
        assertEquals(listOf(ExactTerrainBox(0.0, 0.0, 0.0, 2.0, .5, 1.0)), TerrainBoxUnion.merge(source))
        val blocks = (0..15).map { x -> SectionSnapshot.BlockShapeSnapshot(x, 0, 0,
            listOf(AABB(0.0, 0.0, 0.0, 1.0, .5, 1.0)), false) }
        assertEquals(1, TerrainShapePlan.build(SectionSnapshot(SectionPos.of(0, 0, 0), 1, blocks)).boxes.size)
    }

    @Test fun preservesStairsFencesWallsHolesOverhangsAndTinyGaps() {
        val cases = listOf(
            listOf(ExactTerrainBox(0.0, 0.0, 0.0, 2.0, .5, 1.0), ExactTerrainBox(0.0, .5, .5, 2.0, 1.0, 1.0)),
            listOf(ExactTerrainBox(.375, 0.0, .375, .625, 1.5, .625), ExactTerrainBox(0.0, .375, .4375, 1.0, 1.125, .5625)),
            listOf(ExactTerrainBox(.25, 0.0, .25, .75, 1.5, .75), ExactTerrainBox(0.0, 0.0, .3125, 1.0, 1.0, .6875)),
            listOf(ExactTerrainBox(0.0, 0.0, 0.0, 1.0, 1.0, 3.0), ExactTerrainBox(2.0, 0.0, 0.0, 3.0, 1.0, 3.0),
                ExactTerrainBox(1.0, 0.0, 0.0, 2.0, 1.0, 1.0), ExactTerrainBox(1.0, 0.0, 2.0, 2.0, 1.0, 3.0)),
            listOf(ExactTerrainBox(-.25, 0.0, 0.0, 1.25, 1.5, 1.0), ExactTerrainBox(1.25, .5, 0.0, 2.0, 1.5, 1.0)),
            listOf(ExactTerrainBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0), ExactTerrainBox(1.0 + 1e-10, 0.0, 0.0, 2.0, 1.0, 1.0)),
            listOf(ExactTerrainBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0), ExactTerrainBox(1.0, 1.0, 1.0, 2.0, 2.0, 2.0)),
        )
        cases.forEach { assertExactUnion(it, TerrainBoxUnion.merge(it)) }
        assertEquals(2, TerrainBoxUnion.merge(cases[5]).size, "tiny gap must not be rounded away")
    }

    @Test fun randomOverlappingPartialBoxesAreExactNonOverlappingAndDeterministic() {
        val random = Random(20261115)
        repeat(30) {
            val source = List(25) {
                val x = random.nextInt(-2, 8) * .25; val y = random.nextInt(0, 8) * .125; val z = random.nextInt(0, 8) * .25
                ExactTerrainBox(x, y, z, x + random.nextInt(1, 5) * .25, y + random.nextInt(1, 5) * .125, z + random.nextInt(1, 5) * .25)
            }
            val merged = TerrainBoxUnion.merge(source)
            assertExactUnion(source, merged)
            assertEquals(merged, TerrainBoxUnion.merge(source.shuffled(random)))
            assertEquals(merged, TerrainBoxUnion.merge(merged))
        }
    }

    private fun plan(x: Int, y: Int = 0, z: Int = 0, revision: Long = 1, hole: Boolean = false): TerrainShapePlan {
        val boxes = if (hole) listOf(ExactTerrainBox(-8.0, -8.0, -8.0, -1.0, -7.5, 8.0),
            ExactTerrainBox(0.0, -8.0, -8.0, 8.0, -7.5, 8.0))
        else listOf(ExactTerrainBox(-8.0, -8.0, -8.0, 8.0, -7.5, 8.0))
        return TerrainShapePlan(SectionPos.of(x, y, z), revision, boxes.map { it.shapeBox() }, boxes)
    }

    @Test fun crossSectionCacheReusesBodiesAndRemovesOnlyUnloadedGeometry() {
        NativePhysicsLoader.load()
        val cache = TerrainBoxCache()
        val space = PhysicsSpace(PhysicsSpace.BroadphaseType.DBVT)
        fun replace(plans: List<TerrainShapePlan>) = cache.replace(plans, {}, space::addCollisionObject, space::removeCollisionObject)
        try {
            val initial = listOf(plan(-1), plan(0), plan(1))
            replace(initial)
            assertEquals(1, cache.size)
            val body = cache.bodies.single()
            assertEquals(Vector3f(8f, .25f, 8f), body.getPhysicsLocation(null))
            assertEquals(Vector3f(24f, .25f, 8f), (body.collisionShape as BoxCollisionShape).getHalfExtents(null))
            replace(initial.map { it.copy(revision = 2) })
            assertSame(body, cache.bodies.single(), "unchanged geometry must keep native manifolds")
            assertEquals(setOf(2L), cache.sources.values.toSet())
            replace(listOf(plan(-1), plan(1)))
            assertEquals(2, cache.size)
            assertTrue(space.rayTest(Vector3f(8f, 2f, 8f), Vector3f(8f, -1f, 8f)).isEmpty(), "unloaded middle section remains collidable")
            assertTrue(space.rayTest(Vector3f(-8f, 2f, 8f), Vector3f(-8f, -1f, 8f)).isNotEmpty())
            replace(listOf(plan(-1), plan(0, revision = 3, hole = true), plan(1)))
            assertTrue(space.rayTest(Vector3f(7.5f, 2f, 8f), Vector3f(7.5f, -1f, 8f)).isEmpty(), "block removal filled its hole")
            replace(initial)
            assertEquals(1, cache.size)
            cache.clear(space::removeCollisionObject)
            assertEquals(0, space.pcoList.size)
        } finally { space.destroy() }
    }

    @Test fun cacheRollsBackFailedAdditionWithoutRemovingOldFloor() {
        NativePhysicsLoader.load()
        val cache = TerrainBoxCache()
        val space = PhysicsSpace(PhysicsSpace.BroadphaseType.DBVT)
        try {
            cache.replace(listOf(plan(0)), {}, space::addCollisionObject, space::removeCollisionObject)
            val old = cache.bodies.single()
            assertThrows(IllegalStateException::class.java) {
                cache.replace(listOf(plan(0), plan(1)), {}, { space.addCollisionObject(it); error("injected admission failure") },
                    { if (it.isInWorld) space.removeCollisionObject(it) })
            }
            assertSame(old, cache.bodies.single())
            assertEquals(setOf(old), space.pcoList.toSet())
        } finally { space.destroy() }
    }

    @Test fun mergedSectionSeamsKeepNativeSweepNormalsHeightAndStaticLoad() {
        NativePhysicsLoader.load()
        val cache = TerrainBoxCache()
        val space = PhysicsSpace(PhysicsSpace.BroadphaseType.DBVT)
        try {
            cache.replace(listOf(plan(0), plan(1)), {}, space::addCollisionObject, space::removeCollisionObject)
            val sphere = SphereCollisionShape(.25f)
            repeat(101) { sample ->
                val x = 15.5f + sample * .01f
                val hits = ArrayList<PhysicsSweepTestResult>()
                space.sweepTest(sphere, Transform(Vector3f(x, 1.5f, 8f), Quaternion()),
                    Transform(Vector3f(x, .6f, 8f), Quaternion()), hits, 0f)
                val hit = hits.minByOrNull { it.hitFraction }
                assertNotNull(hit)
                assertTrue(hit!!.getHitNormalLocal(null).y > .999f)
                assertEquals(.5f, 1.5f - .9f * hit.hitFraction - .25f, .001f)
            }
            val load = PhysicsRigidBody(BoxCollisionShape(Vector3f(.4f, .2f, .4f)), 1000f)
            load.setPhysicsLocation(Vector3f(16f, 1.5f, 8f))
            space.addCollisionObject(load)
            repeat(480) { space.update(1f / 240, 0) }
            assertEquals(.7f, load.getPhysicsLocation(null).y, .005f)
            assertTrue(kotlin.math.abs(load.getLinearVelocity(null).y) < .01f)
        } finally { space.destroy() }
    }

    @Test fun partialShapeNativeRaysAndSweepsMatchOriginalExterior() {
        NativePhysicsLoader.load()
        val source = listOf(
            // Two adjacent stairs plus a wall and fence whose boxes overlap.
            ExactTerrainBox(0.0, 0.0, 0.0, 1.0, .5, 1.0), ExactTerrainBox(0.0, .5, .5, 1.0, 1.0, 1.0),
            ExactTerrainBox(1.0, 0.0, 0.0, 2.0, .5, 1.0), ExactTerrainBox(1.0, .5, .5, 2.0, 1.0, 1.0),
            ExactTerrainBox(3.25, 0.0, .25, 3.75, 1.5, .75), ExactTerrainBox(3.0, 0.0, .3125, 4.0, 1.0, .6875),
            ExactTerrainBox(5.375, 0.0, .375, 5.625, 1.5, .625), ExactTerrainBox(5.0, .375, .4375, 6.0, 1.125, .5625),
        )
        val merged = TerrainBoxUnion.merge(source)
        val originalSpace = PhysicsSpace(PhysicsSpace.BroadphaseType.DBVT)
        val mergedSpace = PhysicsSpace(PhysicsSpace.BroadphaseType.DBVT)
        try {
            // The default SubSimplex ray cast stops at a squared-distance
            // epsilon (1e-4), giving size-dependent millimetre errors. Use the
            // native GJK ray path for a strict exterior comparison; production
            // query flags and all collision/solver settings remain unchanged.
            originalSpace.rayTestFlags = RayTestFlag.GjkRaytest
            mergedSpace.rayTestFlags = RayTestFlag.GjkRaytest
            TerrainBoxBodies.create(source.map { it.shapeBox() }, Vector3f()).forEach(originalSpace::addCollisionObject)
            TerrainBoxBodies.create(merged.map { it.shapeBox() }, Vector3f()).forEach(mergedSpace::addCollisionObject)
            val probe = SphereCollisionShape(.02f)
            for (xi in 0..95) for (zi in 0..11) {
                val x = -.1f + xi * .067f; val z = -.05f + zi * .103f
                val from = Vector3f(x, 2f, z); val to = Vector3f(x, -.25f, z)
                val before = originalSpace.rayTest(from, to).minByOrNull { it.hitFraction }
                val after = mergedSpace.rayTest(from, to).minByOrNull { it.hitFraction }
                assertEquals(before == null, after == null, "ray occupancy $x,$z")
                if (before != null) {
                    assertEquals(before.hitFraction, after!!.hitFraction, .0001f, "ray surface $x,$z")
                    assertEquals(before.getHitNormalLocal(null).y, after.getHitNormalLocal(null).y, .001f)
                }
                fun sweep(space: PhysicsSpace): PhysicsSweepTestResult? {
                    val hits = ArrayList<PhysicsSweepTestResult>()
                    space.sweepTest(probe, Transform(from, Quaternion()), Transform(to, Quaternion()), hits, 0f)
                    return hits.minByOrNull { it.hitFraction }
                }
                val oldSweep = sweep(originalSpace); val newSweep = sweep(mergedSpace)
                assertEquals(oldSweep == null, newSweep == null, "sweep occupancy $x,$z")
                if (oldSweep != null) assertEquals(oldSweep.hitFraction, newSweep!!.hitFraction, .001f, "sweep surface $x,$z")
            }
        } finally { originalSpace.destroy(); mergedSpace.destroy() }
    }
}
