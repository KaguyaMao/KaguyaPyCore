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

    @Test fun installedBoxQueryFollowsEditsAndUnloadsAndFreezesItsRevision() {
        // Plan K4 read-only query (exchanges 0230/0233): closed overlap so boxes touching the window are
        // returned, boxes copied out of the cache, and a revision token frozen at installation. Limit: the
        // physics-thread assertion of PhysicsChunkManager.installedBoxes needs a level and is not covered here.
        NativePhysicsLoader.load()
        val cache = TerrainBoxCache()
        val space = PhysicsSpace(PhysicsSpace.BroadphaseType.DBVT)
        fun replace(plans: List<TerrainShapePlan>) = cache.replace(plans, {}, space::addCollisionObject, space::removeCollisionObject)
        fun solidAt(boxes: List<ExactTerrainBox>, x: Double) = boxes.any { it.minX < x && x < it.maxX && it.minY < .25 && .25 < it.maxY }
        val everything = AABB(-100.0, -100.0, -100.0, 100.0, 100.0, 100.0)
        try {
            assertEquals(TerrainRevisionToken.of(emptyMap()), cache.revision)
            val initial = listOf(plan(-1), plan(0), plan(1))
            replace(initial)
            // Three 16 m sections of a 0.5 m floor merge into one box x in [-16, 32], y in [0, 0.5], z in [0, 16].
            val floor = ExactTerrainBox(-16.0, 0.0, 0.0, 32.0, .5, 16.0)
            val initialBody = cache.bodies.single()
            assertEquals(floor, cache.boxFor(initialBody))
            val held = cache.overlapping(AABB(0.0, .5, 0.0, 1.0, 1.0, 1.0))
            assertEquals(listOf(floor), held, "a window touching only the top face returns the box")
            assertTrue(cache.overlapping(AABB(0.0, .5 + Math.scalb(1.0, -20), 0.0, 1.0, 1.0, 1.0)).isEmpty())
            val first = cache.revision
            assertEquals(TerrainRevisionToken.of(initial.associate { it.sectionPos to it.revision }), first)

            replace(listOf(plan(-1), plan(0, revision = 3, hole = true), plan(1)))
            assertEquals(listOf(floor), held, "a returned list is detached from later installations")
            assertEquals(setOf(1L), first.sectionRevisions.values.toSet(), "a held token keeps the installation it named")
            assertNotEquals(first, cache.revision)
            assertEquals(3L, cache.revision.sectionRevisions[SectionPos.of(0, 0, 0)])
            val edited = cache.overlapping(everything)
            assertNull(cache.boxFor(initialBody), "the displaced collider no longer names an installed box")
            assertEquals(edited.toSet(), cache.bodies.map { cache.boxFor(it) }.toSet())
            assertFalse(solidAt(edited, 7.5), "the removed block's column is open")
            assertTrue(solidAt(edited, 6.5) && solidAt(edited, 8.5) && solidAt(edited, -8.0) && solidAt(edited, 24.0))

            replace(listOf(plan(-1), plan(1)))
            val unloaded = cache.overlapping(everything)
            assertFalse(solidAt(unloaded, 8.0), "the unloaded middle section is gone")
            assertTrue(solidAt(unloaded, -8.0) && solidAt(unloaded, 24.0))
            assertEquals(setOf(SectionPos.of(-1, 0, 0), SectionPos.of(1, 0, 0)), cache.revision.sectionRevisions.keys)

            val retiring = cache.bodies.toList()
            cache.clear(space::removeCollisionObject)
            assertEquals(TerrainRevisionToken.of(emptyMap()), cache.revision)
            assertTrue(cache.overlapping(everything).isEmpty())
            retiring.forEach { assertNull(cache.boxFor(it)) }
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
            assertEquals(cache.overlapping(AABB(0.0, 0.0, 0.0, 16.0, .5, 16.0)).single(), cache.boxFor(old))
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

    private fun worldBoxesOf(plans: Collection<TerrainShapePlan>): List<ExactTerrainBox> =
        plans.flatMap { plan ->
            val p = plan.sectionPos
            plan.exactBoxes.map { it.translated(p.minBlockX() + 8.0, p.minBlockY() + 8.0, p.minBlockZ() + 8.0) }
        }

    private fun makePlan(pos: SectionPos, revision: Long, localBoxes: List<ExactTerrainBox>): TerrainShapePlan =
        TerrainShapePlan(pos, revision, localBoxes.map { it.shapeBox() }, localBoxes)

    @Test fun incrementalCacheMatchesFullUnionAcrossAddRemoveSplitJoinVerticalAndShapeEdits() {
        NativePhysicsLoader.load()
        val cache = TerrainBoxCache()
        val space = PhysicsSpace(PhysicsSpace.BroadphaseType.DBVT)
        fun syncAndVerify(plans: List<TerrainShapePlan>, stage: String) {
            cache.replace(plans, {}, space::addCollisionObject, space::removeCollisionObject)
            val expected = TerrainBoxUnion.mergeSingleComponent(TerrainBoxUnion.coalesce(worldBoxesOf(plans)))
            val actual = cache.overlapping(AABB(-1e6, -1e6, -1e6, 1e6, 1e6, 1e6))
                .sortedWith(compareBy({ it.minY }, { it.minZ }, { it.minX }, { it.maxY }, { it.maxZ }, { it.maxX }))
            assertEquals(expected, actual, "增量合并与全量单分量合并在阶段 [$stage] 必须逐盒等价")
            assertEquals(actual.size, space.pcoList.size, "Bullet 刚体数量在阶段 [$stage] 必须精确匹配")
        }
        try {
            val fullFloor = listOf(ExactTerrainBox(-8.0, -8.0, -8.0, 8.0, -7.0, 8.0))
            val halfFloor = listOf(ExactTerrainBox(-8.0, -8.0, -8.0, 8.0, -7.5, 8.0))
            val bridge = listOf(ExactTerrainBox(-8.0, -8.0, -8.0, 8.0, -7.0, 8.0))
            val splitFloor = listOf(
                ExactTerrainBox(-8.0, -8.0, -8.0, -1.0, -7.0, 8.0),
                ExactTerrainBox(1.0, -8.0, -8.0, 8.0, -7.0, 8.0),
            )
            // 1. 初始两个分离岛 (x=-2 和 x=2) + 远处第三岛 (x=10)
            val sLeft = makePlan(SectionPos.of(-1, 0, 0), 1, fullFloor)
            val sRight = makePlan(SectionPos.of(1, 0, 0), 1, fullFloor)
            val sFar = makePlan(SectionPos.of(10, 0, 10), 1, fullFloor)
            syncAndVerify(listOf(sLeft, sRight, sFar), "initial-disjoint")
            val farBodyBefore = cache.bodies.first { cache.boxFor(it)!!.minX >= 150.0 }

            // 2. 两区域连接：加入中间区段 x=0 将左/右合并成一个 48m 长盒，远岛刚体必须纹丝不动被复用
            val sMid = makePlan(SectionPos.of(0, 0, 0), 1, bridge)
            syncAndVerify(listOf(sLeft, sMid, sRight, sFar), "join-two-regions")
            val farBodyAfterJoin = cache.bodies.first { cache.boxFor(it)!!.minX >= 150.0 }
            assertSame(farBodyBefore, farBodyAfterJoin, "未受影响远岛的原生刚体必须保持原实例复用")

            // 3. 垂直跨区段合并：在 (0, -1, 0) 顶部追加恰好紧贴 y=0 的厚板，向上与 (0, 0, 0) 连通
            val sBelow = makePlan(SectionPos.of(0, -1, 0), 1, listOf(ExactTerrainBox(-8.0, 7.0, -8.0, 8.0, 8.0, 8.0)))
            syncAndVerify(listOf(sLeft, sMid, sRight, sBelow, sFar), "vertical-cross-section-merge")

            // 4. 方块碰撞形状变化：将中间区段从整格降为半砖
            val sMidHalf = makePlan(SectionPos.of(0, 0, 0), 2, halfFloor)
            syncAndVerify(listOf(sLeft, sMidHalf, sRight, sBelow, sFar), "shape-change-full-to-slab")

            // 5. 区域分裂：中间区段挖槽分裂为两半
            val sMidSplit = makePlan(SectionPos.of(0, 0, 0), 3, splitFloor)
            syncAndVerify(listOf(sLeft, sMidSplit, sRight, sBelow, sFar), "split-region")

            // 6. 单块增加（突出台阶）与单块删除
            val sMidWithStep = makePlan(
                SectionPos.of(0, 0, 0), 4,
                splitFloor + ExactTerrainBox(1.0, -7.0, -2.0, 2.0, -6.0, -1.0),
            )
            syncAndVerify(listOf(sLeft, sMidWithStep, sRight, sBelow, sFar), "add-single-block")
            syncAndVerify(listOf(sLeft, sMidSplit.copy(revision = 5), sRight, sBelow, sFar), "remove-single-block")

            // 7. 区段卸载（卸载中间与下方区段）
            syncAndVerify(listOf(sLeft, sRight, sFar), "unload-middle-and-below")
            assertSame(farBodyBefore, cache.bodies.first { cache.boxFor(it)!!.minX >= 150.0 })
            assertTrue(cache.incrementalUpdates >= 6, "连续局部变更应稳定命中增量合并: inc=${cache.incrementalUpdates}")
            assertEquals(0L, cache.fallbackFullUpdates, "正常局部变更不应触发回退")
        } finally {
            space.destroy()
        }
    }

    @Test fun incrementalCacheBenchmarkOn18DisjointRegionsShowsMajorReductionWithExactEquivalence() {
        NativePhysicsLoader.load()
        val random = Random(20261215)
        // 构造 18 个彼此分离的活跃载具区域，每区 3×3 个复杂非整格台阶/柱体区段（共 162 区段、数千源盒）
        val plans = LinkedHashMap<SectionPos, TerrainShapePlan>()
        fun buildComplexBoxes(seed: Int): List<ExactTerrainBox> {
            val r = Random(seed)
            val list = ArrayList<ExactTerrainBox>(20)
            // 底层平地 + 若干半砖/台阶/墙体形成丰富的 Y/Z 切面
            list += ExactTerrainBox(-8.0, -8.0, -8.0, 8.0, -7.0, 8.0)
            for (k in 0 until 12) {
                val x = -8.0 + r.nextInt(0, 14)
                val z = -8.0 + r.nextInt(0, 14)
                val h = if (k % 2 == 0) 0.5 else 1.0
                list += ExactTerrainBox(x, -7.0, z, x + 2.0, -7.0 + h, z + 2.0)
            }
            return TerrainBoxUnion.merge(list)
        }
        var rev = 1L
        val regionPositions = ArrayList<SectionPos>()
        for (island in 0 until 18) {
            val baseX = (island % 6) * 8
            val baseZ = (island / 6) * 8
            for (dx in 0..2) {
                for (dz in 0..2) {
                    val pos = SectionPos.of(baseX + dx, 0, baseZ + dz)
                    plans[pos] = makePlan(pos, rev, buildComplexBoxes(island * 31 + dx * 7 + dz))
                    if (dx == 1 && dz == 1) regionPositions += pos
                }
            }
        }

        val cache = TerrainBoxCache()
        val space = PhysicsSpace(PhysicsSpace.BroadphaseType.DBVT)
        try {
            cache.replace(plans.values, {}, space::addCollisionObject, space::removeCollisionObject)
            // 预热
            repeat(5) { step ->
                val target = regionPositions[step % regionPositions.size]
                plans[target] = makePlan(target, ++rev, buildComplexBoxes(10_000 + step))
                cache.replace(plans.values, {}, space::addCollisionObject, space::removeCollisionObject)
            }

            // 交错对比：旧全局单分量合并 vs 新局部增量（含完整 prepare + Bullet 差量 commit 总耗时）
            var fullTotalNs = 0L
            var incTotalNs = 0L
            val trials = 12
            for (t in 0 until trials) {
                val target = regionPositions[random.nextInt(regionPositions.size)]
                plans[target] = makePlan(target, ++rev, buildComplexBoxes(20_000 + t))
                val snap = plans.values.toList()

                val t0 = System.nanoTime()
                val fullResult = TerrainBoxUnion.mergeSingleComponent(TerrainBoxUnion.coalesce(worldBoxesOf(snap)))
                val t1 = System.nanoTime()
                fullTotalNs += (t1 - t0)

                val t2 = System.nanoTime()
                cache.replace(snap, {}, space::addCollisionObject, space::removeCollisionObject)
                val t3 = System.nanoTime()
                incTotalNs += (t3 - t2)

                val actual = cache.overlapping(AABB(-1e6, -1e6, -1e6, 1e6, 1e6, 1e6))
                    .sortedWith(compareBy({ it.minY }, { it.minZ }, { it.minX }, { it.maxY }, { it.maxZ }, { it.maxX }))
                assertEquals(fullResult, actual, "第 $t 次局部编辑增量结果必须与全局合并逐盒相等")
            }
            val fullMeanMs = fullTotalNs / 1e6 / trials
            val incMeanMs = incTotalNs / 1e6 / trials
            val reductionPct = (1.0 - incMeanMs / fullMeanMs) * 100.0
            println(
                "[P2_TERRAIN_BENCH] 18_disjoint_regions(162_sections) fullMeanMs=${"%.3f".format(fullMeanMs)} " +
                    "incWithCommitMeanMs=${"%.3f".format(incMeanMs)} reduction=${"%.2f".format(reductionPct)}% " +
                    "incHits=${cache.incrementalUpdates} fallbacks=${cache.fallbackFullUpdates}",
            )
            assertTrue(incMeanMs < fullMeanMs * 0.25, "18 分离区域局部更新应至少下降 75%: full=$fullMeanMs inc=$incMeanMs")
        } finally {
            space.destroy()
        }
    }
}
