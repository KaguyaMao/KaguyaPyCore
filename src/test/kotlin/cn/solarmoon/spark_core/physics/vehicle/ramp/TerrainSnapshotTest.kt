package cn.solarmoon.spark_core.physics.vehicle.ramp

import cn.solarmoon.spark_core.physics.terrain.SectionSnapshot
import cn.solarmoon.spark_core.physics.terrain.SectionSnapshot.BlockShapeSnapshot
import cn.solarmoon.spark_core.physics.terrain.TerrainRegionSnapshot
import cn.solarmoon.spark_core.physics.terrain.TerrainRevisionToken
import net.minecraft.core.SectionPos
import net.minecraft.world.phys.AABB
import net.minecraft.world.phys.Vec3
import org.junit.jupiter.api.Assertions.*
import org.junit.jupiter.api.Test

internal object TerrainFixture {
    val gear = TerrainEnvelope(-1.8, 1.9, -1.1, 0.6, -3.7, 3.8)
    val policy = CompiledTerrain(windowRadiusBlocks = 14, minRunM = 0.5)

    /** A cross-section riser, negative coordinates, partial blocks and an overhead deck. */
    fun snapshot(window: AABB, scene: Int, revision: Long): TerrainRegionSnapshot {
        val blocks = linkedMapOf<SectionPos, MutableList<BlockShapeSnapshot>>()
        fun block(x: Int, y: Int, z: Int, vararg boxes: AABB) {
            val key = SectionPos.of(x shr 4, y shr 4, z shr 4)
            val parts = boxes.toList().ifEmpty { listOf(AABB(0.0, 0.0, 0.0, 1.0, 1.0, 1.0)) }
            blocks.getOrPut(key) { arrayListOf() }.add(BlockShapeSnapshot(x and 15, y and 15, z and 15, parts, boxes.isEmpty()))
        }
        for (x in -16..15) for (z in -16..15) {
            val top = when (scene) {
                0 -> 0
                1 -> if (z >= 0) 2 else 0
                2 -> if (z >= 0) 3 else 0
                3 -> ((z + 9) / 3).coerceIn(0, 4)
                4 -> if (x + z >= 0) 1 else 0
                5 -> if (x >= 0 && z >= 0) 2 else 0
                6 -> if (x >= 0 || z >= 0) 1 else 0
                7 -> if (z >= 2) 1 else 0
                8 -> if (z >= 1) 2 else 0
                else -> if (z >= 0) 1 else 0
            }
            if (scene == 9 && z in -2..-1 && x in -2..2) continue
            for (y in -2 until top) block(x, y, z)
            if (scene == 7 && z == 0) block(x, 0, z, AABB(0.0, 0.0, 0.0, 1.0, 0.5, 1.0))
            if (scene == 7 && z == 1) block(x, 0, z, AABB(0.0, 0.0, 0.0, 1.0, 0.5, 1.0),
                AABB(0.0, 0.5, 0.5, 1.0, 1.0, 1.0))
            if (scene == 8 && z in -4..0) block(x, if (x < 0) 1 else 4, z)
            if (scene == 10 && z == -1) block(x, 0, z, AABB(0.0, 0.0, 0.0, 1.0, 0.125, 1.0))
        }
        val sections = blocks.map { (pos, cells) -> SectionSnapshot(pos, revision, cells) }
        return TerrainRegionSnapshot(window, sections, TerrainRevisionToken.of(blocks.keys.associateWith { revision }))
    }
}

class TerrainSnapshotTest {
    @Test fun movingAcrossSpeedThresholdsUsesAscentHysteresisAndFourPhysicsTicks() {
        val bands = TerrainSpeedBands()
        assertEquals(0, bands.update(0, 3.0, -20.0, 0.0))
        assertEquals(1, bands.update(1, 3.0, 3.0, 0.0))
        assertEquals(1, bands.update(4, 0.0, 0.0, 14.0))
        assertEquals(2, bands.update(5, 0.0, 0.0, 40.0 / 3.6))
        assertEquals(2, bands.update(9, -34.0 / 3.6, 0.0, 0.0))
        assertEquals(1, bands.update(10, 0.0, Double.NaN, -33.9 / 3.6))
        assertEquals(1, bands.update(14, 0.0, 0.0, 11.5 / 3.6))
        assertEquals(0, bands.update(15, 0.0, 0.0, 11.4 / 3.6))
        assertEquals(1, bands.update(19, 0.0, 0.0, 15.0 / 3.6))
    }

    @Test fun dispatchFavorsUncoveredVehiclesAndEditsUnderBackpressure() {
        class Participant(val urgency: TerrainRefreshUrgency, val time: Double) : TrackedLocalTerrainParticipant {
            override fun belongsTo(world: net.minecraft.world.level.Level) = true
            override fun terrainReady() = true
            override fun maintainTerrainRequest() = Unit
            override fun samplePublishedTerrain(world: net.minecraft.world.level.Level, force: Boolean) = Unit
            override fun refreshPriority() = TerrainRefreshPriority(urgency, time)
        }
        val scheduler = TrackedTerrainAutoSampler
        val edit = Participant(TerrainRefreshUrgency.LOCAL_BLOCK_EDIT, 0.1)
        val critical = Participant(TerrainRefreshUrgency.CRITICAL_BOUNDARY, 0.2)
        val starved = Participant(TerrainRefreshUrgency.NORMAL_SHIFT, 1.2)
        val vehicles = List(30) { Participant(TerrainRefreshUrgency.HIGH_SPEED_APPROACH, 0.3) } +
            listOf(edit, critical, starved)
        val ages = mutableMapOf<TrackedLocalTerrainParticipant, Long>(starved to 1L)
        val selected = scheduler.selectBatchForTick(vehicles, 20, ages, scheduler.queueHighWatermark(2), 2)
        assertEquals(listOf(critical, edit), selected)
        val next = scheduler.selectBatchForTick(vehicles, 21, ages, 0, 2)
        assertEquals(starved, next[2])
    }

    @Test fun windowSnapsAndPreviewsWithoutLosingSupport() {
        val center = Vec3(-0.5, 0.5, -1.51)
        val origin = Vec3.ZERO
        val sampler = TrackedTerrainSampler
        assertEquals(Vec3(0.0, 1.0, -2.0), sampler.snap(center))
        assertFalse(sampler.wantsRebuild(origin, Vec3(2.0, 1.0, 0.0)))
        assertTrue(sampler.wantsRebuild(origin, Vec3(1.5, 0.0, 1.5)))
        assertTrue(sampler.wantsRebuild(origin, Vec3(0.0, 1.001, 0.0)))
        val shift = sampler.maxPreviewShift(TerrainFixture.gear, TerrainFixture.policy)
        val preview = sampler.predictedCenter(center, 25.0, -25.0, 3.0, shift)
        assertEquals(shift, preview.distanceTo(center), 1e-8)
        val window = sampler.window(preview, TerrainFixture.gear, TerrainFixture.policy)
        assertTrue(sampler.coversAssembly(window, center, TerrainFixture.gear))
        assertThrows(IllegalArgumentException::class.java) {
            sampler.window(center, TerrainFixture.gear, TerrainFixture.policy.copy(windowRadiusBlocks = 8))
        }
    }

    @Test fun cachedGeometryDoesNotReuseRevisionAndEditsDoNotLeaveGhostSlopes() {
        val window = TrackedTerrainSampler.window(Vec3.ZERO, TerrainFixture.gear, TerrainFixture.policy)
        val cache = TrackedTerrainSampler.SectionCache()
        fun sample(scene: Int, revision: Long, band: Int = 0): TerrainMeshPlan {
            val snapshot = TerrainFixture.snapshot(window, scene, revision)
            val gate = TrackedLocalTerrainController.rampGateForMotion(window, Vec3.ZERO, 0.0, 1.0,
                0.0, 0.0, TerrainFixture.gear).copy(speedBand = band)
            return (TrackedTerrainSampler.sample(snapshot, TerrainFixture.policy, revision, 7, gate,
                cache, null) as TrackedTerrainSampleResult.Ready).plan
        }
        val ramp = sample(1, 1)
        val same = sample(1, 2)
        assertTrue(ramp.rampCount > 0)
        assertSame(ramp.geometry, same.geometry)
        assertNotEquals(ramp.terrainRevision, same.terrainRevision)
        assertTrue(ramp.isSupersededBy(same))
        val floor = sample(0, 3)
        assertEquals(0, floor.rampCount)
        assertNotEquals(ramp.contentHash, floor.contentHash)
        assertSame(ramp.geometry, sample(1, 4).geometry)
        assertEquals(0, sample(2, 5).rampCount)
        for (band in 0..2) {
            val plan = sample(11, 6L + band, band)
            assertEquals(band, plan.rampSpeedBand)
            assertEquals(-(band + 1.0), plan.panels.minOf { it.z0 }, 1e-5)
        }
    }
}
