package cn.solarmoon.spark_core.physics.terrain

import cn.solarmoon.spark_core.physics.body.CollisionGroups
import com.mojang.serialization.JsonOps
import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Assertions.assertFalse
import org.junit.jupiter.api.Assertions.assertTrue
import org.junit.jupiter.api.Test

class SparkCoreUpstreamAlignmentTest {

    @Test
    fun sectionFluidIndexMainColumnAndExceptionSegmentQueryCorrectly() {
        // 手动构造 1 个含主柱(y=10..12, topQ=14) + 下方悬空例外段(y=2..4, topQ=16) 的列 c=(3,5)
        val c = SectionFluidIndex.colIndexOf(3, 5)
        val colTopY = ByteArray(256)
        val colBottomY = ByteArray(256)
        val colTopQ = ByteArray(256)
        val colType = ByteArray(256)
        colTopY[c] = 12
        colBottomY[c] = 10
        colTopQ[c] = 14
        colType[c] = 1

        val layerMask = (1 shl 10) or (1 shl 11) or (1 shl 12) or (1 shl 2) or (1 shl 3) or (1 shl 4)
        val index = SectionFluidIndex(
            layerMask = layerMask,
            colTopY = colTopY,
            colBottomY = colBottomY,
            colTopQ = colTopQ,
            colType = colType,
            colReachesTopBits = LongArray(4),
            palette = intArrayOf(42),
            excCol = intArrayOf(c),
            excBottomY = byteArrayOf(2),
            excTopY = byteArrayOf(4),
            excTopQ = byteArrayOf(16),
            excType = byteArrayOf(1),
        )

        val surface = FloatArray(1)
        // 主柱命中（y0=64，surfaceY = 64 + 12 + 14/16 = 76.875）
        assertEquals(42, index.sampleLocal(3, 11, 5, 64, 75.5, surface))
        assertEquals(76.875f, surface[0], 1e-4f)
        // 液面之上返回 -1
        assertEquals(-1, index.sampleLocal(3, 12, 5, 64, 76.9, surface))
        // 夹层空洞返回 -1
        assertEquals(-1, index.sampleLocal(3, 7, 5, 64, 71.2, surface))
        // 下层悬空例外段命中（surfaceY = 64 + 4 + 16/16 = 69.0）
        assertEquals(42, index.sampleLocal(3, 3, 5, 64, 67.5, surface))
        assertEquals(69.0f, surface[0], 1e-4f)
    }

    @Test
    fun blockAndFluidPhysicsDataCodecsRoundTripAndCollisionGroupsStayDisjoint() {
        val block = BlockPhysicsData(0.85f, 0.25f, 0.1f, 0.05f, 0.4f)
        val encodedBlock = BlockPhysicsData.CODEC.encodeStart(JsonOps.INSTANCE, block).result().orElseThrow()
        assertEquals(block, BlockPhysicsData.CODEC.parse(JsonOps.INSTANCE, encodedBlock).result().orElseThrow())

        val fluid = FluidPhysicsData(1025f, 1.2e-3f, 0.52f, true, 0.02f)
        val encodedFluid = FluidPhysicsData.CODEC.encodeStart(JsonOps.INSTANCE, fluid).result().orElseThrow()
        assertEquals(fluid, FluidPhysicsData.CODEC.parse(JsonOps.INSTANCE, encodedFluid).result().orElseThrow())

        // 确保 1.20.1 PROJECTILE 不与 CHASSIS/WHEEL/TRACK_LINK 及 SBW TERRAIN_MESH/SUPPORT_WHEEL 冲突
        val existingMask = CollisionGroups.TERRAIN or CollisionGroups.PHYSICS_BODY or CollisionGroups.PAWN or
            CollisionGroups.TRIGGER or CollisionGroups.CHASSIS or CollisionGroups.WHEEL or
            CollisionGroups.TRACK_LINK or (1 shl 7) or (((1 shl 12) - 1) shl 8)
        assertEquals(0, CollisionGroups.PROJECTILE and existingMask)
        assertTrue(CollisionGroups.PROJECTILE in CollisionGroups.SNAPSHOT_TRACKED)
        assertFalse(CollisionGroups.TERRAIN in CollisionGroups.SNAPSHOT_TRACKED)
    }
}
