package cn.solarmoon.spark_core.gametest

import cn.solarmoon.spark_core.SparkCore
import cn.solarmoon.spark_core.physics.SparkPhysics
import cn.solarmoon.spark_core.physics.body.CollisionGroups
import cn.solarmoon.spark_core.physics.query.TerrainRayQuery
import com.jme3.math.Vector3f
import com.simsilica.mathd.Vec3d
import net.minecraft.core.BlockPos
import net.minecraft.gametest.framework.GameTest
import net.minecraft.gametest.framework.GameTestHelper
import net.minecraft.server.level.TicketType
import net.minecraft.world.level.ChunkPos
import net.minecraft.world.level.block.Blocks
import net.minecraft.world.level.levelgen.Heightmap
import net.minecraft.world.phys.AABB
import net.minecraftforge.gametest.GameTestHolder
import net.minecraftforge.gametest.PrefixGameTestTemplate
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicReference

@GameTestHolder(SparkCore.MOD_ID)
@PrefixGameTestTemplate(false)
object TerrainCacheGameTests {
    internal const val BORDER_TEST_TIMEOUT_TICKS = 300

    // The normal path releases its tickets after verifying physics cache removal.
    // Expiry also releases them if the test fails before it reaches cleanup.
    private val borderChunkTicket = TicketType.create(
        "spark_core_border_terrain_test",
        Comparator.comparingLong(ChunkPos::toLong),
        BORDER_TEST_TIMEOUT_TICKS,
    )

    /** Real main-thread snapshots, async plans, worker install and block edits
     * straddling a section boundary. No vehicle driving is involved.
     */
    @JvmStatic
    @GameTest(template = "empty", templateNamespace = "spark_core", timeoutTicks = BORDER_TEST_TIMEOUT_TICKS)
    fun partialTerrainSurvivesCrossSectionEditsAndRelease(helper: GameTestHelper) {
        val x = helper.absolutePos(BlockPos.ZERO).x
        checkBorderSlabs(helper, ((x + 2048) shr 4) shl 4, doubleRay = false)
    }

    internal fun doublePrecisionPartialTerrainSurvivesCrossSectionEditsAndRelease(helper: GameTestHelper) {
        // Float spacing is two metres here. The blocks are still inside the
        // Minecraft world border and the slab geometry is unchanged.
        checkBorderSlabs(helper, (1 shl 24) + 16, doubleRay = true)
    }

    private data class SurfaceHit(val height: Double, val normalY: Double)

    private fun checkBorderSlabs(helper: GameTestHelper, seam: Int, doubleRay: Boolean) {
        val level = helper.level
        val physics = SparkPhysics.get(level)
        val anchor = helper.absolutePos(BlockPos.ZERO)
        val z = anchor.z
        val sourceChunks = if (doubleRay) {
            listOf(ChunkPos(BlockPos(seam - 1, anchor.y, z)), ChunkPos(BlockPos(seam, anchor.y, z)))
        } else {
            emptyList()
        }
        val y = if (doubleRay) {
            // The template's tickets do not cover these remote source chunks.
            // Keep both loaded through the edit and physics cache release checks.
            for (chunk in sourceChunks) {
                level.chunkSource.addRegionTicket(borderChunkTicket, chunk, 0, chunk)
            }
            level.getChunkAt(BlockPos(seam - 1, anchor.y, z))
            level.getChunkAt(BlockPos(seam, anchor.y, z))
            // Keep the probe above the generated surface at the remote seam.
            val surface = (-2..1).maxOf { level.getHeight(Heightmap.Types.MOTION_BLOCKING, seam + it, z) }
            surface + 4
        } else {
            anchor.y + 8
        }
        val positions = (-2..1).map { BlockPos(seam + it, y, z) }
        positions.forEach { level.setBlockAndUpdate(it, Blocks.STONE_SLAB.defaultBlockState()) }
        val bounds = AABB((seam - 2).toDouble(), y.toDouble(), z.toDouble(),
            (seam + 2).toDouble(), y + 1.0, z + 1.0)
        val id = -982731L
        val error = AtomicReference<Throwable?>()
        val checked = AtomicBoolean()
        var revision = -1L
        fun cast(x: Double): SurfaceHit? {
            val top = y + 2.0
            val bottom = y + .1
            if (!doubleRay) {
                val hit = physics.raycastClosestTerrain(TerrainRayQuery(
                    x.toFloat(), top.toFloat(), z + .5f, x.toFloat(), bottom.toFloat(), z + .5f,
                )) ?: return null
                return SurfaceHit(hit.pointY.toDouble(), hit.normalY.toDouble())
            }
            val hit = physics.physicsSpace().rayTestDp(
                Vec3d(x, top, z + .5), Vec3d(x, bottom, z + .5), ArrayList(),
            ).firstOrNull { it.collisionObject.collisionGroup and CollisionGroups.TERRAIN != 0 } ?: return null
            val height = top + (bottom - top) * hit.hitFraction
            return SurfaceHit(height, hit.getHitNormalLocal(Vector3f()).y.toDouble())
        }
        fun checkSurface(hole: Boolean) {
            checked.set(false)
            physics.submitImmediateTask {
                try {
                    for ((index, pos) in positions.withIndex()) {
                        val hit = cast(pos.x + .5)
                        if (hole && index == 1) check(hit == null) { "Removed border slab remains collidable: $hit" }
                        else {
                            check(hit != null) { "Missing border slab $pos" }
                            check(kotlin.math.abs(hit.height - (y + .5)) < .001) { "Changed slab height at $pos: $hit" }
                            check(hit.normalY > .999) { "Changed slab normal: $hit" }
                        }
                    }
                } catch (failure: Throwable) { error.set(failure) }
                checked.set(true)
            }
        }
        helper.startSequence()
            .thenWaitUntil {
                physics.terrainManager.requestRegion(id, bounds)
                helper.assertTrue(physics.terrainManager.isReady(bounds), "Border terrain not ready")
            }
            .thenExecute { checkSurface(false) }
            .thenWaitUntil { helper.assertTrue(checked.get(), "Worker did not query installed slab") }
            .thenExecute {
                error.get()?.let { throw it }
                revision = physics.terrainManager.appliedRevisionAt(positions[1])
                level.setBlockAndUpdate(positions[1], Blocks.AIR.defaultBlockState())
            }
            .thenWaitUntil {
                physics.terrainManager.requestRegion(id, bounds)
                helper.assertTrue(physics.terrainManager.appliedRevisionAt(positions[1]) > revision &&
                    physics.terrainManager.isReady(bounds), "Edited border revision not installed")
            }
            .thenExecute { checkSurface(true) }
            .thenWaitUntil { helper.assertTrue(checked.get(), "Worker did not query edited slab") }
            .thenExecute {
                error.get()?.let { throw it }
                physics.terrainManager.releaseRegion(id)
                positions.forEach { level.setBlockAndUpdate(it, Blocks.AIR.defaultBlockState()) }
            }
            .thenWaitUntil {
                helper.assertTrue(physics.terrainManager.appliedRevisionAt(positions[0]) == -1L,
                    "Released terrain cache retained its source section")
            }
            .thenExecute {
                checked.set(false)
                physics.submitImmediateTask {
                    try {
                        val hit = cast(seam - .5)
                        check(hit == null) { "Released cache retained native terrain geometry" }
                    } catch (failure: Throwable) { error.set(failure) }
                    checked.set(true)
                }
            }
            .thenWaitUntil { helper.assertTrue(checked.get(), "Release query not completed") }
            .thenExecute {
                error.get()?.let { throw it }
                for (chunk in sourceChunks) {
                    level.chunkSource.removeRegionTicket(borderChunkTicket, chunk, 0, chunk)
                }
            }
            .thenSucceed()
    }
}
