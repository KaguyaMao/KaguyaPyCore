package cn.solarmoon.spark_core.physics.rapier

import cn.solarmoon.spark_core.physics.api.*
import cn.solarmoon.spark_core.physics.backend.rapier.RapierBackendProvider
import cn.solarmoon.spark_core.physics.spi.PhysicsWorldConfig
import cn.solarmoon.spark_core.physics.vehicle.ramp.TrackedTerrainTilePool
import cn.solarmoon.spark_core.physics.vehicle.ramp.TrackedTerrainTiles
import org.junit.jupiter.api.Assertions.*
import org.junit.jupiter.api.Test
import org.junit.jupiter.api.condition.EnabledIfSystemProperty

/** Requires the owner-aware native test build selected via -PrapierLibrary. */
class TerrainOwnerTest {
    @Test
    @EnabledIfSystemProperty(named = "spark.physics.rapier.library", matches = ".+")
    fun overlappingVariantsOnlySupportTheirOwnersAndCanBeReassigned() {
        val key = TrackedTerrainTiles.Key(0, 0, 0)
        fun floor(y: Float): Map<TrackedTerrainTiles.Key, TrackedTerrainTiles.Tile> {
            val points = floatArrayOf(0f,y,0f, 0f,y,4f, 4f,y,4f, 0f,y,0f, 4f,y,4f, 4f,y,0f)
            return mapOf(key to TrackedTerrainTiles.Tile(key, points,
                LongArray(points.size) { (points[it] * 10000).toLong() }, hasRamps = y > 0))
        }
        RapierBackendProvider().createWorld(PhysicsWorldConfig(name = "owner-test", solverIterations = 4)).use { world ->
            val pool = TrackedTerrainTilePool(world)
            fun position(x: Double) = Transformd(Vec3d(x, 2.0, 2.0), Quatd.IDENTITY)
            fun tree(x: Double) = world.createMultiBody(MultiBodySpec("probe", position(x), 100.0,
                baseShape = SparkShape.Sphere(0.25)))
            val a = tree(1.0)
            val b = tree(3.0)
            val low = floor(0f)
            val high = floor(1f)
            fun settle(ay: Double, by: Double) {
                repeat(45) { assertEquals(0, world.stepBatch(1.0 / 60, 3).quarantinedCount) }
                val pose = LinkPoseState()
                for ((id, expected) in listOf(a to ay, b to by)) {
                    assertTrue(world.readLinkState(id, -1, pose))
                    assertEquals(expected, pose.posY, 0.02, "tree=$id")
                }
            }
            pool.install(a, low)
            pool.install(b, high)
            assertEquals(2, pool.variantCount(key))
            settle(0.25, 1.25)
            pool.install(a, high)
            assertEquals(1, pool.variantCount(key))
            world.teleportMultiBody(a, position(1.0), true)
            settle(1.25, 1.25)
            pool.install(b, low)
            assertEquals(2, pool.variantCount(key))
            settle(1.25, 0.25)
            pool.release(a)
            pool.release(b)
            assertEquals(0, pool.variantCount(key))
        }
    }
}
