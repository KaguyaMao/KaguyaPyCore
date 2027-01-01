package cn.solarmoon.spark_core.physics.rapier

import cn.solarmoon.spark_core.physics.api.SparkPhysicsBackendWorld
import cn.solarmoon.spark_core.physics.api.Vec3d
import cn.solarmoon.spark_core.physics.terrain.SectionSnapshot
import cn.solarmoon.spark_core.physics.terrain.TerrainRegionSnapshot
import cn.solarmoon.spark_core.physics.terrain.TerrainRevisionToken
import cn.solarmoon.spark_core.physics.vehicle.ramp.*
import com.google.gson.Gson
import com.google.gson.JsonObject
import net.minecraft.core.SectionPos
import net.minecraft.world.phys.AABB
import net.minecraft.world.phys.Vec3

/**
 * Deterministic replay of a vehicle moving over unit blocks. The game provides snapshots
 * asynchronously. This fixture supplies them immediately and assumes 50 ms build latency
 * for predicting the window centre. The sampler, revision records and tile pool are real.
 */
internal class MovingTerrainFixture(
    world: SparkPhysicsBackendWorld,
    private val tank: Long,
    blocks: List<TerrainBox>,
    config: JsonObject,
) {
    private val pool = TrackedTerrainTilePool(world)
    private val cache = TrackedTerrainSampler.SectionCache()
    private val bands = TerrainSpeedBands()
    private val gear = runningGearBounds(config)
    private val policy = Gson().run {
        CompiledTerrain.compile(fromJson(config["terrain"], TrackedTerrainDefinition::class.java))
            .forVehicle(fromJson(config["bullet_ramps"], VehicleRampSettings::class.java), true)
    }
    private val sections = blocks.groupBy {
        SectionPos.of(it.minX.toInt() shr 4, it.minY.toInt() shr 4, it.minZ.toInt() shr 4)
    }.map { (pos, boxes) ->
        SectionSnapshot(pos, 1L, boxes.map {
            SectionSnapshot.BlockShapeSnapshot(
                it.minX.toInt() and 15, it.minY.toInt() and 15, it.minZ.toInt() and 15,
                emptyList(), true,
            )
        })
    }
    private val revision = TerrainRevisionToken.of(sections.associate { it.sectionPos to 1L })
    private var tick = 0L
    private var anchor: Vec3? = null
    private var installed: AABB? = null
    private var plan: TerrainMeshPlan? = null
    var builds = 0
        private set

    fun update(position: Vec3d, velocity: Vec3d = Vec3d.ZERO): TerrainSurfaceQuery {
        tick += 3L
        val sampler = TrackedTerrainSampler
        val band = bands.update(tick, velocity.x, velocity.y, velocity.z)
        val predicted = sampler.predictedCenter(
            position.toMcVec3(), velocity.x, velocity.z, 0.05, sampler.maxPreviewShift(gear, policy),
        )
        val center = anchor?.takeUnless { sampler.wantsRebuild(it, predicted) } ?: sampler.snap(predicted)
        anchor = center
        val window = sampler.window(center, gear, policy)
        if (plan?.rampSpeedBand != band || installed?.let { sampler.sameWindow(it, window) } != true) {
            val snapshot = TerrainRegionSnapshot(window, sections, revision)
            val gate = TrackedLocalTerrainController.rampGateForMotion(
                window, position.toMcVec3(), 0.0, 1.0, velocity.x, velocity.z, gear,
            ).copy(speedBand = band)
            val result = sampler.sample(snapshot, policy, tick, 1L, gate, cache, null)
            check(result is TrackedTerrainSampleResult.Ready) { "No terrain at $position, band $band" }
            pool.install(tank, result.plan)
            installed = window
            plan = result.plan
            builds++
        }
        return checkNotNull(plan?.surface) { "Vehicle left the fixture at $position" }
    }

    /** Compute the reference envelope directly from the addon's JSON, relative to the chassis COM. */
    private fun runningGearBounds(config: JsonObject): TerrainEnvelope {
        val com = config.getAsJsonObject("chassis").getAsJsonArray("com_offset")
        val belt = config.getAsJsonObject("track_belt")
        val min = DoubleArray(3)
        val max = DoubleArray(3)
        val sets = listOf(config.getAsJsonArray("wheels"), belt.getAsJsonArray("left_fixed_rollers"),
            belt.getAsJsonArray("right_fixed_rollers"))
        for (set in sets) for (item in set) {
            val wheel = item.asJsonObject
            val center = wheel.getAsJsonArray("center")
            val radius = if (wheel.has("lower_limit")) {
                maxOf(wheel["radius"].asDouble, center[1].asDouble - belt["ground_contact_y_m"].asDouble)
            } else {
                wheel["radius"].asDouble + belt["pad_thickness_m"].asDouble
            }
            val extent = doubleArrayOf(maxOf(radius, belt["track_half_width_m"].asDouble), radius, radius)
            for (axis in 0..2) {
                val c = center[axis].asDouble - com[axis].asDouble
                val lower = if (axis == 1) wheel["lower_limit"]?.asDouble ?: 0.0 else 0.0
                val upper = if (axis == 1) wheel["upper_limit"]?.asDouble ?: 0.0 else 0.0
                min[axis] = minOf(min[axis], c - extent[axis] + lower)
                max[axis] = maxOf(max[axis], c + extent[axis] + upper)
            }
        }
        return TerrainEnvelope(min[0], max[0], min[1], max[1], min[2], max[2])
    }
}
