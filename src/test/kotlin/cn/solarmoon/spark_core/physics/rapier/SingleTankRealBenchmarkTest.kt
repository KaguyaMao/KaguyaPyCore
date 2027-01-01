package cn.solarmoon.spark_core.physics.rapier

import cn.solarmoon.spark_core.physics.api.*
import cn.solarmoon.spark_core.physics.backend.rapier.RapierBackendProvider
import cn.solarmoon.spark_core.physics.backend.rapier.RapierNativeLoader
import cn.solarmoon.spark_core.physics.spi.PhysicsWorldConfig
import cn.solarmoon.spark_core.physics.vehicle.ramp.SpeedTierRampPlanner
import cn.solarmoon.spark_core.physics.vehicle.ramp.SurfaceHeightSampler
import cn.solarmoon.spark_core.physics.vehicle.recoil.WeaponRecoilFormula
import cn.solarmoon.spark_core.physics.vehicle.recoil.WeaponRecoilSpec
import cn.solarmoon.spark_core.physics.vehicle.transmission.GearRatioSpec
import cn.solarmoon.spark_core.physics.vehicle.transmission.GroundTransmission
import cn.solarmoon.spark_core.physics.vehicle.transmission.GroundTransmissionConfig
import com.google.gson.JsonObject
import com.google.gson.JsonParser
import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Assertions.assertTrue
import org.junit.jupiter.api.Assumptions.assumeTrue
import org.junit.jupiter.api.Test
import java.nio.file.Files
import java.nio.file.Path
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.sqrt

/**
 * 基于 EsVehicle 真实数据包（M1A2 63t 7对轮 + T-72B3 46t 6对错位轮，含 24 点车体斜装甲 ConvexHull）的
 * 单车全工况真机 Rapier JNI 实测报告。
 */
class SingleTankRealBenchmarkTest {

    private fun buildTankFromEsVehicleJson(
        world: SparkPhysicsBackendWorld,
        jsonPath: Path,
        spawnPos: Vec3d,
    ): Triple<Long, Int, JsonObject> {
        val root = JsonParser.parseString(Files.readString(jsonPath)).asJsonObject
        val ch = root.getAsJsonObject("chassis")
        val comArr = ch.getAsJsonArray("com_offset")
        val com = Vec3d(comArr[0].asDouble, comArr[1].asDouble, comArr[2].asDouble)
        val massKg = ch.get("mass_kg").asDouble
        val inertiaArr = ch.getAsJsonArray("inertia_diag")
        val inertia = Vec3d(inertiaArr[0].asDouble, inertiaArr[1].asDouble, inertiaArr[2].asDouble)

        val convexArr = ch.getAsJsonArray("hull_convex_points")
        val pts = DoubleArray(convexArr.size() * 3)
        for (i in 0 until convexArr.size()) {
            val p = convexArr[i].asJsonArray
            pts[i * 3] = p[0].asDouble - com.x
            pts[i * 3 + 1] = p[1].asDouble - com.y
            pts[i * 3 + 2] = p[2].asDouble - com.z
        }
        val baseShape = SparkShape.ConvexHull(pts)

        val links = ArrayList<MultiBodyLinkSpec>()
        val leftIdx = ArrayList<Int>()
        val rightIdx = ArrayList<Int>()
        for (el in root.getAsJsonArray("wheels")) {
            val w = el.asJsonObject
            val idx = links.size
            val left = w.get("side").asString.equals("LEFT", ignoreCase = true)
            if (left) leftIdx.add(idx) else rightIdx.add(idx)
            val c = w.getAsJsonArray("center")
            val center = Vec3d(c[0].asDouble, c[1].asDouble, c[2].asDouble)
            links.add(
                MultiBodyLinkSpec(
                    name = w.get("id").asString,
                    parentIndex = -1,
                    jointKind = MultiBodyJointKind.PRISMATIC,
                    localAnchorOnParent = center - com,
                    localAnchorOnChild = Vec3d.ZERO,
                    jointAxis = Vec3d.UNIT_Y,
                    massKg = 280.0,
                    shape = SparkShape.Sphere(w.get("radius").asDouble),
                    friction = 1.0,
                    restitution = 0.0,
                    lowerLimit = w.get("lower_limit").asDouble,
                    upperLimit = w.get("upper_limit").asDouble,
                    springStiffness = w.get("stiffness").asDouble,
                    springDamping = w.get("damping").asDouble,
                    restPosition = 0.0,
                    maxMotorForce = 900_000.0,
                    armature = 14.0,
                    collisionGroup = 0x0002,
                    collisionMask = 0xFFFD,
                    frictionGroupId = if (left) 1 else 2,
                    driveEnabled = true,
                )
            )
        }
        val wheelCount = links.size
        val tur = root.getAsJsonObject("turret")
        val tp = tur.getAsJsonArray("turret_pivot").let { Vec3d(it[0].asDouble, it[1].asDouble, it[2].asDouble) }
        val bp = tur.getAsJsonArray("barrel_pivot").let { Vec3d(it[0].asDouble, it[1].asDouble, it[2].asDouble) }
        val th = tur.getAsJsonArray("turret_half_extents").let { Vec3d(it[0].asDouble, it[1].asDouble, it[2].asDouble) }
        val bh = tur.getAsJsonArray("barrel_half_extents").let { Vec3d(it[0].asDouble, it[1].asDouble, it[2].asDouble) }

        val turretLink = links.size
        links.add(
            MultiBodyLinkSpec(
                name = "turret",
                parentIndex = -1,
                jointKind = MultiBodyJointKind.REVOLUTE,
                localAnchorOnParent = tp - com,
                localAnchorOnChild = Vec3d.ZERO,
                jointAxis = Vec3d.UNIT_Y,
                massKg = tur.get("turret_mass_kg").asDouble,
                shape = SparkShape.Box(th),
                friction = 0.3,
                springDamping = 2200.0,
                armature = 120.0,
                collisionGroup = 0x0004,
                collisionMask = 0xFFFB,
            )
        )
        links.add(
            MultiBodyLinkSpec(
                name = "barrel",
                parentIndex = turretLink,
                jointKind = MultiBodyJointKind.REVOLUTE,
                localAnchorOnParent = bp - tp,
                localAnchorOnChild = Vec3d(0.0, 0.0, -bh.z * 0.7),
                jointAxis = Vec3d.UNIT_X,
                massKg = tur.get("barrel_mass_kg").asDouble,
                shape = SparkShape.Box(bh),
                friction = 0.3,
                lowerLimit = Math.toRadians(tur.get("pitch_min_deg").asDouble),
                upperLimit = Math.toRadians(tur.get("pitch_max_deg").asDouble),
                springDamping = 900.0,
                armature = 45.0,
                collisionGroup = 0x0004,
                collisionMask = 0xFFFB,
            )
        )

        val handle = world.createMultiBody(
            MultiBodySpec(
                debugName = root.get("vehicle_id").asString,
                initialTransform = Transformd(Vec3d(spawnPos.x, spawnPos.y + com.y + 0.12, spawnPos.z), Quatd.IDENTITY),
                baseMassKg = massKg,
                baseInertiaDiag = inertia,
                baseShape = baseShape,
                baseFriction = 0.45,
                linearDamping = ch.get("linear_damping").asDouble,
                angularDamping = ch.get("angular_damping").asDouble,
                selfContactsEnabled = false,
                links = links,
            )
        )
        world.upsertWeightedRow(
            handle,
            WeightedRowSpec(1, leftIdx.toIntArray(), DoubleArray(leftIdx.size) { 1.0 }, 0.0, -350_000.0, 350_000.0, 0.25, 1e-4)
        )
        world.upsertWeightedRow(
            handle,
            WeightedRowSpec(2, rightIdx.toIntArray(), DoubleArray(rightIdx.size) { 1.0 }, 0.0, -350_000.0, 350_000.0, 0.25, 1e-4)
        )
        return Triple(handle, wheelCount, root)
    }

    @Test
    fun runSingleTankM1A2AndT72B3FullDynamicsReport() {
        assumeTrue(RapierNativeLoader.isAvailable(), "未提供 spark_rapier 原生库")
        val provider = RapierBackendProvider()
        val vehiclesDir = Path.of("/home/kaguya/EsVehicle/src/main/resources/data/es_vehicle/ywzj_physic_rebuild/vehicles")

        for (name in listOf("m1a2", "t72b3")) {
            val jsonPath = vehiclesDir.resolve("$name.json")
            assertTrue(Files.isRegularFile(jsonPath))
            println("\n================ SINGLE VEHICLE TEST: ${name.uppercase()} ================")

            // --- 工况 1: 平地沉降 + 3 秒全油门加速 + 2 秒倒车 + 1 秒原地中心转向 + 炮塔伺服 + 主炮后坐力 + 性能计时 ---
            provider.createWorld(PhysicsWorldConfig(name = "single_$name", workerThreads = 4, solverIterations = 4)).use { world ->
                world.createStaticBox(Vec3d(0.0, -1.0, 0.0), Vec3d(200.0, 1.0, 200.0), 1.0)
                val (tank, wheelCount, cfgJson) = buildTankFromEsVehicleJson(world, jsonPath, Vec3d(0.0, 0.0, 0.0))
                val txJson = cfgJson.getAsJsonObject("transmission")
                val maxFwdKmh = txJson.get("max_forward_speed_kmh").asDouble
                val maxRevKmh = txJson.get("max_reverse_speed_kmh").asDouble
                val massKg = cfgJson.getAsJsonObject("chassis").get("mass_kg").asDouble
                val tx = GroundTransmission(
                    GroundTransmissionConfig(
                        ratedPowerKw = txJson.get("engine_power_kw").asDouble,
                        dualFlowPivotTurn = true,
                        forwardGears = listOf(
                            GearRatioSpec(1, maxFwdKmh * 0.22, 4.2),
                            GearRatioSpec(2, maxFwdKmh * 0.45, 2.5),
                            GearRatioSpec(3, maxFwdKmh * 0.72, 1.65),
                            GearRatioSpec(4, maxFwdKmh, 1.15),
                        ),
                        reverseGears = if (maxRevKmh <= 12.0) listOf(GearRatioSpec(-1, maxRevKmh, 5.8))
                        else listOf(GearRatioSpec(-1, maxRevKmh * 0.48, 3.8), GearRatioSpec(-2, maxRevKmh, 1.9)),
                    )
                )

                val root = LinkPoseState()
                val link = LinkPoseState()

                // 1) 静置沉降 1.0 秒 (20 MC ticks = 60 substeps)
                for (t in 0 until 20) world.stepBatch(1.0 / 60.0, 3)
                world.readLinkState(tank, -1, root)
                var avgWheelTravel = 0.0
                for (i in 0 until wheelCount) {
                    world.readLinkState(tank, i, link)
                    avgWheelTravel += link.jointCoord
                }
                avgWheelTravel /= wheelCount
                val comY = cfgJson.getAsJsonObject("chassis").getAsJsonArray("com_offset")[1].asDouble
                val entityY = root.posY - comY
                println(String.format("[1. 静置沉降] entityY=%.4f m, avgWheelCompression=%.4f m, linVel=%.4f m/s", entityY, avgWheelTravel, root.linearVelocity().length()))
                assertTrue(abs(entityY) < 0.35, "静置底盘高度异常: $entityY")

                // 2) 全油门前进 4.0 秒 (80 MC ticks) + 精确统计单车 60 Hz 性能耗时
                var totalNativeNanos = 0L
                var totalTicks = 0
                var peakFwdKmh = 0.0
                for (t in 0 until 80) {
                    world.readLinkState(tank, -1, root)
                    val fwd = root.rotation().rotate(Vec3d.UNIT_Z)
                    val vFwd = root.linearVelocity().dot(fwd)
                    val out = tx.step(1.0, 0.0, false, vFwd, massKg, true, 0.05)
                    world.configureFrictionGroup(tank, FrictionGroupConfig(1, out.leftTargetSpeedMs, out.leftMaxDriveForceN, 1.05, 1.28, false))
                    world.configureFrictionGroup(tank, FrictionGroupConfig(2, out.rightTargetSpeedMs, out.rightMaxDriveForceN, 1.05, 1.28, false))
                    val st = world.stepBatch(1.0 / 60.0, 3)
                    assertEquals(0, st.quarantinedCount)
                    totalNativeNanos += st.nativeStepNanos
                    totalTicks++
                    world.readLinkState(tank, -1, root)
                    val kmh = root.linearVelocity().dot(root.rotation().rotate(Vec3d.UNIT_Z)) * 3.6
                    if (kmh > peakFwdKmh) peakFwdKmh = kmh
                }
                val avgMcTickMs = (totalNativeNanos / 1e6) / totalTicks
                val avgSubstepMs = avgMcTickMs / 3.0
                println(String.format("[2. 4秒全油门加速 & 性能] z=%.2f m, peakSpeed=%.2f km/h (gear=%d), avg_substep=%.3f ms, avg_mc_tick(3x60Hz)=%.3f ms",
                    root.posZ, peakFwdKmh, tx.currentGear, avgSubstepMs, avgMcTickMs))
                assertTrue(peakFwdKmh > 18.0, "$name 4秒加速过慢: $peakFwdKmh km/h")

                // 3) 刹车停止并倒车 3.0 秒 (60 MC ticks)
                for (t in 0 until 20) {
                    world.configureFrictionGroup(tank, FrictionGroupConfig(1, 0.0, 360_000.0, 1.05, 1.28, true))
                    world.configureFrictionGroup(tank, FrictionGroupConfig(2, 0.0, 360_000.0, 1.05, 1.28, true))
                    world.stepBatch(1.0 / 60.0, 3)
                }
                var peakRevKmh = 0.0
                for (t in 0 until 60) {
                    world.readLinkState(tank, -1, root)
                    val vFwd = root.linearVelocity().dot(root.rotation().rotate(Vec3d.UNIT_Z))
                    val out = tx.step(-1.0, 0.0, false, vFwd, massKg, true, 0.05)
                    world.configureFrictionGroup(tank, FrictionGroupConfig(1, out.leftTargetSpeedMs, out.leftMaxDriveForceN, 1.05, 1.28, false))
                    world.configureFrictionGroup(tank, FrictionGroupConfig(2, out.rightTargetSpeedMs, out.rightMaxDriveForceN, 1.05, 1.28, false))
                    world.stepBatch(1.0 / 60.0, 3)
                    world.readLinkState(tank, -1, root)
                    val kmh = -root.linearVelocity().dot(root.rotation().rotate(Vec3d.UNIT_Z)) * 3.6
                    if (kmh > peakRevKmh) peakRevKmh = kmh
                }
                println(String.format("[3. 倒车实测] peakReverse=%.2f km/h (configMax=%.1f km/h)", peakRevKmh, maxRevKmh))
                if (name == "t72b3") {
                    assertTrue(peakRevKmh in 3.0..9.0, "T-72B3 俄系低速倒车应在 ~7.2 km/h 附近，实测=$peakRevKmh")
                } else {
                    assertTrue(peakRevKmh > 12.0, "M1A2 高速倒车应明显快于 T-72B3，实测=$peakRevKmh")
                }

                // 4) 先刹停再测原地双流中心转向 1.5 秒 (30 MC ticks，使用变速箱速度感知双流输出)
                for (t in 0 until 20) {
                    world.configureFrictionGroup(tank, FrictionGroupConfig(1, 0.0, 380_000.0, 1.05, 1.28, true))
                    world.configureFrictionGroup(tank, FrictionGroupConfig(2, 0.0, 380_000.0, 1.05, 1.28, true))
                    world.stepBatch(1.0 / 60.0, 3)
                }
                world.readLinkState(tank, -1, root)
                val yawBefore = atan2(root.rotation().rotate(Vec3d.UNIT_Z).x, root.rotation().rotate(Vec3d.UNIT_Z).z)
                for (t in 0 until 30) {
                    world.readLinkState(tank, -1, root)
                    val vFwd = root.linearVelocity().dot(root.rotation().rotate(Vec3d.UNIT_Z))
                    val out = tx.step(0.0, 1.0, false, vFwd, massKg, true, 0.05)
                    world.configureFrictionGroup(tank, FrictionGroupConfig(1, out.leftTargetSpeedMs, out.leftMaxDriveForceN, 1.10, 1.25, false))
                    world.configureFrictionGroup(tank, FrictionGroupConfig(2, out.rightTargetSpeedMs, out.rightMaxDriveForceN, 1.10, 1.25, false))
                    world.stepBatch(1.0 / 60.0, 3)
                }
                world.readLinkState(tank, -1, root)
                val yawAfter = atan2(root.rotation().rotate(Vec3d.UNIT_Z).x, root.rotation().rotate(Vec3d.UNIT_Z).z)
                val turnDeg = Math.toDegrees(abs(yawAfter - yawBefore))
                println(String.format("[4. 原地双流中心转向 1.5s] 偏航转角=%.1f deg (%.1f deg/s)", turnDeg, turnDeg / 1.5))
                assertTrue(turnDeg > 15.0, "原地中心转向应有效旋转，实测=$turnDeg deg")

                // 5) 炮塔伺服转向 + 主炮开火真实后坐力冲量
                val turretLink = wheelCount
                val barrelLink = wheelCount + 1
                world.readLinkState(tank, turretLink, link)
                val turretStartDeg = Math.toDegrees(link.jointCoord)
                val targetTurretDeg = turretStartDeg + 35.0
                world.setRevoluteServo(tank, turretLink, Math.toRadians(targetTurretDeg), 0.0, 180_000.0, 24_000.0, 220_000.0)
                for (t in 0 until 35) world.stepBatch(1.0 / 60.0, 3)
                world.readLinkState(tank, turretLink, link)
                val turretEndDeg = Math.toDegrees(link.jointCoord)
                val turretDeltaDeg = turretEndDeg - turretStartDeg

                world.readLinkState(tank, -1, root)
                val angBefore = root.angularVelocity()
                val recoilImp = WeaponRecoilFormula.computeImpulseVectorWorld(
                    WeaponRecoilSpec(recoilFactor = if (name == "t72b3") 1.15 else 1.0, caliberMm = if (name == "t72b3") 125.0 else 120.0),
                    root.rotation().rotate(Vec3d.UNIT_Z),
                )
                world.applyPointImpulse(tank, barrelLink, recoilImp, root.position() + Vec3d(0.0, 1.1, 3.0))
                val stRecoil = world.stepBatch(1.0 / 60.0, 3)
                world.readLinkState(tank, -1, root)
                val angDelta = (root.angularVelocity() - angBefore).length()
                println(String.format("[5. 炮塔与主炮后坐] turretDelta=+%.1f deg (%.1f -> %.1f deg), recoilImpulse=%.0f N·s, hullAngVelDelta=%.4f rad/s, quarantined=%d",
                    turretDeltaDeg, turretStartDeg, turretEndDeg, recoilImp.length(), angDelta, stRecoil.quarantinedCount))
                assertEquals(0, stRecoil.quarantinedCount)
                assertTrue(turretDeltaDeg > 20.0 && angDelta > 1e-3)
            }

            // --- 工况 2: 1 格高台阶三档静态建坡爬坡 + 4 格高墙防蹭翻 ---
            provider.createWorld(PhysicsWorldConfig(name = "ramp_$name", workerThreads = 4, solverIterations = 4)).use { world ->
                // 用 SpeedTierRampPlanner 生成真实 1 格高台阶静态斜坡（z >= 10 抬高 1 格）
                val planner = SpeedTierRampPlanner()
                val sampler = SurfaceHeightSampler { _, bz, _ ->
                    when {
                        bz >= 24 -> 4.0 // 4 格垂直高墙
                        bz >= 10 -> 1.0 // 1 格台阶
                        else -> 0.0
                    }
                }
                // 铺设底面与 4 格墙 + 建坡网格
                world.createStaticBox(Vec3d(0.0, -1.0, 0.0), Vec3d(80.0, 1.0, 80.0), 1.0)
                world.createStaticBox(Vec3d(0.0, 2.0, 24.5), Vec3d(15.0, 2.0, 0.5), 1.0)
                val rampMesh = planner.planIfDirty(0.0, 0.0, 10.0, 25.0, sampler, forceRebuild = true)!!
                world.createStaticMesh(rampMesh, Transformd.IDENTITY, 1.0)
                world.createStaticBox(Vec3d(0.0, 0.5, 17.0), Vec3d(15.0, 0.5, 7.0), 1.0)

                val (tank, _, cfgJson) = buildTankFromEsVehicleJson(world, jsonPath, Vec3d(0.0, 0.0, 0.0))
                val comY = cfgJson.getAsJsonObject("chassis").getAsJsonArray("com_offset")[1].asDouble
                val root = LinkPoseState()

                for (t in 0 until 15) world.stepBatch(1.0 / 60.0, 3)
                world.configureFrictionGroup(tank, FrictionGroupConfig(1, 9.0, 280_000.0, 1.05, 1.25, false))
                world.configureFrictionGroup(tank, FrictionGroupConfig(2, 9.0, 280_000.0, 1.05, 1.25, false))

                var maxZ = 0.0
                var maxEntityY = 0.0
                var climbedOneBlock = false
                for (t in 0 until 140) {
                    world.stepBatch(1.0 / 60.0, 3)
                    world.readLinkState(tank, -1, root)
                    val ey = root.posY - comY
                    if (root.posZ > maxZ) maxZ = root.posZ
                    if (ey > maxEntityY) maxEntityY = ey
                    if (root.posZ > 12.5 && ey > 0.75) climbedOneBlock = true
                }
                println(String.format("[6. 爬1格坡 & 撞4格垂直墙] climbed1Block=%s, maxZ=%.2f m (墙在 z=24), maxEntityY=%.2f m",
                    climbedOneBlock, maxZ, maxEntityY))
                assertTrue(climbedOneBlock, "$name 应顺畅爬上 1 格台阶静态坡")
                assertTrue(maxZ < 24.5, "$name 绝不可翻越 4 格垂直高墙 (maxZ=$maxZ)")
                assertTrue(maxEntityY < 2.3, "$name 撞墙时绝不可垂直蹭墙起飞 (maxEntityY=$maxEntityY)")
            }
        }
    }
}
