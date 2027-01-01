package cn.solarmoon.spark_core.physics.rapier

import cn.solarmoon.spark_core.physics.api.*
import cn.solarmoon.spark_core.physics.backend.rapier.RapierBackendProvider
import cn.solarmoon.spark_core.physics.backend.rapier.RapierNativeLoader
import cn.solarmoon.spark_core.physics.spi.PhysicsWorldConfig
import cn.solarmoon.spark_core.physics.vehicle.dynamics.GroundDynamicsControl
import cn.solarmoon.spark_core.physics.vehicle.ramp.*
import cn.solarmoon.spark_core.physics.vehicle.transmission.GearRatioSpec
import cn.solarmoon.spark_core.physics.vehicle.transmission.GroundTransmission
import cn.solarmoon.spark_core.physics.vehicle.transmission.GroundTransmissionConfig
import cn.solarmoon.spark_core.physics.vehicle.transmission.TrackedDriveOutput
import com.google.gson.JsonObject
import com.google.gson.JsonParser
import org.junit.jupiter.api.Assertions.*
import org.junit.jupiter.api.Assumptions.assumeTrue
import org.junit.jupiter.api.Test
import java.nio.file.Files
import java.nio.file.Path
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min

/**
 * 对齐 SuperbWarfare 原版建坡与爬坡性能的真机 Rapier JNI 严苛专项验收测试：
 * 1. 三档速度梯度静态建坡（0/<15/15~40/>40 -> 1/1/2/3 格底边，2 格递减至 1 格，>2 格高墙不建坡）
 *    + 拱门顶部净空保护 + 悬空桥底保护 + 4×4 静态瓦片缓存零重建；
 * 2. 连续 1 格高 2 格底边缓坡夹 1 格宽平台（4 级连续缓坡）：前进爬坡不掉速、不卡死、最终越顶不离坡起飞；
 * 3. 同一连续缓坡从顶倒车下坡至最底一阶及水平地板：履带尾部有持续动力不卡死、不发生尾部异常弹跳；
 * 4. 固定地形和移动窗口分别验证 3 格、4 格直墙阻挡，移动窗口还要求炮管实际撞墙。
 */
class SbwAlignedClimbAndRampTest {

    private fun installStaticTerrain(world: SparkPhysicsBackendWorld, plan: TerrainMeshPlan, tiled: Boolean) {
        if (tiled) {
            for ((key, tile) in plan.tiles) {
                world.createStaticMesh(tile.toSparkTriMesh(), key.originTransform(), 1.0)
            }
        } else {
            world.createStaticMesh(plan.toSparkTriMesh(), Transformd.IDENTITY, 1.0)
        }
    }

    // Preserve the static benchmarks' original gains and inputs. The moving route uses the addon's servos.
    private fun holdTurret(world: SparkPhysicsBackendWorld, tank: Long, wheelCount: Int, moving: Boolean) {
        if (moving) {
            world.setRevoluteServo(tank, wheelCount, 0.0, 0.0, 180_000.0, 24_000.0, 220_000.0)
            world.setRevoluteServo(tank, wheelCount + 1, 0.0, 0.0, 120_000.0, 16_000.0, 140_000.0)
        } else {
            world.setRevoluteServo(tank, wheelCount, 0.0, 0.0, 260_000.0, 22_000.0, 160_000.0)
            world.setRevoluteServo(tank, wheelCount + 1, 0.0, 0.0, 65_000.0, 6_000.0, 48_000.0)
        }
    }

    private fun drive(world: SparkPhysicsBackendWorld, tank: Long, out: TrackedDriveOutput, mu: Double, moving: Boolean) {
        world.configureFrictionGroup(tank, FrictionGroupConfig(
            1, out.leftTargetSpeedMs, out.leftMaxDriveForceN, mu, 1.32, out.braking,
            if (moving) out.leftSteadySpeedMs else 0.0,
        ))
        world.configureFrictionGroup(tank, FrictionGroupConfig(
            2, out.rightTargetSpeedMs, out.rightMaxDriveForceN, mu, 1.32, out.braking,
            if (moving) out.rightSteadySpeedMs else 0.0,
        ))
    }

    private fun buildTankFromJson(
        world: SparkPhysicsBackendWorld,
        jsonPath: Path,
        spawnPos: Vec3d,
        beltContact: Boolean = false,
    ): Triple<Long, Int, JsonObject> {
        val root = JsonParser.parseString(Files.readString(jsonPath)).asJsonObject
        val ch = root.getAsJsonObject("chassis")
        val comArr = ch.getAsJsonArray("com_offset")
        val com = Vec3d(comArr[0].asDouble, comArr[1].asDouble, comArr[2].asDouble)
        val massKg = ch.get("mass_kg").asDouble
        val inertiaArr = ch.getAsJsonArray("inertia_diag")
        val inertia = Vec3d(inertiaArr[0].asDouble, inertiaArr[1].asDouble, inertiaArr[2].asDouble)

        val baseShape: SparkShape = if (ch.has("hull_convex_points")) {
            val convexArr = ch.getAsJsonArray("hull_convex_points")
            val pts = DoubleArray(convexArr.size() * 3)
            for (i in 0 until convexArr.size()) {
                val p = convexArr[i].asJsonArray
                pts[i * 3] = p[0].asDouble - com.x
                pts[i * 3 + 1] = p[1].asDouble - com.y
                pts[i * 3 + 2] = p[2].asDouble - com.z
            }
            SparkShape.ConvexHull(pts)
        } else {
            val he = ch.getAsJsonArray("half_extents")
            SparkShape.Box(Vec3d(he[0].asDouble, he[1].asDouble, he[2].asDouble))
        }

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
            val radius = w.get("radius").asDouble
            val contactRadius = if (beltContact) {
                max(radius, center.y - root.getAsJsonObject("track_belt").get("ground_contact_y_m").asDouble)
            } else radius
            links.add(
                MultiBodyLinkSpec(
                    name = w.get("id").asString,
                    parentIndex = -1,
                    jointKind = MultiBodyJointKind.PRISMATIC,
                    localAnchorOnParent = center - com,
                    localAnchorOnChild = Vec3d.ZERO,
                    jointAxis = Vec3d.UNIT_Y,
                    massKg = 280.0,
                    shape = SparkShape.Sphere(contactRadius),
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
                friction = 0.05,
                lowerLimit = Math.toRadians(tur.get("pitch_min_deg").asDouble),
                upperLimit = Math.toRadians(tur.get("pitch_max_deg").asDouble),
                springDamping = 900.0,
                armature = 45.0,
                collisionGroup = 0x0004,
                collisionMask = 0xFFFA,
            )
        )

        // 同步接入前诱导轮与后主动轮作为刚性履带驱动轮，还原真实倾斜前段履带爬 2:1 陡坡能力
        val tb = root.getAsJsonObject("track_belt")
        for ((key, gid) in listOf("left_fixed_rollers" to 1, "right_fixed_rollers" to 2)) {
            if (tb != null && tb.has(key)) {
                for (el in tb.getAsJsonArray(key)) {
                    val r = el.asJsonObject
                    val c = r.getAsJsonArray("center")
                    val center = Vec3d(c[0].asDouble, c[1].asDouble, c[2].asDouble)
                    links.add(
                        MultiBodyLinkSpec(
                            name = "fixed_drive_${r.get("bone").asString}",
                            parentIndex = -1,
                            jointKind = MultiBodyJointKind.FIXED,
                            localAnchorOnParent = center - com,
                            localAnchorOnChild = Vec3d.ZERO,
                            jointAxis = Vec3d.UNIT_Y,
                            massKg = 180.0,
                            shape = SparkShape.Sphere(max(0.18, r.get("radius").asDouble)),
                            friction = 1.0,
                            restitution = 0.0,
                            collisionGroup = 0x0002,
                            collisionMask = 0xFFFD,
                            frictionGroupId = gid,
                            driveEnabled = true,
                        )
                    )
                }
            }
        }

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
        world.upsertWeightedRow(handle, WeightedRowSpec(1, leftIdx.toIntArray(), DoubleArray(leftIdx.size) { 1.0 }, 0.0, -350_000.0, 350_000.0, 0.25, 1e-4))
        world.upsertWeightedRow(handle, WeightedRowSpec(2, rightIdx.toIntArray(), DoubleArray(rightIdx.size) { 1.0 }, 0.0, -350_000.0, 350_000.0, 0.25, 1e-4))
        return Triple(handle, wheelCount, root)
    }

    private fun createTransmissionForJson(cfgJson: JsonObject): GroundTransmission {
        val txJson = cfgJson.getAsJsonObject("transmission")
        val massKg = cfgJson.getAsJsonObject("chassis").get("mass_kg").asDouble
        val maxFwdKmh = txJson.get("max_forward_speed_kmh").asDouble
        val maxRevKmh = txJson.get("max_reverse_speed_kmh").asDouble
        val pivotSpeed = if (massKg <= 50_000.0) 2.0 else 2.2
        return GroundTransmission(
            GroundTransmissionConfig(
                ratedPowerKw = txJson.get("engine_power_kw").asDouble,
                dualFlowPivotTurn = true,
                maxTurnDifferentialSpeedMs = pivotSpeed,
                forwardGears = listOf(
                    GearRatioSpec(1, maxFwdKmh * 0.21, 4.90),
                    GearRatioSpec(2, maxFwdKmh * 0.36, 3.35),
                    GearRatioSpec(3, maxFwdKmh * 0.54, 2.32),
                    GearRatioSpec(4, maxFwdKmh * 0.72, 1.65),
                    GearRatioSpec(5, maxFwdKmh * 0.87, 1.20),
                    GearRatioSpec(6, maxFwdKmh, 0.88),
                ),
                reverseGears = if (maxRevKmh <= 12.0) listOf(GearRatioSpec(-1, maxRevKmh, 6.20))
                else listOf(GearRatioSpec(-1, maxRevKmh * 0.48, 3.80), GearRatioSpec(-2, maxRevKmh, 1.90)),
            )
        )
    }

    @Test
    fun testSbwSpeedGradedStaticRampGeometryHeadroomBridgeAndTileReuse() {
        val terrain = CompiledTerrain()
        // 1. 精确校验三档速度梯度：0/15/40 km/h -> 1/2/3 格底边；半格台阶（0.5 m）最长底边同样设为 3 格（1/2/3 格）；2 格高递减至 1 格
        assertEquals(1.0, terrain.targetRunFor(1.0, 0), 1e-6)
        assertEquals(2.0, terrain.targetRunFor(1.0, 1), 1e-6)
        assertEquals(3.0, terrain.targetRunFor(1.0, 2), 1e-6)
        assertEquals(1.0, terrain.targetRunFor(0.5, 0), 1e-6)
        assertEquals(2.0, terrain.targetRunFor(0.5, 1), 1e-6)
        assertEquals(3.0, terrain.targetRunFor(0.5, 2), 1e-6)
        assertEquals(1.0, terrain.targetRunFor(0.125, 0), 1e-6, "1 层 EsTerrin(0.125m) 应整格对齐 1.0 m 无缝衔接")
        assertEquals(1.0, terrain.targetRunFor(0.125, 1), 1e-6, "1 层 EsTerrin(0.125m) 中速档不拖长尾且整格对齐")
        assertEquals(1.0, terrain.targetRunFor(0.125, 2), 1e-6, "1 层 EsTerrin(0.125m) 高速档不拖出 3 格长坡且整格对齐")
        assertEquals(1.0, terrain.targetRunFor(0.25, 0), 1e-6)
        assertEquals(2.0, terrain.targetRunFor(0.25, 1), 1e-6)
        assertEquals(2.0, terrain.targetRunFor(0.25, 2), 1e-6)
        assertEquals(1.0, terrain.targetRunFor(0.375, 0), 1e-6)
        assertEquals(2.0, terrain.targetRunFor(0.375, 1), 1e-6)
        assertEquals(3.0, terrain.targetRunFor(0.375, 2), 1e-6)
        val prodMinRunTerrain = terrain.copy(minRunM = 0.5)
        assertTrue(prodMinRunTerrain.acceptsRun(0.125, 0.25), "生产配置 MinRun=0.5 绝不可误杀 0.125m 低层短坡")
        assertTrue(prodMinRunTerrain.acceptsRun(0.25, 0.50), "生产配置 MinRun=0.5 应接受 0.25m 浅沟半格对分坡")
        assertEquals(1.0, terrain.targetRunFor(2.0, 0), 1e-6)
        assertEquals(1.0, terrain.targetRunFor(2.0, 1), 1e-6)
        assertEquals(1.0, terrain.targetRunFor(2.0, 2), 1e-6)
        assertFalse(terrain.allowsStepRise(0.0, 3.0), "3 格垂直墙禁止建坡")
        assertFalse(terrain.allowsStepRise(0.0, 4.0), "4 格垂直墙禁止建坡")

        // 1b. 半格台阶（0.5 m 高差）高速档实测生成最长 3.0 格底边缓坡面板
        val halfStepBoxes = ArrayList<TerrainBox>()
        for (x in -3..3) {
            for (z in -4..6) {
                val topY = if (z >= 2) 0.5 else 0.0
                halfStepBoxes.add(TerrainBox(x.toDouble(), -1.0, z.toDouble(), x + 1.0, topY, z + 1.0))
            }
        }
        val halfStepHighSpeedPlan = TrackedTerrainMeshPlanner.build(
            boxes = halfStepBoxes,
            terrain = terrain,
            originX = -4.0, originY = -2.0, originZ = -5.0,
            contentHash = 99L,
            region = TerrainBox(-4.0, -2.0, -5.0, 5.0, 4.0, 8.0),
            rampGate = RampGate.worldForSpeedBand(2),
        )
        val halfStepPanels = halfStepHighSpeedPlan.panels.filter { it.floorY <= 0.01 && it.highest > 0.01 }
        assertTrue(halfStepPanels.isNotEmpty(), "半格台阶应生成连贯区域坡面")
        val halfStepMinZ = halfStepPanels.minOf { it.z0 }
        val halfStepMaxZ = halfStepPanels.maxOf { it.z1 }
        assertEquals(3.0, halfStepMaxZ - halfStepMinZ, 0.05, "高速档半格台阶建坡底边长度必须为 3 格 (z=-1..2)")
        val halfStepTopY = halfStepPanels.maxOf { it.highest }
        assertEquals(0.5, halfStepTopY, 1e-4, "半格台阶坡顶高度应精确贴合 0.5 m")

        // 2. 速度滞回档位判定（15 / 11.5 km/h 与 40 / 34 km/h）
        assertEquals(0, RampGate.speedBandFor(10.0 / 3.6, 0))
        assertEquals(1, RampGate.speedBandFor(16.0 / 3.6, 0))
        assertEquals(1, RampGate.speedBandFor(13.0 / 3.6, 1), "13 km/h 在滞回带内应保持 1 档不抖动")
        assertEquals(0, RampGate.speedBandFor(10.0 / 3.6, 1))
        assertEquals(2, RampGate.speedBandFor(42.0 / 3.6, 1))
        assertEquals(2, RampGate.speedBandFor(36.0 / 3.6, 2), "36 km/h 在滞回带内应保持 2 档不抖动")
        assertEquals(1, RampGate.speedBandFor(32.0 / 3.6, 2))

        // 3. 顶部零净空拱门/天花板保护 + 悬空桥底保护
        val boxes = ArrayList<TerrainBox>()
        for (x in -3..3) {
            for (z in -4..6) {
                boxes.add(TerrainBox(x.toDouble(), -1.0, z.toDouble(), x + 1.0, 0.0, z + 1.0))
            }
        }
        // 在 z = 2 放置 1 格高台阶，并在 y = 1.0..2.0 上方紧贴一层天花板（零净空 -> 应被 MIN_RAMP_HEADROOM_M=0.45 拦住不建穿顶坡）
        for (x in -3..3) {
            boxes.add(TerrainBox(x.toDouble(), 0.0, 2.0, x + 1.0, 1.0, 3.0))
            boxes.add(TerrainBox(x.toDouble(), 1.0, 0.0, x + 1.0, 2.0, 2.0)) // 天花板紧贴 y=1.0
        }
        val lowCeilingPlan = TrackedTerrainMeshPlanner.build(
            boxes = boxes,
            terrain = terrain,
            originX = -4.0, originY = -2.0, originZ = -5.0,
            contentHash = 1L,
            region = TerrainBox(-4.0, -2.0, -5.0, 5.0, 5.0, 8.0),
            rampGate = RampGate.worldForSpeedBand(1),
        )
        val lowCeilingPanelsUnderRoof = lowCeilingPlan.panels.filter { it.floorY <= 0.01 && it.z0 < 2.0 - 1e-4 }
        assertEquals(0, lowCeilingPanelsUnderRoof.size, "零净空天花板正下方（z < 2）绝不可生成穿顶斜坡")

        // 4. 悬空桥（底部 y=0.6 > MAX_RISER_UNDER_GAP_M=0.25）下方绝不生成穿桥坡
        val bridgeBoxes = ArrayList<TerrainBox>()
        for (x in -2..2) {
            for (z in -2..4) {
                bridgeBoxes.add(TerrainBox(x.toDouble(), -1.0, z.toDouble(), x + 1.0, 0.0, z + 1.0))
            }
            bridgeBoxes.add(TerrainBox(x.toDouble(), 0.6, 2.0, x + 1.0, 1.0, 3.0)) // 悬空 0.6m 桥板
        }
        val bridgePlan = TrackedTerrainMeshPlanner.build(
            boxes = bridgeBoxes,
            terrain = terrain,
            originX = -3.0, originY = -2.0, originZ = -3.0,
            contentHash = 2L,
            region = TerrainBox(-3.0, -2.0, -3.0, 4.0, 4.0, 5.0),
            rampGate = RampGate.worldForSpeedBand(1),
        )
        assertEquals(0, bridgePlan.panels.size, "悬空桥板（离地 0.6m）不应从地面建穿桥斜坡")

        // 5. 4×4 瓦片 LRU 静态缓存复用验证
        val tileCache = TrackedTerrainTiles.Cache()
        val stepBoxes = ArrayList<TerrainBox>()
        for (x in -4..4) {
            for (z in -4..8) {
                val topY = if (z >= 2) 1.0 else 0.0
                stepBoxes.add(TerrainBox(x.toDouble(), -1.0, z.toDouble(), x + 1.0, topY, z + 1.0))
            }
        }
        val planA = TrackedTerrainMeshPlanner.build(stepBoxes, terrain, -5.0, -2.0, -5.0, 10L,
            TerrainBox(-5.0, -2.0, -5.0, 6.0, 4.0, 10.0), RampGate.worldForSpeedBand(1))
        val tilesA = planA.splitTiles(tileCache)
        val tilesB = planA.splitTiles(tileCache)
        assertTrue(tilesA.isNotEmpty())
        assertTrue(planA.panels.isNotEmpty(), "1 格开阔台阶应生成连续区域坡面")
        for ((k, tileA) in tilesA) {
            assertSame(tileA, tilesB[k], "同地形同速度档 4×4 瓦片应直接命中 LRU 静态缓存零重分配")
        }
    }

    @Test
    fun testContinuousTerracedRampClimbReverseAndVerticalWallRejection() = verifyContinuousTerracedRampClimbReverseAndVerticalWallRejection(false)

    @Test
    fun testTiledContinuousTerracedRampClimbReverseAndVerticalWallRejection() = verifyContinuousTerracedRampClimbReverseAndVerticalWallRejection(true)

    @Test
    fun testMovingContinuousTerracedRampClimbReverseAndVerticalWallRejection() =
        verifyContinuousTerracedRampClimbReverseAndVerticalWallRejection(tiled = true, movingWindow = true)

    private fun verifyContinuousTerracedRampClimbReverseAndVerticalWallRejection(
        tiled: Boolean, movingWindow: Boolean = false,
    ) {
        assumeTrue(RapierNativeLoader.isAvailable(), "未提供 spark_rapier 原生库")
        val provider = RapierBackendProvider()
        val vehiclesDir = Path.of(System.getProperty("user.home"), "EsVehicle/src/main/resources/data/es_vehicle/ywzj_physic_rebuild/vehicles")

        // 构造用户历史最严苛地形：
        // - z in [-12, 11]: 平地 y = 0（起步加速区）
        // - 连续 4 级“1 格高、2 格底边缓坡 + 1 格宽平台”（每级跨度 3 格：2 格缓坡引坡 + 1 格平台）：
        //   level 1 (y=1): z = 12..14
        //   level 2 (y=2): z = 15..17
        //   level 3 (y=3): z = 18..20
        //   level 4 (y=4): z = 21..33（坡顶平台）
        // - z >= 34: 8 格高（比坡顶高出 4 格的垂直高墙，y = 8）！
        val allBoxes = ArrayList<TerrainBox>()
        fun terrainHeight(bz: Int): Double = when {
            bz >= 34 -> 8.0 // 4 格高垂直墙（相对于 y=4 坡顶）
            bz >= 21 -> 4.0
            bz >= 18 -> 3.0
            bz >= 15 -> 2.0
            bz >= 12 -> 1.0
            else -> 0.0
        }
        for (x in -14..14) {
            for (z in -12..42) {
                val h = terrainHeight(z)
                if (tiled) {
                    for (y in -2 until h.toInt()) {
                        allBoxes.add(TerrainBox(x.toDouble(), y.toDouble(), z.toDouble(), x + 1.0, y + 1.0, z + 1.0))
                    }
                } else {
                    allBoxes.add(TerrainBox(x.toDouble(), -2.0, z.toDouble(), x + 1.0, h, z + 1.0))
                }
            }
        }
        val terrainPolicy = CompiledTerrain()
        val fullRegion = TerrainBox(-15.0, -3.0, -13.0, 16.0, 12.0, 44.0)
        // 用中速档（15..40 km/h -> 1 格高 2 格底边）生成连续缓坡静态三角网
        val meshPlan = TrackedTerrainMeshPlanner.build(
            boxes = allBoxes,
            terrain = terrainPolicy,
            originX = fullRegion.minX,
            originY = fullRegion.minY,
            originZ = fullRegion.minZ,
            contentHash = 42L,
            region = fullRegion,
            rampGate = RampGate.worldForSpeedBand(1),
        )
        val surface = meshPlan.surface!!
        assertTrue(meshPlan.panels.isNotEmpty(), "连续 4 级缓坡夹 1 格宽平台应生成连贯区域坡面")
        // 核实前瞻查询在中段平台（z=13.5, y=1.0）能识别前方仍在持续上升
        val midAheadRise = surface.aheadTerrainRise(0.0, 1.0, 13.5, 0.0, 1.0)
        assertTrue(midAheadRise > 0.25, "连续缓坡中段 1 格平台前瞻坡度应 > 0.25，实测=$midAheadRise")
        // 核实最终坡顶（z=24.0, y=4.0）前瞻坡度归零（不把前方 4 格垂直墙误认成可爬缓坡）
        val crestAheadRise = surface.aheadTerrainRise(0.0, 4.0, 24.0, 0.0, 1.0)
        assertTrue(crestAheadRise < 0.05, "坡顶平台前瞻上升应接近 0，实测=$crestAheadRise")

        for (name in listOf("m1a2", "t72b3")) {
            val jsonPath = vehiclesDir.resolve("$name.json")
            println("\n================ SBW-ALIGNED CLIMB / REVERSE / WALL TEST: ${name.uppercase()} ================")

            provider.createWorld(PhysicsWorldConfig(name = "sbw_climb_$name", workerThreads = 4, solverIterations = 4)).use { world ->
                if (!movingWindow) installStaticTerrain(world, meshPlan, tiled)
                val (tank, wheelCount, cfgJson) = buildTankFromJson(world, jsonPath, Vec3d(0.0, 0.0, 0.0), beltContact = tiled)
                val moving = if (movingWindow) MovingTerrainFixture(world, tank, allBoxes, cfgJson) else null
                moving?.update(Vec3d(0.0, 1.0, 0.0))
                val tx = createTransmissionForJson(cfgJson)
                val massKg = cfgJson.getAsJsonObject("chassis").get("mass_kg").asDouble
                val inertiaX = cfgJson.getAsJsonObject("chassis").getAsJsonArray("inertia_diag")[0].asDouble
                val comY = cfgJson.getAsJsonObject("chassis").getAsJsonArray("com_offset")[1].asDouble
                val root = LinkPoseState()
                val link = LinkPoseState()

                val halfWheels = wheelCount / 2
                var airborneS = 0.0

                // 静置沉降 0.5 s
                for (t in 0 until 10) world.stepBatch(1.0 / 60.0, 3)

                // --- 阶段 A: 加速爬连续 4 级（1 格高 2 格底边夹 1 格宽平台）缓坡 + 越顶不飞坡 + 撞 4 格垂直墙不蹭翻 ---
                var approachSpeedKmh = 0.0
                var minSlopeSpeedKmh = Double.POSITIVE_INFINITY
                var maxCrestOvershootY = 0.0
                var reachedTop = false
                var maxZ = 0.0
                var maxEntityY = 0.0

                for (t in 0 until 130) { // 6.5 秒：足够加速 + 爬完 4 级连续缓坡 + 越顶 + 全力顶撞 4 格墙 2 秒
                    world.readLinkState(tank, -1, root)
                    val rot = root.rotation()
                    val fwd = rot.rotate(Vec3d.UNIT_Z)
                    val vel = root.linearVelocity()
                    val vFwd = vel.dot(fwd)
                    val slopeSin = fwd.y.coerceIn(-0.85, 0.85)
                    val entityY = root.posY - comY

                    var frontG = false
                    var rearG = false
                    var gCount = 0
                    for (i in 0 until wheelCount) {
                        if (world.readLinkState(tank, i, link) && link.isGrounded) {
                            gCount++
                            val localSlot = i % halfWheels
                            if (localSlot < halfWheels / 2) frontG = true else rearG = true
                        }
                    }
                    airborneS = if (gCount == 0) airborneS + 0.05 else 0.0

                    val current = moving?.update(root.position(), vel) ?: surface
                    val aheadRise = current.aheadTerrainRise(root.posX, entityY, root.posZ, fwd.x, fwd.z)
                    val onSlope = abs(slopeSin) > 0.08 || current.hasNearbyGradeChange(root.posX, entityY, root.posZ, fwd.x, fwd.z, 2.6)
                    val crestUnload = GroundDynamicsControl.shouldCrestUnload(1.0, vFwd, vel.y, frontG, rearG, max(0.0, slopeSin), aheadRise)
                    val out = tx.step(if (crestUnload) 0.0 else 1.0, 0.0, false, vFwd, massKg, true, 0.05, slopeSin, aheadRise, gCount.toDouble() / wheelCount)

                    val longMu = if (onSlope || aheadRise > 0.08) 1.42 else 1.12
                    drive(world, tank, out, longMu, movingWindow)
                    holdTurret(world, tank, wheelCount, movingWindow)

                    val cw = GroundDynamicsControl.computeCrestDamping(
                        massKg, 9.80665, inertiaX, rot, vel, root.angularVelocity(),
                        airborneS, frontG, rearG, onSlope, false, 0.0, aheadRise, max(0.0, slopeSin),
                    )
                    if (cw != null && !cw.isZero) {
                        world.addExternalForceAndTorque(tank, -1, cw.forceWorld, cw.torqueWorld)
                    }

                    val st = world.stepBatch(1.0 / 60.0, 3)
                    assertEquals(0, st.quarantinedCount)

                    world.readLinkState(tank, -1, root)
                    val curEntityY = root.posY - comY
                    val curKmh = root.linearVelocity().dot(root.rotation().rotate(Vec3d.UNIT_Z)) * 3.6
                    if (root.posZ in 8.0..10.5) approachSpeedKmh = max(approachSpeedKmh, curKmh)
                    if (root.posZ in 12.0..20.5) minSlopeSpeedKmh = min(minSlopeSpeedKmh, curKmh)
                    if (root.posZ in 21.0..29.0) {
                        if (curEntityY > 3.65) reachedTop = true
                        maxCrestOvershootY = max(maxCrestOvershootY, curEntityY - 4.0)
                    }
                    if (root.posZ > maxZ) maxZ = root.posZ
                    if (curEntityY > maxEntityY) maxEntityY = curEntityY
                }
                println(String.format(
                    "[A. 连续4级缓坡爬坡 & 越顶 & 撞4格垂直墙] approach=%.1f km/h, minSlopeSpeed=%.1f km/h, reachedTop=%s, crestOvershoot=%.2f m, maxZ=%.2f m (4格墙在 z=34), maxEntityY=%.2f m",
                    approachSpeedKmh, minSlopeSpeedKmh, reachedTop, maxCrestOvershootY, maxZ, maxEntityY
                ))
                assertTrue(reachedTop, "$name 必须顺畅爬上连续 4 级缓坡夹 1 格宽平台")
                assertTrue(minSlopeSpeedKmh > 12.0, "$name 连续缓坡中段不可严重掉速卡死 (minSlopeSpeed=$minSlopeSpeedKmh km/h)")
                assertTrue(maxCrestOvershootY < 0.75, "$name 最终越顶不可严重离坡飞坡 (overshoot=$maxCrestOvershootY m)")
                assertTrue(maxZ < 34.5, "$name 绝不可蹭翻 4 格垂直高墙 (maxZ=$maxZ)")
                assertTrue(maxEntityY < 5.6, "$name 撞 4 格垂直墙绝不可蹭墙抬升翻越 (maxEntityY=$maxEntityY, 顶台=4.0m)")

                // --- 阶段 B: 从坡顶平稳倒车退下连续 4 级缓坡、经过最底一阶并稳稳退回水平地板 ---
                // 将车端正停在坡顶平台 z=24 沉降 0.3s 后，零舵角纯直退下 4 级连续缓坡至最底一阶及水平地板
                val reverseStart = Vec3d(0.0, 4.0 + comY + 0.12, 24.0)
                moving?.update(reverseStart)
                world.teleportMultiBody(tank, Transformd(reverseStart, Quatd.IDENTITY), true)
                world.configureFrictionGroup(tank, FrictionGroupConfig(1, 0.0, 380_000.0, 1.12, 1.32, true))
                world.configureFrictionGroup(tank, FrictionGroupConfig(2, 0.0, 380_000.0, 1.12, 1.32, true))
                for (t in 0 until 6) world.stepBatch(1.0 / 60.0, 3)

                tx.reset()
                var minRevZ = Double.POSITIVE_INFINITY
                var bottomTransitionMinRevSpeedKmh = Double.POSITIVE_INFINITY
                var maxRevUpwardBounceVy = 0.0
                var reachedFloor = false

                for (t in 0 until 320) { // 16.0 秒（兼容 T-72B3 7.2 km/h = 2 m/s 俄系慢倒车退 20 米）
                    world.readLinkState(tank, -1, root)
                    val rot = root.rotation()
                    val fwd = rot.rotate(Vec3d.UNIT_Z)
                    val vel = root.linearVelocity()
                    val vFwd = vel.dot(fwd)
                    val slopeSin = fwd.y.coerceIn(-0.85, 0.85)

                    moving?.update(root.position(), vel)
                    val out = tx.step(-1.0, 0.0, false, vFwd, massKg, true, 0.05, slopeSin, 0.0, 1.0)
                    drive(world, tank, out, 1.35, movingWindow)
                    val st = world.stepBatch(1.0 / 60.0, 3)
                    assertEquals(0, st.quarantinedCount)

                    world.readLinkState(tank, -1, root)
                    val curEntityY = root.posY - comY
                    val revKmh = -root.linearVelocity().dot(root.rotation().rotate(Vec3d.UNIT_Z)) * 3.6
                    if (root.posZ < minRevZ) minRevZ = root.posZ
                    // 重点监测最底一阶到水平地板过渡区（z in 6..13）：是否卡尾失动力或尾部弹跳
                    if (root.posZ in 6.0..13.0) {
                        bottomTransitionMinRevSpeedKmh = min(bottomTransitionMinRevSpeedKmh, revKmh)
                        if (root.linVelY > maxRevUpwardBounceVy) maxRevUpwardBounceVy = root.linVelY
                    }
                    if (root.posZ < 5.0 && abs(curEntityY) < 0.45) {
                        reachedFloor = true
                        break
                    }
                }
                println(String.format(
                    "[B. 连续缓坡倒车至最底一阶与地板] reachedFloor=%s, minRevZ=%.2f m, bottomTransMinRevSpeed=%.2f km/h, maxBounceVy=%.2f m/s",
                    reachedFloor, minRevZ, bottomTransitionMinRevSpeedKmh, maxRevUpwardBounceVy
                ))
                if (moving != null) assertTrue(moving.builds > 1, "$name must cross a window boundary")
                assertTrue(reachedFloor, "$name 应顺畅倒车退回水平地板（不卡尾失动力），minRevZ=$minRevZ")
                assertTrue(bottomTransitionMinRevSpeedKmh > 2.5, "$name 倒车过最底一阶与地板时不可卡死慢蠕 (min=$bottomTransitionMinRevSpeedKmh km/h)")
                assertTrue(maxRevUpwardBounceVy < 2.2, "$name 倒车下坡不可发生异常尾部弹跳 (maxVy=$maxRevUpwardBounceVy m/s)")
            }
        }
    }

    /**
     * 专项验证：2 格高垂直台阶在任意速度档均建立 1 格底边（2:1，63.43°）陡坡且双车均可顺利爬上 2 格高台；
     * 而高台后方 3 格高垂直墙（总高 y=5）绝不建坡、绝不可蹭墙翻越！
     */
    @Test
    fun testTwoBlockHighOneBlockRunSteepRampClimbAndThreeBlockWallRejection() = verifyTwoBlockHighOneBlockRunSteepRampClimbAndThreeBlockWallRejection(false)

    @Test
    fun testTiledTwoBlockHighOneBlockRunSteepRampClimbAndThreeBlockWallRejection() = verifyTwoBlockHighOneBlockRunSteepRampClimbAndThreeBlockWallRejection(true)

    @Test
    fun testMovingTwoBlockHighOneBlockRunSteepRampClimbAndThreeBlockWallRejection() =
        verifyTwoBlockHighOneBlockRunSteepRampClimbAndThreeBlockWallRejection(tiled = true, movingWindow = true)

    private fun verifyTwoBlockHighOneBlockRunSteepRampClimbAndThreeBlockWallRejection(
        tiled: Boolean, movingWindow: Boolean = false,
    ) {
        assumeTrue(RapierNativeLoader.isAvailable(), "未提供 spark_rapier 原生库")
        val provider = RapierBackendProvider()
        val vehiclesDir = Path.of(System.getProperty("user.home"), "EsVehicle/src/main/resources/data/es_vehicle/ywzj_physic_rebuild/vehicles")

        // 构造地形：
        // - z in [-6, 11]: 平地 y = 0.0
        // - z in [12, 25]: 2 格高平台 y = 2.0（z=11..12 处自动生成 1 格底边 2:1 = 63.43° 陡坡！）
        // - z in [26, 34]: 相对高台再抬高 3 格的垂直墙 y = 5.0（超过 maxClimb=2.0，绝不建坡且绝不蹭翻！）
        val boxes = ArrayList<TerrainBox>()
        for (x in -14..14) {
            for (z in -6..34) {
                val h = when {
                    z >= 26 -> 5.0
                    z >= 12 -> 2.0
                    else -> 0.0
                }
                if (tiled) {
                    for (y in -2 until h.toInt()) {
                        boxes.add(TerrainBox(x.toDouble(), y.toDouble(), z.toDouble(), x + 1.0, y + 1.0, z + 1.0))
                    }
                } else {
                    boxes.add(TerrainBox(x.toDouble(), -2.0, z.toDouble(), x + 1.0, h, z + 1.0))
                }
            }
        }
        val region = TerrainBox(-15.0, -3.0, -7.0, 16.0, 9.0, 36.0)
        val policy = CompiledTerrain()
        // 验证 0 / 1 / 2 三档速度在 2 格高台阶处生成的底边均严格为 1.0 格
        for (band in 0..2) {
            val planCheck = TrackedTerrainMeshPlanner.build(
                boxes = boxes, terrain = policy,
                originX = region.minX, originY = region.minY, originZ = region.minZ,
                contentHash = 100L + band, region = region, rampGate = RampGate.worldForSpeedBand(band),
            )
            val steepPanels = planCheck.panels.filter { it.floorY == 0.0 && it.highest >= 1.99 }
            assertTrue(steepPanels.isNotEmpty(), "速度档 $band 应对 2 格高台阶建立 1 格底边陡坡")
            assertTrue(steepPanels.all { it.z0 >= 10.99 && it.z1 <= 12.01 }, "2 格高台阶陡坡底边应严格为 1 格 (z=11..12)")
            val illegalWallPanels = planCheck.panels.filter { it.floorY >= 1.99 && it.highest >= 4.99 }
            assertEquals(0, illegalWallPanels.size, "3 格高垂直墙绝不可建坡")
        }

        val meshPlan = TrackedTerrainMeshPlanner.build(
            boxes = boxes, terrain = policy,
            originX = region.minX, originY = region.minY, originZ = region.minZ,
            contentHash = 200L, region = region, rampGate = RampGate.worldForSpeedBand(0),
        )
        val surface = meshPlan.surface!!

        for (name in listOf("m1a2", "t72b3")) {
            val jsonPath = vehiclesDir.resolve("$name.json")
            println("\n================ 2-BLOCK STEEP RAMP (1-BLOCK RUN, 63.4°) TEST: ${name.uppercase()} ================")
            provider.createWorld(PhysicsWorldConfig(name = "steep2_$name", workerThreads = 4, solverIterations = 4)).use { world ->
                if (!movingWindow) installStaticTerrain(world, meshPlan, tiled)
                val (tank, wheelCount, cfgJson) = buildTankFromJson(world, jsonPath, Vec3d(0.0, 0.0, 5.5), beltContact = tiled)
                val moving = if (movingWindow) MovingTerrainFixture(world, tank, boxes, cfgJson) else null
                moving?.update(Vec3d(0.0, 1.0, 5.5))
                val tx = createTransmissionForJson(cfgJson)
                val massKg = cfgJson.getAsJsonObject("chassis").get("mass_kg").asDouble
                val inertiaX = cfgJson.getAsJsonObject("chassis").getAsJsonArray("inertia_diag")[0].asDouble
                val comY = cfgJson.getAsJsonObject("chassis").getAsJsonArray("com_offset")[1].asDouble
                val root = LinkPoseState()
                val link = LinkPoseState()
                val halfWheels = wheelCount / 2
                var airborneS = 0.0

                for (t in 0 until 8) world.stepBatch(1.0 / 60.0, 3)

                var climbedTwoBlock = false
                var maxZ = 0.0
                var maxRampEntityY = 0.0
                var barrelWallContacts = 0
                var maxWallEntityY = 0.0
                var maxPitchDeg = 0.0
                var flipped = false

                // Keep the original 8 s benchmark. The moving route also needs time for actual wall contact.
                val driveTicks = if (movingWindow) 320 else 160
                for (t in 0 until driveTicks) {
                    world.readLinkState(tank, -1, root)
                    val rot = root.rotation()
                    val fwd = rot.rotate(Vec3d.UNIT_Z)
                    val up = rot.rotate(Vec3d.UNIT_Y)
                    val vel = root.linearVelocity()
                    val vFwd = vel.dot(fwd)
                    val slopeSin = fwd.y.coerceIn(-0.92, 0.92)
                    val entityY = root.posY - comY
                    val pitchDeg = Math.toDegrees(kotlin.math.asin(fwd.y.coerceIn(-1.0, 1.0)))
                    if (pitchDeg > maxPitchDeg) maxPitchDeg = pitchDeg
                    if (up.y < 0.25) flipped = true

                    var frontG = false
                    var rearG = false
                    var gCount = 0
                    for (i in 0 until wheelCount) {
                        if (world.readLinkState(tank, i, link) && link.isGrounded) {
                            gCount++
                            if ((i % halfWheels) < halfWheels / 2) frontG = true else rearG = true
                        }
                    }
                    airborneS = if (gCount == 0) airborneS + 0.05 else 0.0

                    val current = moving?.update(root.position(), vel) ?: surface
                    val aheadRise = current.aheadTerrainRise(root.posX, entityY, root.posZ, fwd.x, fwd.z)
                    val onSlope = abs(slopeSin) > 0.08 || current.hasNearbyGradeChange(root.posX, entityY, root.posZ, fwd.x, fwd.z, 2.6)
                    val crestUnload = GroundDynamicsControl.shouldCrestUnload(1.0, vFwd, vel.y, frontG, rearG, max(0.0, slopeSin), aheadRise)
                    val out = tx.step(if (crestUnload) 0.0 else 1.0, 0.0, false, vFwd, massKg, true, 0.05, slopeSin, aheadRise, gCount.toDouble() / wheelCount)

                    // 照搬 SBW：在 2 格高 1 格底边陡坡（2:1）按正常中低速爬坡（接近坡脚 z=7..13 或陡坡上控速，并验证 2 格登顶不飞坡）
                    val maxGrade = max(abs(slopeSin), aheadRise)
                    val longMu = if (maxGrade > 0.55) 2.40 else if (onSlope || aheadRise > 0.08) 1.55 else 1.12
                    drive(world, tank, out, longMu, movingWindow)
                    holdTurret(world, tank, wheelCount, movingWindow)

                    val cw = GroundDynamicsControl.computeCrestDamping(
                        massKg, 9.80665, inertiaX, rot, vel, root.angularVelocity(),
                        airborneS, frontG, rearG, onSlope, up.y < 0.25, 0.0, aheadRise, max(0.0, slopeSin),
                    )
                    if (cw != null && !cw.isZero) {
                        world.addExternalForceAndTorque(tank, -1, cw.forceWorld, cw.torqueWorld)
                    }

                    val st = world.stepBatch(1.0 / 60.0, 3)
                    assertEquals(0, st.quarantinedCount)

                    world.readLinkState(tank, -1, root)
                    val curEy = root.posY - comY
                    if (root.posZ > maxZ) maxZ = root.posZ
                    if (root.posZ < 19.0) {
                        if (curEy > maxRampEntityY) maxRampEntityY = curEy
                    } else {
                        if (movingWindow && world.readLinkState(tank, wheelCount + 1, link) && link.isGrounded) {
                            barrelWallContacts++
                        }
                        if (curEy > maxWallEntityY) maxWallEntityY = curEy
                    }
                    if (root.posZ > 15.0 && curEy > 1.70) climbedTwoBlock = true
                }
                println(String.format(
                    "[2格高1格底边陡坡实测] climbed2Block=%s, maxPitch=%.1f deg, flipped=%s, maxRampY=%.2f m, maxZ=%.2f m (3格墙在 z=26), maxWallY=%.2f m",
                    climbedTwoBlock, maxPitchDeg, flipped, maxRampEntityY, maxZ, maxWallEntityY
                ))
                if (moving != null) {
                    assertTrue(moving.builds > 1, "$name must cross a window boundary")
                    assertTrue(maxZ > 19.0 && maxWallEntityY > 1.7, "$name must reach the wall observation area")
                    assertTrue(barrelWallContacts > 0, "$name must actually hit the wall")
                    println("$name builds=${moving.builds} barrel contact frames=$barrelWallContacts")
                }
                assertTrue(climbedTwoBlock, "$name 应能顺利爬上 2 格高 1 格底边（2:1）陡坡")
                assertFalse(flipped, "$name 爬 2 格陡坡不可后空翻翻车")
                assertTrue(maxZ < 26.5, "$name 绝不可翻越 3 格垂直高墙 (maxZ=$maxZ)")
                assertTrue(maxWallEntityY < 3.2, "$name 撞 3 格垂直高墙绝不可蹭墙攀升 (maxWallY=$maxWallEntityY, 2格顶台=2.0m)")
            }
        }
    }
}
