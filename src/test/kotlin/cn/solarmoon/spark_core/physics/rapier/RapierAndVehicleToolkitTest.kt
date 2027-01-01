package cn.solarmoon.spark_core.physics.rapier

import cn.solarmoon.spark_core.physics.api.*
import cn.solarmoon.spark_core.physics.backend.rapier.RapierBackendProvider
import cn.solarmoon.spark_core.physics.backend.rapier.RapierNativeLoader
import cn.solarmoon.spark_core.physics.spi.PhysicsWorldConfig
import cn.solarmoon.spark_core.physics.vehicle.align.BedrockBoneObbAligner
import cn.solarmoon.spark_core.physics.vehicle.align.BoneLocalObb
import cn.solarmoon.spark_core.physics.vehicle.belt.EnvelopeTrackBeltSolver
import cn.solarmoon.spark_core.physics.vehicle.belt.TrackWheelNode2D
import cn.solarmoon.spark_core.physics.vehicle.client.SpatialGain
import cn.solarmoon.spark_core.physics.vehicle.client.VehicleRenderSnapshot
import cn.solarmoon.spark_core.physics.vehicle.client.VehicleSnapshotTimeline
import cn.solarmoon.spark_core.physics.vehicle.ramp.RampSpeedTier
import cn.solarmoon.spark_core.physics.vehicle.ramp.SpeedTierRampPlanner
import cn.solarmoon.spark_core.physics.vehicle.ramp.SurfaceHeightSampler
import cn.solarmoon.spark_core.physics.vehicle.recoil.WeaponRecoilFormula
import cn.solarmoon.spark_core.physics.vehicle.recoil.WeaponRecoilSpec
import cn.solarmoon.spark_core.physics.vehicle.suspension.GroundSuspensionProfile
import cn.solarmoon.spark_core.physics.vehicle.suspension.SuspensionMode
import cn.solarmoon.spark_core.physics.vehicle.suspension.WheelSuspensionParams
import cn.solarmoon.spark_core.physics.vehicle.transmission.GearRatioSpec
import cn.solarmoon.spark_core.physics.vehicle.transmission.GroundTransmission
import cn.solarmoon.spark_core.physics.vehicle.transmission.GroundTransmissionConfig
import cn.solarmoon.spark_core.physics.vehicle.turret.TurretArticulationController
import cn.solarmoon.spark_core.physics.vehicle.turret.TurretServoConfig
import org.junit.jupiter.api.Assertions.*
import org.junit.jupiter.api.Assumptions.assumeTrue
import org.junit.jupiter.api.Test
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin

class RapierAndVehicleToolkitTest {

    @Test
    fun testRigidSuspensionForbidsTuningAndIndependentAllowsPerWheelOverride() {
        val rigid = GroundSuspensionProfile(
            mode = SuspensionMode.RIGID,
            defaultParams = WheelSuspensionParams(0.0, 0.0),
            perWheelOverrides = mapOf("wheel_0" to WheelSuspensionParams(90_000.0, 9_000.0)),
        )
        assertTrue(rigid.validate().isNotEmpty(), "硬悬挂存在单轮覆写时应检出校验问题")
        val resolvedRigid = rigid.resolveForWheel("wheel_0")
        assertEquals(0.0, resolvedRigid.stiffnessNm, 1e-6)
        assertEquals(0.0, resolvedRigid.lowerLimitM, 1e-6)

        val independent = GroundSuspensionProfile(
            mode = SuspensionMode.INDEPENDENT_TORSION,
            defaultParams = WheelSuspensionParams(420_000.0, 32_000.0),
            perWheelOverrides = mapOf("wheel_L2" to WheelSuspensionParams(480_000.0, 35_000.0)),
        )
        assertTrue(independent.validate().isEmpty())
        assertEquals(480_000.0, independent.resolveForWheel("wheel_L2").stiffnessNm, 1e-6)
        assertEquals(420_000.0, independent.resolveForWheel("wheel_L3").stiffnessNm, 1e-6)
    }

    @Test
    fun testGroundTransmissionForwardReverseAndPivot() {
        val m1Tx = GroundTransmission(GroundTransmissionConfig(ratedPowerKw = 1119.0))
        val t72Tx = GroundTransmission(
            GroundTransmissionConfig(
                ratedPowerKw = 840.0,
                reverseGears = listOf(GearRatioSpec(-1, 7.2, 6.2)),
            )
        )

        val fwd = m1Tx.step(1.0, 0.0, false, 4.0, 63_000.0, true, 1.0 / 60.0)
        assertTrue(fwd.leftTargetSpeedMs > 3.5 && fwd.rightTargetSpeedMs > 3.5)
        assertTrue(fwd.leftMaxDriveForceN > 40_000.0)

        // T-72B3 低速倒车档严格限制在 ~7.2 km/h (2.0 m/s)
        val revT72 = t72Tx.step(-1.0, 0.0, false, -1.5, 46_000.0, true, 1.0 / 60.0)
        assertTrue(revT72.leftTargetSpeedMs < 0.0 && abs(revT72.leftTargetSpeedMs) <= 2.15)

        // 原地双流中心转向：左右履带反向等速
        val pivot = m1Tx.step(0.0, 1.0, false, 0.0, 63_000.0, true, 1.0 / 60.0)
        assertTrue(pivot.leftTargetSpeedMs * pivot.rightTargetSpeedMs < -0.5)
    }

    @Test
    fun testSpeedTierStaticRampBaseLengthAndMeshContinuity() {
        val planner = SpeedTierRampPlanner()
        assertEquals(1.0, planner.computeRampRun(RampSpeedTier.LOW_OR_STATIC, 1.0), 1e-6)
        assertEquals(2.0, planner.computeRampRun(RampSpeedTier.MEDIUM, 1.0), 1e-6)
        assertEquals(3.0, planner.computeRampRun(RampSpeedTier.HIGH, 1.0), 1e-6)
        // 2 格高台阶退化到 1 格底边；超过 2 格垂直墙不建坡
        assertEquals(1.0, planner.computeRampRun(RampSpeedTier.HIGH, 2.0), 1e-6)
        assertEquals(0.0, planner.computeRampRun(RampSpeedTier.HIGH, 3.0), 1e-6)

        val sampler = SurfaceHeightSampler { _, bz, _ -> if (bz >= 2) 1.0 else 0.0 }
        val mesh = planner.planIfDirty(0.0, 0.0, 0.0, 25.0, sampler, forceRebuild = true)
        assertNotNull(mesh)
        assertTrue(mesh!!.vertices.isNotEmpty() && mesh.indices.isNotEmpty())
        assertEquals(0, mesh.indices.size % 3)
        // 同位置同档位第二次调用零重建（返回 null 复用静态坡）
        assertNull(planner.planIfDirty(0.2, 0.0, 0.2, 25.0, sampler))
    }

    @Test
    fun testTurretStabilizerNoOvershootAndUnblockedReverse() {
        val ctrl = TurretArticulationController(TurretServoConfig())
        var yaw = 0.0
        val dt = 1.0 / 60.0
        val targetAngle = Math.toRadians(25.0)
        // 目标在车体局部 (-sin(yaw), 0, cos(yaw))
        val targetDir = Vec3d(-sin(targetAngle), 0.0, cos(targetAngle))
        for (i in 0 until 80) {
            val cmd = ctrl.step(targetDir, Quatd.IDENTITY, Vec3d.ZERO, yaw, 0.0, dt, true)
            yaw = cmd.yawTargetRad
            assertTrue(yaw <= targetAngle + 1e-5, "不允许转过头超调: yaw=$yaw")
        }
        assertEquals(targetAngle, yaw, 1e-2)

        // 向右被卡在 25° 而玩家持续瞄准 60° -> 判定受阻后，往左侧 5° 未受阻方向应立刻自由响应
        val blockedDir = Vec3d(-sin(Math.toRadians(60.0)), 0.0, cos(Math.toRadians(60.0)))
        var cmdBlocked = ctrl.step(blockedDir, Quatd.IDENTITY, Vec3d.ZERO, targetAngle, 0.0, dt, true)
        for (i in 0 until 20) {
            cmdBlocked = ctrl.step(blockedDir, Quatd.IDENTITY, Vec3d.ZERO, targetAngle, 0.0, dt, true)
        }
        assertEquals(1, cmdBlocked.yawBlockedDir)

        val reverseDir = Vec3d(-sin(Math.toRadians(5.0)), 0.0, cos(Math.toRadians(5.0)))
        val cmdReverse = ctrl.step(reverseDir, Quatd.IDENTITY, Vec3d.ZERO, targetAngle, 0.0, dt, true)
        assertTrue(cmdReverse.yawTargetRad < targetAngle, "向未受阻反方向必须立刻自由旋转")
    }

    @Test
    fun testRecoilFormulaAndEnvelopeTrackBeltArcLengthConservation() {
        val recoil = WeaponRecoilFormula.computeImpulseVectorWorld(
            spec = WeaponRecoilSpec(recoilFactor = 1.0, caliberMm = 120.0, muzzleVelocityMs = 1650.0),
            fireDirectionWorld = Vec3d(0.0, 0.0, 1.0),
        )
        assertTrue(recoil.z < -15_000.0, "120mm 主炮后坐力冲量应显著向后: $recoil")

        val restWheels = listOf(
            TrackWheelNode2D(3.19, 0.95, 0.36),
            TrackWheelNode2D(2.24, 0.43, 0.32),
            TrackWheelNode2D(1.22, 0.43, 0.32),
            TrackWheelNode2D(0.42, 0.43, 0.32),
            TrackWheelNode2D(-0.40, 0.43, 0.32),
            TrackWheelNode2D(-1.16, 0.43, 0.32),
            TrackWheelNode2D(-1.96, 0.43, 0.32),
            TrackWheelNode2D(-2.72, 0.43, 0.32),
            TrackWheelNode2D(-3.64, 1.00, 0.40),
        )
        // 先求静息总弧长 L_0
        val initSolver = EnvelopeTrackBeltSolver(restTotalLengthM = 16.5)
        val restSamples = initSolver.solveClosedEnvelope(restWheels)
        assertTrue(restSamples.size >= 16)
        val restL0 = restSamples.last().arcS
        val solver = EnvelopeTrackBeltSolver(restTotalLengthM = restL0)

        // 模拟前 3 个负重轮上抬压缩 0.22m
        val compressedWheels = restWheels.mapIndexed { i, w ->
            when (i) {
                1 -> w.copy(y = w.y + 0.22)
                2 -> w.copy(y = w.y + 0.16)
                3 -> w.copy(y = w.y + 0.08)
                else -> w
            }
        }
        val solved = solver.solveClosedEnvelope(compressedWheels)
        val newLength = solved.last().arcS
        val driftRatio = abs(newLength - restL0) / restL0
        assertTrue(driftRatio < 0.015, "连续包络履带总弧长守恒误差应 < 1.5%，实测=${driftRatio * 100}%")

        // OBB 对齐 + 客户端插值 + 空间音频校验
        val (barrelTf, muzzleTf) = BedrockBoneObbAligner.computeBarrelAndMuzzleTransform(
            hullWorld = Transformd(Vec3d(10.0, 64.0, 20.0), Quatd.IDENTITY),
            turretPivotInHull = Vec3d(0.0, 1.5, 0.0),
            turretYawRad = Math.PI / 2.0,
            barrelPivotInTurret = Vec3d(0.0, 0.2, 0.8),
            barrelPitchRad = 0.0,
            muzzleOffsetInBarrel = Vec3d(0.0, 0.0, 5.2),
        )
        assertTrue(muzzleTf.position.x > 15.5)
        assertNotNull(BedrockBoneObbAligner.alignObb(BoneLocalObb("barrel", Vec3d(0.0, 0.0, 2.5), Vec3d(0.15, 0.15, 2.5)), barrelTf))

        val timeline = VehicleSnapshotTimeline()
        timeline.push(VehicleRenderSnapshot(0.0, Vec3d.ZERO, Quatd.IDENTITY, Vec3d.ZERO, 0.0, 0.0, floatArrayOf(0f), 0f, 0f))
        timeline.push(VehicleRenderSnapshot(0.05, Vec3d(1.0, 0.0, 0.0), Quatd.IDENTITY, Vec3d(20.0, 0.0, 0.0), 1.0, 1.0, floatArrayOf(0.1f), 0.2f, 0.1f))
        val mid = timeline.sample(0.5)
        assertNotNull(mid)
        assertEquals(0.5, mid!!.position.x, 1e-6)
        assertTrue(SpatialGain.computeEngineVolume(10.0, 48.0, true, 0.8) > 0f)
        assertTrue(SpatialGain.computeEnginePitch(0.6, true) > 1.0f)
    }

    @Test
    fun testRapierNativeEndToEndTrackedMultiBody() {
        assumeTrue(RapierNativeLoader.isAvailable(), "未提供 spark_rapier 原生库时跳过真机 JNI 集成测试")
        val provider = RapierBackendProvider()
        provider.createWorld(PhysicsWorldConfig(name = "junit_e2e", workerThreads = 2, solverIterations = 4)).use { world ->
            val ground = world.createStaticBox(Vec3d(0.0, -1.0, 0.0), Vec3d(100.0, 1.0, 100.0), 1.0)
            assertTrue(ground != 0L)

            val links = mutableListOf<MultiBodyLinkSpec>()
            val zList = doubleArrayOf(1.8, 0.0, -1.8)
            for (side in intArrayOf(-1, 1)) {
                val gid = if (side < 0) 1 else 2
                for ((wi, z) in zList.withIndex()) {
                    links.add(
                        MultiBodyLinkSpec(
                            name = "w_${gid}_$wi",
                            parentIndex = -1,
                            jointKind = MultiBodyJointKind.PRISMATIC,
                            localAnchorOnParent = Vec3d(side * 1.4, -0.35, z),
                            localAnchorOnChild = Vec3d.ZERO,
                            jointAxis = Vec3d.UNIT_Y,
                            massKg = 280.0,
                            shape = SparkShape.Sphere(0.35),
                            friction = 1.0,
                            lowerLimit = -0.25,
                            upperLimit = 0.25,
                            springStiffness = 380_000.0,
                            springDamping = 28_000.0,
                            restPosition = 0.0,
                            maxMotorForce = 800_000.0,
                            armature = 12.0,
                            collisionGroup = 0x0002,
                            collisionMask = 0xFFFD,
                            frictionGroupId = gid,
                            driveEnabled = true,
                        )
                    )
                }
            }
            // 炮塔方向机 (link 6)
            links.add(
                MultiBodyLinkSpec(
                    name = "turret",
                    parentIndex = -1,
                    jointKind = MultiBodyJointKind.REVOLUTE,
                    localAnchorOnParent = Vec3d(0.0, 0.85, 0.0),
                    localAnchorOnChild = Vec3d.ZERO,
                    jointAxis = Vec3d.UNIT_Y,
                    massKg = 10_000.0,
                    shape = SparkShape.Box(Vec3d(1.1, 0.35, 1.3)),
                    friction = 0.3,
                    armature = 100.0,
                    collisionGroup = 0x0004,
                    collisionMask = 0xFFFB,
                )
            )

            val tank = world.createMultiBody(
                MultiBodySpec(
                    debugName = "e2e_tank",
                    initialTransform = Transformd(Vec3d(0.0, 1.05, 0.0), Quatd.IDENTITY),
                    baseMassKg = 45_000.0,
                    baseShape = SparkShape.Box(Vec3d(1.5, 0.55, 2.8)),
                    links = links,
                )
            )
            assertTrue(tank != 0L)

            val rootPose = LinkPoseState()
            val turretPose = LinkPoseState()
            world.stepBatch(1.0 / 60.0, 12)
            assertTrue(world.readLinkState(tank, -1, rootPose))
            assertTrue(rootPose.posY in 0.4..1.5, "静置高度异常: ${rootPose.posY}")

            // 驱动左右履带向前 + 炮塔转向
            world.configureFrictionGroup(tank, FrictionGroupConfig(1, 6.5, 220_000.0))
            world.configureFrictionGroup(tank, FrictionGroupConfig(2, 6.5, 220_000.0))
            world.setRevoluteServo(tank, 6, 0.65, 0.0, 140_000.0, 22_000.0, 180_000.0)

            for (t in 0 until 40) {
                world.stepBatch(1.0 / 60.0, 3)
            }
            assertTrue(world.readLinkState(tank, -1, rootPose))
            assertTrue(world.readLinkState(tank, 6, turretPose))
            assertTrue(rootPose.posZ > 2.5, "履带车应沿 +Z 明显前进，实测 z=${rootPose.posZ}")
            assertTrue(turretPose.jointCoord > 0.25, "炮塔应朝目标角旋转，实测=${turretPose.jointCoord}")

            // 注入 120mm 主炮后坐力点冲量，校验稳定性与零 NaN
            world.applyPointImpulse(tank, 6, Vec3d(0.0, 0.0, -35_000.0), rootPose.position() + Vec3d(0.0, 1.2, 2.5))
            val stats = world.stepBatch(1.0 / 60.0, 3)
            assertEquals(0, stats.quarantinedCount)
            assertTrue(world.readLinkState(tank, -1, rootPose))
            assertTrue(rootPose.position().isFinite())
        }
    }
}
