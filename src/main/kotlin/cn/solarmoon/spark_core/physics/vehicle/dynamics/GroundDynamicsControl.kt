package cn.solarmoon.spark_core.physics.vehicle.dynamics

import cn.solarmoon.spark_core.physics.api.PointWeightedRowSpec
import cn.solarmoon.spark_core.physics.api.Quatd
import cn.solarmoon.spark_core.physics.api.Vec3d
import kotlin.math.abs
import kotlin.math.asin
import kotlin.math.hypot
import kotlin.math.max

/**
 * 地面载具越顶防离坡起飞与坡道姿态纯被动阻尼控制器（1:1 对齐 SuperbWarfare GroundDynamicsControl）。
 *
 * 所有输出均为纯被动耗散（平地静置与倒车下坡严格输出 null，永不注入前向推进能量）：
 * - 连续缓坡夹 1 格宽平台（`aheadTerrainRise > 0.10`）：保留沿坡预期竖直速度 `v_horiz * sin(theta)`，绝不误断动力砸死车速；
 * - 真正到达最终坡顶（`aheadTerrainRise <= 0.10` 且前轮卸载或短暂腾空）：平滑抑制多余向上抛射速度与过度抬头，杜绝离坡起飞；
 * - 倒车下坡或车速低于阈值：严格不介入，杜绝砸头力矩引发的履带尾部弹跳。
 */
object GroundDynamicsControl {
    const val REBOUND_DEADBAND_MPS = 0.04
    const val REBOUND_MIN_HORIZ_SPEED_MPS = 2.0
    const val REBOUND_FULL_HORIZ_SPEED_MPS = 5.0
    const val BUMP_STOP_START_FRACTION = 0.78
    const val CREST_MIN_HORIZ_SPEED_MPS = 4.5
    const val CREST_AIRBORNE_WINDOW_S = 0.45

    private val UNIT_WEIGHT = doubleArrayOf(1.0)

    /**
     * 1:1 复刻 SBW `GroundDynamicsControl.updateAsymmetricSuspensionRow`：
     * 为单根棱柱负重轮悬架生成按需非对称油气回弹阀与 78% 末端渐进压缩阻尼行（直接进 Rapier 求解器联立求解）。
     * - 平地静置/正常小幅起伏时返回停用行（`minForceN = 0, maxForceN = 0`），保持 0.00% 静载误差与原生休眠；
     * - 中高速快速回弹（`qd < -0.04 m/s`）施加单向回弹阻尼，彻底消除连续隔行台阶/过坡顶的弹簧跳板共振；
     * - 行程压入 `> 78%` 且高速压缩（`qd > 0.35 m/s`）施加渐进末端油气压缩阻尼，防撞死硬限位硬反弹。
     */
    @JvmStatic
    fun buildAsymmetricSuspensionRow(
        rowKey: Int,
        linkIndex: Int,
        q: Double,
        qd: Double,
        limitUpM: Double,
        extraReboundDampingNsPerM: Double,
        maxForceN: Double,
        horizSpeedMps: Double,
    ): PointWeightedRowSpec {
        val speedWeight = ((horizSpeedMps - REBOUND_MIN_HORIZ_SPEED_MPS) /
            (REBOUND_FULL_HORIZ_SPEED_MPS - REBOUND_MIN_HORIZ_SPEED_MPS)).coerceIn(0.0, 1.0)
        val bumpStart = limitUpM * BUMP_STOP_START_FRACTION
        val inBumpZone = speedWeight > 0.0 && limitUpM > 0.02 && q > bumpStart && qd > 0.35
        val rebounding = speedWeight > 0.0 && qd < -REBOUND_DEADBAND_MPS

        if (!inBumpZone && !rebounding) {
            return PointWeightedRowSpec(rowKey = rowKey, minForceN = 0.0, maxForceN = 0.0)
        }
        val links = intArrayOf(linkIndex)
        return if (rebounding) {
            // Rapier GenericJointConstraint 约定：J=+1，Δv = -dlambda * M⁻¹；
            // 回弹 qd < 0 需要向上拉住（+Δqd），对应 impulse ∈ [-maxForceN * dt, 0]。
            PointWeightedRowSpec(
                rowKey = rowKey,
                linkIndices = links,
                weights = UNIT_WEIGHT,
                posError = 0.0,
                targetVel = 0.0,
                springStiffness = 0.0,
                springDamping = extraReboundDampingNsPerM * speedWeight,
                minForceN = -maxForceN,
                maxForceN = 0.0,
            )
        } else {
            // 末端压缩 qd > 0 需要向下缓压（-Δqd），对应 impulse ∈ [0, +maxForceN * dt]。
            val depth = q - bumpStart
            val span = (limitUpM - bumpStart).coerceAtLeast(0.02)
            val ratio = (depth / span).coerceIn(0.15, 1.0)
            val bumpDamping = extraReboundDampingNsPerM * 0.70 * ratio * speedWeight
            PointWeightedRowSpec(
                rowKey = rowKey,
                linkIndices = links,
                weights = UNIT_WEIGHT,
                posError = 0.0,
                targetVel = 0.0,
                springStiffness = 0.0,
                springDamping = bumpDamping,
                minForceN = 0.0,
                maxForceN = maxForceN,
            )
        }
    }

    data class CrestWrench(
        val forceWorld: Vec3d,
        val torqueWorld: Vec3d,
    ) {
        val isZero: Boolean
            get() = forceWorld.dot(forceWorld) <= 1.0e-8 && torqueWorld.dot(torqueWorld) <= 1.0e-8
    }

    /**
     * 越顶卸载判定：仅在前向高速越顶、前轮离地后轮贴地、**前方无持续上升坡面**且出现显著超额向上抛射时返回 true。
     */
    @JvmStatic
    fun shouldCrestUnload(
        throttle: Double,
        centerSpeedMps: Double,
        velWorldY: Double,
        frontGrounded: Boolean,
        rearGrounded: Boolean,
        supportRise: Double,
        aheadTerrainRise: Double = 0.0,
    ): Boolean {
        if (throttle <= 0.0 || centerSpeedMps <= 7.5) return false
        if (frontGrounded || !rearGrounded || supportRise <= 0.12) return false
        if (aheadTerrainRise > 0.10) return false
        val expectedClimbVy = centerSpeedMps * supportRise.coerceIn(0.0, 0.7071)
        return velWorldY > max(2.0, expectedClimbVy * 0.75)
    }

    /**
     * 计算高速冲坡越顶过渡期的纯被动俯仰阻尼力矩与垂向过冲压制力（严格遵循真实物理姿态）：
     * - **全车离地腾空（`!frontGrounded && !rearGrounded`）时绝对返回 null**：严禁在半空中施加“虚空压头”
     *   或“虚空向下砸地力”，让坦克从 45° 跳台/坡顶飞出时完全按真实重力、质心与角动量做自由抛物线运动！
     * - **仍在坡面行驶（`frontGrounded && rearGrounded`）时绝不施加向下砸地力**，仅在濒临后空翻（>36° 且仍在猛抬头）
     *   时施加纯角速度被动阻尼；
     * - **仅当前轮刚越过普通缓坡顶且后轮仍在坡面（`!frontGrounded && rearGrounded && pitchRad <= 28°`）**且前方不再上升时，
     *   施加温和的 SBW 级越顶过冲阻尼，防 Minecraft 1 格折角平顶跳板共振，绝不干预 45° 跳台正常飞出！
     */
    @JvmStatic
    fun computeCrestDamping(
        massKg: Double,
        gravity: Double,
        baseInertiaX: Double,
        rotation: Quatd,
        velWorld: Vec3d,
        angVelWorld: Vec3d,
        airborneSeconds: Double,
        frontGrounded: Boolean,
        rearGrounded: Boolean,
        onSlope: Boolean,
        overturned: Boolean = false,
        externalImpulseCooldownS: Double = 0.0,
        aheadTerrainRise: Double = 0.0,
        supportSlopeRise: Double = 0.0,
    ): CrestWrench? {
        if (overturned || externalImpulseCooldownS > 0.0 || massKg <= 0.0) return null
        // 真实物理铁律：全车已完全离地进入空中时，绝不施加任何“虚空压头”力矩或“虚空重力”下压力！
        if (!frontGrounded && !rearGrounded) return null

        val fwd = rotation.rotate(Vec3d.UNIT_Z)
        val pitchRad = asin(fwd.y.coerceIn(-1.0, 1.0))
        val effectivePitchInertia = max(baseInertiaX, massKg * 0.30)
        val invRot = rotation.conjugate()

        // 1. 低速陡坡防后空翻纯角速度被动阻尼（绝不把 45° 正常爬坡强行压平）
        val forwardHorizSpeed = forwardHorizSpeedCheck(velWorld.x, velWorld.z, fwd)
        val expectedSlopeRad = asin(max(aheadTerrainRise, supportSlopeRise).coerceIn(0.0, 0.91))
        val antiFlipStartRad = max(Math.toRadians(38.0), (expectedSlopeRad + Math.toRadians(14.0)).coerceAtMost(Math.toRadians(70.0)))
        val antiFlipHardRad = max(Math.toRadians(44.0), (expectedSlopeRad + Math.toRadians(18.0)).coerceAtMost(Math.toRadians(75.0)))
        if ((onSlope || (!frontGrounded && rearGrounded)) && pitchRad > antiFlipStartRad) {
            val localAngLow = invRot.rotate(angVelWorld)
            val lowSpeedNoseUp = (-localAngLow.x).coerceAtLeast(0.0)
            if (forwardHorizSpeed < CREST_MIN_HORIZ_SPEED_MPS) {
                if (lowSpeedNoseUp <= 0.15 && pitchRad <= antiFlipHardRad) return null
                val excessPitch = (pitchRad - (antiFlipStartRad + Math.toRadians(3.0))).coerceAtLeast(0.0)
                val antiFlipAlpha = (lowSpeedNoseUp * 6.5 + excessPitch * 16.0).coerceIn(0.0, 20.0)
                val worldTorque = rotation.rotate(Vec3d(effectivePitchInertia * antiFlipAlpha, 0.0, 0.0))
                return CrestWrench(Vec3d.ZERO, worldTorque)
            }
        }

        // 2. 仅在前向中高速冲坡、且后轮仍在地面接触时，对普通缓坡顶的极端向上抛射做温和被动耗散
        if (forwardHorizSpeed < CREST_MIN_HORIZ_SPEED_MPS || velWorld.y <= 0.20) return null

        val crestUnloaded = !frontGrounded && rearGrounded
        if (!crestUnloaded && !onSlope) return null

        val localAng = invRot.rotate(angVelWorld)
        val pitchRateRadPerS = localAng.x // 绕 +X（左轴）负值为车头向上仰
        val noseUpRate = (-pitchRateRadPerS).coerceAtLeast(0.0)

        val risingAhead = aheadTerrainRise > 0.10
        var downForceN = 0.0
        var localTorqueX = 0.0

        if (crestUnloaded && risingAhead) {
            // 连续缓坡短平台：留足沿坡预期竖直速度，仅在极端超速弹射时温和介入
            val effectiveSlope = max(aheadTerrainRise, supportSlopeRise.coerceAtLeast(0.0)).coerceIn(0.0, 0.7071)
            val expectedClimbVy = forwardHorizSpeed * effectiveSlope
            val vyThreshold = expectedClimbVy + 1.35
            if (velWorld.y > vyThreshold) {
                val excessVy = velWorld.y - vyThreshold
                val speedFactor = ((forwardHorizSpeed - CREST_MIN_HORIZ_SPEED_MPS) / 6.0).coerceIn(0.45, 1.0)
                val targetDownAccel = (excessVy * 4.5 * speedFactor).coerceIn(0.0, gravity * 1.0)
                downForceN = massKg * targetDownAccel
            }
            if (noseUpRate > 0.75 && pitchRad > Math.toRadians(28.0)) {
                val dampAlpha = ((noseUpRate - 0.65) * 3.5).coerceIn(0.0, 6.0)
                localTorqueX = effectivePitchInertia * dampAlpha
            }
        } else if (crestUnloaded) {
            // 仅对普通缓坡（仰角 <= 28° 且后轮仍着地）越顶做 SBW 级防跳板耗散；45° 跳台（pitchRad > 28° 或腾空）0% 触发，绝无虚空压头！
            if (pitchRad <= Math.toRadians(28.0)) {
                val blend = ((forwardHorizSpeed - 6.8) / 2.8).coerceIn(0.0, 1.0)
                val vyThreshold = 1.65 - 0.55 * blend
                if (velWorld.y > vyThreshold) {
                    val excessVy = velWorld.y - vyThreshold
                    val speedFactor = ((forwardHorizSpeed - CREST_MIN_HORIZ_SPEED_MPS) / 5.5).coerceIn(0.50, 1.0)
                    val targetDownAccel = (excessVy * 9.5 * speedFactor).coerceIn(0.0, gravity * 2.5)
                    downForceN = massKg * targetDownAccel
                }
                // 仅阻尼多余的继续抬头角速度（不凭静态仰角强摁车头）
                if (noseUpRate > 0.45) {
                    val dampAlpha = ((noseUpRate - 0.35) * 4.5).coerceIn(0.0, 6.5)
                    localTorqueX = effectivePitchInertia * dampAlpha
                }
            } else if (pitchRad > antiFlipStartRad && noseUpRate > 0.50) {
                // 陡坡仅在极端临近后空翻且仍在猛抬头时做纯角速度防翻保护
                val dampAlpha = ((noseUpRate - 0.45) * 4.0).coerceIn(0.0, 8.0)
                localTorqueX = effectivePitchInertia * dampAlpha
            }
        } else if (onSlope) {
            // 仍在斜坡上：1:1 对齐 SBW，绝不施加下压力！仅在濒临后空翻且高速抬头时纯角速度阻尼防翻
            if (pitchRad > antiFlipStartRad && noseUpRate > 0.45) {
                val antiFlip = (pitchRad - antiFlipHardRad).coerceAtLeast(0.0) * 14.0
                localTorqueX = effectivePitchInertia * ((noseUpRate - 0.40) * 3.5 + antiFlip).coerceIn(0.0, 16.0)
            }
        }

        if (downForceN <= 1.0e-3 && abs(localTorqueX) <= 1.0e-3) return null
        val worldTorque = rotation.rotate(Vec3d(localTorqueX, 0.0, 0.0))
        return CrestWrench(
            forceWorld = Vec3d(0.0, -downForceN, 0.0),
            torqueWorld = worldTorque,
        )
    }

    private fun forwardHorizSpeedCheck(velWorldX: Double, velWorldZ: Double, fwd: Vec3d): Double {
        val fhLen = hypot(fwd.x, fwd.z)
        return if (fhLen > 1.0e-4) (velWorldX * fwd.x + velWorldZ * fwd.z) / fhLen else 0.0
    }
}
