package cn.solarmoon.spark_core.physics.vehicle.transmission

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sign
import kotlin.math.sqrt

data class GearRatioSpec(
    val gearIndex: Int, // > 0 前进档，< 0 倒车档
    val maxSpeedKmh: Double,
    val torqueMultiplier: Double,
)

data class GroundTransmissionConfig(
    val ratedPowerKw: Double = 1100.0,
    val idleRpm: Double = 700.0,
    val redlineRpm: Double = 2600.0,
    val drivetrainEfficiency: Double = 0.85,
    val dualFlowPivotTurn: Boolean = true,
    /** 原地中心转向单侧履带线速度上限（m/s）：重坦默认 2.2 m/s，对应真实 35~45 °/s 稳健原地转向。 */
    val maxTurnDifferentialSpeedMs: Double = 2.2,
    val serviceBrakeForceN: Double = 380_000.0,
    val rollingResistanceCoeff: Double = 0.022,
    val forwardGears: List<GearRatioSpec> = listOf(
        GearRatioSpec(1, 14.0, 4.90),
        GearRatioSpec(2, 24.0, 3.35),
        GearRatioSpec(3, 36.0, 2.32),
        GearRatioSpec(4, 48.0, 1.65),
        GearRatioSpec(5, 58.0, 1.20),
        GearRatioSpec(6, 67.0, 0.88),
    ),
    val reverseGears: List<GearRatioSpec> = listOf(
        GearRatioSpec(-1, 16.0, 3.80),
        GearRatioSpec(-2, 32.0, 1.90),
    ),
    /** 液力变矩器低速失速增扭倍率（对齐 SBW 履带默认 1.90）。 */
    val torqueConverterRatio: Double = 1.90,
    /** 驱动轮有效半径（m），用于扭矩-轮边力折算与转速耦合。 */
    val driveWheelRadiusM: Double = 0.36,
    /** 空气动力学等效阻力面积 Cd * A（m²）。 */
    val dragAreaM2: Double = 3.6,
    /** 换挡过程时长（秒），上坡期间维持 94% 动力换挡保持率。 */
    val shiftDurationSeconds: Double = 0.09,
    /** 换挡完成后的防拉锯冷却时间（秒）。 */
    val shiftCooldownSeconds: Double = 0.25,
)

data class TrackedDriveOutput(
    val leftTargetSpeedMs: Double,
    val rightTargetSpeedMs: Double,
    val leftMaxDriveForceN: Double,
    val rightMaxDriveForceN: Double,
    val currentGear: Int,
    val rpmNormalized: Double,
    val engineLoad: Double,
    val braking: Boolean,
    val shifting: Boolean = false,
    val engineRpm: Double = 700.0,
    val availableAccelMps2: Double = 0.0,
    val gradeSupportForceN: Double = 0.0,
    /** Signed steady targets before the per-step acceleration limit. Zero disables slope compensation. */
    val leftSteadySpeedMs: Double = 0.0,
    val rightSteadySpeedMs: Double = 0.0,
    /** 整车总轮边最大驱动力（N，上坡已叠加 gradeSupportForceN + slopeRecoveryReserveN，无 1.45 mg 硬截断）。 */
    val totalMaxDriveForceN: Double = leftMaxDriveForceN + rightMaxDriveForceN,
    /** 滑行温和发动机制动力（N，SBW 1:1）。 */
    val engineBrakeForceN: Double = 0.0,
    /** 随车速自适应的转向敏捷倍率（低速 1.15×，高速平稳收敛）。 */
    val steerAgilityScale: Double = 1.0,
)

/**
 * 履带式地面载具通用物理变速箱与双流转向控制器（1:1 对齐 SuperbWarfare GroundTransmission 爬坡性能模型）：
 *
 * 1. **发动机外特性扭矩曲线**：怠速 68% 起跳 → 峰值扭矩平台 → 功率包络 → 红线柔性断油；
 * 2. **液力变矩器低速增扭**：低转速大油门起步最高 [GroundTransmissionConfig.torqueConverterRatio] 倍增扭；
 * 3. **坡道载荷感知自动换挡 + 跨 2 挡 Kickdown + 上坡 94% Power-Shift 动力换挡保持率**；
 * 4. **体素坡度负载增扭补偿 + 坡脚动量恢复余量**：
 *    针对 Minecraft 1:3 / 1:2 连续缓坡（几何坡度 31.6%~44.7%）在上坡时精准补偿坡道重力分量，
 *    平地与下坡（`uphillSin <= 0.02`）严格归零，到达极速或越顶平滑归零，确保连续缓坡爬坡不掉速、越顶不飞坡；
 * 5. **速度感知双流中心转向**：原地/低速敏捷、高速收敛稳健。
 */
class GroundTransmission(var config: GroundTransmissionConfig) {
    var currentGear: Int = 0
        private set
    var engineRpm: Double = config.idleRpm
        private set
    var rpmNormalized: Double = 0.25
        private set

    private var shiftTimerS: Double = 0.0
    private var shiftCooldownS: Double = 0.0
    private var pendingGear: Int = 0
    private var smoothedThrottle: Double = 0.0
    private var unloadedSeconds: Double = 0.0

    fun reset() {
        currentGear = 0
        engineRpm = config.idleRpm
        rpmNormalized = 0.25
        shiftTimerS = 0.0
        shiftCooldownS = 0.0
        pendingGear = 0
        smoothedThrottle = 0.0
        unloadedSeconds = 0.0
    }

    /** 兼容旧签名（平地默认 `forwardSlopeSin = 0.0`）。 */
    fun step(
        throttle: Double,
        steer: Double,
        brakeInput: Boolean,
        forwardSpeedMs: Double,
        vehicleMassKg: Double,
        enginePowered: Boolean,
        dtSeconds: Double,
        manualLockedGear: Int? = null,
    ): TrackedDriveOutput = step(
        throttle = throttle,
        steer = steer,
        brakeInput = brakeInput,
        forwardSpeedMs = forwardSpeedMs,
        vehicleMassKg = vehicleMassKg,
        enginePowered = enginePowered,
        dtSeconds = dtSeconds,
        forwardSlopeSin = 0.0,
        aheadTerrainRise = 0.0,
        groundedFraction = 1.0,
        manualLockedGear = manualLockedGear,
    )

    /**
     * 完整 SBW 级单步解算：注入实测车体前向坡度 [forwardSlopeSin] 与前瞻上升坡度 [aheadTerrainRise]。
     */
    @JvmOverloads
    fun step(
        throttle: Double,
        steer: Double,
        brakeInput: Boolean,
        forwardSpeedMs: Double,
        vehicleMassKg: Double,
        enginePowered: Boolean,
        dtSeconds: Double,
        forwardSlopeSin: Double,
        aheadTerrainRise: Double = 0.0,
        groundedFraction: Double = 1.0,
        manualLockedGear: Int? = null,
        sustainedTerrainSlopeSin: Double = 0.0,
    ): TrackedDriveOutput {
        val dt = if (dtSeconds.isFinite() && dtSeconds > 0.0) dtSeconds else (1.0 / 60.0)
        val massKg = vehicleMassKg.coerceAtLeast(500.0)
        val rawThrottle = if (enginePowered && !brakeInput && throttle.isFinite()) throttle.coerceIn(-1.0, 1.0) else 0.0
        val clampedSteer = if (steer.isFinite()) steer.coerceIn(-1.0, 1.0) else 0.0
        val speed = if (forwardSpeedMs.isFinite()) forwardSpeedMs else 0.0
        val absSpeed = abs(speed)
        val slopeSin = if (forwardSlopeSin.isFinite()) forwardSlopeSin.coerceIn(-0.92, 0.92) else 0.0
        val sustainedSin = if (sustainedTerrainSlopeSin.isFinite()) sustainedTerrainSlopeSin.coerceIn(-0.92, 0.92) else 0.0
        val aheadSin = if (aheadTerrainRise.isFinite()) aheadTerrainRise.coerceIn(0.0, 0.91) else 0.0

        val idleRpm = config.idleRpm.coerceIn(100.0, 2_000.0)
        val redlineRpm = config.redlineRpm.coerceAtLeast(idleRpm + 600.0)
        val peakTorqueRpm = idleRpm + (redlineRpm - idleRpm) * 0.48
        val ratedPowerRpm = idleRpm + (redlineRpm - idleRpm) * 0.88
        val peakTorqueNm = (RPM_TORQUE_CONST * config.ratedPowerKw / ratedPowerRpm) * 1.30

        val fwdSorted = config.forwardGears.sortedBy { it.maxSpeedKmh }
        val revSorted = config.reverseGears.sortedBy { it.maxSpeedKmh }
        val maxFwdSpeedMs = (fwdSorted.lastOrNull()?.maxSpeedKmh ?: 65.0) / 3.6
        val maxRevSpeedMs = (revSorted.lastOrNull()?.maxSpeedKmh ?: 12.0) / 3.6
        val topFwdRatio = fwdSorted.lastOrNull()?.torqueMultiplier?.coerceAtLeast(0.2) ?: 0.88
        val radiusM = config.driveWheelRadiusM.coerceIn(0.15, 1.2)
        val finalDriveRatio = ((redlineRpm * 2.0 * PI / 60.0) / (((maxFwdSpeedMs * 1.03) / radiusM) * topFwdRatio))
            .coerceIn(0.5, 60.0)

        fun gearRatioOf(gearIdx: Int): Double = when {
            gearIdx > 0 -> fwdSorted.firstOrNull { it.gearIndex == gearIdx }?.torqueMultiplier
                ?: fwdSorted[(gearIdx - 1).coerceIn(0, fwdSorted.lastIndex)].torqueMultiplier
            gearIdx < 0 -> revSorted.firstOrNull { it.gearIndex == gearIdx }?.torqueMultiplier
                ?: revSorted[(-gearIdx - 1).coerceIn(0, revSorted.lastIndex)].torqueMultiplier
            else -> 0.0
        }

        fun coupledRpmFor(vMs: Double, gearIdx: Int): Double {
            if (gearIdx == 0) return idleRpm
            val totalRatio = gearRatioOf(gearIdx) * finalDriveRatio
            val wheelRpm = (abs(vMs) / radiusM) * (60.0 / (2.0 * PI))
            return wheelRpm * totalRatio
        }

        fun engineTorqueNm(rpm: Double): Double {
            val c = rpm.coerceAtLeast(0.0)
            if (c >= redlineRpm * 1.04) return 0.0
            return when {
                c <= idleRpm -> peakTorqueNm * 0.68
                c <= peakTorqueRpm -> {
                    val u = ((c - idleRpm) / max(peakTorqueRpm - idleRpm, 1.0)).coerceIn(0.0, 1.0)
                    val eased = 1.0 - (1.0 - u) * (1.0 - u)
                    peakTorqueNm * (0.68 + 0.32 * eased)
                }
                c <= redlineRpm -> {
                    val u = ((c - peakTorqueRpm) / max(redlineRpm - peakTorqueRpm, 1.0)).coerceIn(0.0, 1.0)
                    val torqueDrop = peakTorqueNm * (1.0 - 0.24 * u * u)
                    val powerCap = RPM_TORQUE_CONST * config.ratedPowerKw / c
                    min(torqueDrop, powerCap * 1.06)
                }
                else -> {
                    val tail = ((redlineRpm * 1.04 - c) / (redlineRpm * 0.04)).coerceIn(0.0, 1.0)
                    peakTorqueNm * 0.72 * tail
                }
            }.coerceAtLeast(0.0)
        }

        if (!enginePowered) {
            currentGear = 0
            shiftTimerS = 0.0
            pendingGear = 0
            smoothedThrottle = 0.0
            engineRpm = max(0.0, engineRpm - dt * 1500.0)
            rpmNormalized = (engineRpm / redlineRpm).coerceIn(0.0, 1.0)
            if (brakeInput) {
                val halfBrake = config.serviceBrakeForceN * 0.5
                return TrackedDriveOutput(0.0, 0.0, halfBrake, halfBrake, 0, rpmNormalized, 0.0, true, false, engineRpm)
            }
            val coastBrake = massKg * GRAVITY * config.rollingResistanceCoeff * 0.5
            return TrackedDriveOutput(0.0, 0.0, coastBrake, coastBrake, 0, rpmNormalized, 0.0, false, false, engineRpm)
        }

        val throttleAlpha = (dt / 0.045).coerceIn(0.0, 1.0)
        smoothedThrottle += (rawThrottle - smoothedThrottle) * throttleAlpha
        if (abs(rawThrottle) < 1.0e-4 && abs(smoothedThrottle) < 0.01) smoothedThrottle = 0.0
        shiftCooldownS = (shiftCooldownS - dt).coerceAtLeast(0.0)

        val wantsForward = rawThrottle > THROTTLE_DEADZONE
        val wantsReverse = rawThrottle < -THROTTLE_DEADZONE
        val reversingBrake = (wantsForward && speed < -REVERSE_ENGAGE_SPEED_MPS) ||
            (wantsReverse && speed > REVERSE_ENGAGE_SPEED_MPS)

        // 有效爬坡坡度：前进爬坡结合车体当前坡度与前瞻地形上升（覆盖 1:2 缓坡与 2:1 = 63.4° 两格高陡坡）
        val activeGradeSin = when {
            reversingBrake -> 0.0
            wantsForward -> max(slopeSin, aheadSin * 0.92)
            wantsReverse -> -slopeSin
            else -> 0.0
        }
        val uphillSin = activeGradeSin.coerceIn(0.0, 0.91)
        // 纯净脚下支承坡度（不含前瞻高度跳变 aheadSin 与单点墙角抬头）：仅用于识别真实中陡坡/45° 陡坡！
        val sustainedUphillSin = when {
            reversingBrake -> 0.0
            wantsForward -> sustainedSin.coerceIn(0.0, 0.91)
            wantsReverse -> (-sustainedSin).coerceIn(0.0, 0.91)
            else -> 0.0
        }
        val steepBlend = ((sustainedUphillSin - 0.30) / 0.22).coerceIn(0.0, 1.0)

        if (brakeInput || reversingBrake) {
            shiftTimerS = 0.0
            pendingGear = 0
            if (brakeInput && absSpeed < 0.25) currentGear = 0
            engineRpm += (idleRpm - engineRpm) * (dt / 0.12).coerceIn(0.0, 1.0)
            rpmNormalized = ((engineRpm - idleRpm) / max(redlineRpm - idleRpm, 1.0)).coerceIn(0.0, 1.0)
            val halfBrake = config.serviceBrakeForceN * 0.5
            return TrackedDriveOutput(
                leftTargetSpeedMs = 0.0,
                rightTargetSpeedMs = 0.0,
                leftMaxDriveForceN = halfBrake,
                rightMaxDriveForceN = halfBrake,
                currentGear = currentGear,
                rpmNormalized = rpmNormalized,
                engineLoad = 0.2,
                braking = true,
                shifting = false,
                engineRpm = engineRpm,
            )
        }

        // 1. 坡道载荷感知自动选挡（含手动锁挡、滞回与跨 2 挡 Kickdown）
        if (manualLockedGear != null && manualLockedGear != 0) {
            currentGear = manualLockedGear
            shiftTimerS = 0.0
            pendingGear = 0
        } else {
            updateGearSelection(
                wantsForward = wantsForward,
                wantsReverse = wantsReverse,
                speed = speed,
                absSpeed = absSpeed,
                activeGradeSin = activeGradeSin,
                steepBlend = steepBlend,
                steerMag = abs(clampedSteer),
                dt = dt,
                massKg = massKg,
                idleRpm = idleRpm,
                redlineRpm = redlineRpm,
                fwdGears = fwdSorted,
                revGears = revSorted,
                finalDriveRatio = finalDriveRatio,
                radiusM = radiusM,
                coupledRpmFor = ::coupledRpmFor,
                engineTorqueNm = ::engineTorqueNm,
            )
        }

        val activeGear = currentGear
        val activeGearSpec = when {
            activeGear > 0 -> fwdSorted.firstOrNull { it.gearIndex == activeGear }
                ?: fwdSorted[(activeGear - 1).coerceIn(0, fwdSorted.lastIndex)]
            activeGear < 0 -> revSorted.firstOrNull { it.gearIndex == activeGear }
                ?: revSorted[(-activeGear - 1).coerceIn(0, revSorted.lastIndex)]
            else -> null
        }

        if (activeGearSpec == null && abs(clampedSteer) <= 0.05) {
            // 松油滑行：温和发动机制动/滚动阻力
            engineRpm += (idleRpm - engineRpm) * (dt / 0.12).coerceIn(0.0, 1.0)
            rpmNormalized = ((engineRpm - idleRpm) / max(redlineRpm - idleRpm, 1.0)).coerceIn(0.0, 1.0)
            val dragHalf = massKg * GRAVITY * config.rollingResistanceCoeff * 0.5
            return TrackedDriveOutput(
                leftTargetSpeedMs = speed * 0.96,
                rightTargetSpeedMs = speed * 0.96,
                leftMaxDriveForceN = dragHalf,
                rightMaxDriveForceN = dragHalf,
                currentGear = 0,
                rpmNormalized = rpmNormalized,
                engineLoad = 0.05,
                braking = false,
                shifting = false,
                engineRpm = engineRpm,
            )
        }

        val pivotDemand = if (abs(rawThrottle) < 0.15 && abs(clampedSteer) > 0.10) abs(clampedSteer) * 0.85 else 0.0
        val engineWorkDemand = max(abs(rawThrottle), pivotDemand)
        val effectiveGear = when {
            pivotDemand > 0.0 && absSpeed < 2.5 -> fwdSorted.firstOrNull()?.gearIndex ?: 1
            activeGear != 0 -> activeGear
            else -> fwdSorted.firstOrNull()?.gearIndex ?: 1
        }
        val totalRatio = gearRatioOf(effectiveGear) * finalDriveRatio
        val coupledRpm = coupledRpmFor(speed, effectiveGear)
        val stallFloorRpm = if (engineWorkDemand > THROTTLE_DEADZONE) {
            idleRpm + (peakTorqueRpm - idleRpm) * 0.55 * engineWorkDemand
        } else {
            idleRpm
        }
        unloadedSeconds = if (groundedFraction <= 0.0 && abs(rawThrottle) > THROTTLE_DEADZONE) {
            (unloadedSeconds + dt).coerceAtMost(0.45)
        } else 0.0
        val freeRev = ((unloadedSeconds - 0.08) / 0.37).coerceIn(0.0, 1.0)
        val rpmFloor = stallFloorRpm + (redlineRpm - stallFloorRpm) * freeRev * abs(rawThrottle)
        val targetRpm = when {
            shiftTimerS > 0.0 && pendingGear != 0 -> max(idleRpm, coupledRpmFor(speed, pendingGear).coerceIn(idleRpm, redlineRpm))
            else -> max(coupledRpm, rpmFloor).coerceIn(idleRpm, redlineRpm * 1.03)
        }
        engineRpm += (targetRpm - engineRpm) * (dt / 0.10).coerceIn(0.0, 1.0)
        rpmNormalized = ((engineRpm - idleRpm) / max(redlineRpm - idleRpm, 1.0)).coerceIn(0.0, 1.0)

        // 2. 液力变矩器低速增扭与上坡 94% 动力换挡保持率
        val converterRatio = if (engineWorkDemand > THROTTLE_DEADZONE) {
            val sr = (coupledRpm / max(stallFloorRpm, 1.0)).coerceIn(0.0, 1.0)
            1.0 + (config.torqueConverterRatio - 1.0) * (1.0 - sr) * (1.0 - sr)
        } else 1.0
        val shifting = shiftTimerS > 0.0
        val shiftTorqueRetention = when {
            !shifting -> 1.0
            uphillSin > 0.04 -> 0.94
            else -> 0.78
        }

        // 3. 物理轮边驱动力 + SBW 体素坡度负载增扭补偿 + 坡脚动量恢复余量
        val engineTorque = engineTorqueNm(engineRpm)
        val rawWheelTorqueNm = engineTorque * totalRatio * config.drivetrainEfficiency * converterRatio * shiftTorqueRetention
        val baseMaxDriveForceN = rawWheelTorqueNm / radiusM

        val dirSign = when {
            wantsForward -> 1.0
            wantsReverse -> -1.0
            else -> 0.0
        }
        val directionalMaxSpeed = if (dirSign < 0.0) maxRevSpeedMs else maxFwdSpeedMs
        // 严格以纯净脚下已踏支承坡度 sustainedUphillSin（不含前瞻高度跳变 aheadSin 与墙角抬头）驱动陡坡增扭：
        // - 平地、垂直墙、跨深沟与 EsTerrin 缓坡（<= 17.5°）：steepBlend === 0，与稳健基线逐比特等价；
        // - 真实中陡坡至 45° 陡坡（sin > 0.30）：平滑切换至随坡度收敛的稳态巡航上限（1:2 坡 ~91%，45° 坡 ~78%），
        //   既给予 45° 陡坡充沛爬坡动力不掉速，又从物理上杜绝“爬坡反加速”或垂直墙前误增扭！
        val softCapStart = 0.92 + 0.03 * steepBlend
        val softCapSpan = (1.005 - softCapStart).coerceAtLeast(0.025)
        val speedCapRatio = if (directionalMaxSpeed > 0.5 && absSpeed > directionalMaxSpeed * softCapStart) {
            ((directionalMaxSpeed * 1.005 - absSpeed) / (directionalMaxSpeed * softCapSpan)).coerceIn(0.0, 1.0)
        } else 1.0
        val gradeTargetFrac = if (sustainedUphillSin > 0.04) {
            (0.97 - 0.20 * ((sustainedUphillSin - 0.25) / 0.48).coerceIn(0.0, 1.0)).coerceIn(0.76, 0.97)
        } else 1.0
        val gradeTargetSpeed = directionalMaxSpeed * gradeTargetFrac
        val baseGradeCapRatio = if (directionalMaxSpeed > 0.5 && absSpeed > directionalMaxSpeed * 0.92) {
            ((directionalMaxSpeed * 0.985 - absSpeed) / (directionalMaxSpeed * 0.065)).coerceIn(0.0, 1.0)
        } else 1.0
        val steepGradeCapRatio = if (directionalMaxSpeed > 0.5 && absSpeed > gradeTargetSpeed * 0.92) {
            ((gradeTargetSpeed * 1.02 - absSpeed) / (gradeTargetSpeed * 0.10)).coerceIn(0.0, 1.0)
        } else 1.0
        val gradeCapRatio = baseGradeCapRatio + (steepGradeCapRatio - baseGradeCapRatio) * steepBlend

        val activeThrottleMag = abs(smoothedThrottle)
        val throttleScale = activeThrottleMag.coerceAtLeast(if (abs(rawThrottle) > THROTTLE_DEADZONE) 0.35 else 0.0)
        val throttleDemand = max(activeThrottleMag, abs(rawThrottle) * 0.85).coerceIn(0.0, 1.0)
        // 分段连续体素坡度负载增扭补偿：
        // - sustainedUphillSin <= 0.30（平地/缓坡/墙前/涉沟）：严格保持基线 0.65 - 0.18*fade；
        // - sustainedUphillSin > 0.30（真实 1:2 与 45° 陡坡）：平滑过渡至 86%~90% 补偿，临近坡度巡航上限随 gradeCapRatio 归零。
        val baseSteepFade = ((uphillSin - 0.48) / 0.24).coerceIn(0.0, 1.0)
        val baseGradeCompShare = 0.65 - 0.18 * baseSteepFade
        val highSteepFade = ((sustainedUphillSin - 0.50) / 0.28).coerceIn(0.0, 1.0)
        val steepGradeCompShare = 0.96 - 0.135 * highSteepFade
        val gradeCompShare = baseGradeCompShare + (steepGradeCompShare - baseGradeCompShare) * steepBlend
        val gradeSupportForceN = if (abs(rawThrottle) > THROTTLE_DEADZONE && uphillSin > 0.02) {
            massKg * GRAVITY * uphillSin * gradeCompShare * throttleDemand * gradeCapRatio
        } else 0.0
        // 坡脚动量恢复余量：
        // - sustainedUphillSin <= 0.30：严格保持基线 < 4 m/s 微量防停滞（0.06 mg）；
        // - 真实中陡坡/45° 陡坡：在低于坡度巡航上限时随 steepBlend 平滑提供 0.15 mg 恢复余量，临近上限归零。
        val lowSpeedSlopeWeight = ((4.0 - absSpeed) / 2.5).coerceIn(0.0, 1.0)
        val baseLowSpeedReserveN = if (gradeSupportForceN > 0.0 && lowSpeedSlopeWeight > 0.0) {
            massKg * GRAVITY * 0.06 * (uphillSin / 0.30).coerceIn(0.0, 1.0) * throttleDemand * lowSpeedSlopeWeight
        } else 0.0
        val recoveryHeadroom = if (gradeTargetSpeed > 0.5) {
            ((gradeTargetSpeed * 0.94 - absSpeed) / max(gradeTargetSpeed * 0.22, 1.5)).coerceIn(0.0, 1.0)
        } else 0.0
        val steepRecoveryReserveN = if (gradeSupportForceN > 0.0 && steepBlend > 0.0 && recoveryHeadroom > 0.0) {
            massKg * GRAVITY * 0.15 * steepBlend * throttleDemand * recoveryHeadroom
        } else 0.0
        val slopeRecoveryReserveN = max(baseLowSpeedReserveN, steepRecoveryReserveN)

        val cosSlope = sqrt((1.0 - slopeSin * slopeSin).coerceAtLeast(0.1))
        val aeroDragN = 0.5 * AIR_DENSITY * config.dragAreaM2 * absSpeed * absSpeed
        val rollingDragN = config.rollingResistanceCoeff * massKg * GRAVITY * cosSlope
        val uncompensatedGradeDragN = if (uphillSin > 0.02) {
            (massKg * GRAVITY * uphillSin - gradeSupportForceN).coerceAtLeast(0.0)
        } else 0.0
        val effectiveDriveForceN = (baseMaxDriveForceN + steepRecoveryReserveN) * throttleScale * speedCapRatio
        val netPropulsiveForceN = (effectiveDriveForceN - aeroDragN - rollingDragN - uncompensatedGradeDragN).coerceAtLeast(0.0)
        // 对齐 SBW ZTZ-99A / T-90A 重坦物理加速包络（Drivetrain.Accel = 4.6 m/s²，倒挡 3.4 m/s²），
        // 消除 1 挡/倒挡 0.95g 火箭弹射后再断崖衰减的诡异加速曲线！
        val maxPhysicalAccel = if (dirSign < 0.0) 3.4 else 4.6
        val availableAccel = (netPropulsiveForceN / massKg).coerceIn(0.0, maxPhysicalAccel)

        val totalDriveForceN = ((baseMaxDriveForceN + slopeRecoveryReserveN * throttleScale) * speedCapRatio + gradeSupportForceN)
            .coerceIn(massKg * 2.0, massKg * GRAVITY * 2.8)
        // SBW AnimatedBeltRuntime：上坡单侧扭矩分摊提升至 0.68，平地 0.55，支持单侧重载/坡道载荷转移
        val sideTorqueShare = if (uphillSin > 0.04) 0.68 else 0.55
        val perSideForceN = totalDriveForceN * sideTorqueShare

        val engineBrakeN = if (activeGear != 0 && abs(rawThrottle) <= THROTTLE_DEADZONE && !brakeInput) {
            val rpmFactor = ((engineRpm - idleRpm) / max(redlineRpm - idleRpm, 1.0)).coerceIn(0.0, 1.0)
            (peakTorqueNm * 0.14 * (0.35 + 0.65 * rpmFactor) * totalRatio / radiusM)
                .coerceAtMost(massKg * GRAVITY * 0.16)
        } else 0.0

        val speedNorm = (absSpeed / max(maxFwdSpeedMs, 4.0)).coerceIn(0.0, 1.0)
        val steerAgility = (1.15 * (1.0 - 0.35 * speedNorm) + 0.35 * speedNorm).coerceIn(0.65, 1.65)

        // SBW TrackedDriveController 的双向摩擦分支。巡航限速与接触面的速度需求不同。
        // 以实际车速为基准，避免一侧履带短时卸载时积累滑移并在坡顶突然偏航。
        val requestedSpeed = directionalMaxSpeed * abs(rawThrottle)
        val travel = max(0.0, speed * dirSign)
        val supportRise = max(abs(slopeSin), if (wantsForward) aheadSin else 0.0)
        val lead = contactSpeedLead(travel, supportRise, abs(rawThrottle), availableAccel, dt)
        val baseLinearTarget = dirSign * min(requestedSpeed, travel + lead)
        val effectivePivot = if (absSpeed <= 2.0) {
            config.maxTurnDifferentialSpeedMs
        } else {
            val t = ((absSpeed - 2.0) / 8.0).coerceIn(0.0, 1.0)
            config.maxTurnDifferentialSpeedMs * (1.0 - 0.48 * t)
        }
        val diffSpeed = clampedSteer * effectivePivot

        val pivotOnly = abs(rawThrottle) < THROTTLE_DEADZONE && config.dualFlowPivotTurn
        val (leftTarget, rightTarget) = if (pivotOnly) {
            Pair(diffSpeed, -diffSpeed)
        } else {
            val rawL = baseLinearTarget + diffSpeed
            val rawR = baseLinearTarget - diffSpeed
            val peak = max(abs(rawL), abs(rawR))
            val cap = max(directionalMaxSpeed, 1.0)
            val scale = if (peak > cap) cap / peak else 1.0
            Pair(rawL * scale, rawR * scale)
        }

        val steady = dirSign * requestedSpeed
        val steadyPeak = abs(steady) + abs(diffSpeed)
        val steadyScale = when {
            abs(rawThrottle) < THROTTLE_DEADZONE -> 0.0
            steadyPeak > max(directionalMaxSpeed, 1.0) -> max(directionalMaxSpeed, 1.0) / steadyPeak
            else -> 1.0
        }
        val pivotLoad = if (abs(rawThrottle) < 0.15 && abs(clampedSteer) > 0.10) abs(clampedSteer) * 0.65 else 0.0
        val demandLoad = abs(smoothedThrottle) * shiftTorqueRetention * speedCapRatio * (engineTorque / max(peakTorqueNm, 1.0))

        return TrackedDriveOutput(
            leftTargetSpeedMs = leftTarget,
            rightTargetSpeedMs = rightTarget,
            leftMaxDriveForceN = perSideForceN,
            rightMaxDriveForceN = perSideForceN,
            currentGear = currentGear,
            rpmNormalized = rpmNormalized,
            engineLoad = max(demandLoad, pivotLoad).coerceIn(0.0, 1.0),
            braking = false,
            shifting = shifting,
            engineRpm = engineRpm,
            availableAccelMps2 = availableAccel,
            gradeSupportForceN = gradeSupportForceN,
            leftSteadySpeedMs = (steady + diffSpeed) * steadyScale,
            rightSteadySpeedMs = (steady - diffSpeed) * steadyScale,
            totalMaxDriveForceN = totalDriveForceN,
            engineBrakeForceN = engineBrakeN,
            steerAgilityScale = steerAgility,
        )
    }

    /** 每次控制更新允许的履带超前量，单位 m/s。沿用 SBW 在混合坡面低速起步时的余量。 */
    private fun contactSpeedLead(
        travel: Double,
        supportRise: Double,
        throttle: Double,
        acceleration: Double,
        dt: Double,
    ): Double {
        val slopeFactor = (supportRise / FULL_CLIMB_RISE).coerceIn(0.0, 1.0)
        val gain = 1.0 + slopeFactor * (MAX_CLIMB_ACCEL_MULTIPLIER - 1.0)
        val lead = acceleration * dt * gain
        if (slopeFactor <= 0.05 || travel >= LOW_SPEED_CLIMB_BLEND_END_MPS) return lead

        val lowSpeedWeight = ((LOW_SPEED_CLIMB_BLEND_END_MPS - travel) /
            (LOW_SPEED_CLIMB_BLEND_END_MPS - LOW_SPEED_CLIMB_PLATEAU_MPS)).coerceIn(0.0, 1.0)
        val startLead = LOW_SPEED_CLIMB_HEADROOM_MPS * max(throttle, 0.55) * max(slopeFactor, 0.45) * lowSpeedWeight
        return max(lead, startLead)
    }

    private fun effectiveGradeResistanceN(massKg: Double, uphillSin: Double, steepBlend: Double): Double {
        if (uphillSin <= 0.0) return 0.0
        val baseFade = ((uphillSin - 0.50) / 0.24).coerceIn(0.0, 1.0)
        val baseUncomp = (1.0 - (0.94 - 0.30 * baseFade)).coerceIn(0.06, 0.45)
        val steepFade = ((uphillSin - 0.50) / 0.28).coerceIn(0.0, 1.0)
        val steepUncomp = (1.0 - (0.94 - 0.115 * steepFade)).coerceIn(0.06, 0.20)
        val uncompensatedShare = baseUncomp + (steepUncomp - baseUncomp) * steepBlend
        return massKg * GRAVITY * uphillSin * uncompensatedShare
    }

    private fun updateGearSelection(
        wantsForward: Boolean,
        wantsReverse: Boolean,
        speed: Double,
        absSpeed: Double,
        activeGradeSin: Double,
        steepBlend: Double,
        steerMag: Double,
        dt: Double,
        massKg: Double,
        idleRpm: Double,
        redlineRpm: Double,
        fwdGears: List<GearRatioSpec>,
        revGears: List<GearRatioSpec>,
        finalDriveRatio: Double,
        radiusM: Double,
        coupledRpmFor: (Double, Int) -> Double,
        engineTorqueNm: (Double) -> Double,
    ) {
        if (shiftTimerS > 0.0) {
            shiftTimerS = (shiftTimerS - dt).coerceAtLeast(0.0)
            if (shiftTimerS <= 0.0 && pendingGear != 0) {
                currentGear = pendingGear
                pendingGear = 0
                shiftCooldownS = config.shiftCooldownSeconds
            }
            return
        }

        fun bestGear(forward: Boolean): Int {
            val table = if (forward) fwdGears else revGears
            if (table.isEmpty()) return 0
            if (table.size == 1 || absSpeed < 1.2) return table.first().gearIndex
            val desiredRatio = if (activeGradeSin > 0.10) 0.72 else 0.62
            var chosen = table.first().gearIndex
            for (g in table) {
                val rpm = coupledRpmFor(absSpeed, g.gearIndex)
                chosen = g.gearIndex
                if (rpm <= redlineRpm * desiredRatio) break
            }
            return chosen
        }

        if (wantsForward && currentGear <= 0) {
            currentGear = bestGear(true)
            shiftCooldownS = config.shiftCooldownSeconds * 0.5
            return
        }
        if (wantsReverse && currentGear >= 0) {
            currentGear = bestGear(false)
            shiftCooldownS = config.shiftCooldownSeconds * 0.5
            return
        }
        if (!wantsForward && !wantsReverse) {
            if (absSpeed < 0.35 && steerMag < 0.10) {
                currentGear = 0
                return
            }
            if (steerMag >= 0.10 && currentGear == 0) {
                currentGear = fwdGears.firstOrNull()?.gearIndex ?: 1
                return
            }
            return
        }
        if (shiftCooldownS > 0.0) return

        val inForward = currentGear > 0
        val table = if (inForward) fwdGears else revGears
        val idx = table.indexOfFirst { it.gearIndex == currentGear }.takeIf { it >= 0 } ?: 0
        val coupledRpm = coupledRpmFor(speed, currentGear)

        val uphillFactor = activeGradeSin.coerceIn(0.0, 0.55)
        val shiftUpRpm = redlineRpm * (0.88 + 0.10 * (uphillFactor / 0.45).coerceIn(0.0, 1.0)).coerceAtMost(0.96)
        val shiftDownRpm = redlineRpm * (0.50 + 0.18 * (uphillFactor / 0.45).coerceIn(0.0, 1.0)).coerceAtMost(0.74)

        // 1. 优先降挡（支持上坡负载过大跨 2 挡 Kickdown）
        if (idx > 0) {
            val curTorque = engineTorqueNm(max(coupledRpm, idleRpm))
            val curForce = curTorque * table[idx].torqueMultiplier * finalDriveRatio * config.drivetrainEfficiency / radiusM
            val gradeResist = effectiveGradeResistanceN(massKg, max(0.0, activeGradeSin), steepBlend)
            val rollResist = config.rollingResistanceCoeff * massKg * GRAVITY
            val overloaded = activeGradeSin > 0.08 && curForce < (gradeResist + rollResist) * 1.18
            if (coupledRpm < shiftDownRpm || overloaded) {
                var targetIdx = idx - 1
                if (targetIdx > 0 && activeGradeSin > 0.08) {
                    val twoDownGear = table[idx - 2].gearIndex
                    if (coupledRpmFor(speed, twoDownGear) <= redlineRpm * 0.88) {
                        targetIdx = idx - 2
                    }
                }
                val targetGear = table[targetIdx].gearIndex
                if (coupledRpmFor(speed, targetGear) <= redlineRpm * 1.05) {
                    beginShift(targetGear)
                    return
                }
            }
        }

        // 2. 升挡检查（平地与缓坡严格维持基线 1.20 裕度；真实陡坡按 steepBlend 平滑放宽并启用红线防死锁保护）
        if (idx < table.lastIndex && coupledRpm >= shiftUpRpm) {
            val nextGear = table[idx + 1].gearIndex
            val nextRpm = coupledRpmFor(speed, nextGear)
            val nextTorque = engineTorqueNm(max(nextRpm, idleRpm))
            val nextForce = nextTorque * table[idx + 1].torqueMultiplier * finalDriveRatio * config.drivetrainEfficiency / radiusM
            val gradeResist = effectiveGradeResistanceN(massKg, max(0.0, activeGradeSin), steepBlend)
            val rollResist = config.rollingResistanceCoeff * massKg * GRAVITY
            val aeroResist = 0.5 * AIR_DENSITY * config.dragAreaM2 * absSpeed * absSpeed
            val pullMargin = 1.20 - 0.12 * steepBlend
            val nearRedlineCutoff = steepBlend > 0.25 && coupledRpm >= redlineRpm * 0.97
            val nextCanPull = activeGradeSin <= 0.05
                || nextForce > (gradeResist + rollResist + aeroResist) * pullMargin
                || (nearRedlineCutoff && nextForce > (gradeResist + rollResist) * 0.72)
            if (nextRpm >= idleRpm * 1.05 && nextCanPull) {
                beginShift(nextGear)
            }
        }
    }

    private fun beginShift(targetGear: Int) {
        if (targetGear == currentGear) return
        if (config.shiftDurationSeconds <= 1.0e-4) {
            currentGear = targetGear
            pendingGear = 0
            shiftTimerS = 0.0
            shiftCooldownS = config.shiftCooldownSeconds
        } else {
            pendingGear = targetGear
            shiftTimerS = config.shiftDurationSeconds
        }
    }

    companion object {
        private const val FULL_CLIMB_RISE = 0.7071067811865476
        private const val MAX_CLIMB_ACCEL_MULTIPLIER = 3.0
        private const val LOW_SPEED_CLIMB_HEADROOM_MPS = 0.80
        private const val LOW_SPEED_CLIMB_PLATEAU_MPS = 2.5
        private const val LOW_SPEED_CLIMB_BLEND_END_MPS = 3.8

        private const val GRAVITY = 9.80665
        private const val AIR_DENSITY = 1.225
        private const val RPM_TORQUE_CONST = 9549.29658551372
        private const val THROTTLE_DEADZONE = 0.02
        private const val REVERSE_ENGAGE_SPEED_MPS = 1.5
    }
}
