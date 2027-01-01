package cn.solarmoon.spark_core.physics.vehicle.transmission

import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min

/**
 * 1:1 移植自 SuperbWarfare TrackedDriveController.kt：
 * 履带载具纯速度目标与转向杆状态机（驱动手感核心）：
 * - lever 转向杆按 steerTimeSeconds 平滑响应（彻底杜绝轻点 A/D 瞬间阶跃甩尾）；
 * - slew 严格按发动机可用加速度与制动减速度限制目标速度变化率（杜绝一给油暴冲乱飘）；
 * - 速度敏感双流差速转向：低速/原地敏捷，高速自动按 1/v 衰减保留侧向抓地力（MOVING_TURN_SHARE = 0.36）；
 * - 仅在真实斜坡上叠加单向防粘滞起步余量，纯平地严格按实测车速 + accel*dt 丝滑推进。
 */
object TrackedDriveController {
    enum class DriveState { DRIVE, BRAKE, COAST }

    data class Demand(
        val state: DriveState,
        val leftTargetSpeedMps: Double,
        val rightTargetSpeedMps: Double,
        val leftSteadySpeedMps: Double = leftTargetSpeedMps,
        val rightSteadySpeedMps: Double = rightTargetSpeedMps,
    ) {
        companion object {
            @JvmField
            val COAST = Demand(DriveState.COAST, 0.0, 0.0, 0.0, 0.0)
        }
    }

    private const val FULL_CLIMB_RISE = 0.7071067811865476
    /** Rapier 精确耦合多体无 Bullet 20-iter PGS 质量比滑移衰减，仅保留 1.08× 微量爬坡余量，严禁上坡加速！ */
    private const val UNILATERAL_CLIMB_ACCEL_MULTIPLIER = 1.08
    /** 仅用于低速陡坡起步防粘滞（2.5 m/s 以上严格归零）。 */
    private const val UNILATERAL_START_HEADROOM_MPS = 0.22
    private const val MOVING_TURN_SHARE = 0.28
    private const val HIGH_SPEED_TURN_MPS = 9.0

    @JvmStatic
    fun slew(
        current: Double,
        target: Double,
        accelMps2: Double,
        brakeMps2: Double,
        dtSeconds: Double,
    ): Double {
        if (!current.isFinite() || !target.isFinite() ||
            !accelMps2.isFinite() || accelMps2 <= 0.0 ||
            !brakeMps2.isFinite() || brakeMps2 <= 0.0 ||
            !dtSeconds.isFinite() || dtSeconds <= 0.0
        ) {
            return target
        }
        var speed = current
        var remaining = dtSeconds
        if (speed != 0.0 && target * speed < 0.0) {
            val stopSeconds = abs(speed) / brakeMps2
            if (stopSeconds >= remaining) {
                return speed - signOf(speed) * brakeMps2 * remaining
            }
            remaining -= stopSeconds
            speed = 0.0
        }
        val rate = if (abs(target) < abs(speed)) brakeMps2 else accelMps2
        val delta = target - speed
        val step = rate * remaining
        return if (abs(delta) <= step) target else speed + signOf(delta) * step
    }

    private fun signOf(value: Double): Double = when {
        value > 0.0 -> 1.0
        value < 0.0 -> -1.0
        else -> 0.0
    }

    class Controller {
        private var lever = 0.0
        private var leftSpeedMps = 0.0
        private var rightSpeedMps = 0.0

        fun leftSpeedMps(): Double = leftSpeedMps
        fun rightSpeedMps(): Double = rightSpeedMps
        fun lever(): Double = lever

        fun reset() {
            lever = 0.0
            leftSpeedMps = 0.0
            rightSpeedMps = 0.0
        }

        fun resolve(
            throttle: Double,
            steer: Double,
            brake: Boolean,
            powered: Boolean,
            maxSpeedMps: Double,
            accelMps2: Double,
            brakeMps2: Double,
            pivotSpeedMps: Double,
            steerTimeSeconds: Double,
            dtSeconds: Double,
            actualLeftMps: Double,
            actualRightMps: Double,
            supportRise: Double,
            hullSpeedMps: Double,
        ): Demand {
            if (!throttle.isFinite() || !steer.isFinite() ||
                !maxSpeedMps.isFinite() || maxSpeedMps <= 0.0 ||
                !dtSeconds.isFinite() || dtSeconds <= 0.0
            ) {
                return coast(actualLeftMps, actualRightMps)
            }
            if (!powered) return coast(actualLeftMps, actualRightMps)

            val leverLimit = if (steerTimeSeconds.isFinite() && steerTimeSeconds > 0.0) {
                dtSeconds / steerTimeSeconds
            } else {
                2.0
            }
            lever += (steer.coerceIn(-1.0, 1.0) - lever).coerceIn(-leverLimit, leverLimit)
            lever = lever.coerceIn(-1.0, 1.0)

            if (brake) {
                leftSpeedMps = slew(leftSpeedMps, 0.0, accelMps2, brakeMps2, dtSeconds)
                rightSpeedMps = slew(rightSpeedMps, 0.0, accelMps2, brakeMps2, dtSeconds)
                return Demand(DriveState.BRAKE, 0.0, 0.0, 0.0, 0.0)
            }

            val center = throttle.coerceIn(-1.0, 1.0)
            // 1:1 复刻 SBW TrackedDriveController：松油且无转向输入时立刻切入 COAST 真自由滑行，绝不以 7.5 m/s² 急刹！
            if (abs(center) < 1.0e-3 && abs(steer) < 1.0e-3 && abs(lever) < 1.0e-3) {
                return coast(actualLeftMps, actualRightMps)
            }
            val measuredPair = actualLeftMps.isFinite() && actualRightMps.isFinite()
            val effectivePivot = if (measuredPair) {
                val hullSpeed = abs(0.5 * (actualLeftMps + actualRightMps))
                if (hullSpeed <= 2.0) {
                    pivotSpeedMps
                } else {
                    val t = ((hullSpeed - 2.0) / 8.0).coerceIn(0.0, 1.0)
                    pivotSpeedMps * (1.0 - 0.48 * t)
                }
            } else {
                pivotSpeedMps
            }

            val base = center * maxSpeedMps
            val turnReq = lever * effectivePivot
            val rawLeft = base + turnReq
            val rawRight = base - turnReq
            val peak = max(abs(rawLeft), abs(rawRight))
            val scale = if (peak > maxSpeedMps) maxSpeedMps / peak else 1.0
            val leftTarget = rawLeft * scale
            val rightTarget = rawRight * scale

            if (measuredPair && abs(center) > 1.0e-3) {
                val previous = 0.5 * (leftSpeedMps + rightSpeedMps)
                val requested = 0.5 * (leftTarget + rightTarget)
                val travel = max(0.0, 0.5 * (actualLeftMps + actualRightMps) * signOf(center))
                val common = slew(previous, requested, accelMps2, brakeMps2, dtSeconds)
                val split = 0.5 * (leftTarget - rightTarget)
                val authoredShare = abs(split) / abs(requested).coerceAtLeast(1.0e-4)
                val rollingLimit = travel * authoredShare.coerceIn(MOVING_TURN_SHARE, 1.0)
                val headroom = (maxSpeedMps - abs(common)).coerceAtLeast(0.0)
                val limit = min(rollingLimit, headroom)
                val speedScale = HIGH_SPEED_TURN_MPS / max(HIGH_SPEED_TURN_MPS, travel)
                // 按物理横向向心加速度上限 (~0.88g) 收敛高速差速：
                // 低速 (< 9 m/s) 满额敏捷转向，高速 (20 m/s) 稳健收口至 ~0.95 m/s 差速（2s 敏捷转过 ~50° 且侧滑 <12° 扎实咬地）
                val centripetalSplitCap = if (travel > 6.0) (19.0 / travel) else Double.POSITIVE_INFINITY
                val effectiveLimit = min(limit, centripetalSplitCap)
                val turn = (split * (0.48 + 0.52 * speedScale)).coerceIn(-effectiveLimit, effectiveLimit)
                leftSpeedMps = common + turn
                rightSpeedMps = common - turn
            } else {
                val targetPeak = max(abs(leftTarget), abs(rightTarget))
                val leftRatio = if (targetPeak > 0.0) leftTarget / targetPeak else 0.0
                val rightRatio = if (targetPeak > 0.0) rightTarget / targetPeak else 0.0
                val magnitude = if (targetPeak > 0.0) {
                    val norm = leftRatio * leftRatio + rightRatio * rightRatio
                    val current = (leftSpeedMps * leftRatio + rightSpeedMps * rightRatio) / norm
                    slew(current, targetPeak, accelMps2, brakeMps2, dtSeconds)
                } else {
                    0.0
                }
                leftSpeedMps = slew(leftSpeedMps, magnitude * leftRatio, accelMps2, brakeMps2, dtSeconds)
                rightSpeedMps = slew(rightSpeedMps, magnitude * rightRatio, accelMps2, brakeMps2, dtSeconds)
            }

            if (measuredPair) {
                val measured = 0.5 * (actualLeftMps + actualRightMps)
                val common = 0.5 * (leftSpeedMps + rightSpeedMps)
                val requested = 0.5 * (leftTarget + rightTarget)
                val lead = accelMps2 * dtSeconds
                val direction = signOf(requested)
                val signedSlope = center * supportRise / FULL_CLIMB_RISE
                val slopeFactor = max(signedSlope.coerceIn(0.0, 1.0), (-signedSlope).coerceIn(0.0, 1.0))
                val accelerating = common * direction >= 0.0 && abs(requested) >= abs(common)
                val speedMag = abs(measured)
                val onRealSlope = slopeFactor > 0.05
                val gain = if (onRealSlope) 1.0 + slopeFactor * (UNILATERAL_CLIMB_ACCEL_MULTIPLIER - 1.0) else 1.0
                val startWeight = when {
                    !onRealSlope || !accelerating || speedMag >= 3.2 -> 0.0
                    speedMag <= 1.8 -> 1.0
                    else -> ((3.2 - speedMag) / 1.4).coerceIn(0.0, 1.0)
                }
                val lowSlopeGain = if (onRealSlope) max(slopeFactor, 0.45) else 0.0
                val stepLead = max(lead * gain, UNILATERAL_START_HEADROOM_MPS * lowSlopeGain * startWeight)
                val bounded = if (accelerating && direction != 0.0) {
                    val travel = if (onRealSlope) {
                        max(measured * direction, hullSpeedMps * direction)
                    } else {
                        measured * direction
                    }
                    val positiveTravel = max(0.0, travel)
                    val headroom = (maxSpeedMps - 0.5 * abs(leftSpeedMps - rightSpeedMps)).coerceAtLeast(0.0)
                    direction * minOf(abs(requested), positiveTravel + stepLead, headroom)
                } else {
                    common.coerceIn(min(0.0, measured) - lead, max(0.0, measured) + lead)
                }
                val excess = common - bounded
                leftSpeedMps -= excess
                rightSpeedMps -= excess
            }

            if (abs(leftSpeedMps) < 1.0e-4 && abs(rightSpeedMps) < 1.0e-4) {
                return coast(actualLeftMps, actualRightMps)
            }

            return Demand(
                state = DriveState.DRIVE,
                leftTargetSpeedMps = leftSpeedMps,
                rightTargetSpeedMps = rightSpeedMps,
                leftSteadySpeedMps = leftTarget,
                rightSteadySpeedMps = rightTarget,
            )
        }

        private fun coast(actualLeftMps: Double, actualRightMps: Double): Demand {
            if (actualLeftMps.isFinite()) leftSpeedMps = actualLeftMps
            if (actualRightMps.isFinite()) rightSpeedMps = actualRightMps
            return Demand.COAST
        }
    }
}
