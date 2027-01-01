package cn.solarmoon.spark_core.physics.vehicle.turret

import cn.solarmoon.spark_core.physics.api.Quatd
import cn.solarmoon.spark_core.physics.api.Vec3d
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sign

data class TurretServoConfig(
    val yawMaxSpeedRadPerSec: Double = Math.toRadians(36.0),
    val pitchMaxSpeedRadPerSec: Double = Math.toRadians(22.0),
    val pitchMinRad: Double = Math.toRadians(-10.0),
    val pitchMaxRad: Double = Math.toRadians(20.0),
    val yawServoStiffness: Double = 180_000.0,
    val yawServoDamping: Double = 24_000.0,
    val yawMaxTorqueNm: Double = 220_000.0,
    val pitchServoStiffness: Double = 120_000.0,
    val pitchServoDamping: Double = 16_000.0,
    val pitchMaxTorqueNm: Double = 140_000.0,
    val stabilizerEnabled: Boolean = true,
    /** 物理防受阻死锁判定阈值（弧度）：指令与物理实测差超过该值且同向停滞时允许自由向未受阻反方向旋转。 */
    val stallErrorThresholdRad: Double = Math.toRadians(4.0),
)

data class TurretServoCommand(
    val yawTargetRad: Double,
    val yawTargetVelRadPerSec: Double,
    val pitchTargetRad: Double,
    val pitchTargetVelRadPerSec: Double,
    val yawBlockedDir: Int,   // -1 / 0 / +1
    val pitchBlockedDir: Int, // -1 / 0 / +1
)

/**
 * 物理炮塔统一伺服与双轴稳像仪控制器：
 * 1. 第一人称与第三人称统一采用固定最大角速度匀速追随目标方向，彻底消除转过头再回正的超调现象；
 * 2. 当炮塔/炮管因碰撞受阻时，自动同步指令参考点并允许玩家立刻向未受阻的反方向自由旋转，杜绝卡死；
 * 3. 开启双轴物理稳像仪时，基于车体实时世界四元数与物理角速度前馈，在颠簸爬坡时稳住炮口世界指向。
 */
class TurretArticulationController(var config: TurretServoConfig = TurretServoConfig()) {
    private var commandedYawRad: Double = 0.0
    private var commandedPitchRad: Double = 0.0
    private var initialized: Boolean = false

    fun reset(actualYawRad: Double, actualPitchRad: Double) {
        commandedYawRad = wrapRad(actualYawRad)
        commandedPitchRad = actualPitchRad.coerceIn(config.pitchMinRad, config.pitchMaxRad)
        initialized = true
    }

    /**
     * @param desiredWorldAimDir 玩家/火控期望瞄准的世界单位方向向量
     * @param hullRotation 车体实时物理四元数
     * @param hullAngularVelocityWorld 车体实时物理世界角速度（rad/s，用于稳像仪前馈抵消）
     * @param actualYawRad 多体方向机当前实测关节角（rad）
     * @param actualPitchRad 多体高低机当前实测关节角（rad）
     */
    fun step(
        desiredWorldAimDir: Vec3d,
        hullRotation: Quatd,
        hullAngularVelocityWorld: Vec3d,
        actualYawRad: Double,
        actualPitchRad: Double,
        dtSeconds: Double,
        hasPower: Boolean,
    ): TurretServoCommand {
        if (!initialized) {
            reset(actualYawRad, actualPitchRad)
        }
        if (!hasPower) {
            commandedYawRad = wrapRad(actualYawRad)
            commandedPitchRad = actualPitchRad.coerceIn(config.pitchMinRad, config.pitchMaxRad)
            return TurretServoCommand(commandedYawRad, 0.0, commandedPitchRad, 0.0, 0, 0)
        }

        // 将世界目标方向转换到车体局部坐标系（车头 +Z，上 +Y，右 +X）
        val localAim = hullRotation.conjugate().rotate(desiredWorldAimDir.normalized())
        val targetLocalYaw = atan2(-localAim.x, localAim.z)
        val horizLen = max(1e-6, kotlin.math.sqrt(localAim.x * localAim.x + localAim.z * localAim.z))
        val targetLocalPitch = atan2(localAim.y, horizLen).coerceIn(config.pitchMinRad, config.pitchMaxRad)

        // 1. 受阻检测与防卡死：若上次指令已超前物理实测较多，说明该方向遇到硬障碍
        val yawTrackingErr = wrapRad(commandedYawRad - actualYawRad)
        val yawDesiredDeltaFromActual = wrapRad(targetLocalYaw - actualYawRad)
        var yawBlockedDir = 0
        if (abs(yawTrackingErr) > config.stallErrorThresholdRad) {
            val blockedSign = sign(yawTrackingErr).toInt()
            if (sign(yawDesiredDeltaFromActual).toInt() == -blockedSign) {
                // 玩家正在向未受阻的反方向转：立即把指令锚点拉回实测角度，瞬间响应零延迟！
                commandedYawRad = wrapRad(actualYawRad)
            } else {
                yawBlockedDir = blockedSign
                // 防止指令积分越攒越远
                commandedYawRad = wrapRad(actualYawRad + blockedSign * config.stallErrorThresholdRad)
            }
        }

        val pitchTrackingErr = commandedPitchRad - actualPitchRad
        val pitchDesiredDeltaFromActual = targetLocalPitch - actualPitchRad
        var pitchBlockedDir = 0
        if (abs(pitchTrackingErr) > config.stallErrorThresholdRad) {
            val blockedSign = sign(pitchTrackingErr).toInt()
            if (sign(pitchDesiredDeltaFromActual).toInt() == -blockedSign) {
                commandedPitchRad = actualPitchRad
            } else {
                pitchBlockedDir = blockedSign
                commandedPitchRad = (actualPitchRad + blockedSign * config.stallErrorThresholdRad)
                    .coerceIn(config.pitchMinRad, config.pitchMaxRad)
            }
        }

        // 2. 第一/第三人称一致的固定最大角速度匀速推进（绝不超调回正）
        val yawDelta = wrapRad(targetLocalYaw - commandedYawRad)
        val maxYawStep = config.yawMaxSpeedRadPerSec * dtSeconds
        val appliedYawStep = yawDelta.coerceIn(-maxYawStep, maxYawStep)
        commandedYawRad = wrapRad(commandedYawRad + appliedYawStep)

        val pitchDelta = targetLocalPitch - commandedPitchRad
        val maxPitchStep = config.pitchMaxSpeedRadPerSec * dtSeconds
        val appliedPitchStep = pitchDelta.coerceIn(-maxPitchStep, maxPitchStep)
        commandedPitchRad = (commandedPitchRad + appliedPitchStep).coerceIn(config.pitchMinRad, config.pitchMaxRad)

        // 3. 双轴物理稳像仪前馈：用车体局部角速度反向抵消颠簸扰动
        var ffYawVel = appliedYawStep / max(1e-4, dtSeconds)
        var ffPitchVel = appliedPitchStep / max(1e-4, dtSeconds)
        if (config.stabilizerEnabled) {
            val localHullOmega = hullRotation.conjugate().rotate(hullAngularVelocityWorld)
            // 车体绕局部 Y 轴转 +omegaY，炮塔需反向补偿 -omegaY
            ffYawVel -= localHullOmega.y
            // 车体绕局部 X 轴俯仰 +omegaX（需按当前炮塔水平转角投影到炮管俯仰轴）
            val cosY = kotlin.math.cos(actualYawRad)
            val sinY = kotlin.math.sin(actualYawRad)
            val turretPitchAxisHullOmega = localHullOmega.x * cosY + localHullOmega.z * sinY
            ffPitchVel -= turretPitchAxisHullOmega
            ffYawVel = ffYawVel.coerceIn(-config.yawMaxSpeedRadPerSec * 1.6, config.yawMaxSpeedRadPerSec * 1.6)
            ffPitchVel = ffPitchVel.coerceIn(-config.pitchMaxSpeedRadPerSec * 1.6, config.pitchMaxSpeedRadPerSec * 1.6)
        }

        return TurretServoCommand(
            yawTargetRad = commandedYawRad,
            yawTargetVelRadPerSec = ffYawVel,
            pitchTargetRad = commandedPitchRad,
            pitchTargetVelRadPerSec = ffPitchVel,
            yawBlockedDir = yawBlockedDir,
            pitchBlockedDir = pitchBlockedDir,
        )
    }

    companion object {
        fun wrapRad(angle: Double): Double {
            var a = (angle + PI) % (2.0 * PI)
            if (a < 0.0) a += 2.0 * PI
            return a - PI
        }
    }
}
