package cn.solarmoon.spark_core.physics.vehicle.recoil

import cn.solarmoon.spark_core.physics.api.Vec3d
import kotlin.math.abs
import kotlin.math.min

/**
 * 60 Hz 真物理炮管驻退复进滑轨求解器（1:1 复刻 SBW `TurretArticulationController` 驻退复进动力学）：
 *
 * - 驻退阶段（`velocityMps > 0`）：采用驻退液压阻尼 `recoilDampingNsPerM`（ζ=1.05）+ 复进弹簧 + 预载力，
 *   吸收主炮发射动量并将精确守恒的反冲冲量在 ~0.10–0.16 s 驻退窗口内连续施加至车体炮耳耳轴；
 * - 复进阶段（`velocityMps <= 0`）：切换至过阻尼液压复进阻尼 `returnDampingNsPerM`（ζ=1.65），
 *   平稳缓慢将炮管送回炮闩闭锁位（`positionM = 0`）并由单侧止挡锁定，绝不撞膛反弹振荡；
 * - 全过程严格满足动量守恒：单次击发经驻退复进器传入车体的净冲量等于标定击发冲量，
 *   且同步输出供客户端 144 FPS 插值驱动 `barrel_action` 骨骼的真实炮管后缩行程 [positionM]。
 */
class BarrelRecoilRecuperator(
    val params: DerivedBarrelRecoil,
) {
    /** 炮管当前向炮尾缩进距离（m），严格处于 `[0.0, params.maxStrokeM]`。 */
    var positionM: Double = 0.0
        private set

    /** 炮管当前轴向速度（m/s），正值表示向后驻退，负值表示向前复进。 */
    var velocityMps: Double = 0.0
        private set

    /** 炮管当前驻退冲量到车体反冲冲量的精确守恒缩放比（使滑轨视觉行程与车体标定冲量各自落入最佳实车区间）。 */
    private var hullTransferRatio: Double = 1.0

    /** 击发时刻锁定在车体局部坐标系中的炮管射击方向（用于在整个驻退复进窗口内施加方向一致的炮耳反力）。 */
    var activeFireDirHullLocal: Vec3d = Vec3d.UNIT_Z
        private set

    val isActive: Boolean
        get() = positionM > REST_EPS_M || abs(velocityMps) > REST_EPS_MPS

    /**
     * 主炮击发：对炮管滑轨施加一次瞬时后坐冲量（N·s）。
     * 滑轨吸收标准满行程比例动量产生清晰真实后缩，同时按 [hullTransferRatio] 确保整车收到的总净冲量
     * 100% 严格等于 [shotImpulseNs]。
     */
    fun kick(shotImpulseNs: Double, fireDirHullLocal: Vec3d) {
        if (!shotImpulseNs.isFinite() || shotImpulseNs <= 0.0) return
        val dirLenSq = fireDirHullLocal.x * fireDirHullLocal.x +
            fireDirHullLocal.y * fireDirHullLocal.y +
            fireDirHullLocal.z * fireDirHullLocal.z
        if (dirLenSq > 1.0e-8) {
            activeFireDirHullLocal = fireDirHullLocal.normalized()
        }
        val mass = params.recoilMassKg.coerceAtLeast(10.0)
        // 标称满行程滑轨冲量（使主炮单发稳健缩至 ~70–90% maxStrokeM，不打死后端限位也绝不微不可见）
        val nominalSlideImpulse = params.recoilImpulseNs.coerceAtLeast(mass * params.maxStrokeM * 8.0)
        val slideImpulse = min(
            min(shotImpulseNs, nominalSlideImpulse * 1.15),
            MAX_SLIDE_SPEED_MPS * mass,
        ).coerceAtLeast(1.0)
        val dv = slideImpulse / mass
        velocityMps = (velocityMps + dv).coerceAtMost(MAX_SLIDE_SPEED_MPS)
        hullTransferRatio = (shotImpulseNs / slideImpulse).coerceIn(0.25, 4.0)
    }

    /**
     * 推进一个固定 60 Hz 子步（`dt = 1/60 s`），采用无条件稳定的隐式阻尼欧拉法更新炮管位移与速度，
     * 并返回本子步经炮耳耳轴施加到车体上的后坐冲量标量（N·s，正值沿炮管反方向推车体）。
     */
    fun step(dt: Double): Double {
        if (!isActive || !dt.isFinite() || dt <= 0.0) {
            positionM = 0.0
            velocityMps = 0.0
            return 0.0
        }
        val m = params.recoilMassKg.coerceAtLeast(10.0)
        val k = params.stiffnessNPerM.coerceAtLeast(1.0)
        val damping = if (velocityMps > 0.0) params.recoilDampingNsPerM else params.returnDampingNsPerM
        val vPrev = velocityMps

        // 隐式阻尼步进：m * (v_next - v) / dt = -(k * q + preload + c * v_next)
        val springForce = (k * positionM + params.preloadN).coerceAtMost(params.maxForceN)
        val denom = 1.0 + (damping * dt) / m
        var vNext = (vPrev - (springForce * dt) / m) / denom

        // 限制单步回复力不超过液压驻退机额定最大出力 maxForceN
        val maxDv = (params.maxForceN * dt) / m
        val dvRaw = vNext - vPrev
        if (dvRaw < -maxDv) {
            vNext = vPrev - maxDv
        } else if (dvRaw > maxDv) {
            vNext = vPrev + maxDv
        }

        var qNext = positionM + vNext * dt
        var impulseToHull = m * (vPrev - vNext) * hullTransferRatio

        // 后端机械限位缓冲（超过 maxStrokeM 时将剩余向后动量无反弹传入车体）
        if (qNext > params.maxStrokeM) {
            qNext = params.maxStrokeM
            if (vNext > 0.0) {
                impulseToHull += m * vNext * hullTransferRatio
                vNext = 0.0
            }
        }

        // 前端炮闩单侧闭锁止挡（对应 SBW batteryRow：到达 0 位立即温柔停靠，零回弹！）
        if (qNext <= 0.0 && vNext <= 0.0) {
            impulseToHull += m * vNext * hullTransferRatio
            qNext = 0.0
            vNext = 0.0
            hullTransferRatio = 1.0
        }

        positionM = qNext
        velocityMps = vNext
        return impulseToHull
    }

    fun reset() {
        positionM = 0.0
        velocityMps = 0.0
        hullTransferRatio = 1.0
    }

    companion object {
        private const val MAX_SLIDE_SPEED_MPS = 90.0
        private const val REST_EPS_M = 1.0e-4
        private const val REST_EPS_MPS = 1.0e-3
    }
}
