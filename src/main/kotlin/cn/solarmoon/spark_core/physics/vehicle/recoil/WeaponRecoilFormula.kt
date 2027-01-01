package cn.solarmoon.spark_core.physics.vehicle.recoil

import cn.solarmoon.spark_core.physics.api.Vec3d
import kotlin.math.PI
import kotlin.math.max
import kotlin.math.pow
import kotlin.math.sqrt

/**
 * 1:1 复刻 SBW 单发载具武器的弹道与后坐力系数输入（纯值类型，无 Minecraft 依赖）。
 */
data class WeaponBallisticsInput @JvmOverloads constructor(
    /** 单发直击伤害。 */
    val damage: Double = 0.0,
    /** 单发爆炸伤害。 */
    val explosionDamage: Double = 0.0,
    /** 爆炸半径（格）。 */
    val explosionRadius: Double = 0.0,
    /** 弹丸初速（格/tick；1 格/tick = 20 m/s）。 */
    val velocity: Double = 0.0,
    /** 单次击发弹丸数（最小 1）。 */
    val projectileAmount: Int = 1,
    /** 武器独立精简后坐力系数（null/<0 回退 legacyRecoilForce；0 关闭该武器物理后坐）。 */
    val recoilFactor: Double? = null,
    /** 兼容旧 RecoilForce 字段。 */
    val legacyRecoilForce: Double = 0.0,
) {
    fun effectiveWeaponFactor(): Double {
        val explicit = recoilFactor
        if (explicit != null && explicit.isFinite() && explicit >= 0.0) {
            return explicit
        }
        return if (legacyRecoilForce.isFinite() && legacyRecoilForce > 0.0) legacyRecoilForce else 0.0
    }
}

/**
 * 由精简系数字段经预封装物理公式自动推导出的炮管滑轨 / 液压驻退复进器全套 SI 参数（1:1 对齐 SBW）。
 */
data class DerivedBarrelRecoil(
    val recoilMassKg: Double,
    val maxStrokeM: Double,
    val stiffnessNPerM: Double,
    val recoilDampingNsPerM: Double,
    val returnDampingNsPerM: Double,
    val preloadN: Double,
    val maxForceN: Double,
    val recoilImpulseNs: Double,
    val recoilFactor: Double = 1.0,
    val returnSpeedFactor: Double = 1.0,
)

/**
 * 精简系数字段武器后坐力配置：
 * 每个载具的每一门武器只需配置一个无量纲 [recoilFactor]（0 = 关闭该武器物理后坐，1.0 = 标准标定），
 * 以及是否驱动主炮炮管物理驻退滑轨 [drivesBarrelSlide]，其余冲量与驻退复进参数全部由预封装公式自动闭合。
 */
data class WeaponRecoilSpec @JvmOverloads constructor(
    /** 精简主控系数：0 = 无后坐，1.0 = 该口径标准标定后坐，>1.0 按比例增强。 */
    val recoilFactor: Double = 1.0,
    /** 武器口径（毫米）；主炮 ~120/125mm，同轴机枪 ~7.62mm，重机枪 ~12.7mm，烟幕发射器 ~81mm。 */
    val caliberMm: Double = 120.0,
    /** 炮口初速（m/s）；<= 0 时按口径自动估算典型初速。 */
    val muzzleVelocityMs: Double = 1650.0,
    /** 可选弹丸质量（kg）；<= 0 时按口径经验律自动估算。 */
    val projectileMassKg: Double = -1.0,
    /** 燃气后效系数（实车滑膛炮通常 ~1.25–1.35）。 */
    val gasMultiplier: Double = 1.35,
    /** 单发最大安全冲量限幅（N·s），防止极端误填参数导致多体数值发散。 */
    val maxImpulseNs: Double = WeaponRecoilFormula.MAX_SHOT_IMPULSE_NS,
    /** 是否驱动主炮 60 Hz 物理炮管驻退复进滑轨（主炮 true；同轴机枪/烟幕 false）。 */
    val drivesBarrelSlide: Boolean = false,
    /** 可选炮口动能（kJ）；仅在显式提供且口径未指定弹丸质量时辅助校核。 */
    val muzzleEnergyKj: Double = -1.0,
)

/**
 * 1:1 复刻 SBW 载具武器物理后坐力与炮管驻退复进器预封装公式引擎：
 * - 支持仅凭精简系数（武器级 `recoil_factor`、整车级 `recoil_factor`、炮管级 `barrel_recoil.recoil_factor`）
 *   自动推导 60 Hz 绝对稳定的炮管驻退弹簧刚度、非对称液压阻尼与单发物理冲量；
 * - 严格保留每武器独立可配能力（主炮 APFSDS / HEAT / HE、同轴机枪、烟幕发射器各算各的，互不串扰）。
 */
object WeaponRecoilFormula {

    /** 60 Hz 下默认标准复进固有频率（Hz）：ω_n * dt ≈ 0.174 << 1.0，数值绝对稳定。 */
    const val BASE_RETURN_FREQUENCY_HZ: Double = 1.66

    /** 驻退阶段临界阻尼比（吸收发射冲击，抑制打底反弹）。 */
    const val RECOIL_DAMPING_RATIO: Double = 1.05

    /** 复进阶段临界阻尼比（过阻尼平稳回膛，避免炮管回弹振荡）。 */
    const val RETURN_DAMPING_RATIO: Double = 1.65

    /** 标准重力加速度（m/s²），用于计算大仰角不滑膛预载力。 */
    const val STANDARD_GRAVITY: Double = 9.81

    /** 默认整车质量回退（kg）。 */
    const val DEFAULT_VEHICLE_MASS_KG: Double = 50_000.0

    /** 单发物理冲量安全上限（N·s）。 */
    const val MAX_SHOT_IMPULSE_NS: Double = 500_000.0

    /**
     * 实车炮口动量到 60 Hz Rapier/扭杆多体体感标定增益（对齐 SBW T-90A/M1A2 实机标定 38–55 kN·s 区间）：
     * 使 46–63 t 重坦开火产生清晰的 2.5°–4.5° 车体俯仰/侧倾与负重轮起伏，绝不过轻无感也不浮夸翻车。
     */
    const val CALIBRATED_IMPULSE_GAIN: Double = 2.60

    private const val REFERENCE_STROKE_M: Double = 0.55
    private const val REFERENCE_VELOCITY_MPS: Double = 400.0
    private const val LOW_VELOCITY_THRESHOLD_MPS: Double = 160.0
    private const val CALIBER_IMPULSE_COEFF: Double = 95.0
    private const val CALIBER_POWER_EXPONENT: Double = 0.90
    private const val FALLBACK_NON_BALLISTIC_IMPULSE_NS: Double = 1_000.0

    /**
     * SBW 原版弹道当量基准冲量（N·s），用于纯弹道伤害/初速输入场景。
     */
    @JvmStatic
    fun computeBaseCaliberImpulseNs(weapon: WeaponBallisticsInput): Double {
        val dmg = if (weapon.damage.isFinite()) weapon.damage.coerceAtLeast(0.0) else 0.0
        val expDmg = if (weapon.explosionDamage.isFinite()) weapon.explosionDamage.coerceAtLeast(0.0) else 0.0
        val expRad = if (weapon.explosionRadius.isFinite()) weapon.explosionRadius.coerceAtLeast(0.0) else 0.0
        val powerIndex = dmg + 0.60 * expDmg + 2.0 * expRad * expRad
        val pellets = weapon.projectileAmount.coerceIn(1, 32).toDouble()
        if (powerIndex <= 1.0e-3) {
            return FALLBACK_NON_BALLISTIC_IMPULSE_NS * pellets
        }
        val rawVel = if (weapon.velocity.isFinite()) weapon.velocity else 0.0
        val effectiveVelMps = when {
            rawVel <= 0.0 -> 300.0
            rawVel >= 10_000.0 -> REFERENCE_VELOCITY_MPS
            else -> (rawVel * 20.0).coerceIn(15.0, 1_500.0)
        }
        val speedFactor = if (effectiveVelMps < LOW_VELOCITY_THRESHOLD_MPS) {
            val baseAtLow = (LOW_VELOCITY_THRESHOLD_MPS / REFERENCE_VELOCITY_MPS).pow(0.35)
            (effectiveVelMps / LOW_VELOCITY_THRESHOLD_MPS).pow(1.2) * baseAtLow
        } else {
            (effectiveVelMps / REFERENCE_VELOCITY_MPS).pow(0.35).coerceIn(0.60, 1.45)
        }
        val perProjectile = (CALIBER_IMPULSE_COEFF * powerIndex.pow(CALIBER_POWER_EXPONENT) * speedFactor)
            .coerceIn(60.0, 150_000.0)
        return (perProjectile * pellets).coerceAtMost(MAX_SHOT_IMPULSE_NS)
    }

    /**
     * 按口径/初速/动能闭环估算单发标定后坐冲量（N·s）。
     * 完整覆盖 7.62mm/12.7mm 机枪、30mm 机炮、81mm 烟幕榴弹、105/120/125mm 滑膛主炮。
     */
    @JvmStatic
    fun computeImpulseMagnitudeNs(spec: WeaponRecoilSpec): Double {
        if (!spec.recoilFactor.isFinite() || spec.recoilFactor <= 0.0) return 0.0
        val caliber = if (spec.caliberMm.isFinite() && spec.caliberMm > 0.0) spec.caliberMm else 120.0
        val velocity = when {
            spec.muzzleVelocityMs.isFinite() && spec.muzzleVelocityMs > 0.0 -> spec.muzzleVelocityMs.coerceAtLeast(15.0)
            caliber >= 90.0 -> 1650.0
            caliber >= 60.0 -> 45.0
            caliber >= 20.0 -> 960.0
            else -> 850.0
        }
        val massKg = when {
            spec.projectileMassKg.isFinite() && spec.projectileMassKg > 0.0 -> spec.projectileMassKg
            spec.muzzleEnergyKj.isFinite() && spec.muzzleEnergyKj > 0.0 && velocity >= 100.0 -> {
                // 由炮口动能 E = 1/2 m v^2 反推等效弹丸质量，并限制在口径合理物理包络内
                val energyMass = (2.0 * spec.muzzleEnergyKj * 1_000.0) / (velocity * velocity)
                val nominal = estimateMassByCaliberKg(caliber)
                energyMass.coerceIn(nominal * 0.45, nominal * 2.2)
            }
            else -> estimateMassByCaliberKg(caliber)
        }
        val gas = if (spec.gasMultiplier.isFinite() && spec.gasMultiplier > 0.0) spec.gasMultiplier else 1.25
        val rawMomentumNs = massKg * velocity * gas
        // 实车动量经统一 SBW 标定增益映射（低速抛射烟幕/迫击炮保持自然柔和反冲）
        val calibrated = rawMomentumNs * CALIBRATED_IMPULSE_GAIN * spec.recoilFactor
        val cap = if (spec.maxImpulseNs.isFinite() && spec.maxImpulseNs > 0.0) spec.maxImpulseNs else MAX_SHOT_IMPULSE_NS
        return calibrated.coerceIn(0.0, cap.coerceAtMost(MAX_SHOT_IMPULSE_NS))
    }

    /**
     * 综合单武器配置、整车总后坐系数与主炮滑轨系数的最终击发冲量（N·s）。
     */
    @JvmStatic
    @JvmOverloads
    fun computeShotImpulseNs(
        spec: WeaponRecoilSpec,
        vehicleRecoilFactor: Double = 1.0,
        barrelRecoil: DerivedBarrelRecoil? = null,
    ): Double {
        if (!vehicleRecoilFactor.isFinite() || vehicleRecoilFactor <= 0.0) return 0.0
        val base = computeImpulseMagnitudeNs(spec)
        if (base <= 0.0) return 0.0
        val slideScale = if (spec.drivesBarrelSlide && barrelRecoil != null) {
            if (!barrelRecoil.recoilFactor.isFinite() || barrelRecoil.recoilFactor <= 0.0) return 0.0
            barrelRecoil.recoilFactor
        } else {
            1.0
        }
        val cap = if (spec.maxImpulseNs.isFinite() && spec.maxImpulseNs > 0.0) spec.maxImpulseNs else MAX_SHOT_IMPULSE_NS
        return (base * vehicleRecoilFactor * slideScale).coerceIn(0.0, cap.coerceAtMost(MAX_SHOT_IMPULSE_NS))
    }

    /**
     * 沿炮口世界射击方向的反方向生成完整点冲量向量（N·s）。
     */
    @JvmStatic
    fun computeImpulseVectorWorld(spec: WeaponRecoilSpec, fireDirectionWorld: Vec3d): Vec3d {
        val mag = computeImpulseMagnitudeNs(spec)
        if (mag <= 1e-6) return Vec3d.ZERO
        return fireDirectionWorld.normalized() * (-mag)
    }

    /**
     * 1:1 复刻 SBW [WeaponRecoilFormula.deriveBarrelRecoil]：
     * 通过精简系数字段自动推导 60 Hz 物理稳定的炮管滑轨与非对称液压驻退复进器全套 SI 参数。
     */
    @JvmStatic
    @JvmOverloads
    fun deriveBarrelRecoil(
        vehicleMassKg: Double = DEFAULT_VEHICLE_MASS_KG,
        recoilFactor: Double = 1.0,
        returnSpeedFactor: Double = 1.0,
        maxStrokeM: Double? = null,
        recoilMassKgOverride: Double? = null,
        stiffnessNPerMOverride: Double? = null,
        recoilDampingNsPerMOverride: Double? = null,
        returnDampingNsPerMOverride: Double? = null,
        preloadNOverride: Double? = null,
        maxForceNOverride: Double? = null,
        recoilImpulseNsOverride: Double? = null,
    ): DerivedBarrelRecoil {
        val safeVehicleMass = if (vehicleMassKg.isFinite() && vehicleMassKg > 0.0) {
            vehicleMassKg.coerceAtLeast(1_000.0)
        } else {
            DEFAULT_VEHICLE_MASS_KG
        }
        val safeRecoilFactor = if (recoilFactor.isFinite()) recoilFactor.coerceAtLeast(0.0) else 1.0
        val safeReturnFactor = if (returnSpeedFactor.isFinite()) returnSpeedFactor.coerceIn(0.25, 3.0) else 1.0

        val stroke = (maxStrokeM?.takeIf { it.isFinite() && it > 0.02 } ?: run {
            val nominalMass = (safeVehicleMass * 0.045).coerceIn(180.0, 5_000.0)
            (0.18 + 0.37 * ((nominalMass - 200.0) / 2_200.0).coerceIn(0.0, 1.35)).coerceIn(0.18, 0.72)
        }).coerceIn(0.05, 1.20)
        val strokeScale = (stroke / REFERENCE_STROKE_M).coerceIn(0.35, 1.25)
        val derivedMass = (safeVehicleMass * 0.045 * strokeScale).coerceIn(180.0, 5_000.0)
        val authoredMass = recoilMassKgOverride?.takeIf { it.isFinite() && it > 0.0 }
        val effectiveMass = authoredMass ?: derivedMass

        val freqHz = (BASE_RETURN_FREQUENCY_HZ * sqrt(safeReturnFactor)).coerceIn(0.70, 3.20)
        val omega = 2.0 * PI * freqHz
        val stiffness = stiffnessNPerMOverride ?: (effectiveMass * omega * omega)
        val criticalScale = 2.0 * sqrt(max(stiffness * effectiveMass, 1.0))
        val recoilDamping = recoilDampingNsPerMOverride ?: (RECOIL_DAMPING_RATIO * criticalScale)
        val returnDamping = returnDampingNsPerMOverride ?: (RETURN_DAMPING_RATIO * criticalScale)

        val defaultPreload = (0.55 * effectiveMass * STANDARD_GRAVITY)
            .coerceAtMost(0.18 * stiffness * stroke)
            .coerceAtLeast(500.0)
        val preload = preloadNOverride ?: defaultPreload
        val defaultMaxForce = max(5.5 * stiffness * stroke + preload, 12.0 * preload)
        val maxForce = maxForceNOverride ?: max(defaultMaxForce, preload * 2.0 + 1_000.0)
        val defaultImpulse = (effectiveMass * stroke * omega * 2.75 * safeRecoilFactor)
            .coerceIn(0.0, MAX_SHOT_IMPULSE_NS)
        val impulse = recoilImpulseNsOverride ?: defaultImpulse

        return DerivedBarrelRecoil(
            recoilMassKg = effectiveMass,
            maxStrokeM = stroke,
            stiffnessNPerM = stiffness,
            recoilDampingNsPerM = recoilDamping,
            returnDampingNsPerM = returnDamping,
            preloadN = preload,
            maxForceN = maxForce,
            recoilImpulseNs = impulse,
            recoilFactor = safeRecoilFactor,
            returnSpeedFactor = safeReturnFactor,
        )
    }

    private fun estimateMassByCaliberKg(caliberMm: Double): Double {
        return if (caliberMm >= 20.0) {
            // 120mm -> 8.5 kg, 125mm -> 9.6 kg, 81mm -> 2.6 kg, 30mm -> 0.133 kg
            8.5 * (caliberMm / 120.0).pow(3.0)
        } else {
            // 12.7mm -> 0.046 kg, 7.62mm -> 0.015 kg（小口径枪弹截面密度分段连续）
            0.046 * (caliberMm / 12.7).pow(2.2)
        }
    }
}
