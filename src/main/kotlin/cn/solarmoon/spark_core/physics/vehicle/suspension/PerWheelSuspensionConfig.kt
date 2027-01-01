package cn.solarmoon.spark_core.physics.vehicle.suspension

import cn.solarmoon.spark_core.SparkCore

enum class SuspensionMode {
    INDEPENDENT_TORSION,
    COIL_SPRING,
    /** 硬性悬挂：不允许通过单轮覆写修改刚度、阻尼或行程。 */
    RIGID,
}

data class WheelSuspensionParams(
    val stiffnessNm: Double,
    val dampingNsPerM: Double,
    val restPositionM: Double = 0.0,
    val lowerLimitM: Double = -0.22,
    val upperLimitM: Double = 0.22,
    val maxForceN: Double = 900_000.0,
    val wheelRadiusM: Double = 0.36,
)

/**
 * 单轮可调悬挂配置与硬性悬挂校验器。
 * 保证支持每个负重轮单独微调刚度/阻尼/行程，同时在硬性悬挂模式下严格拒绝调参覆写。
 */
data class GroundSuspensionProfile(
    val mode: SuspensionMode = SuspensionMode.INDEPENDENT_TORSION,
    val defaultParams: WheelSuspensionParams = WheelSuspensionParams(420_000.0, 32_000.0),
    val perWheelOverrides: Map<String, WheelSuspensionParams> = emptyMap(),
) {
    fun resolveForWheel(wheelId: String): WheelSuspensionParams {
        if (mode == SuspensionMode.RIGID) {
            if (perWheelOverrides.containsKey(wheelId)) {
                SparkCore.LOGGER.warn(
                    "Ignored per-wheel suspension override for '{}' because suspension mode is RIGID.",
                    wheelId
                )
            }
            return WheelSuspensionParams(
                stiffnessNm = 0.0,
                dampingNsPerM = 0.0,
                restPositionM = 0.0,
                lowerLimitM = 0.0,
                upperLimitM = 0.0,
                maxForceN = 0.0,
                wheelRadiusM = defaultParams.wheelRadiusM,
            )
        }
        return perWheelOverrides[wheelId] ?: defaultParams
    }

    fun validate(): List<String> {
        val issues = ArrayList<String>()
        if (mode == SuspensionMode.RIGID && perWheelOverrides.isNotEmpty()) {
            issues.add("Suspension mode is RIGID; per-wheel overrides (${perWheelOverrides.keys}) are disallowed and will be ignored.")
        }
        for ((id, p) in perWheelOverrides) {
            if (p.stiffnessNm < 0.0 || p.dampingNsPerM < 0.0 || p.lowerLimitM > p.upperLimitM) {
                issues.add("Invalid suspension parameters on wheel '$id': $p")
            }
        }
        return issues
    }
}
