package cn.solarmoon.spark_core.physics.vehicle.belt

import cn.solarmoon.spark_core.physics.api.PointWeightedRowSpec
import cn.solarmoon.spark_core.physics.api.Vec3d
import cn.solarmoon.spark_core.physics.api.WheelContactData
import cn.solarmoon.spark_core.physics.vehicle.transmission.TrackedDriveController
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * 1:1 移植自 SBW BeltPathTraction + TrackedContactDrive + TrackedServiceBrake + AnimatedBeltRuntime.updateCrestRows：
 * 基于履带下支重段路径与真实物理地形耦合的接触面摩擦力驱动、实测载荷坡度感知与求解器内凸棱支撑。
 */
object TrackedBeltPathDrive {
    /** cos(atan(2)) - 1e-4，允许 2:1 陡坡支撑，拒绝 3+ 格垂直墙。 */
    const val MIN_SUPPORT_NORMAL_Y = 0.4472135955 - 0.0001
    /** 直行/松舵满血 1.25g 履刺抓地（铁轨不飘），打舵时 0.96g 黄金平衡：高速满舵灵敏过弯且最大侧滑角锁死 <= 12° */
    const val LATERAL_GROUSER_FRICTION = 1.25
    const val STEERING_LATERAL_GROUSER_FRICTION = 0.96
    const val PIVOT_LATERAL_GROUSER_FRICTION = 0.30
    /** 1:1 对齐 SBW TrackedContactDrive 单向主动驱动反向滚动阻力系数 */
    const val ACTIVE_DRIVE_ROLLING_RATIO = 0.03
    /** 1:1 对齐 SBW 凸棱接触有效检测容差（2 mm，彻底告别 25 mm 空气垫拉丝） */
    const val CREST_CONTACT_MARGIN_M = 0.002
    /** SBW updateCrestRows 梯度法向分量防奇异下限 */
    const val MIN_CREST_GRADIENT_DENOM = 0.25
    /** SBW 凸棱最大允许向上弓起深度硬上限（m） */
    const val MAX_CREST_BOW_M = 0.25
    /** SBW 履带张紧前瞻激活间隙（m） */
    const val BELT_LOOKAHEAD_M = 0.05
    /** SBW 履带弹性张紧默认刚度 / 阻尼 / 最大张力 / 硬伸长容差 */
    const val BELT_STRETCH_STIFFNESS_N_PER_M = 2.0e6
    const val BELT_STRETCH_DAMPING_NS_PER_M = 6.0e4
    const val BELT_MAX_TENSION_N = 8.0e5
    const val BELT_HARD_STRETCH_M = 0.02

    /**
     * 1:1 移植自 SBW `TrackedContactDrive.SupportMotion`：
     * 载荷加权单侧履带真实接触速度与实测支撑坡度 `combinedRise`，支持剥离绕轮轴俯仰角速度污染。
     */
    class SupportMotion {
        private var ox = 0.0
        private var oy = 0.0
        private var oz = 0.0
        private var linX = 0.0
        private var linY = 0.0
        private var linZ = 0.0
        private var angX = 0.0
        private var angY = 0.0
        private var angZ = 0.0
        var loadNs: Double = 0.0
            private set

        fun begin(basePosition: Vec3d) {
            ox = basePosition.x; oy = basePosition.y; oz = basePosition.z
            linX = 0.0; linY = 0.0; linZ = 0.0
            angX = 0.0; angY = 0.0; angZ = 0.0
            loadNs = 0.0
        }

        fun record(point: Vec3d, tangent: Vec3d, normalImpulseNs: Double) {
            if (normalImpulseNs <= 0.0) return
            val rx = point.x - ox
            val ry = point.y - oy
            val rz = point.z - oz
            val tx = tangent.x * normalImpulseNs
            val ty = tangent.y * normalImpulseNs
            val tz = tangent.z * normalImpulseNs
            linX += tx; linY += ty; linZ += tz
            angX += ry * tz - rz * ty
            angY += rz * tx - rx * tz
            angZ += rx * ty - ry * tx
            loadNs += normalImpulseNs
        }

        fun speedMps(velocity: Vec3d, angularVelocity: Vec3d, fallbackMps: Double, upAxis: Vec3d? = null): Double {
            if (loadNs <= 0.0) return fallbackMps
            val translation = linX * velocity.x + linY * velocity.y + linZ * velocity.z
            val rotation = if (upAxis != null) {
                val yawRate = angularVelocity.x * upAxis.x + angularVelocity.y * upAxis.y + angularVelocity.z * upAxis.z
                angX * (upAxis.x * yawRate) + angY * (upAxis.y * yawRate) + angZ * (upAxis.z * yawRate)
            } else {
                angX * angularVelocity.x + angY * angularVelocity.y + angZ * angularVelocity.z
            }
            return (translation + rotation) / loadNs
        }

        fun combinedRise(other: SupportMotion): Double {
            val total = loadNs + other.loadNs
            return if (total > 0.0) (linY + other.linY) / total else 0.0
        }
    }

    /**
     * 1:1 移植自 SBW `TrackedContactDrive.conservativeDriveSpeed`：
     * 防着陆低头俯冲时轮底速度虚低导致的单步暴冲。
     */
    @JvmStatic
    @JvmOverloads
    fun conservativeDriveSpeed(
        throttle: Double,
        noPitchSpeedMps: Double,
        fullSpeedMps: Double,
        pitchRateRadPerS: Double = 0.0,
        wheelDepthM: Double = 0.45,
    ): Double {
        if (!noPitchSpeedMps.isFinite()) return fullSpeedMps
        if (throttle > 0.0 && pitchRateRadPerS.isFinite() && pitchRateRadPerS > 0.25) {
            val rawFull = if (fullSpeedMps.isFinite()) fullSpeedMps else noPitchSpeedMps
            val pitchCompensated = noPitchSpeedMps - min(pitchRateRadPerS * wheelDepthM, 0.50)
            return minOf(noPitchSpeedMps, rawFull, pitchCompensated)
        }
        return noPitchSpeedMps
    }

    /**
     * 1:1 移植自 SBW `TrackedContactDrive.driveGroupDirection`：
     * 仅在实际斜坡/入坡/折角/搓板过渡期（`slopeEngaged == true`）且主动驱动、未超极速、非内侧刻意减速转弯时
     * 开启单向主动驱动（`+1` 前进 / `-1` 倒车，反向仅保留 3% 滚动阻力），根除跨坡脚与隔行台阶前后轮反向急刹互锁！
     */
    @JvmStatic
    @JvmOverloads
    fun driveGroupDirection(
        state: TrackedDriveController.DriveState,
        targetSpeedMps: Double,
        steadySpeedMps: Double,
        measuredSideSpeedMps: Double,
        slopeEngaged: Boolean = true,
        measuredFullSpeedMps: Double = measuredSideSpeedMps,
        oppositeTargetSpeedMps: Double = targetSpeedMps,
    ): Int {
        if (state != TrackedDriveController.DriveState.DRIVE) return 0
        if (!slopeEngaged) return 0
        if (!targetSpeedMps.isFinite() || abs(targetSpeedMps) < 0.05) return 0
        val dir = if (targetSpeedMps > 0.0) 1 else -1
        val targetMag = abs(targetSpeedMps)
        val oppMag = if (oppositeTargetSpeedMps.isFinite()) abs(oppositeTargetSpeedMps) else targetMag
        val measuredInDir = measuredSideSpeedMps * dir
        // 内侧履带刻意减速转弯时保留双边制动，确保差速拉动转向精准有力
        if (targetMag + 0.05 < oppMag && targetMag < measuredInDir - 0.05) {
            return 0
        }
        // 超过稳态极速放宽阈值（上坡 +0.45 m/s）时切回双边摩擦保留限速
        val steadyMag = if (steadySpeedMps.isFinite() && abs(steadySpeedMps) > 0.05) abs(steadySpeedMps) else targetMag
        val capAllowance = if (slopeEngaged) 0.45 else -0.05
        if (measuredInDir > steadyMag + capAllowance || (measuredFullSpeedMps * dir) > steadyMag + capAllowance + 0.35) {
            return 0
        }
        return dir
    }

    /**
     * 1:1 移植自 SBW `BeltPathTraction`（Post-Solve 残余抓地路径助推）：
     * 在 `stepBatch` 求解完成后，根据真实回读的每轮法向/纵向/侧向冲量，按椭圆摩擦锥精确扣除车轮已消耗的抓地，
     * 每轮仅借出 50% 残余抓地给相邻前后两跨暴露底段面片与凸棱接触段，剥离俯仰角速度，并以左右双侧 2×2 交叉耦合施加冲量！
     */
    class PostSolveBeltPathTraction(
        wheelCount: Int,
        private val targetMps: Double,
        private val budgetNs: Double,
        private val friction: Double,
        private val lateralFriction: Double,
        private val axle: Vec3d,
        private val forward: Vec3d,
        private val maxStepDeltaMps: Double = Double.POSITIVE_INFINITY,
    ) {
        private val remainingGrip = DoubleArray(wheelCount)
        private var spentNs = 0.0
        private var gripNs = 0.0
        private var wpX = 0.0; private var wpY = 0.0; private var wpZ = 0.0
        private var wdX = 0.0; private var wdY = 0.0; private var wdZ = 0.0
        var appliedNs: Double = 0.0
            private set

        private fun remainingCapacity(normalNs: Double, longitudinalNs: Double, lateralNs: Double): Double {
            spentNs += abs(longitudinalNs)
            val latLimit = min(friction, lateralFriction) * normalNs
            if (normalNs <= 0.0 || latLimit <= 0.0) return 0.0
            val used = (lateralNs / latLimit).coerceIn(-1.0, 1.0)
            val available = friction * normalNs * sqrt((1.0 - used * used).coerceAtLeast(0.0))
            return (available - abs(longitudinalNs)).coerceAtLeast(0.0)
        }

        fun recordWheel(localWheelIdx: Int, normalNs: Double, longitudinalNs: Double, lateralNs: Double, supported: Boolean) {
            val cap = remainingCapacity(normalNs, longitudinalNs, lateralNs)
            if (supported && localWheelIdx in remainingGrip.indices) {
                remainingGrip[localWheelIdx] += cap
            }
        }

        fun includeSurfaces(contacts: List<BeltSurfaceContact>) {
            if (contacts.isEmpty() || remainingGrip.size < 2) return
            val coverage = DoubleArray(remainingGrip.size - 1)
            for (patch in contacts) {
                if (patch.span in coverage.indices) coverage[patch.span] += patch.coverage
            }
            for (patch in contacts) {
                if (patch.span !in coverage.indices) continue
                val grip = 0.5 * (remainingGrip[patch.span] + remainingGrip[patch.span + 1])
                if (grip <= 0.0) continue
                val tangent = beltDirection(patch.normal, axle, forward) ?: continue
                val fraction = patch.coverage / coverage[patch.span].coerceAtLeast(1.0)
                include(patch.point, tangent, grip * fraction)
            }
        }

        fun includeCrestPoint(point: Vec3d, normal: Vec3d, capacityNs: Double) {
            if (capacityNs <= 0.0 || !hasSupport(normal.y)) return
            val tangent = beltDirection(normal, axle, forward) ?: return
            include(point, tangent, capacityNs)
        }

        private fun include(point: Vec3d, tangent: Vec3d, capacity: Double) {
            if (capacity <= 0.0) return
            gripNs += capacity
            wpX += point.x * capacity; wpY += point.y * capacity; wpZ += point.z * capacity
            wdX += tangent.x * capacity; wdY += tangent.y * capacity; wdZ += tangent.z * capacity
        }

        data class TractionRequest(
            val owner: PostSolveBeltPathTraction,
            val point: Vec3d,
            val direction: Vec3d,
            val invMassSelf: Double,
            val momentUp: Double,
            val slip: Double,
            val impulse: Double,
        )

        fun buildRequest(
            hullComWorld: Vec3d,
            hullVelWorld: Vec3d,
            hullAngVelWorld: Vec3d,
            hullUpWorld: Vec3d,
            totalMassKg: Double,
            yawInertiaKgM2: Double,
        ): TractionRequest? {
            if (gripNs <= 0.0 || !targetMps.isFinite() || abs(targetMps) < 1.0e-4) return null
            val point = Vec3d(wpX / gripNs, wpY / gripNs, wpZ / gripNs)
            val tangent = Vec3d(wdX / gripNs, wdY / gripNs, wdZ / gripNs)
            val tLen = tangent.length()
            if (tLen < 1.0e-5) return null
            val dir = tangent * (1.0 / tLen)
            val r = point - hullComWorld
            val moment = r.cross(dir)
            val pitchRate = hullAngVelWorld.dot(axle)
            val angVelNoPitch = Vec3d(
                hullAngVelWorld.x - axle.x * pitchRate,
                hullAngVelWorld.y - axle.y * pitchRate,
                hullAngVelWorld.z - axle.z * pitchRate,
            )
            val speedMps = hullVelWorld.dot(dir) + angVelNoPitch.dot(moment)
            val rawSlip = targetMps - speedMps
            if (abs(rawSlip) < 1.0e-6 || rawSlip * targetMps <= 0.0) return null
            val slip = if (maxStepDeltaMps.isFinite() && maxStepDeltaMps > 0.0) {
                rawSlip.coerceIn(-maxStepDeltaMps, maxStepDeltaMps)
            } else {
                rawSlip
            }
            val capacity = min(budgetNs - spentNs, gripNs * tLen)
            if (capacity <= 0.0) return null
            val yawArm = moment.dot(hullUpWorld)
            val invM = (1.0 / max(500.0, totalMassKg)) + (yawArm * yawArm) / max(500.0, yawInertiaKgM2)
            if (invM <= 0.0) return null
            val impulse = (slip / invM).coerceIn(-capacity, capacity)
            return TractionRequest(this, point, dir, invM, yawArm, slip, impulse)
        }

        companion object {
            /** 左右双侧 2×2 交叉耦合缩放（1:1 对齐 SBW `BeltPathTraction.apply`）。 */
            @JvmStatic
            fun resolveCoupledScale(
                left: TractionRequest?,
                right: TractionRequest?,
                totalMassKg: Double,
                yawInertiaKgM2: Double,
            ): Double {
                if (left == null || right == null) return 1.0
                val cross = (left.direction.dot(right.direction) / max(500.0, totalMassKg)) +
                    (left.momentUp * right.momentUp) / max(500.0, yawInertiaKgM2)
                fun scaleFor(self: TractionRequest, other: TractionRequest): Double {
                    val change = self.invMassSelf * self.impulse + cross * other.impulse
                    return if (change * self.slip > 0.0 && abs(change) > abs(self.slip)) self.slip / change else 1.0
                }
                return min(scaleFor(left, right), scaleFor(right, left)).coerceIn(0.0, 1.0)
            }
        }
    }

    /** 单个凸棱槽位的 4 行并行求解器约束（1:1 复刻 SBW AnimatedBeltRuntime.updateCrestRows）：硬法向 + 柔法向 + 切向驱动 + 侧向防滑。 */
    data class CrestSolverRows(
        val hardNormal: PointWeightedRowSpec,
        val softNormal: PointWeightedRowSpec,
        val traction: PointWeightedRowSpec,
        val lateral: PointWeightedRowSpec,
    )

    /**
     * 1:1 复刻 SBW `AnimatedBeltRuntime.updateCrestRows` 四行并行凸棱约束：
     * 1. `hardNormal` 与 `softNormal` 并行激活，底盘获得完整 `1.0 * inwardNormalWorld` 雅可比，
     *    负重轮权重精确投影到悬架轴 `inwardNormalWorld.dot(hullUpWorld)`（已融合固定导轮由 Rust 层自动忽略不污染 link 0）；
     * 2. `traction` 沿履带凸棱切线方向直接施加求解器内履带切线驱动/驻坡制动，使无建坡过沟/骑坎时即使轮子悬空也能靠履带切线摩擦力顺滑拉出；
     * 3. `lateral` 沿车体横轴施加凸棱侧向防滑约束。
     */
    @JvmStatic
    fun buildSolverCrestFourRows(
        baseRowKey: Int,
        crest: BeltCrest?,
        worldPoint: Vec3d,
        inwardNormalWorld: Vec3d,
        hullAxleWorld: Vec3d,
        hullUpWorld: Vec3d,
        hullForwardWorld: Vec3d,
        beltSlackM: Double,
        linkIndexA: Int,
        linkIndexB: Int,
        totalMassKg: Double,
        targetSpeedMps: Double,
        sideBudgetForceN: Double,
        longitudinalMu: Double,
        lateralMu: Double,
        driveSign: Int,
        passive: Boolean,
        anchorWrapRadiusM: Double = 0.40,
        crestGradNormalProj: Double = 0.5,
    ): CrestSolverRows {
        val offHard = PointWeightedRowSpec(rowKey = baseRowKey)
        val offSoft = PointWeightedRowSpec(rowKey = baseRowKey + 1)
        val offTract = PointWeightedRowSpec(rowKey = baseRowKey + 2)
        val offLat = PointWeightedRowSpec(rowKey = baseRowKey + 3)

        if (crest == null || crest.depth <= CREST_CONTACT_MARGIN_M || !hasSupport(inwardNormalWorld.y)) {
            return CrestSolverRows(offHard, offSoft, offTract, offLat)
        }
        val station = crest.station.coerceIn(0.0, 1.0)
        val denom = max(crestGradNormalProj, MIN_CREST_GRADIENT_DENOM)
        val maxBowM = min(0.5 * anchorWrapRadiusM.coerceAtLeast(0.16), MAX_CREST_BOW_M)
        val bowGap = maxBowM - crest.depth
        val softGap = beltSlackM / denom
        val hardGap = min((beltSlackM + BELT_HARD_STRETCH_M) / denom, bowGap)
        if (softGap >= BELT_LOOKAHEAD_M && hardGap >= 0.0) {
            return CrestSolverRows(offHard, offSoft, offTract, offLat)
        }

        // 精确投影到负重轮悬架轴（SBW weighted_row.h: fillContactJacobianMultiDof 对棱柱关节的准确投影）
        val wheelUpProj = inwardNormalWorld.dot(hullUpWorld).coerceIn(0.0, 1.0)
        val links = intArrayOf(linkIndexA, linkIndexB)
        val weights = doubleArrayOf((1.0 - station) * wheelUpProj, station * wheelUpProj)
        val maxNormalN = min(BELT_MAX_TENSION_N * denom, 2.2 * totalMassKg * 9.80665)

        val softRow = if (softGap < BELT_LOOKAHEAD_M) {
            val kEff = BELT_STRETCH_STIFFNESS_N_PER_M * denom * denom * 0.70
            val cEff = BELT_STRETCH_DAMPING_NS_PER_M * denom * denom * 2.2
            PointWeightedRowSpec(
                rowKey = baseRowKey + 1,
                worldPoint = worldPoint,
                linDir = inwardNormalWorld,
                linkIndices = links,
                weights = weights,
                posError = min(0.0, softGap).coerceAtLeast(-0.04),
                targetVel = 0.0,
                springStiffness = kEff,
                springDamping = cEff,
                minForceN = -maxNormalN,
                maxForceN = 0.0,
            )
        } else {
            offSoft
        }

        val hardRow = if (hardGap < 0.0) {
            // 与 softRow 并行存在的重阻尼硬止挡（彻底取代二选一跳变，既托起车体又防止隔行半砖垂直弹飞）
            PointWeightedRowSpec(
                rowKey = baseRowKey,
                worldPoint = worldPoint,
                linDir = inwardNormalWorld,
                linkIndices = links,
                weights = weights,
                posError = hardGap.coerceAtLeast(-0.05),
                targetVel = 0.0,
                springStiffness = BELT_STRETCH_STIFFNESS_N_PER_M * denom * denom * 1.4,
                springDamping = BELT_STRETCH_DAMPING_NS_PER_M * denom * denom * 3.0,
                minForceN = -maxNormalN,
                maxForceN = 0.0,
            )
        } else {
            offHard
        }

        // 估算当前凸棱承受的物理法向载荷（严格按履带张紧侵入深度与接触深度上界计算，绝不凭空造力）
        val penM = max(0.0, -softGap) + max(0.0, -hardGap) * 1.5
        val springEstN = BELT_STRETCH_STIFFNESS_N_PER_M * denom * denom * penM * 0.45
        val contactFloorN = if (crest.depth > CREST_CONTACT_MARGIN_M * 2.0) {
            min(0.28 * totalMassKg * 9.80665, maxNormalN * 0.35) * (crest.depth / 0.08).coerceIn(0.15, 1.0)
        } else {
            0.0
        }
        val estNormalN = max(springEstN, contactFloorN).coerceIn(0.0, min(maxNormalN, 0.55 * totalMassKg * 9.80665))

        val tangent = beltDirection(inwardNormalWorld, hullAxleWorld, hullForwardWorld)
        val tractCapN = min(sideBudgetForceN.coerceAtLeast(0.0), longitudinalMu * estNormalN)
        val tractRow = if (tangent != null && tractCapN > 50.0) {
            // Rapier GenericJointConstraint：dvel = -targetVel + J·v，Δv = -dlambda * M⁻¹J；
            // 沿 +tangent 加速需 Δv > 0 -> dlambda < 0（minForceN = -cap），沿 -tangent 需 dlambda > 0（maxForceN = +cap）。
            if (passive) {
                val rollCap = min(tractCapN, 0.07 * estNormalN)
                PointWeightedRowSpec(
                    rowKey = baseRowKey + 2,
                    worldPoint = worldPoint,
                    linDir = tangent,
                    posError = 0.0,
                    targetVel = 0.0,
                    springStiffness = 0.0,
                    springDamping = 0.0,
                    minForceN = -rollCap,
                    maxForceN = rollCap,
                    erp = 0.0,
                    cfm = 1.0e-6,
                )
            } else {
                val rollCap = min(tractCapN, ACTIVE_DRIVE_ROLLING_RATIO * estNormalN)
                val (minF, maxF) = when {
                    driveSign > 0 -> (-tractCapN) to rollCap
                    driveSign < 0 -> (-rollCap) to tractCapN
                    else -> (-tractCapN) to tractCapN
                }
                PointWeightedRowSpec(
                    rowKey = baseRowKey + 2,
                    worldPoint = worldPoint,
                    linDir = tangent,
                    posError = 0.0,
                    targetVel = targetSpeedMps,
                    springStiffness = 0.0,
                    springDamping = 0.0,
                    minForceN = minF,
                    maxForceN = maxF,
                    erp = 0.0,
                    cfm = 1.0e-6,
                )
            }
        } else {
            offTract
        }

        val latCapN = min(sideBudgetForceN.coerceAtLeast(0.0), lateralMu.coerceAtLeast(0.1) * estNormalN)
        val latRow = if (latCapN > 50.0) {
            PointWeightedRowSpec(
                rowKey = baseRowKey + 3,
                worldPoint = worldPoint,
                linDir = hullAxleWorld,
                posError = 0.0,
                targetVel = 0.0,
                springStiffness = 0.0,
                springDamping = 0.0,
                minForceN = -latCapN,
                maxForceN = latCapN,
                erp = 0.0,
                cfm = 1.0e-6,
            )
        } else {
            offLat
        }

        return CrestSolverRows(hardRow, softRow, tractRow, latRow)
    }

    /** 兼容旧调用签名（单法向行） */
    @JvmStatic
    fun buildSolverCrestNormalRow(
        rowKey: Int,
        crest: BeltCrest?,
        worldPoint: Vec3d,
        inwardNormalWorld: Vec3d,
        beltSlackM: Double,
        linkIndexA: Int,
        linkIndexB: Int,
        totalMassKg: Double,
        anchorWrapRadiusM: Double = 0.40,
        crestGradNormalProj: Double = 0.5,
    ): PointWeightedRowSpec {
        if (crest == null || crest.depth <= CREST_CONTACT_MARGIN_M || !hasSupport(inwardNormalWorld.y)) {
            return PointWeightedRowSpec(rowKey = rowKey, minForceN = 0.0, maxForceN = 0.0)
        }
        val station = crest.station.coerceIn(0.0, 1.0)
        val denom = max(crestGradNormalProj, MIN_CREST_GRADIENT_DENOM)
        val maxBowM = min(0.5 * anchorWrapRadiusM.coerceAtLeast(0.16), MAX_CREST_BOW_M)
        val bowGap = maxBowM - crest.depth
        val softGap = beltSlackM / denom
        val hardGap = min((beltSlackM + BELT_HARD_STRETCH_M) / denom, bowGap)
        if (softGap >= BELT_LOOKAHEAD_M && hardGap >= 0.0) {
            return PointWeightedRowSpec(rowKey = rowKey, minForceN = 0.0, maxForceN = 0.0)
        }
        val wheelScale = 0.65
        val chassisScale = 0.55
        val links = intArrayOf(linkIndexA, linkIndexB)
        val weights = doubleArrayOf((1.0 - station) * wheelScale, station * wheelScale)
        val maxForceN = min(BELT_MAX_TENSION_N * denom, 2.2 * totalMassKg * 9.80665)
        val scaledDir = inwardNormalWorld * chassisScale
        // Rapier GenericJointConstraint 约定：期望沿 +inwardNormalWorld 推开底盘与托起两轮（+Δv），
        // 因 Δv = -dlambda * M⁻¹J，单向向上托举力对应 impulse ∈ [-maxForceN * dt, 0]。
        return if (hardGap < 0.0) {
            // 超过弓起上限或硬伸长极限：重阻尼平滑止挡，将冲击经相邻负重轮弹簧柔和过滤（防隔行半砖垂直踹飞）
            PointWeightedRowSpec(
                rowKey = rowKey,
                worldPoint = worldPoint,
                linDir = scaledDir,
                linkIndices = links,
                weights = weights,
                posError = hardGap.coerceAtLeast(-0.025),
                targetVel = 0.0,
                springStiffness = BELT_STRETCH_STIFFNESS_N_PER_M * denom * denom * 0.45,
                springDamping = BELT_STRETCH_DAMPING_NS_PER_M * denom * denom * 3.0,
                minForceN = -maxForceN,
                maxForceN = 0.0,
            )
        } else {
            // 柔顺履带张紧承托：平滑托起绝不硬踹
            val kEff = BELT_STRETCH_STIFFNESS_N_PER_M * denom * denom * 0.35
            val cEff = BELT_STRETCH_DAMPING_NS_PER_M * denom * denom * 2.2
            PointWeightedRowSpec(
                rowKey = rowKey,
                worldPoint = worldPoint,
                linDir = scaledDir,
                linkIndices = links,
                weights = weights,
                posError = min(0.0, softGap).coerceAtLeast(-0.02),
                targetVel = 0.0,
                springStiffness = kEff,
                springDamping = cEff,
                minForceN = -maxForceN,
                maxForceN = 0.0,
            )
        }
    }

    data class PatchImpulse(
        val pointWorld: Vec3d,
        val impulseWorld: Vec3d,
        val measuredSpeedMps: Double,
        val contactCount: Int,
    )

    class ServiceBrake {
        private var pressure = 0.0

        fun step(braking: Boolean, speedMps: Double, dt: Double, massKg: Double, decelMps2: Double): Double {
            if (!braking) {
                pressure = 0.0
                return 0.0
            }
            pressure = if (speedMps < 0.15) 1.0 else min(1.0, pressure + dt / 0.32)
            return 0.5 * massKg * decelMps2 * (0.15 + 0.85 * pressure) * dt
        }
    }

    @JvmStatic
    fun hasSupport(normalY: Double, faceY: Double = 0.0): Boolean =
        normalY > 0.0 && max(normalY, faceY) >= MIN_SUPPORT_NORMAL_Y

    @JvmStatic
    fun beltDirection(normal: Vec3d, axle: Vec3d, forward: Vec3d): Vec3d? {
        if (!normal.isFinite() || !axle.isFinite() || !forward.isFinite()) return null
        val direction = axle.cross(normal)
        val lenSq = direction.dot(direction)
        if (lenSq < 1.0e-10) return null
        val alignment = direction.dot(forward)
        if (abs(alignment) < 1.0e-8) return null
        val scale = (if (alignment > 0.0) 1.0 else -1.0) / sqrt(lenSq)
        return direction * scale
    }

    /**
     * 计算单侧履带路径与真实物理地形耦合接触面产生的切向牵引冲量。
     */
    @JvmStatic
    fun computeSidePathImpulse(
        patches: List<BeltSurfaceContact>,
        crests: List<BeltCrest>,
        crestWorldPoints: List<Vec3d>,
        targetSpeedMps: Double,
        maxSideForceN: Double,
        longitudinalFriction: Double,
        sideNormalLoadN: Double,
        hullComWorld: Vec3d,
        hullVelWorld: Vec3d,
        hullAngVelWorld: Vec3d,
        hullAxleWorld: Vec3d,
        hullForwardWorld: Vec3d,
        hullUpWorld: Vec3d,
        totalMassKg: Double,
        yawInertiaKgM2: Double,
        dt: Double,
    ): PatchImpulse? {
        if (!targetSpeedMps.isFinite() || abs(targetSpeedMps) < 1.0e-4 || dt <= 0.0) return null
        if (maxSideForceN <= 0.0 || longitudinalFriction <= 0.0 || sideNormalLoadN <= 0.0) return null

        var totalWeight = 0.0
        var wpX = 0.0; var wpY = 0.0; var wpZ = 0.0
        var wdX = 0.0; var wdY = 0.0; var wdZ = 0.0
        var count = 0

        for (patch in patches) {
            if (!hasSupport(patch.normal.y)) continue
            val tangent = beltDirection(patch.normal, hullAxleWorld, hullForwardWorld) ?: continue
            val w = patch.coverage.coerceIn(0.05, 1.0)
            totalWeight += w
            wpX += patch.point.x * w
            wpY += patch.point.y * w
            wpZ += patch.point.z * w
            wdX += tangent.x * w
            wdY += tangent.y * w
            wdZ += tangent.z * w
            count++
        }

        for (i in crests.indices) {
            if (i >= crestWorldPoints.size) break
            val crest = crests[i]
            val worldPt = crestWorldPoints[i]
            val w = (crest.depth * 10.0).coerceIn(0.15, 1.0)
            val tangent = beltDirection(hullUpWorld, hullAxleWorld, hullForwardWorld) ?: continue
            totalWeight += w
            wpX += worldPt.x * w
            wpY += worldPt.y * w
            wpZ += worldPt.z * w
            wdX += tangent.x * w
            wdY += tangent.y * w
            wdZ += tangent.z * w
            count++
        }

        if (count == 0 || totalWeight <= 1.0e-6) return null

        val cop = Vec3d(wpX / totalWeight, wpY / totalWeight, wpZ / totalWeight)
        val rawDir = Vec3d(wdX / totalWeight, wdY / totalWeight, wdZ / totalWeight)
        val dirLen = rawDir.length()
        if (dirLen < 1.0e-4) return null
        val dir = rawDir * (1.0 / dirLen)

        // 1:1 复刻 SBW BeltPathTraction.request：剔除绕轮轴俯仰角速度，保留平动 + 偏航转向角速度
        val pitchRate = hullAngVelWorld.dot(hullAxleWorld)
        val angVelNoPitch = Vec3d(
            hullAngVelWorld.x - hullAxleWorld.x * pitchRate,
            hullAngVelWorld.y - hullAxleWorld.y * pitchRate,
            hullAngVelWorld.z - hullAxleWorld.z * pitchRate,
        )
        val r = cop - hullComWorld
        val moment = r.cross(dir)
        val measuredSpeed = hullVelWorld.dot(dir) + angVelNoPitch.dot(moment)
        val slip = targetSpeedMps - measuredSpeed
        if (abs(slip) < 1.0e-4 || slip * targetSpeedMps <= 0.0) {
            return null
        }

        val yawArm = moment.dot(hullUpWorld)
        val invMass = (1.0 / max(100.0, totalMassKg)) + (yawArm * yawArm) / max(100.0, yawInertiaKgM2)
        val maxStepDelta = 0.65 * dt
        val boundedSlip = slip.coerceIn(-maxStepDelta, maxStepDelta)
        val desiredImpulse = boundedSlip / invMass
        val gripBudgetNs = min(maxSideForceN, sideNormalLoadN * longitudinalFriction) * dt * 0.22
        val clampedImpulse = desiredImpulse.coerceIn(-gripBudgetNs, gripBudgetNs)
        if (abs(clampedImpulse) < 1.0e-3) return null

        return PatchImpulse(
            pointWorld = cop,
            impulseWorld = dir * clampedImpulse,
            measuredSpeedMps = measuredSpeed,
            contactCount = count,
        )
    }

    /**
     * 1:1 复刻 SBW AnimatedBeltRuntime.updateCrestRows（隐式临界阻尼无弹跳版本）：
     * 当非坡面棱角（台阶唇/窄墙顶/方块棱）顶入两相邻负重轮之间的履带下支重段时：
     * 1. 按 SBW 公式计算梯度法向投影 `denom = max(grad · inward, 0.25)`；
     * 2. 双机制判断：履带张紧柔性间隙 `softGap = slack / denom` 与硬弓起止挡 `hardGap = min((slack + 0.02) / denom, maxBow - depth)`；
     * 3. 通过有效单点逆质量 `invMassEff` 计算临界阻尼单步法向冲量（绝不因显式弹簧过冲把坦克踹飞！）；
     * 4. 按 `(1 - station, station)` 向上托起相邻负重轮，并在凸棱世界点施加车体法向承托 + 纵向切向牵引 + 侧向防滑阻尼，
     *    即便车腹“骑坎”时轮子悬空也能靠履带跨段稳健拖过棱角且绝不穿模。
     */
    data class CrestSupportResult(
        val jointImpulseA: Double,
        val jointImpulseB: Double,
        val worldPoint: Vec3d,
        val hullImpulseWorld: Vec3d,
    )

    @JvmStatic
    @JvmOverloads
    fun computeCrestSupport(
        crest: BeltCrest,
        worldPoint: Vec3d,
        inwardNormalWorld: Vec3d,
        beltSlackM: Double,
        targetSpeedMps: Double,
        longitudinalFriction: Double,
        hullComWorld: Vec3d,
        hullVelWorld: Vec3d,
        hullAngVelWorld: Vec3d,
        hullAxleWorld: Vec3d,
        hullForwardWorld: Vec3d,
        totalMassKg: Double,
        dt: Double,
        anchorWrapRadiusM: Double = 0.40,
        crestGradNormalProj: Double = 0.5,
        pitchInertiaKgM2: Double = 60_000.0,
        lateralFriction: Double = LATERAL_GROUSER_FRICTION,
    ): CrestSupportResult? {
        if (crest.depth <= 0.002 || dt <= 0.0) return null
        if (!hasSupport(inwardNormalWorld.y)) return null

        val station = crest.station.coerceIn(0.0, 1.0)
        val denom = max(crestGradNormalProj, MIN_CREST_GRADIENT_DENOM)
        val maxBowM = min(0.5 * anchorWrapRadiusM.coerceAtLeast(0.16), MAX_CREST_BOW_M)
        val bowGap = maxBowM - crest.depth

        val softGap = beltSlackM / denom
        val hardGap = min((beltSlackM + BELT_HARD_STRETCH_M) / denom, bowGap)
        // 未进入张紧前瞻区间且无弓起硬侵入时，履带处于松弛包裹状态，仅微弱托起负重轮不踹车
        val r = worldPoint - hullComWorld
        val pointVel = hullVelWorld + hullAngVelWorld.cross(r)
        val normalVel = pointVel.dot(inwardNormalWorld) // 朝环内（向上推离）为正

        // 等效点质量 m_eff = 1 / (1/M + |r × n|^2 / I_pitch)
        val rn = r.cross(inwardNormalWorld)
        val invMassEff = (1.0 / max(500.0, totalMassKg)) + (rn.dot(rn) / max(5000.0, pitchInertiaKgM2))
        val mEff = 1.0 / max(invMassEff, 1.0e-9)

        // 隐式 Baumgarte + 临界阻尼速度求解（严格保证 1 步收敛绝不震荡过冲）
        val maxHardImpulseNs = 4.0 * totalMassKg * 9.80665 * dt
        var desiredNormalImpulseNs = 0.0

        // 1. 柔性履带张紧支撑（当履带接近绷紧或已被拉伸时，softGap < 0.05）
        if (softGap < BELT_LOOKAHEAD_M) {
            val kEff = BELT_STRETCH_STIFFNESS_N_PER_M * denom * denom
            val cEff = BELT_STRETCH_DAMPING_NS_PER_M * denom * denom
            val penetration = max(0.0, -softGap)
            // 隐式合规因子 denomImp = mEff + dt*cEff + dt^2*kEff -> 无条件稳定！
            val compliance = 1.0 / (1.0 / mEff + dt * (cEff + dt * kEff) / (mEff * mEff).coerceAtLeast(1.0))
            val springTargetVel = (penetration / max(dt, 1e-4)) * 0.25
            val softDeltaV = max(0.0, springTargetVel - normalVel)
            val softCapNs = max(BELT_MAX_TENSION_N * denom * dt, maxHardImpulseNs)
            val softImp = (softDeltaV * min(mEff, compliance * 1.15) + penetration * kEff * dt * 0.12)
                .coerceIn(0.0, min(softCapNs, mEff * (2.5 + max(0.0, -normalVel))))
            desiredNormalImpulseNs = max(desiredNormalImpulseNs, softImp)
        }

        // 2. 硬止挡支撑（超过最大弓起或硬伸长极限时强硬止挡防穿模）
        if (hardGap < 0.0) {
            val hardPen = -hardGap
            val biasVel = min(3.5, (hardPen / max(dt, 1e-4)) * 0.35)
            val neededDeltaV = max(0.0, biasVel - normalVel)
            val hardImp = (neededDeltaV * mEff).coerceIn(0.0, maxHardImpulseNs)
            desiredNormalImpulseNs = max(desiredNormalImpulseNs, hardImp)
        } else if (crest.depth > 0.015 && normalVel < -0.02) {
            // 履带下跨贴到凸棱但尚未绷紧时，给予温和的被动阻尼托举，抑制负重轮砸穿凸棱
            val dampImp = (-normalVel * mEff * 0.30).coerceIn(0.0, totalMassKg * 9.80665 * 0.35 * dt)
            desiredNormalImpulseNs = max(desiredNormalImpulseNs, dampImp)
        }

        if (desiredNormalImpulseNs <= 1.0e-3) return null

        // 按 (1 - station, station) 把凸棱法向反推传递给相邻两个负重轮，向上压起轮组
        val wheelTransferShare = 0.28
        val jointImpulseA = desiredNormalImpulseNs * (1.0 - station) * wheelTransferShare
        val jointImpulseB = desiredNormalImpulseNs * station * wheelTransferShare

        // 车体法向承托 + 凸棱纵向切向牵引 + 侧向防滑阻尼（防“骑坎”打滑）
        var hullImpulse = inwardNormalWorld * (desiredNormalImpulseNs * 0.72)
        val tangent = beltDirection(inwardNormalWorld, hullAxleWorld, hullForwardWorld)
        if (tangent != null) {
            val rt = r.cross(tangent)
            val invMT = (1.0 / max(500.0, totalMassKg)) + (rt.dot(rt) / max(5000.0, pitchInertiaKgM2))
            val mEffT = 1.0 / max(invMT, 1.0e-9)

            if (targetSpeedMps.isFinite()) {
                val tangentSpeed = pointVel.dot(tangent)
                val slip = targetSpeedMps - tangentSpeed
                val maxFrictionNs = desiredNormalImpulseNs * longitudinalFriction.coerceIn(0.1, 1.8)
                val desiredTangentialNs = slip * mEffT * 0.45
                hullImpulse = hullImpulse + tangent * desiredTangentialNs.coerceIn(-maxFrictionNs, maxFrictionNs)
            }

            // 侧向履刺防滑阻尼（沿 normalize(inwardNormal × tangent) 将侧向速度归零）
            val latRaw = inwardNormalWorld.cross(tangent)
            val latLen = latRaw.length()
            if (latLen > 1.0e-4) {
                val latDir = latRaw * (1.0 / latLen)
                val latVel = pointVel.dot(latDir)
                val maxLatNs = desiredNormalImpulseNs * lateralFriction.coerceIn(0.1, 1.5)
                val latImp = (-latVel * mEffT * 0.40).coerceIn(-maxLatNs, maxLatNs)
                hullImpulse = hullImpulse + latDir * latImp
            }
        }

        return CrestSupportResult(
            jointImpulseA = jointImpulseA,
            jointImpulseB = jointImpulseB,
            worldPoint = worldPoint,
            hullImpulseWorld = hullImpulse,
        )
    }
}
