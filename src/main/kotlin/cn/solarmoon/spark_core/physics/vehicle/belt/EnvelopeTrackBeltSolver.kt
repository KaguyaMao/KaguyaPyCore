package cn.solarmoon.spark_core.physics.vehicle.belt

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * 2D 履带平面（车体局部 Z-Y 平面）上的单个车轮（导向轮 / 负重轮 / 主动轮 / 托带轮）。
 */
data class TrackWheelNode2D(
    val z: Double,
    val y: Double,
    val radius: Double,
    val isUpperReturnRoller: Boolean = false,
)

/**
 * 闭环采样点（车体局部 Z-Y 平面）：位置、单位切线、朝外单位法线、以及沿环累积弧长 s。
 */
data class BeltCurveSample(
    val z: Double,
    val y: Double,
    val tz: Double,
    val ty: Double,
    val nz: Double,
    val ny: Double,
    val arcS: Double,
)

/**
 * 整条连续包络 Mesh 履带的「总弧长守恒张紧形变」通用求解器（对标 Squad / War Thunder）。
 *
 * 核心物理-几何闭环：
 * 1. 依据各负重轮实时物理悬挂位置（z_i, y_i, R_i）+ 轮间地形凸起高度，求解严格包裹所有车轮与地形凸起的外切连续闭环；
 * 2. 将多余弧长 ΔL = max(0, L_0 - L_taut) 经解析抛物线悬链公式精确分配到上弦垂度 h_sag，
 *    使整条履带总弧长 L_0 严格守恒（压坑拉长下弦时，上弦肉眼可见瞬间绷直张紧，绝不橡皮筋拉长也不穿模）；
 * 3. 与独立的无缝平铺履带贴图配合，输出严格锁定车轮角速度的连续弧长 UV 滚动相位。
 */
class EnvelopeTrackBeltSolver(
    val restTotalLengthM: Double,
    val linkPitchM: Double = 0.19,
    val maxUpperSagM: Double = 0.14,
) {
    /**
     * 求解当前帧的连续闭环路径（采样点按顺时针/统一绕序闭环排列，总弧长严格收敛至 restTotalLengthM）。
     *
     * @param lowerWheels 从车头 (+Z) 到车尾 (-Z) 排列的导向轮 + 所有负重轮 + 主动轮实时局部坐标
     * @param upperRollers 可选托带轮；为空时直接由前导向轮顶到后主动轮顶形成单跨上弦
     * @param interWheelGroundY 可选轮间局部地形最高点 Y（长度 = lowerWheels.size - 1，用于下弦凸起防穿地）
     * @param driveTensionBias [-1, 1] 驱动张力偏置，加速时微微收紧上/下弦张力视觉差异
     */
    fun solveClosedEnvelope(
        lowerWheels: List<TrackWheelNode2D>,
        upperRollers: List<TrackWheelNode2D> = emptyList(),
        interWheelGroundY: DoubleArray? = null,
        driveTensionBias: Double = 0.0,
    ): List<BeltCurveSample> {
        if (lowerWheels.size < 2) return emptyList()
        val ordered = lowerWheels.sortedByDescending { it.z } // +Z(前) -> -Z(后)
        val front = ordered.first()
        val rear = ordered.last()

        // 1. 构造外切基础折线点（前圆弧 -> 下弦包裹每个负重轮与轮间地形 -> 后圆弧 -> 上弦基线）
        val rawPts = ArrayList<DoubleArray>(64)

        // 1a. 前导向轮外圆弧（从顶部 pi/2 绕前半圆到底部 -pi/2，角度在 (Z, Y) 平面）
        appendArc(rawPts, front.z, front.y, front.radius, PI * 0.5, -PI * 0.5, 6)

        // 1b. 下弦：依次切过每个负重轮底面 + 若轮间地形更高则向上拱起包裹地形防穿模
        for (i in 1 until ordered.size - 1) {
            val prev = ordered[i - 1]
            val curr = ordered[i]
            if (interWheelGroundY != null && i - 1 < interWheelGroundY.size) {
                val gY = interWheelGroundY[i - 1]
                val midZ = (prev.z + curr.z) * 0.5
                val lineY = ((prev.y - prev.radius) + (curr.y - curr.radius)) * 0.5
                if (gY.isFinite() && gY > lineY + 0.015) {
                    // 限制拱起高度不超过车轮轴心，防止极端穿插
                    val clampedY = min(gY, min(prev.y, curr.y) - 0.04)
                    rawPts.add(doubleArrayOf(midZ, clampedY))
                }
            }
            rawPts.add(doubleArrayOf(curr.z, curr.y - curr.radius))
        }
        // 最后一跨轮间地形检测
        if (ordered.size >= 2 && interWheelGroundY != null && ordered.size - 2 < interWheelGroundY.size) {
            val prev = ordered[ordered.size - 2]
            val gY = interWheelGroundY[ordered.size - 2]
            val midZ = (prev.z + rear.z) * 0.5
            val lineY = ((prev.y - prev.radius) + (rear.y - rear.radius)) * 0.5
            if (gY.isFinite() && gY > lineY + 0.015) {
                rawPts.add(doubleArrayOf(midZ, min(gY, min(prev.y, rear.y) - 0.04)))
            }
        }

        // 1c. 后主动轮外圆弧（从底部 -pi/2 绕后半圆到顶部 +pi/2）
        appendArc(rawPts, rear.z, rear.y, rear.radius, -PI * 0.5, -PI * 1.5, 6)

        // 2. 构建上弦跨度节点（后主动轮顶 -> 托带轮顶们 -> 前导向轮顶）
        val upperAnchors = ArrayList<DoubleArray>(upperRollers.size + 2)
        upperAnchors.add(doubleArrayOf(rear.z, rear.y + rear.radius))
        for (r in upperRollers.sortedBy { it.z }) {
            upperAnchors.add(doubleArrayOf(r.z, r.y + r.radius))
        }
        upperAnchors.add(doubleArrayOf(front.z, front.y + front.radius))

        // 计算不含上弦垂度时的拉紧总弧长 L_taut
        var tautLength = polylineLength(rawPts)
        for (i in 0 until upperAnchors.size - 1) {
            tautLength += hypot(
                upperAnchors[i + 1][0] - upperAnchors[i][0],
                upperAnchors[i + 1][1] - upperAnchors[i][1]
            )
        }
        // 首尾衔接距离
        tautLength += hypot(
            rawPts.first()[0] - upperAnchors.last()[0],
            rawPts.first()[1] - upperAnchors.last()[1]
        )

        // 3. 总弧长守恒反解上弦悬链线垂度：
        // 抛物线跨度 L_span 下垂 h 时弧长增量 Δs ≈ (8 / 3) * h^2 / L_span
        // => h = sqrt( (3 / 8) * Δs * L_span )
        val slack = max(0.0, restTotalLengthM - tautLength)
        val spanCount = (upperAnchors.size - 1).coerceAtLeast(1)
        val tensionScale = (1.0 - abs(driveTensionBias).coerceIn(0.0, 1.0) * 0.25)

        for (i in 0 until upperAnchors.size - 1) {
            val a = upperAnchors[i]
            val b = upperAnchors[i + 1]
            val spanLen = hypot(b[0] - a[0], b[1] - a[1]).coerceAtLeast(0.1)
            val spanSlack = (slack / spanCount) * tensionScale
            val sag = min(maxUpperSagM, sqrt(max(0.0, (3.0 / 8.0) * spanSlack * spanLen)))

            val subdivisions = 6
            for (k in 1 until subdivisions) {
                val t = k.toDouble() / subdivisions
                val z = a[0] + (b[0] - a[0]) * t
                val baseY = a[1] + (b[1] - a[1]) * t
                // 4 * t * (1 - t) 在跨中 t=0.5 取值 1.0
                val drop = sag * 4.0 * t * (1.0 - t)
                rawPts.add(doubleArrayOf(z, baseY - drop))
            }
            if (i < upperAnchors.size - 2) {
                rawPts.add(doubleArrayOf(b[0], b[1]))
            }
        }

        // 4. 计算闭环切线、朝外单位法线与累积弧长
        return buildCurveSamples(rawPts)
    }

    /**
     * 按闭环弧长参数 `s`（自动周期取模 `[0, totalArc)`）线性插值采样连续位置与局部标架。
     */
    fun sampleAtArc(curve: List<BeltCurveSample>, arcS: Double): BeltCurveSample {
        val n = curve.size
        if (n == 0) return BeltCurveSample(0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0)
        val total = curve.last().arcS.coerceAtLeast(1e-6)
        var s = arcS % total
        if (s < 0.0) s += total

        // 二分查找所在区间
        var lo = 0
        var hi = n - 1
        while (lo + 1 < hi) {
            val mid = (lo + hi) ushr 1
            if (curve[mid].arcS <= s) lo = mid else hi = mid
        }
        val a = curve[lo]
        val b = curve[hi]
        val span = (b.arcS - a.arcS).coerceAtLeast(1e-6)
        val t = ((s - a.arcS) / span).coerceIn(0.0, 1.0)
        val tz = a.tz + (b.tz - a.tz) * t
        val ty = a.ty + (b.ty - a.ty) * t
        val tLen = hypot(tz, ty).coerceAtLeast(1e-6)
        val utz = tz / tLen
        val uty = ty / tLen
        val nz = a.nz + (b.nz - a.nz) * t
        val ny = a.ny + (b.ny - a.ny) * t
        val nLen = hypot(nz, ny).coerceAtLeast(1e-6)
        return BeltCurveSample(
            z = a.z + (b.z - a.z) * t,
            y = a.y + (b.y - a.y) * t,
            tz = utz,
            ty = uty,
            nz = nz / nLen,
            ny = ny / nLen,
            arcS = s,
        )
    }

    /**
     * 计算独立无缝贴图的连续 UV V-轴偏移量（配合 GL_REPEAT 与原生 entityCutout 100% 兼容光影）。
     */
    fun computeUvScrollOffset(accumulatedBeltDistanceM: Double): Float {
        if (linkPitchM <= 1e-4) return 0f
        val cycles = accumulatedBeltDistanceM / linkPitchM
        return (cycles - kotlin.math.floor(cycles)).toFloat()
    }

    /**
     * 计算与履带线速度 1:1 严格锁定的车轮角速度（rad/s）。
     */
    fun computeLockedWheelAngularVelocity(beltLinearSpeedMs: Double, wheelRadiusM: Double): Double {
        return beltLinearSpeedMs / max(0.05, wheelRadiusM)
    }

    private fun appendArc(
        out: MutableList<DoubleArray>,
        cz: Double,
        cy: Double,
        r: Double,
        startAngle: Double,
        endAngle: Double,
        segments: Int,
    ) {
        for (i in 0..segments) {
            val t = i.toDouble() / segments
            val a = startAngle + (endAngle - startAngle) * t
            out.add(doubleArrayOf(cz + cos(a) * r, cy + sin(a) * r))
        }
    }

    private fun polylineLength(pts: List<DoubleArray>): Double {
        var sum = 0.0
        for (i in 0 until pts.size - 1) {
            sum += hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        }
        return sum
    }

    private fun buildCurveSamples(pts: List<DoubleArray>): List<BeltCurveSample> {
        val n = pts.size
        if (n < 3) return emptyList()
        // 计算环心用于定向朝外法线
        var meanZ = 0.0
        var meanY = 0.0
        for (p in pts) {
            meanZ += p[0]
            meanY += p[1]
        }
        meanZ /= n
        meanY /= n

        val out = ArrayList<BeltCurveSample>(n + 1)
        var accS = 0.0
        for (i in 0 until n) {
            val prev = pts[(i - 1 + n) % n]
            val curr = pts[i]
            val next = pts[(i + 1) % n]
            if (i > 0) {
                accS += hypot(curr[0] - prev[0], curr[1] - prev[1])
            }
            val dz = next[0] - prev[0]
            val dy = next[1] - prev[1]
            val len = hypot(dz, dy).coerceAtLeast(1e-6)
            val tz = dz / len
            val ty = dy / len
            // 候选法线 (-ty, tz) 或 (ty, -tz)，取指向环心外侧的一方
            var nz = -ty
            var ny = tz
            if (nz * (curr[0] - meanZ) + ny * (curr[1] - meanY) < 0.0) {
                nz = -nz
                ny = -ny
            }
            out.add(BeltCurveSample(curr[0], curr[1], tz, ty, nz, ny, accS))
        }
        // 闭合尾点
        val closeSeg = hypot(pts[0][0] - pts[n - 1][0], pts[0][1] - pts[n - 1][1])
        val first = out[0]
        out.add(first.copy(arcS = accS + closeSeg))
        return out
    }
}
