package cn.solarmoon.spark_core.physics.vehicle.belt

import kotlin.math.acos
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * 单侧履带中心平面内的二维点/向量（米，y 沿车体上方，z 沿车体前方）。
 * 1:1 移植自 SBW BeltPlane.kt，保证服务端约束与履带路径地形耦合解算数值完全一致。
 */
data class BeltPoint(val y: Double, val z: Double) {
    operator fun plus(other: BeltPoint): BeltPoint = BeltPoint(y + other.y, z + other.z)

    operator fun minus(other: BeltPoint): BeltPoint = BeltPoint(y - other.y, z - other.z)

    operator fun times(scale: Double): BeltPoint = BeltPoint(y * scale, z * scale)

    fun dot(other: BeltPoint): Double = y * other.y + z * other.z

    fun length(): Double = hypot(y, z)

    fun distanceTo(other: BeltPoint): Double = hypot(y - other.y, z - other.z)

    fun unitOrNull(epsilon: Double = 1.0e-12): BeltPoint? {
        val size = length()
        if (size <= epsilon || !size.isFinite()) return null
        return BeltPoint(y / size, z / size)
    }

    /** 顺时针闭环（前诱导轮 -> 下支重段向后 -> 后主动轮 -> 上支重段向前）的内侧法线。 */
    fun rightNormal(): BeltPoint = BeltPoint(y = -z, z = y)

    fun isFinite(): Boolean = y.isFinite() && z.isFinite()

    companion object {
        @JvmField
        val ZERO = BeltPoint(0.0, 0.0)
    }
}

/**
 * 履带中心线包绕的滑轮圆（radius = 轮半径 + 半履带厚度）。
 */
data class BeltCircle(val center: BeltPoint, val radius: Double) {
    init {
        require(center.isFinite()) { "belt circle centre must be finite, was $center" }
        require(radius > 0.0 && radius.isFinite()) { "belt circle radius must be positive, was $radius" }
    }

    fun angleOf(point: BeltPoint): Double = atan2(point.y - center.y, point.z - center.z)

    fun pointAt(angle: Double): BeltPoint = BeltPoint(center.y + radius * sin(angle), center.z + radius * cos(angle))

    fun tangentPoint(external: BeltPoint, leaving: Boolean): BeltPoint? {
        val offset = external - center
        val distance = offset.length()
        if (distance <= radius * (1.0 + 1.0e-12)) return null
        val base = atan2(offset.y, offset.z)
        val half = acos(radius / distance)
        for (candidate in listOf(pointAt(base + half), pointAt(base - half))) {
            val travel = if (leaving) external - candidate else candidate - external
            val direction = travel.unitOrNull() ?: continue
            val side = direction.rightNormal().dot(center - candidate)
            if (side > 0.0) return candidate
        }
        return null
    }
}

/**
 * 固定端点间绕过单侧障碍物点集的最短绷紧绳索（上凸包）。
 */
object TautString {
    fun lift(start: BeltPoint, end: BeltPoint, obstacles: List<BeltPoint>, pushSign: Double = 1.0): List<BeltPoint> {
        if (obstacles.isEmpty()) return emptyList()
        val chord = end - start
        val length = chord.length()
        val along = chord.unitOrNull() ?: return emptyList()
        val across = along.rightNormal() * pushSign

        val candidates = ArrayList<Projected>(obstacles.size)
        for (point in obstacles) {
            if (!point.isFinite()) continue
            val relative = point - start
            val x = relative.dot(along)
            if (x <= 0.0 || x >= length) continue
            val w = relative.dot(across)
            if (w <= 0.0) continue
            candidates += Projected(x, w, point)
        }
        if (candidates.isEmpty()) return emptyList()
        candidates.sortBy { it.x }

        val hull = ArrayList<Projected>(candidates.size + 2)
        hull += Projected(0.0, 0.0, start)
        for (candidate in candidates) {
            while (hull.size >= 2 && turn(hull[hull.size - 2], hull[hull.size - 1], candidate) >= 0.0) {
                hull.removeAt(hull.size - 1)
            }
            hull += candidate
        }
        val tail = Projected(length, 0.0, end)
        while (hull.size >= 2 && turn(hull[hull.size - 2], hull[hull.size - 1], tail) >= 0.0) {
            hull.removeAt(hull.size - 1)
        }
        hull += tail
        return hull.subList(1, hull.size - 1).map { it.point }
    }

    private data class Projected(val x: Double, val w: Double, val point: BeltPoint)

    private fun turn(a: Projected, b: Projected, c: Projected): Double =
        (b.x - a.x) * (c.w - a.w) - (b.w - a.w) * (c.x - a.x)
}

internal fun sqrtNonNegative(value: Double): Double = if (value <= 0.0) 0.0 else sqrt(value)
