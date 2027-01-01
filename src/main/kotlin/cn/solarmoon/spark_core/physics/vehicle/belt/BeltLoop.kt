package cn.solarmoon.spark_core.physics.vehicle.belt

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.sqrt

/**
 * 单侧闭环履带静态几何描述（1:1 移植自 SBW BeltLoop.kt）。
 */
class BeltLoopSpec @JvmOverloads constructor(
    val frontGuide: BeltCircle,
    val rearGuide: BeltCircle,
    anchors: List<BeltPoint>,
    val anchorWrapRadius: Double,
    supports: List<BeltPoint> = emptyList(),
    val linkCount: Int = 72,
    val restSagM: Double = 0.015,
    val maxSagM: Double = 0.08,
    val sagSamples: Int = 8,
    private val fixedBeltLengthM: Double? = null,
) {
    val anchors: List<BeltPoint> = anchors.toList()
    val supports: List<BeltPoint> = supports.sortedBy { it.z }

    init {
        require(this.anchors.size >= 2) { "belt loop needs at least two anchors, was ${this.anchors.size}" }
        require(this.anchors.all { it.isFinite() }) { "belt anchors must be finite" }
        require(this.anchors.zipWithNext().all { (front, rear) -> front.z > rear.z }) {
            "belt anchors must be ordered front to rear"
        }
        require(frontGuide.center.z > rearGuide.center.z) { "front guide must be ahead of the rear guide" }
        require(anchorWrapRadius > 0.0 && anchorWrapRadius.isFinite()) { "anchor wrap radius must be positive" }
        require(linkCount > 0) { "link count must be positive, was $linkCount" }
        require(restSagM >= 0.0 && restSagM.isFinite()) { "rest sag must be non-negative" }
        require(maxSagM >= restSagM && maxSagM.isFinite()) { "max sag must not be below rest sag" }
        require(sagSamples >= 2) { "sag needs at least two samples per span" }
    }

    val spanCount: Int get() = anchors.size + 1

    internal val staticUpperPoints: List<BeltPoint> by lazy { BeltLoopSolver.computeUpperPoints(this) }
    internal val staticUpperChords: List<Pair<BeltPoint, BeltPoint>> by lazy { staticUpperPoints.zipWithNext() }
    internal val staticUpperLength: Double by lazy {
        var sum = 0.0
        for (i in 0 until staticUpperPoints.lastIndex) {
            sum += staticUpperPoints[i].distanceTo(staticUpperPoints[i + 1])
        }
        sum
    }
    internal val staticSupportVertices: List<BeltVertex> by lazy {
        val pts = staticUpperPoints
        if (pts.size <= 2) emptyList() else List(pts.size - 2) { idx ->
            val i = idx + 1
            val grad = ((pts[i] - pts[i - 1]).unitOrNull() ?: BeltPoint.ZERO) -
                ((pts[i + 1] - pts[i]).unitOrNull() ?: BeltPoint.ZERO)
            BeltVertex(BeltVertexKind.SUPPORT, idx, pts[i], grad)
        }
    }
    internal val staticFrontUpperInDir: BeltPoint by lazy {
        val pts = staticUpperPoints
        (pts.last() - pts[pts.size - 2]).unitOrNull() ?: BeltPoint.ZERO
    }
    internal val staticRearUpperOutDir: BeltPoint by lazy {
        val pts = staticUpperPoints
        (pts[1] - pts[0]).unitOrNull() ?: BeltPoint.ZERO
    }

    val restTautLength: Double by lazy { BeltLoopSolver.taut(this, DoubleArray(anchors.size), BeltObstacles.NONE).length }

    val restSlack: Double by lazy {
        val spans = staticUpperChords
        val longest = spans.maxOfOrNull { it.first.distanceTo(it.second) } ?: return@lazy 0.0
        if (longest <= 0.0 || restSagM == 0.0) return@lazy 0.0
        val scale = restSagM / (longest * longest)
        spans.sumOf { (from, to) ->
            BeltSag.extraLength(from, to, scale * from.distanceSquared(to), sagSamples)
        }
    }

    val beltLength: Double by lazy { fixedBeltLengthM ?: (restTautLength + restSlack) }
    val pitch: Double get() = beltLength / linkCount
}

private fun BeltPoint.distanceSquared(other: BeltPoint): Double {
    val dy = y - other.y
    val dz = z - other.z
    return dy * dy + dz * dz
}

class BeltObstacles(private val spans: List<List<BeltPoint>>) {
    fun span(index: Int): List<BeltPoint> = spans.getOrNull(index) ?: emptyList()

    companion object {
        @JvmField
        val NONE = BeltObstacles(emptyList())
    }
}

enum class BeltVertexKind { FRONT_GUIDE, ANCHOR, CREST, REAR_GUIDE, SUPPORT }

data class BeltVertex(
    val kind: BeltVertexKind,
    val index: Int,
    val point: BeltPoint,
    val gradient: BeltPoint,
)

data class BeltCrest(val span: Int, val point: BeltPoint, val station: Double, val depth: Double)

class BeltPulley(val kind: BeltVertexKind, val index: Int, val center: BeltPoint, val radius: Double)

class BeltSpan(val start: BeltPoint, val crests: List<BeltPoint>, val end: BeltPoint) {
    val points: List<BeltPoint> by lazy(LazyThreadSafetyMode.NONE) {
        if (crests.isEmpty()) listOf(start, end) else buildList(crests.size + 2) {
            add(start)
            addAll(crests)
            add(end)
        }
    }

    fun firstDirection(): BeltPoint {
        if (crests.isEmpty()) return (end - start).unitOrNull() ?: BeltPoint.ZERO
        (crests[0] - start).unitOrNull()?.let { return it }
        for (i in 1 until crests.size) (crests[i] - crests[i - 1]).unitOrNull()?.let { return it }
        return (end - crests.last()).unitOrNull() ?: BeltPoint.ZERO
    }

    fun lastDirection(): BeltPoint {
        if (crests.isEmpty()) return (end - start).unitOrNull() ?: BeltPoint.ZERO
        (end - crests.last()).unitOrNull()?.let { return it }
        for (i in crests.lastIndex downTo 1) (crests[i] - crests[i - 1]).unitOrNull()?.let { return it }
        return (crests[0] - start).unitOrNull() ?: BeltPoint.ZERO
    }

    fun pieceLengthSum(): Double {
        if (crests.isEmpty()) return start.distanceTo(end)
        var sum = start.distanceTo(crests[0])
        for (i in 1 until crests.size) sum += crests[i - 1].distanceTo(crests[i])
        sum += crests.last().distanceTo(end)
        return sum
    }
}

class BeltTautLoop internal constructor(
    val spec: BeltLoopSpec,
    val pulleys: List<BeltPulley>,
    val spans: List<BeltSpan>,
    val wrapped: List<Boolean>,
    val frontGuideTop: BeltPoint,
    val rearGuideTop: BeltPoint,
    val length: Double,
    val vertices: List<BeltVertex>,
    val crests: List<BeltCrest>,
    val upperChords: List<Pair<BeltPoint, BeltPoint>>,
) {
    /** 每个负重轮锚点下垂位移 s_i（向下为正）对应的履带总长梯度 dL/ds_i。 */
    val droopGradient: DoubleArray = DoubleArray(spec.anchors.size).also { result ->
        for (vertex in vertices) {
            if (vertex.kind == BeltVertexKind.ANCHOR) result[vertex.index] = -vertex.gradient.y
        }
    }

    /** 剩余松弛量 L0 - L（米）；负值表示履带已被拉伸。 */
    val slack: Double get() = spec.beltLength - length
}

object BeltLoopSolver {
    private const val SPAN_ITERATIONS = 6
    private const val WRAP_PASSES = 4
    private const val WRAP_EPSILON = 1.0e-12

    @JvmStatic
    fun taut(spec: BeltLoopSpec, droops: DoubleArray, obstacles: BeltObstacles): BeltTautLoop {
        require(droops.size == spec.anchors.size) { "expected ${spec.anchors.size} droops, was ${droops.size}" }
        val anchors = spec.anchors.mapIndexed { index, rest -> BeltPoint(rest.y - droops[index], rest.z) }
        val wrapRadius = spec.anchorWrapRadius

        val wrapped = BooleanArray(anchors.size)
        wrapped[0] = true
        wrapped[anchors.lastIndex] = true
        var pulleys = pulleysFor(spec, anchors, wrapped, wrapRadius)
        var spans = solveSpans(pulleys, obstacles)
        for (pass in 0 until WRAP_PASSES) {
            var changed = false
            for (index in anchors.indices) {
                val incoming = spans[index].lastDirection()
                val outgoing = spans[index + 1].firstDirection()
                if (!wrapped[index]) {
                    if (incoming.rightNormal().dot(outgoing) > WRAP_EPSILON) {
                        wrapped[index] = true
                        changed = true
                    }
                } else {
                    val circle = BeltCircle(pulleys[index + 1].center, wrapRadius)
                    if (clockwiseSweep(circle, spans[index].end, spans[index + 1].start) > PI) {
                        wrapped[index] = false
                        changed = true
                    }
                }
            }
            if (!changed) break
            pulleys = pulleysFor(spec, anchors, wrapped, wrapRadius)
            spans = solveSpans(pulleys, obstacles)
        }
        // 单向终态解绕保护：防止偶数轮震荡退出时残留 sweep > PI 的 355° 回绕“中国结”
        var unwrappedFinal = false
        for (index in anchors.indices) {
            if (!wrapped[index]) continue
            val circle = BeltCircle(pulleys[index + 1].center, wrapRadius)
            if (clockwiseSweep(circle, spans[index].end, spans[index + 1].start) > PI) {
                wrapped[index] = false
                unwrappedFinal = true
            }
        }
        if (unwrappedFinal) {
            pulleys = pulleysFor(spec, anchors, wrapped, wrapRadius)
            spans = solveSpans(pulleys, obstacles)
        }

        val upperPoints = spec.staticUpperPoints
        val upperChords = spec.staticUpperChords

        var length = spec.staticUpperLength
        length += clockwiseSweep(spec.frontGuide, upperPoints.last(), spans.first().start) * spec.frontGuide.radius
        length += clockwiseSweep(spec.rearGuide, spans.last().end, upperPoints.first()) * spec.rearGuide.radius
        for (index in anchors.indices) {
            if (!wrapped[index]) continue
            val circle = BeltCircle(pulleys[index + 1].center, wrapRadius)
            val sweep = clockwiseSweep(circle, spans[index].end, spans[index + 1].start)
            if (sweep <= PI) {
                length += sweep * wrapRadius
            }
        }
        for (span in spans) {
            length += span.pieceLengthSum()
        }

        val crests = if (obstacles === BeltObstacles.NONE) emptyList() else ArrayList<BeltCrest>()
        val vertices = ArrayList<BeltVertex>(anchors.size + upperPoints.size + 4)
        if (obstacles !== BeltObstacles.NONE) {
            val mutableCrests = crests as ArrayList<BeltCrest>
            for ((spanIndex, span) in spans.withIndex()) {
                if (span.crests.isEmpty()) continue
                val chord = span.end - span.start
                val chordLength = chord.length()
                val along = chord.unitOrNull()
                val points = span.points
                for (crestIndex in span.crests.indices) {
                    val position = crestIndex + 1
                    val point = points[position]
                    val gradient = direction(points[position - 1], point) - direction(point, points[position + 1])
                    vertices += BeltVertex(BeltVertexKind.CREST, spanIndex, point, gradient)
                    val relative = point - span.start
                    val station = if (along == null || chordLength <= 0.0) 0.0 else relative.dot(along) / chordLength
                    val depth = if (along == null) 0.0 else relative.dot(along.rightNormal())
                    mutableCrests += BeltCrest(spanIndex, point, station.coerceIn(0.0, 1.0), depth)
                }
            }
        }
        for (index in anchors.indices) {
            val gradient = spans[index].lastDirection() - spans[index + 1].firstDirection()
            vertices += BeltVertex(BeltVertexKind.ANCHOR, index, pulleys[index + 1].center, gradient)
        }
        val frontGradient = spec.staticFrontUpperInDir - spans.first().firstDirection()
        vertices += BeltVertex(BeltVertexKind.FRONT_GUIDE, 0, spec.frontGuide.center, frontGradient)
        val rearGradient = spans.last().lastDirection() - spec.staticRearUpperOutDir
        vertices += BeltVertex(BeltVertexKind.REAR_GUIDE, 0, spec.rearGuide.center, rearGradient)
        vertices.addAll(spec.staticSupportVertices)

        val wrappedList = List(wrapped.size) { wrapped[it] }
        return BeltTautLoop(
            spec = spec,
            pulleys = pulleys,
            spans = spans,
            wrapped = wrappedList,
            frontGuideTop = upperPoints.last(),
            rearGuideTop = upperPoints.first(),
            length = length,
            vertices = vertices,
            crests = crests,
            upperChords = upperChords,
        )
    }

    private fun pulleysFor(spec: BeltLoopSpec, anchors: List<BeltPoint>, wrapped: BooleanArray, wrapRadius: Double): List<BeltPulley> {
        val result = ArrayList<BeltPulley>(anchors.size + 2)
        result += BeltPulley(BeltVertexKind.FRONT_GUIDE, 0, spec.frontGuide.center, spec.frontGuide.radius)
        for ((index, anchor) in anchors.withIndex()) {
            result += if (wrapped[index]) {
                BeltPulley(BeltVertexKind.ANCHOR, index, BeltPoint(anchor.y + wrapRadius, anchor.z), wrapRadius)
            } else {
                BeltPulley(BeltVertexKind.ANCHOR, index, anchor, 0.0)
            }
        }
        result += BeltPulley(BeltVertexKind.REAR_GUIDE, 0, spec.rearGuide.center, spec.rearGuide.radius)
        return result
    }

    private fun solveSpans(pulleys: List<BeltPulley>, obstacles: BeltObstacles): List<BeltSpan> =
        (0 until pulleys.lastIndex).map { index -> span(pulleys[index], pulleys[index + 1], obstacles.span(index)) }

    private fun span(from: BeltPulley, to: BeltPulley, obstacles: List<BeltPoint>): BeltSpan {
        var ends = tangent(from.center, from.radius, to.center, to.radius)
        if (obstacles.isEmpty()) return BeltSpan(ends.first, emptyList(), ends.second)
        val exterior = obstacles.filter { point ->
            point.isFinite() &&
                (from.radius <= 0.0 || point.distanceTo(from.center) > from.radius * (1.0 + 1.0e-9)) &&
                (to.radius <= 0.0 || point.distanceTo(to.center) > to.radius * (1.0 + 1.0e-9))
        }
        if (exterior.isEmpty()) return BeltSpan(ends.first, emptyList(), ends.second)
        var crests = emptyList<BeltPoint>()
        repeat(SPAN_ITERATIONS) {
            crests = TautString.lift(ends.first, ends.second, exterior)
            val next = if (crests.isEmpty()) {
                tangent(from.center, from.radius, to.center, to.radius)
            } else {
                tangent(from.center, from.radius, crests.first(), 0.0).first to
                    tangent(crests.last(), 0.0, to.center, to.radius).second
            }
            if (next == ends) return BeltSpan(ends.first, crests, ends.second)
            ends = next
        }
        return BeltSpan(ends.first, crests, ends.second)
    }

    internal fun tangent(p: BeltPoint, rp: Double, q: BeltPoint, rq: Double): Pair<BeltPoint, BeltPoint> {
        val dy = q.y - p.y
        val dz = q.z - p.z
        val distSq = dy * dy + dz * dz
        if (distSq <= 1.0e-24) return p to q
        val distance = sqrt(distSq)
        val dr = rp - rq
        val cosine = dr / distance
        if (abs(cosine) > 1.0) return p to q
        val invDist = 1.0 / distance
        val uy = dy * invDist
        val uz = dz * invDist
        val sine = if (dr == 0.0) 1.0 else sqrt((1.0 - cosine * cosine).coerceAtLeast(0.0))

        var bestStart = p
        var bestEnd = q
        var bestScore = Double.NEGATIVE_INFINITY

        for (branch in 0..1) {
            val s = if (branch == 0) sine else -sine
            val ny = uy * cosine + uz * s
            val nz = uz * cosine - uy * s
            val startY = p.y + ny * rp
            val startZ = p.z + nz * rp
            val endY = q.y + ny * rq
            val endZ = q.z + nz * rq
            val tdy = endY - startY
            val tdz = endZ - startZ
            val tLenSq = tdy * tdy + tdz * tdz
            val ty: Double
            val tz: Double
            if (tLenSq > 1.0e-24) {
                val invT = 1.0 / sqrt(tLenSq)
                ty = tdy * invT
                tz = tdz * invT
            } else {
                ty = uy
                tz = uz
            }
            val score = ny * tz - nz * ty
            if (score > bestScore) {
                bestScore = score
                bestStart = BeltPoint(startY, startZ)
                bestEnd = BeltPoint(endY, endZ)
            }
        }
        return if (bestScore.isFinite()) bestStart to bestEnd else (p to q)
    }

    internal fun computeUpperPoints(spec: BeltLoopSpec): List<BeltPoint> {
        val front = spec.frontGuide
        val rear = spec.rearGuide
        if (spec.supports.isEmpty()) {
            val (rearTop, frontTop) = tangent(rear.center, rear.radius, front.center, front.radius)
            return listOf(rearTop, frontTop)
        }
        val rearTop = tangent(rear.center, rear.radius, spec.supports.first(), 0.0).first
        val frontTop = tangent(spec.supports.last(), 0.0, front.center, front.radius).second
        return listOf(rearTop) + spec.supports + listOf(frontTop)
    }

    private fun direction(from: BeltPoint, to: BeltPoint): BeltPoint = (to - from).unitOrNull() ?: BeltPoint.ZERO

    internal fun clockwiseSweep(circle: BeltCircle, from: BeltPoint, to: BeltPoint): Double {
        var sweep = circle.angleOf(from) - circle.angleOf(to)
        while (sweep < 0.0) sweep += 2.0 * PI
        while (sweep >= 2.0 * PI) sweep -= 2.0 * PI
        if (sweep > 2.0 * PI - 1.0e-9) sweep = 0.0
        return sweep
    }
}

internal object BeltSag {
    fun extraLength(from: BeltPoint, to: BeltPoint, sag: Double, samples: Int): Double {
        val dy = to.y - from.y
        val dz = to.z - from.z
        val chord = hypot(dy, dz)
        if (chord <= 0.0 || sag <= 0.0) return 0.0
        val stepZ = dz / samples
        var length = 0.0
        var previousY = from.y
        val inverseSamples = 1.0 / samples
        for (index in 1..samples) {
            val u = index * inverseSamples
            val currentY = from.y + dy * u - 4.0 * sag * u * (1.0 - u)
            length += hypot(currentY - previousY, stepZ)
            previousY = currentY
        }
        return length - chord
    }

    fun sagOffset(u: Double, sag: Double): Double = 4.0 * sag * u * (1.0 - u)
}

/**
 * 1:1 复刻 SBW BeltVisualBuilder 的总弧长守恒闭环采样器：
 * 直接从真实 [BeltTautLoop]（含前诱导轮圆弧、负重轮包绕弧、真实地形凸棱 [BeltCrest] 折点、后主动轮圆弧
 * 及按精确余长二分求解的抛物线上弦垂度）输出连续闭环 [BeltCurveSample] 供 3D Mesh 蒙皮形变。
 */
object BeltLoopSampler {
    private const val SAG_BISECTION_STEPS = 32
    /** 提升前后诱导轮/主动轮圆弧细分数至 24（消除 11 mm 折线弦高误差，保证 3D 实体履带整圈滚动圆润且 0 穿地） */
    private const val ARC_SUBDIVISIONS = 24

    @JvmStatic
    @JvmOverloads
    fun sampleClosedLoop(
        loop: BeltTautLoop,
        offsetY: Double = 0.0,
        offsetZ: Double = 0.0,
        driveTensionBias: Double = 0.0,
    ): List<BeltCurveSample> {
        val spec = loop.spec
        val pts = ArrayList<BeltPoint>(96)

        fun appendPoint(p: BeltPoint) {
            if (pts.isEmpty() || pts.last().distanceTo(p) > 1.0e-5) {
                pts.add(p)
            }
        }

        fun appendArc(circle: BeltCircle, from: BeltPoint, to: BeltPoint, steps: Int) {
            val sweep = BeltLoopSolver.clockwiseSweep(circle, from, to)
            appendPoint(from)
            if (sweep <= 1.0e-6) return
            val startAngle = circle.angleOf(from)
            val segs = maxOf(1, (steps * sweep / PI).toInt().coerceAtLeast(2))
            for (k in 1..segs) {
                val angle = startAngle - sweep * (k.toDouble() / segs)
                appendPoint(circle.pointAt(angle))
            }
        }

        // 1. 前诱导轮圆弧 -> 下支重段（逐跨含真实地形凸棱与负重轮包绕弧）-> 后主动轮圆弧
        val spans = loop.spans
        appendArc(spec.frontGuide, loop.frontGuideTop, spans.first().start, ARC_SUBDIVISIONS)
        for ((index, span) in spans.withIndex()) {
            val spPts = span.points
            for (k in 0 until spPts.lastIndex) {
                val a = spPts[k]
                val b = spPts[k + 1]
                appendPoint(a)
                val segLen = a.distanceTo(b)
                if (segLen > 0.10) {
                    val sub = ((segLen / 0.10).toInt()).coerceIn(2, 10)
                    for (m in 1 until sub) {
                        val u = m.toDouble() / sub
                        appendPoint(BeltPoint(a.y + (b.y - a.y) * u, a.z + (b.z - a.z) * u))
                    }
                }
                appendPoint(b)
            }
            if (index < spans.lastIndex && loop.wrapped[index]) {
                val pulley = loop.pulleys[index + 1]
                val circle = BeltCircle(pulley.center, pulley.radius)
                val sweep = BeltLoopSolver.clockwiseSweep(circle, span.end, spans[index + 1].start)
                if (sweep <= PI) {
                    appendArc(circle, span.end, spans[index + 1].start, 4)
                }
            }
        }
        appendArc(spec.rearGuide, spans.last().end, loop.rearGuideTop, ARC_SUBDIVISIONS)

        // 2. 上支重段：严格按精确物理周长余量 slack 反解共享张力抛物线垂度（1:1 对齐 SBW BeltVisualBuilder，不受瞬时速度偏置抽动干扰）
        val chords = loop.upperChords.map { it.first.distanceTo(it.second) }
        val extra = loop.slack.coerceAtLeast(0.0)
        val sags = solveUpperSags(loop.upperChords, chords, extra, spec)
        for ((index, chord) in loop.upperChords.withIndex()) {
            val sag = sags[index]
            val from = chord.first
            val to = chord.second
            appendPoint(from)
            val samples = spec.sagSamples
            for (k in 1..samples) {
                val u = k.toDouble() / samples
                val cy = from.y + (to.y - from.y) * u - BeltSag.sagOffset(u, sag)
                val cz = from.z + (to.z - from.z) * u
                appendPoint(BeltPoint(cy, cz))
            }
        }
        if (pts.size < 3) return emptyList()
        if (pts.first().distanceTo(pts.last()) > 1.0e-5) {
            pts.add(pts.first())
        }

        // 3. 计算沿顺时针闭环（前诱导轮 -> 下弦向后 -> 后主动轮 -> 上弦向前）的切线、朝外法线与弧长
        val out = ArrayList<BeltCurveSample>(pts.size)
        var arcS = 0.0
        for (i in pts.indices) {
            val curr = pts[i]
            if (i > 0) {
                arcS += curr.distanceTo(pts[i - 1])
            }
            val prev = if (i == 0) pts[pts.size - 2] else pts[i - 1]
            val next = if (i == pts.size - 1) pts[1] else pts[i + 1]
            val tzRaw = next.z - prev.z
            val tyRaw = next.y - prev.y
            val tLen = hypot(tzRaw, tyRaw).coerceAtLeast(1.0e-9)
            val tz = tzRaw / tLen
            val ty = tyRaw / tLen
            // 顺时针闭环下 rightNormal = (-tz, ty) 指向环内，朝外法线 = (tz_out = ty, ty_out = -tz)？
            // 校验：下弦向后 (tz = -1, ty = 0)，朝外向下应为 (nz = 0, ny = -1) => ny = tz, nz = -ty！
            // 校验：上弦向前 (tz = +1, ty = 0)，朝外向上应为 (nz = 0, ny = +1) => ny = tz = +1！
            // 校验：前圆弧向下 (tz = 0, ty = -1)，朝外向前应为 (nz = +1, ny = 0) => nz = -ty = +1！
            val nz = -ty
            val ny = tz
            out.add(
                BeltCurveSample(
                    z = curr.z + offsetZ,
                    y = curr.y + offsetY,
                    tz = tz,
                    ty = ty,
                    nz = nz,
                    ny = ny,
                    arcS = arcS,
                )
            )
        }
        return out
    }

    private fun solveUpperSags(
        upperChords: List<Pair<BeltPoint, BeltPoint>>,
        chords: List<Double>,
        extra: Double,
        spec: BeltLoopSpec,
    ): DoubleArray {
        val count = chords.size
        if (extra <= 1.0e-6 || count == 0) return DoubleArray(count)
        val sq = DoubleArray(count) { chords[it] * chords[it] }
        var shortestSq = Double.POSITIVE_INFINITY
        for (v in sq) if (v > 0.0 && v < shortestSq) shortestSq = v
        if (!shortestSq.isFinite()) return DoubleArray(count)

        fun extraAt(scale: Double): Double {
            var total = 0.0
            for (i in 0 until count) {
                val sag = minOf(spec.maxSagM, scale * sq[i])
                val pair = upperChords[i]
                total += BeltSag.extraLength(pair.first, pair.second, sag, spec.sagSamples)
            }
            return total
        }

        val high = spec.maxSagM / shortestSq
        if (extraAt(high) <= extra) {
            return DoubleArray(count) { minOf(spec.maxSagM, high * sq[it]) }
        }
        var low = 0.0
        var upper = high
        repeat(SAG_BISECTION_STEPS) {
            val mid = 0.5 * (low + upper)
            if (extraAt(mid) < extra) low = mid else upper = mid
        }
        val solved = 0.5 * (low + upper)
        return DoubleArray(count) { minOf(spec.maxSagM, solved * sq[it]) }
    }
}
