package cn.solarmoon.spark_core.physics.vehicle.belt

import cn.solarmoon.spark_core.physics.api.Quatd
import cn.solarmoon.spark_core.physics.api.Vec3d
import cn.solarmoon.spark_core.physics.vehicle.ramp.TerrainSurfaceQuery
import cn.solarmoon.spark_core.physics.vehicle.ramp.TrackedEdgeIdentity
import net.minecraft.world.phys.AABB
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min

data class ProbedTerrainPoint(
    val span: Int,
    val beltPoint: BeltPoint,
    val terrainPoint: BeltPoint,
    val worldPoint: Vec3d,
    val edge: TrackedEdgeIdentity? = null,
)

class BeltProbeResult(
    val obstacles: BeltObstacles,
    private val bySpan: List<List<ProbedTerrainPoint>>,
) {
    fun worldPointOf(crest: BeltCrest): Vec3d? = pointOf(crest)?.worldPoint

    fun pointOf(crest: BeltCrest): ProbedTerrainPoint? {
        val list = bySpan.getOrNull(crest.span) ?: return null
        return list.firstOrNull { it.beltPoint == crest.point }
    }

    companion object {
        @JvmField
        val EMPTY = BeltProbeResult(BeltObstacles.NONE, emptyList())
    }
}

/**
 * 1:1 移植自 SBW BeltTerrainProbe.kt：
 * 将已安装真实物理地形三角网中的凸棱精确裁剪到单侧履带厚片 `[planeX - halfWidth, planeX + halfWidth]`，
 * 投影到履带二维平面，用于求解地形凸棱对下支重段的真实顶起与支撑。
 */
object BeltTerrainProbe {
    @JvmStatic
    @JvmOverloads
    fun searchBounds(
        spec: BeltLoopSpec,
        droops: DoubleArray,
        basePosition: Vec3d,
        rotation: Quatd,
        planeX: Double,
        halfWidth: Double,
        halfThickness: Double,
        margin: Double = 0.05,
    ): AABB {
        val xMin = planeX - halfWidth - margin
        val xMax = planeX + halfWidth + margin
        var yMin = Double.POSITIVE_INFINITY
        var yMax = Double.NEGATIVE_INFINITY
        for (index in spec.anchors.indices) {
            val y = spec.anchors[index].y - droops[index]
            yMin = min(yMin, y - halfThickness - margin)
            yMax = max(yMax, y + spec.anchorWrapRadius + margin)
        }
        yMax = max(yMax, max(spec.frontGuide.center.y + spec.frontGuide.radius, spec.rearGuide.center.y + spec.rearGuide.radius) + margin)
        val zMin = spec.rearGuide.center.z - spec.rearGuide.radius - margin
        val zMax = spec.frontGuide.center.z + spec.frontGuide.radius + margin

        var worldMinX = Double.POSITIVE_INFINITY
        var worldMinY = Double.POSITIVE_INFINITY
        var worldMinZ = Double.POSITIVE_INFINITY
        var worldMaxX = Double.NEGATIVE_INFINITY
        var worldMaxY = Double.NEGATIVE_INFINITY
        var worldMaxZ = Double.NEGATIVE_INFINITY
        for (xi in 0..1) {
            val lx = if (xi == 0) xMin else xMax
            for (yi in 0..1) {
                val ly = if (yi == 0) yMin else yMax
                for (zi in 0..1) {
                    val lz = if (zi == 0) zMin else zMax
                    val rotated = rotation.rotate(Vec3d(lx, ly, lz))
                    val wx = basePosition.x + rotated.x
                    val wy = basePosition.y + rotated.y
                    val wz = basePosition.z + rotated.z
                    worldMinX = min(worldMinX, wx)
                    worldMinY = min(worldMinY, wy)
                    worldMinZ = min(worldMinZ, wz)
                    worldMaxX = max(worldMaxX, wx)
                    worldMaxY = max(worldMaxY, wy)
                    worldMaxZ = max(worldMaxZ, wz)
                }
            }
        }
        return AABB(worldMinX, worldMinY, worldMinZ, worldMaxX, worldMaxY, worldMaxZ)
    }

    @JvmStatic
    @JvmOverloads
    fun probeSurface(
        spec: BeltLoopSpec,
        droops: DoubleArray,
        basePosition: Vec3d,
        rotation: Quatd,
        planeX: Double,
        halfWidth: Double,
        halfThickness: Double,
        contactMargin: Double,
        surface: TerrainSurfaceQuery,
        bounds: AABB = searchBounds(spec, droops, basePosition, rotation, planeX, halfWidth, halfThickness),
        maxIntrusionM: Double = spec.anchorWrapRadius,
        bareLoop: BeltTautLoop? = null,
    ): BeltProbeResult {
        if (surface.isUniformFlat) return BeltProbeResult.EMPTY
        val bare = bareLoop ?: BeltLoopSolver.taut(spec, droops, BeltObstacles.NONE)
        val xMin = planeX - halfWidth
        val xMax = planeX + halfWidth
        val offset = halfThickness + contactMargin

        val basisX = rotation.rotate(Vec3d.UNIT_X)
        val basisY = rotation.rotate(Vec3d.UNIT_Y)
        val basisZ = rotation.rotate(Vec3d.UNIT_Z)

        val candidates = ArrayList<ProjectedVertex>(32)
        surface.forEachConvexRidgeEdge(bounds) { ax, ay, az, bx, by, bz, edge ->
            collectSlabSegmentVertices(
                ax, ay, az, bx, by, bz,
                basePosition, basisX, basisY, basisZ,
                xMin, xMax, candidates, edge,
            )
        }
        if (candidates.isEmpty()) return BeltProbeResult.EMPTY
        return assignToSpans(bare, candidates, offset, maxIntrusionM)
    }

    /**
     * 客户端 1:1 复刻 SBW BeltTerrainProbe.fromWorldPoints：
     * 将服务端同步过来的世界坐标地形凸棱点重新投影到客户端当前插值底盘的履带二维平面，
     * 使 3D Mesh 履带在经过台阶/方块棱角时牢牢贴附静态地形，0 穿模。
     */
    @JvmStatic
    @JvmOverloads
    fun fromWorldPoints(
        spec: BeltLoopSpec,
        droops: DoubleArray,
        basePosition: Vec3d,
        rotation: Quatd,
        halfThickness: Double,
        contactMargin: Double,
        worldPoints: List<Vec3d>,
        maxIntrusionM: Double = spec.anchorWrapRadius,
    ): BeltObstacles {
        if (worldPoints.isEmpty()) return BeltObstacles.NONE
        val bare = BeltLoopSolver.taut(spec, droops, BeltObstacles.NONE)
        val basisY = rotation.rotate(Vec3d.UNIT_Y)
        val basisZ = rotation.rotate(Vec3d.UNIT_Z)
        val candidates = ArrayList<ProjectedVertex>(worldPoints.size)
        for (world in worldPoints) {
            val dx = world.x - basePosition.x
            val dy = world.y - basePosition.y
            val dz = world.z - basePosition.z
            val y = dx * basisY.x + dy * basisY.y + dz * basisY.z
            val z = dx * basisZ.x + dy * basisZ.y + dz * basisZ.z
            candidates += ProjectedVertex(y, z, world, null)
        }
        return assignToSpans(bare, candidates, halfThickness + contactMargin, maxIntrusionM).obstacles
    }

    private data class ProjectedVertex(
        val planeY: Double,
        val planeZ: Double,
        val world: Vec3d,
        val edge: TrackedEdgeIdentity? = null,
    )

    private fun assignToSpans(
        bare: BeltTautLoop,
        candidates: List<ProjectedVertex>,
        offset: Double,
        maxIntrusionM: Double,
    ): BeltProbeResult {
        val spanCount = bare.spans.size
        val probedBySpan = List(spanCount) { ArrayList<ProbedTerrainPoint>(4) }
        val obstaclePoints = List(spanCount) { ArrayList<BeltPoint>(4) }
        var found = false
        for (spanIndex in 0 until spanCount) {
            val span = bare.spans[spanIndex]
            val fromPulley = bare.pulleys[spanIndex]
            val toPulley = bare.pulleys[spanIndex + 1]
            val chordY = span.end.y - span.start.y
            val chordZ = span.end.z - span.start.z
            val chordLength = hypot(chordY, chordZ)
            if (chordLength <= 1.0e-12) continue
            val alongY = chordY / chordLength
            val alongZ = chordZ / chordLength
            val inwardY = -alongZ
            val inwardZ = alongY
            val shiftY = inwardY * offset
            val shiftZ = inwardZ * offset
            val zHigh = max(fromPulley.center.z, toPulley.center.z)
            val zLow = min(fromPulley.center.z, toPulley.center.z)
            val fromR = fromPulley.radius * (1.0 + 1.0e-9)
            val fromR2 = fromR * fromR
            val toR = toPulley.radius * (1.0 + 1.0e-9)
            val toR2 = toR * toR
            val fromCy = fromPulley.center.y
            val fromCz = fromPulley.center.z
            val toCy = toPulley.center.y
            val toCz = toPulley.center.z
            val startY = span.start.y
            val startZ = span.start.z

            for (vertex in candidates) {
                val shiftedZ = vertex.planeZ + shiftZ
                if (shiftedZ > zHigh || shiftedZ < zLow) continue
                val shiftedY = vertex.planeY + shiftY
                val relY = shiftedY - startY
                val relZ = shiftedZ - startZ
                val alongCoord = relY * alongY + relZ * alongZ
                if (alongCoord <= 0.0 || alongCoord >= chordLength) continue
                val depth = relY * inwardY + relZ * inwardZ
                if (depth <= 0.0 || depth > maxIntrusionM) continue
                if (fromR > 0.0) {
                    val dy = shiftedY - fromCy
                    val dz = shiftedZ - fromCz
                    if (dy * dy + dz * dz <= fromR2) continue
                }
                if (toR > 0.0) {
                    val dy = shiftedY - toCy
                    val dz = shiftedZ - toCz
                    if (dy * dy + dz * dz <= toR2) continue
                }
                val shifted = BeltPoint(shiftedY, shiftedZ)
                probedBySpan[spanIndex] += ProbedTerrainPoint(
                    spanIndex, shifted, BeltPoint(vertex.planeY, vertex.planeZ), vertex.world, vertex.edge
                )
                obstaclePoints[spanIndex] += shifted
                found = true
            }
        }
        return if (found) BeltProbeResult(BeltObstacles(obstaclePoints), probedBySpan) else BeltProbeResult.EMPTY
    }

    private fun collectSlabSegmentVertices(
        ax: Double, ay: Double, az: Double,
        bx: Double, by: Double, bz: Double,
        origin: Vec3d,
        basisX: Vec3d,
        basisY: Vec3d,
        basisZ: Vec3d,
        xMin: Double,
        xMax: Double,
        out: MutableList<ProjectedVertex>,
        edge: TrackedEdgeIdentity,
    ) {
        val ox = origin.x; val oy = origin.y; val oz = origin.z
        val la = (ax - ox) * basisX.x + (ay - oy) * basisX.y + (az - oz) * basisX.z
        val lb = (bx - ox) * basisX.x + (by - oy) * basisX.y + (bz - oz) * basisX.z
        if (max(la, lb) < xMin || min(la, lb) > xMax) return

        var t0 = 0.0
        var t1 = 1.0
        val dx = lb - la
        if (abs(dx) > 1.0e-12) {
            val uMin = (xMin - la) / dx
            val uMax = (xMax - la) / dx
            t0 = max(t0, min(uMin, uMax))
            t1 = min(t1, max(uMin, uMax))
            if (t0 > t1) return
        }
        val p0x = ax + (bx - ax) * t0
        val p0y = ay + (by - ay) * t0
        val p0z = az + (bz - az) * t0
        out += projectWorld(p0x, p0y, p0z, ox, oy, oz, basisY, basisZ, edge)
        if (t1 - t0 > 1.0e-9) {
            val p1x = ax + (bx - ax) * t1
            val p1y = ay + (by - ay) * t1
            val p1z = az + (bz - az) * t1
            out += projectWorld(p1x, p1y, p1z, ox, oy, oz, basisY, basisZ, edge)
        }
    }

    private fun projectWorld(
        wx: Double, wy: Double, wz: Double,
        ox: Double, oy: Double, oz: Double,
        basisY: Vec3d,
        basisZ: Vec3d,
        edge: TrackedEdgeIdentity?,
    ): ProjectedVertex {
        val dx = wx - ox; val dy = wy - oy; val dz = wz - oz
        return ProjectedVertex(
            dx * basisY.x + dy * basisY.y + dz * basisY.z,
            dx * basisZ.x + dy * basisZ.y + dz * basisZ.z,
            Vec3d(wx, wy, wz),
            edge,
        )
    }
}
