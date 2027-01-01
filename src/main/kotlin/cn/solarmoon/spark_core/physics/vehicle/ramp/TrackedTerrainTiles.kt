package cn.solarmoon.spark_core.physics.vehicle.ramp

import cn.solarmoon.spark_core.physics.api.Quatd
import cn.solarmoon.spark_core.physics.api.SparkShape
import cn.solarmoon.spark_core.physics.api.Transformd
import cn.solarmoon.spark_core.physics.api.Vec3d
import kotlin.math.floor
import kotlin.math.roundToLong
import kotlin.math.sqrt

/**
 * 稳定的 4×4×4 m 世界网格三角形瓦片切分与多速度档变体 LRU 缓存（1:1 对齐 SuperbWarfare TrackedTerrainTiles）。
 * 车辆移动采样窗口时，脚下几何未变的瓦片保持同一个静态碰撞体句柄不替换，彻底避免接触流形丢失与卡顿。
 */
object TrackedTerrainTiles {
    const val SIZE = 4.0
    private const val PRECISION = 10_000.0

    data class Key(val x: Int, val y: Int, val z: Int) {
        val originX: Double get() = x * SIZE
        val originY: Double get() = y * SIZE
        val originZ: Double get() = z * SIZE
        fun originTransform(): Transformd = Transformd(Vec3d(originX, originY, originZ), Quatd.IDENTITY)
    }

    class Tile(
        val key: Key,
        val vertices: FloatArray,
        val identity: LongArray,
        val normals: FloatArray = computeNormals(vertices),
        val hasRamps: Boolean = false,
    ) {
        val triangleCount: Int get() = vertices.size / 9
        fun sameGeometry(other: Tile): Boolean = hasRamps == other.hasRamps && identity.contentEquals(other.identity)

        /**
         * 转为相对于该瓦片原点 [Key.originTransform] 的 Rapier 静态三角网格。
         * 若整块瓦片全部为同一高度的完整无缺口水平共面平面（如纯平地面/桥底），
         * 自动折叠为 4 顶点 2 三角形（16× 降低窄相与接触流形开销），斜坡/棱角/孔洞 100% 保持原网格。
         */
        fun toSparkTriMesh(): SparkShape.TriMesh {
            val collapsed = tryCollapseFullHorizontalPlane()
            if (collapsed != null) return collapsed
            val vertCount = vertices.size / 3
            val indices = IntArray(vertCount) { it }
            return SparkShape.TriMesh(vertices = vertices, indices = indices, fixInternalEdges = true)
        }

        private fun tryCollapseFullHorizontalPlane(): SparkShape.TriMesh? {
            val triCount = triangleCount
            if (triCount <= 2 || hasRamps) return null
            val refNy = normals[1]
            if (kotlin.math.abs(refNy) < 0.9999f) return null
            val refY = vertices[1]
            var minX = Float.POSITIVE_INFINITY
            var maxX = Float.NEGATIVE_INFINITY
            var minZ = Float.POSITIVE_INFINITY
            var maxZ = Float.NEGATIVE_INFINITY
            var areaSum = 0.0
            for (t in 0 until triCount) {
                val nBase = t * 3
                val ny = normals[nBase + 1]
                if (ny * refNy <= 0f || kotlin.math.abs(ny) < 0.9999f) return null
                val vBase = t * 9
                val ax = vertices[vBase]; val ay = vertices[vBase + 1]; val az = vertices[vBase + 2]
                val bx = vertices[vBase + 3]; val by = vertices[vBase + 4]; val bz = vertices[vBase + 5]
                val cx = vertices[vBase + 6]; val cy = vertices[vBase + 7]; val cz = vertices[vBase + 8]
                if (kotlin.math.abs(ay - refY) > 1.0e-4f || kotlin.math.abs(by - refY) > 1.0e-4f || kotlin.math.abs(cy - refY) > 1.0e-4f) {
                    return null
                }
                if (ax < minX) minX = ax; if (ax > maxX) maxX = ax
                if (bx < minX) minX = bx; if (bx > maxX) maxX = bx
                if (cx < minX) minX = cx; if (cx > maxX) maxX = cx
                if (az < minZ) minZ = az; if (az > maxZ) maxZ = az
                if (bz < minZ) minZ = bz; if (bz > maxZ) maxZ = bz
                if (cz < minZ) minZ = cz; if (cz > maxZ) maxZ = cz
                val crossY = (bx - ax).toDouble() * (cz - az).toDouble() - (bz - az).toDouble() * (cx - ax).toDouble()
                areaSum += 0.5 * kotlin.math.abs(crossY)
            }
            val rectArea = (maxX - minX).toDouble() * (maxZ - minZ).toDouble()
            if (rectArea <= 1.0e-6 || kotlin.math.abs(areaSum - rectArea) > 1.0e-3 * rectArea) {
                return null
            }
            val verts = floatArrayOf(
                minX, refY, minZ,
                minX, refY, maxZ,
                maxX, refY, maxZ,
                maxX, refY, minZ,
            )
            // 保持与原始 normals 一致的绕序（refNy > 0 朝上，refNy < 0 朝下）
            val idxs = if (refNy > 0f) {
                intArrayOf(0, 1, 2, 0, 2, 3)
            } else {
                intArrayOf(0, 2, 1, 0, 3, 2)
            }
            return SparkShape.TriMesh(vertices = verts, indices = idxs, fixInternalEdges = true)
        }
    }

    private fun computeNormals(vertices: FloatArray): FloatArray {
        val count = vertices.size / 9
        val out = FloatArray(count * 3)
        for (tri in 0 until count) {
            val base = tri * 9
            val ax = vertices[base]; val ay = vertices[base + 1]; val az = vertices[base + 2]
            val abx = vertices[base + 3] - ax; val aby = vertices[base + 4] - ay; val abz = vertices[base + 5] - az
            val acx = vertices[base + 6] - ax; val acy = vertices[base + 7] - ay; val acz = vertices[base + 8] - az
            val nx = aby * acz - abz * acy
            val ny = abz * acx - abx * acz
            val nz = abx * acy - aby * acx
            val len = sqrt((nx * nx + ny * ny + nz * nz).toDouble()).toFloat()
            val dst = tri * 3
            if (len > 1.0e-7f) {
                out[dst] = nx / len
                out[dst + 1] = ny / len
                out[dst + 2] = nz / len
            }
        }
        return out
    }

    private class Triangle(val identity: LongArray, val world: DoubleArray, val isRamp: Boolean)

    class Cache {
        private val tiles = object : LinkedHashMap<Key, ArrayList<Tile>>(2048, 0.75f, true) {
            override fun removeEldestEntry(eldest: MutableMap.MutableEntry<Key, ArrayList<Tile>>): Boolean = size > 2048
        }

        @Synchronized
        fun lookup(key: Key, identity: LongArray, hasRamps: Boolean): Tile? {
            val variants = tiles[key] ?: return null
            for (i in 0 until variants.size) {
                val candidate = variants[i]
                if (candidate.hasRamps == hasRamps && candidate.identity.contentEquals(identity)) {
                    return candidate
                }
            }
            return null
        }

        @Synchronized
        fun store(tile: Tile) {
            val variants = tiles.getOrPut(tile.key) { ArrayList(2) }
            for (i in 0 until variants.size) {
                if (variants[i].sameGeometry(tile)) {
                    variants[i] = tile
                    return
                }
            }
            if (variants.size >= MAX_VARIANTS_PER_KEY) {
                variants.removeAt(0)
            }
            variants.add(tile)
        }

        private companion object {
            const val MAX_VARIANTS_PER_KEY = 4
        }
    }

    fun split(plan: TerrainMeshPlan, cache: Cache? = null): Map<Key, Tile> {
        val grouped = linkedMapOf<Key, MutableList<Triangle>>()
        val rampFlags = plan.rampTriangles
        for (offset in plan.indices.indices step 3) {
            val triIndex = offset / 3
            val isRamp = triIndex < rampFlags.size && rampFlags[triIndex]
            val triangle = LongArray(9)
            val world = DoubleArray(9)
            for (corner in 0..2) {
                val index = plan.indices[offset + corner] * 3
                world[corner * 3] = plan.originX + plan.vertices[index]
                world[corner * 3 + 1] = plan.originY + plan.vertices[index + 1]
                world[corner * 3 + 2] = plan.originZ + plan.vertices[index + 2]
                for (axis in 0..2) triangle[corner * 3 + axis] = (world[corner * 3 + axis] * PRECISION).roundToLong()
            }
            var first = 0
            for (corner in 1..2) {
                if (compare(triangle, triangle, corner * 3, first * 3, 3) < 0) first = corner
            }
            val canonical = if (first == 0) triangle else LongArray(9) { triangle[(it + first * 3) % 9] }
            val canonicalWorld = if (first == 0) world else DoubleArray(9) { world[(it + first * 3) % 9] }
            fun cell(axis: Int) = floor(
                (triangle[axis] + triangle[axis + 3] + triangle[axis + 6]) / (3 * PRECISION * SIZE),
            ).toInt()
            grouped.getOrPut(Key(cell(0), cell(1), cell(2))) { arrayListOf() }
                .add(Triangle(canonical, canonicalWorld, isRamp))
        }
        return grouped.mapValues { (key, triangles) ->
            triangles.sortWith { a, b -> compare(a.identity, b.identity) }
            val identity = LongArray(triangles.size * 9) { triangles[it / 9].identity[it % 9] }
            val hasRamps = triangles.any { it.isRamp }
            cache?.lookup(key, identity, hasRamps)?.let { return@mapValues it }
            val origins = doubleArrayOf(key.originX, key.originY, key.originZ)
            Tile(
                key = key,
                vertices = FloatArray(identity.size) { (triangles[it / 9].world[it % 9] - origins[it % 3]).toFloat() },
                identity = identity,
                hasRamps = hasRamps,
            ).also { cache?.store(it) }
        }
    }

    private fun compare(a: LongArray, b: LongArray, startA: Int = 0, startB: Int = 0, size: Int = a.size): Int {
        for (i in 0 until size) {
            val result = a[startA + i].compareTo(b[startB + i])
            if (result != 0) return result
        }
        return 0
    }
}
