package cn.solarmoon.spark_core.physics.terrain

/** Double precision boundaries are kept until the final Bullet conversion. */
data class ExactTerrainBox(
    val minX: Double, val minY: Double, val minZ: Double,
    val maxX: Double, val maxY: Double, val maxZ: Double,
) {
    init {
        require(listOf(minX, minY, minZ, maxX, maxY, maxZ).all { it.isFinite() })
        require(minX < maxX && minY < maxY && minZ < maxZ)
    }

    fun translated(x: Double, y: Double, z: Double) = ExactTerrainBox(
        minX + x, minY + y, minZ + z, maxX + x, maxY + y, maxZ + z,
    )

    fun shapeBox() = TerrainShapePlan.ShapeBox(
        ((minX + maxX) * .5).toFloat(), ((minY + maxY) * .5).toFloat(), ((minZ + maxZ) * .5).toFloat(),
        ((maxX - minX) * .5).toFloat(), ((maxY - minY) * .5).toFloat(), ((maxZ - minZ) * .5).toFloat(),
    )
}

/** Exact union, followed by deterministic face-to-face greedy coalescing.
 * Coordinate sweeps split T junctions and overlaps without a fixed voxel grid,
 * rounding, tolerances, or a potentially cubic dense occupancy allocation.
 */
internal object TerrainBoxUnion {
    private const val SPATIAL_CELL_SIZE = 16.0

    fun boxesTouchClosed(a: ExactTerrainBox, b: ExactTerrainBox): Boolean =
        a.minX <= b.maxX && a.maxX >= b.minX &&
            a.minY <= b.maxY && a.maxY >= b.minY &&
            a.minZ <= b.maxZ && a.maxZ >= b.minZ

    fun boundingBoxOf(boxes: List<ExactTerrainBox>): ExactTerrainBox {
        var minX = Double.POSITIVE_INFINITY
        var minY = Double.POSITIVE_INFINITY
        var minZ = Double.POSITIVE_INFINITY
        var maxX = Double.NEGATIVE_INFINITY
        var maxY = Double.NEGATIVE_INFINITY
        var maxZ = Double.NEGATIVE_INFINITY
        for (b in boxes) {
            if (b.minX < minX) minX = b.minX
            if (b.minY < minY) minY = b.minY
            if (b.minZ < minZ) minZ = b.minZ
            if (b.maxX > maxX) maxX = b.maxX
            if (b.maxY > maxY) maxY = b.maxY
            if (b.maxZ > maxZ) maxZ = b.maxZ
        }
        return ExactTerrainBox(minX, minY, minZ, maxX, maxY, maxZ)
    }

    /**
     * 按三轴闭接触/重叠关系（包含面贴合、边接触与角接触）将盒子集合拆分为严格分离的连通分量。
     * 不同分量间在至少一轴上存在严格正间隙，各自独立执行精确并集合并与全局合并逐盒等价。
     */
    fun splitConnectedComponents(boxes: List<ExactTerrainBox>): List<List<ExactTerrainBox>> {
        val n = boxes.size
        if (n == 0) return emptyList()
        if (n == 1) return listOf(boxes)

        val parent = IntArray(n) { it }
        fun find(x: Int): Int {
            var cur = x
            while (parent[cur] != cur) {
                parent[cur] = parent[parent[cur]]
                cur = parent[cur]
            }
            return cur
        }
        fun union(a: Int, b: Int) {
            val ra = find(a)
            val rb = find(b)
            if (ra != rb) parent[ra] = rb
        }

        // 用 16 m 空间桶索引加速近邻闭接触建图；超大跨度盒子放入 wide 列表做直接扫描。
        val buckets = HashMap<Long, ArrayList<Int>>(n * 2)
        val wide = ArrayList<Int>()

        fun bucketKey(cx: Int, cy: Int, cz: Int): Long =
            ((cx.toLong() and 0x1fffffL) shl 42) or
                ((cy.toLong() and 0xfffffL) shl 22) or
                (cz.toLong() and 0x3fffffL)

        for (i in 0 until n) {
            val b = boxes[i]
            val x0 = kotlin.math.floor(b.minX / SPATIAL_CELL_SIZE).toInt()
            val x1 = kotlin.math.floor(b.maxX / SPATIAL_CELL_SIZE).toInt()
            val y0 = kotlin.math.floor(b.minY / SPATIAL_CELL_SIZE).toInt()
            val y1 = kotlin.math.floor(b.maxY / SPATIAL_CELL_SIZE).toInt()
            val z0 = kotlin.math.floor(b.minZ / SPATIAL_CELL_SIZE).toInt()
            val z1 = kotlin.math.floor(b.maxZ / SPATIAL_CELL_SIZE).toInt()
            val span = (x1.toLong() - x0 + 1) * (y1.toLong() - y0 + 1) * (z1.toLong() - z0 + 1)
            if (span > 64L) {
                for (other in 0 until i) {
                    if (find(i) != find(other) && boxesTouchClosed(b, boxes[other])) {
                        union(i, other)
                    }
                }
                wide.add(i)
                continue
            }
            for (w in wide) {
                if (find(i) != find(w) && boxesTouchClosed(b, boxes[w])) {
                    union(i, w)
                }
            }
            for (cx in x0..x1) {
                for (cy in y0..y1) {
                    for (cz in z0..z1) {
                        val list = buckets.getOrPut(bucketKey(cx, cy, cz)) { ArrayList(4) }
                        for (other in list) {
                            if (find(i) != find(other) && boxesTouchClosed(b, boxes[other])) {
                                union(i, other)
                            }
                        }
                        list.add(i)
                    }
                }
            }
        }

        val groups = LinkedHashMap<Int, ArrayList<ExactTerrainBox>>()
        for (i in 0 until n) {
            groups.getOrPut(find(i)) { ArrayList() }.add(boxes[i])
        }
        return groups.values.toList()
    }

    fun merge(input: List<ExactTerrainBox>): List<ExactTerrainBox> {
        if (input.size < 2) return input.toList()
        val boxes = input.distinct()
        if (boxes.size < 2) return boxes
        if (boxes.size < 8) return mergeSingleComponent(boxes)
        val components = splitConnectedComponents(boxes)
        if (components.size <= 1) return mergeSingleComponent(boxes)
        val combined = ArrayList<ExactTerrainBox>(boxes.size)
        for (component in components) {
            combined.addAll(mergeSingleComponent(component))
        }
        return combined.sortedWith(compareBy({ it.minY }, { it.minZ }, { it.minX }, { it.maxY }, { it.maxZ }, { it.maxX }))
    }

    internal fun mergeSingleComponent(boxes: List<ExactTerrainBox>): List<ExactTerrainBox> {
        if (boxes.size < 2) return boxes.toList()
        val ys = boxes.flatMap { listOf(it.minY, it.maxY) }.distinct().sorted()
        val strips = ArrayList<ExactTerrainBox>()
        for (yi in 0 until ys.lastIndex) {
            val y0 = ys[yi]; val y1 = ys[yi + 1]
            val layer = boxes.filter { it.minY <= y0 && it.maxY >= y1 }
            val zs = layer.flatMap { listOf(it.minZ, it.maxZ) }.distinct().sorted()
            for (zi in 0 until zs.lastIndex) {
                val z0 = zs[zi]; val z1 = zs[zi + 1]
                val runs = layer.filter { it.minZ <= z0 && it.maxZ >= z1 }.sortedBy { it.minX }
                if (runs.isEmpty()) continue
                var x0 = runs[0].minX; var x1 = runs[0].maxX
                for (box in runs.drop(1)) {
                    if (box.minX <= x1) x1 = maxOf(x1, box.maxX)
                    else {
                        strips += ExactTerrainBox(x0, y0, z0, x1, y1, z1)
                        x0 = box.minX; x1 = box.maxX
                    }
                }
                strips += ExactTerrainBox(x0, y0, z0, x1, y1, z1)
            }
        }
        return coalesce(strips)
    }

    /** Fast path for already disjoint section plans. Also valid for overlaps
     * with the same cross section; union of such runs is still a rectangle.
     */
    fun coalesce(input: List<ExactTerrainBox>): List<ExactTerrainBox> {
        var result = input
        do {
            val previous = result.size
            for (axis in intArrayOf(2, 1, 0)) result = mergeAxis(result, axis)
        } while (result.size < previous)
        return result.sortedWith(compareBy({ it.minY }, { it.minZ }, { it.minX }, { it.maxY }, { it.maxZ }, { it.maxX }))
    }

    private fun mergeAxis(boxes: List<ExactTerrainBox>, axis: Int): List<ExactTerrainBox> {
        fun start(b: ExactTerrainBox) = when (axis) { 0 -> b.minX; 1 -> b.minY; else -> b.minZ }
        fun end(b: ExactTerrainBox) = when (axis) { 0 -> b.maxX; 1 -> b.maxY; else -> b.maxZ }
        fun cross(b: ExactTerrainBox) = when (axis) {
            0 -> listOf(b.minY, b.maxY, b.minZ, b.maxZ)
            1 -> listOf(b.minX, b.maxX, b.minZ, b.maxZ)
            else -> listOf(b.minX, b.maxX, b.minY, b.maxY)
        }
        val output = ArrayList<ExactTerrainBox>()
        for (group in boxes.groupBy(::cross).values) {
            val sorted = group.sortedBy(::start)
            var current = sorted.first()
            for (next in sorted.drop(1)) {
                if (start(next) <= end(current)) {
                    val last = maxOf(end(current), end(next))
                    current = when (axis) {
                        0 -> current.copy(maxX = last)
                        1 -> current.copy(maxY = last)
                        else -> current.copy(maxZ = last)
                    }
                } else {
                    output += current
                    current = next
                }
            }
            output += current
        }
        return output
    }
}
