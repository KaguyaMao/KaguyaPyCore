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
    fun merge(input: List<ExactTerrainBox>): List<ExactTerrainBox> {
        if (input.size < 2) return input.toList()
        val boxes = input.distinct()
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
