package cn.solarmoon.spark_core.physics.terrain

import net.minecraft.core.SectionPos

/**
 * Immutable plain-data collision plan for one section.
 *
 * [boxes] are exact merged rectangular prisms, including partial shapes.
 * There are no vehicle-only wedges:
 * terrain collision is exactly the Minecraft block collision geometry.
 */
data class TerrainShapePlan(
    val sectionPos: SectionPos,
    val revision: Long,
    val boxes: List<ShapeBox>,
    val exactBoxes: List<ExactTerrainBox> = boxes.map { it.exactBox() },
) {
    data class ShapeBox(
        val centerX: Float,
        val centerY: Float,
        val centerZ: Float,
        val halfX: Float,
        val halfY: Float,
        val halfZ: Float
    ) {
        fun exactBox() = ExactTerrainBox(
            centerX.toDouble() - halfX, centerY.toDouble() - halfY, centerZ.toDouble() - halfZ,
            centerX.toDouble() + halfX, centerY.toDouble() + halfY, centerZ.toDouble() + halfZ,
        )
    }

    companion object {
        private const val SIZE = SectionPos.SECTION_SIZE

        // X is contiguous so consuming a prism clears one range per row.
        private fun cellIndex(x: Int, y: Int, z: Int): Int = (y * SIZE + z) * SIZE + x

        fun build(snapshot: SectionSnapshot): TerrainShapePlan {
            val output = ArrayList<ShapeBox>()
            val remaining = BooleanArray(SIZE * SIZE * SIZE)
            for (block in snapshot.blocks) {
                if (block.fullCube && block.x in 0 until SIZE && block.y in 0 until SIZE && block.z in 0 until SIZE) {
                    remaining[cellIndex(block.x, block.y, block.z)] = true
                }
            }
            fun available(x: Int, y: Int, z: Int): Boolean = remaining[cellIndex(x, y, z)]

            for (y in 0 until SIZE) {
                for (z in 0 until SIZE) {
                    var x = 0
                    while (x < SIZE) {
                        if (!available(x, y, z)) {
                            x++
                            continue
                        }
                        // Extend through full cells in X, Z, Y order. This preserves holes
                        // and removes the convex sweep seams between rows of a flat floor.
                        var endX = x + 1
                        while (endX < SIZE && available(endX, y, z)) endX++
                        var endZ = z + 1
                        while (endZ < SIZE && (x until endX).all { available(it, y, endZ) }) endZ++
                        var endY = y + 1
                        while (endY < SIZE && (z until endZ).all { pz ->
                            (x until endX).all { px -> available(px, endY, pz) }
                        }) endY++
                        for (py in y until endY) {
                            for (pz in z until endZ) {
                                remaining.fill(false, cellIndex(x, py, pz), cellIndex(endX, py, pz))
                            }
                        }
                        val width = endX - x
                        val height = endY - y
                        val depth = endZ - z
                        output.add(ShapeBox(
                            x + width / 2f - 8f, y + height / 2f - 8f, z + depth / 2f - 8f,
                            width / 2f, height / 2f, depth / 2f,
                        ))
                        x = endX
                    }
                }
            }
            val exact = output.mapTo(ArrayList()) { it.exactBox() }
            snapshot.blocks.filterNot { it.fullCube }.forEach { block ->
                block.boxes.forEach { box ->
                    if (box.minX < box.maxX && box.minY < box.maxY && box.minZ < box.maxZ)
                        exact += ExactTerrainBox(
                            block.x + box.minX - 8.0, block.y + box.minY - 8.0, block.z + box.minZ - 8.0,
                            block.x + box.maxX - 8.0, block.y + box.maxY - 8.0, block.z + box.maxZ - 8.0,
                        )
                }
            }
            val merged = if (snapshot.blocks.all { it.fullCube }) exact else TerrainBoxUnion.merge(exact)
            return TerrainShapePlan(snapshot.sectionPos, snapshot.revision,
                java.util.List.copyOf(merged.map { it.shapeBox() }), java.util.List.copyOf(merged))
        }
    }
}
