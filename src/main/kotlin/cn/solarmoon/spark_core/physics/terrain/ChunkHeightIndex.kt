package cn.solarmoon.spark_core.physics.terrain

import cn.solarmoon.spark_core.util.BlockCollisionUtil
import net.minecraft.world.level.ChunkPos
import net.minecraft.world.level.Level
import net.minecraft.world.level.chunk.LevelChunk
import java.util.concurrent.ConcurrentHashMap

/**
 * 区块实体方块高程索引（对齐 SparkCore 1.0.1051）。
 */
class ChunkHeightIndex {

    val intervals: ConcurrentHashMap<Long, ShortArray> = ConcurrentHashMap()

    fun hasSolidInRange(chunkPos: ChunkPos, minY: Short, maxY: Short): Boolean {
        val arr = intervals[chunkPos.toLong()] ?: return false
        val n = arr.size / 2
        var lo = 0
        var hi = n - 1
        while (lo <= hi) {
            val mid = (lo + hi) ushr 1
            val iMin = arr[mid * 2]
            val iMax = arr[mid * 2 + 1]
            if (maxY < iMin) {
                hi = mid - 1
            } else if (minY > iMax) {
                lo = mid + 1
            } else {
                return true
            }
        }
        return false
    }

    fun getIntervals(chunkPos: ChunkPos): ShortArray? = intervals[chunkPos.toLong()]

    fun hasChunk(chunkPos: ChunkPos): Boolean = intervals.containsKey(chunkPos.toLong())

    val size: Int get() = intervals.size

    fun computeAndPut(chunk: LevelChunk, level: Level) {
        intervals[chunk.pos.toLong()] = computeIntervals(chunk, level)
    }

    fun updateSection(chunkPos: ChunkPos, chunk: LevelChunk, level: Level, sectionY: Int) {
        val packedPos = chunkPos.toLong()
        val existingArr = intervals[packedPos]
        if (existingArr == null) {
            computeAndPut(chunk, level)
            return
        }

        val nowHasSolid = sectionHasSolidBlock(chunk, level, sectionY)
        val secMinY = (sectionY shl 4).toShort()
        val secMaxY = ((sectionY shl 4) + 15).toShort()

        var wasSolid = false
        var coverIdx = -1
        for (i in existingArr.indices step 2) {
            if (secMinY >= existingArr[i] && secMaxY <= existingArr[i + 1]) {
                wasSolid = true
                coverIdx = i
                break
            }
        }

        if (nowHasSolid == wasSolid) return

        val newRanges = mutableListOf<Pair<Short, Short>>()
        if (nowHasSolid) {
            val allRanges = mutableListOf<Pair<Short, Short>>()
            for (i in existingArr.indices step 2) {
                allRanges.add(existingArr[i] to existingArr[i + 1])
            }
            allRanges.add(secMinY to secMaxY)
            allRanges.sortBy { it.first }
            mergeSortedRanges(allRanges, newRanges)
        } else {
            for (i in existingArr.indices step 2) {
                if (i == coverIdx) {
                    val min = existingArr[i]
                    val max = existingArr[i + 1]
                    if (min < secMinY) newRanges.add(min to (secMinY - 1).toShort())
                    if (max > secMaxY) newRanges.add((secMaxY + 1).toShort() to max)
                } else {
                    newRanges.add(existingArr[i] to existingArr[i + 1])
                }
            }
        }

        val newArr = ShortArray(newRanges.size * 2).also { arr ->
            newRanges.forEachIndexed { i, (min, max) ->
                arr[i * 2] = min
                arr[i * 2 + 1] = max
            }
        }
        intervals[packedPos] = newArr
    }

    fun toPersistentMap(): MutableMap<Long, ShortArray> = ConcurrentHashMap(intervals)

    fun loadFromPersistentMap(data: MutableMap<Long, ShortArray>) {
        intervals.clear()
        intervals.putAll(data)
    }

    private fun computeIntervals(chunk: LevelChunk, level: Level): ShortArray {
        val minSection = level.minSection
        val maxSection = level.maxSection
        val ranges = mutableListOf<Pair<Short, Short>>()
        val emptySentinel: Short = (-1).toShort()

        var rangeStart: Short = emptySentinel
        for (secY in minSection until maxSection) {
            val hasSolid = sectionHasSolidBlock(chunk, level, secY)
            if (hasSolid && rangeStart == emptySentinel) {
                rangeStart = (secY shl 4).toShort()
            } else if (!hasSolid && rangeStart != emptySentinel) {
                ranges.add(rangeStart to ((secY shl 4) - 1).toShort())
                rangeStart = emptySentinel
            }
        }
        if (rangeStart != emptySentinel) {
            ranges.add(rangeStart to ((maxSection shl 4) - 1).toShort())
        }

        return ShortArray(ranges.size * 2).also { arr ->
            ranges.forEachIndexed { i, (min, max) ->
                arr[i * 2] = min
                arr[i * 2 + 1] = max
            }
        }
    }

    private fun mergeSortedRanges(
        sorted: List<Pair<Short, Short>>,
        out: MutableList<Pair<Short, Short>>,
    ) {
        var cur = sorted[0]
        for (j in 1 until sorted.size) {
            val next = sorted[j]
            if (next.first <= cur.second + 1) {
                cur = cur.first to maxOf(cur.second, next.second)
            } else {
                out.add(cur)
                cur = next
            }
        }
        out.add(cur)
    }

    private fun sectionHasSolidBlock(chunk: LevelChunk, level: Level, secY: Int): Boolean {
        val sectionIndex = level.getSectionIndexFromSectionY(secY)
        if (sectionIndex < 0 || sectionIndex >= chunk.sections.size) return false
        val section = chunk.sections[sectionIndex]
        if (section.hasOnlyAir()) return false
        for (y in 0 until 16) {
            for (x in 0 until 16) {
                for (z in 0 until 16) {
                    val state = section.getBlockState(x, y, z)
                    if (BlockCollisionUtil.hasCollision(state)) return true
                }
            }
        }
        return false
    }
}
