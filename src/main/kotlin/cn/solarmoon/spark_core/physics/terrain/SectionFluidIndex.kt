package cn.solarmoon.spark_core.physics.terrain

import cn.solarmoon.spark_core.util.FluidCollisionUtil
import net.minecraft.core.registries.BuiltInRegistries
import net.minecraft.world.level.material.Fluid

private fun Byte.u(): Int = toInt() and 0xFF

/**
 * Section 级流体索引（对齐 SparkCore 1.0.1051）。
 */
class SectionFluidIndex internal constructor(
    val layerMask: Int,
    val colTopY: ByteArray,
    val colBottomY: ByteArray,
    val colTopQ: ByteArray,
    val colType: ByteArray,
    val colReachesTopBits: LongArray,
    val palette: IntArray,
    val excCol: IntArray,
    val excBottomY: ByteArray,
    val excTopY: ByteArray,
    val excTopQ: ByteArray,
    val excType: ByteArray,
) {
    companion object {
        const val Q = 16

        @JvmStatic
        fun colIndexOf(lx: Int, lz: Int): Int = lx + (lz shl 4)
    }

    init {
        require(colReachesTopBits.size == 4) { "colReachesTopBits must be LongArray(4) = 256 bit" }
    }

    fun hasColumn(c: Int): Boolean = colTopQ[c].u() != 0

    fun reachesTop(c: Int): Boolean =
        (colReachesTopBits[c shr 6] and (1L shl (c and 63))) != 0L

    fun fluidIdOf(typeIdx: Int): Int {
        if (typeIdx <= 0) return -1
        val i = typeIdx - 1
        return if (i < palette.size) palette[i] else -1
    }

    fun findExceptionSegment(c: Int, ly: Int): Int {
        val n = excCol.size
        if (n == 0) return -1
        var lo = 0
        var hi = n - 1
        var start = -1
        while (lo <= hi) {
            val mid = (lo + hi) ushr 1
            val v = excCol[mid]
            if (v < c) {
                lo = mid + 1
            } else if (v > c) {
                hi = mid - 1
            } else {
                start = mid
                hi = mid - 1
            }
        }
        if (start < 0) return -1
        var k = start
        while (k < n && excCol[k] == c) {
            if (ly >= excBottomY[k].u() && ly <= excTopY[k].u()) return k
            k++
        }
        return -1
    }

    fun sampleLocal(lx: Int, ly: Int, lz: Int, y0: Int, wy: Double, outSurface: FloatArray): Int {
        if (layerMask and (1 shl ly) == 0) return -1
        val c = lx + (lz shl 4)
        val topQ = colTopQ[c].u()
        if (topQ == 0) return -1
        val topY = colTopY[c].u()
        if (ly > topY) return -1
        val botY = colBottomY[c].u()
        if (ly >= botY) {
            val surfaceY = y0 + topY + topQ / Q.toFloat()
            if (wy >= surfaceY) return -1
            outSurface[0] = surfaceY
            return fluidIdOf(colType[c].u())
        }
        val k = findExceptionSegment(c, ly)
        if (k < 0) return -1
        val surfaceY = y0 + excTopY[k].u() + excTopQ[k].u() / Q.toFloat()
        if (wy >= surfaceY) return -1
        outSurface[0] = surfaceY
        return fluidIdOf(excType[k].u())
    }

    class Builder {
        private var layerMask = 0
        private var any = false
        private val palette = ArrayList<Fluid>(2)
        private var voxQ: ByteArray? = null
        private var voxType: ByteArray? = null
        private var colReachesTopBits = LongArray(4)

        fun mark(x: Int, y: Int, z: Int, fluid: Fluid, topQ: Int) {
            var q = voxQ
            var t = voxType
            if (q == null || t == null) {
                q = ByteArray(4096)
                t = ByteArray(4096)
                voxQ = q
                voxType = t
            }
            val i = x + (y shl 4) + (z shl 8)
            q[i] = topQ.coerceIn(1, Q).toByte()
            var pi = palette.indexOf(fluid)
            if (pi < 0) {
                palette.add(fluid)
                pi = palette.size - 1
            }
            t[i] = (pi + 1).toByte()
            layerMask = layerMask or (1 shl y)
            any = true
        }

        fun markReachesTop(x: Int, z: Int) {
            val c = x + (z shl 4)
            colReachesTopBits[c shr 6] = colReachesTopBits[c shr 6] or (1L shl (c and 63))
        }

        fun hasAny(): Boolean = any

        fun build(): SectionFluidIndex? {
            if (!any) return null
            val q = voxQ ?: return null
            val t = voxType ?: return null

            val colTopY = ByteArray(256)
            val colBottomY = ByteArray(256)
            val colTopQ = ByteArray(256)
            val colType = ByteArray(256)

            var excCap = 32
            var excCount = 0
            var aCol = IntArray(excCap)
            var aBot = ByteArray(excCap)
            var aTop = ByteArray(excCap)
            var aQ = ByteArray(excCap)
            var aType = ByteArray(excCap)

            for (z in 0 until 16) {
                for (x in 0 until 16) {
                    val c = x + (z shl 4)
                    var y = 15
                    var seg = 0
                    while (y >= 0) {
                        val i = x + (y shl 4) + (z shl 8)
                        val qq = q[i].toInt() and 0xFF
                        if (qq == 0) {
                            y--
                            continue
                        }
                        val tt = t[i]
                        var yb = y
                        while (yb > 0) {
                            val ib = x + ((yb - 1) shl 4) + (z shl 8)
                            if ((q[ib].toInt() and 0xFF) == 0 || t[ib] != tt) break
                            yb--
                        }
                        if (seg == 0) {
                            colTopY[c] = y.toByte()
                            colBottomY[c] = yb.toByte()
                            colTopQ[c] = qq.toByte()
                            colType[c] = tt
                        } else {
                            if (excCount == excCap) {
                                excCap *= 2
                                aCol = aCol.copyOf(excCap)
                                aBot = aBot.copyOf(excCap)
                                aTop = aTop.copyOf(excCap)
                                aQ = aQ.copyOf(excCap)
                                aType = aType.copyOf(excCap)
                            }
                            aCol[excCount] = c
                            aBot[excCount] = yb.toByte()
                            aTop[excCount] = y.toByte()
                            aQ[excCount] = qq.toByte()
                            aType[excCount] = tt
                            excCount++
                        }
                        seg++
                        y = yb - 1
                    }
                }
            }

            val ids = IntArray(palette.size)
            for (i in palette.indices) {
                ids[i] = BuiltInRegistries.FLUID.getId(palette[i])
            }
            FluidCollisionUtil.ensureBuilt()

            return SectionFluidIndex(
                layerMask = layerMask,
                colTopY = colTopY,
                colBottomY = colBottomY,
                colTopQ = colTopQ,
                colType = colType,
                colReachesTopBits = colReachesTopBits,
                palette = ids,
                excCol = aCol.copyOf(excCount),
                excBottomY = aBot.copyOf(excCount),
                excTopY = aTop.copyOf(excCount),
                excTopQ = aQ.copyOf(excCount),
                excType = aType.copyOf(excCount),
            )
        }
    }
}
