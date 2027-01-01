package cn.solarmoon.spark_core.physics.vehicle.ramp

import cn.solarmoon.spark_core.physics.api.SparkShape
import kotlin.math.abs
import kotlin.math.floor
import kotlin.math.max

/**
 * 三档速度梯度静态建坡策略配置（1:1 对齐 SuperbWarfare 建坡规则）：
 * - 静止 & <= 15 km/h（降档滞回 11.5 km/h）：1 格及以下最大 1 格底边坡；
 * - 15 ~ 40 km/h（降档滞回 34.0 km/h）：1 格及以下最大 2 格底边坡；
 * - > 40 km/h：1 格及以下最大 3 格底边坡；
 * - 高坡递减：1~2 格线性递减至 2 格高为 1 格底边坡；> 2 格垂直高墙绝不建坡。
 */
data class SpeedTierRampConfig(
    val tier1MaxSpeedKmh: Double = 15.0,
    val tier2MaxSpeedKmh: Double = 40.0,
    val tier1RunForOneBlock: Double = 1.0,
    val tier2RunForOneBlock: Double = 2.0,
    val tier3RunForOneBlock: Double = 3.0,
    val maxClimbHeightBlocks: Double = 2.0,
    val runForMaxClimbHeight: Double = 1.0,
    val minStepHeightBlocks: Double = 0.08,
    val sampleRadiusBlocks: Int = 8,
    /** 网格缓存防抖滞回（km/h），对齐 SBW 11.5 / 34.0 km/h 防抖逻辑。 */
    val hysteresisKmh: Double = 3.5,
) {
    fun toCompiledTerrain(): CompiledTerrain = CompiledTerrain(
        rampsEnabled = true,
        maxClimbM = maxClimbHeightBlocks,
        stepM = max(tier3RunForOneBlock, max(tier2RunForOneBlock, tier1RunForOneBlock)),
        windowRadiusBlocks = sampleRadiusBlocks.coerceIn(4, 16),
        maxGrade = 2.0,
        shortenHighRamps = true,
        speedGraded = true,
        lowSpeedMaxRunM = tier1RunForOneBlock,
        midSpeedMaxRunM = tier2RunForOneBlock,
        highSpeedMaxRunM = tier3RunForOneBlock,
        highClimbTopRunM = runForMaxClimbHeight,
    )
}

enum class RampSpeedTier(val maxOneBlockRun: Double, val speedBand: Int) {
    LOW_OR_STATIC(1.0, 0),
    MEDIUM(2.0, 1),
    HIGH(3.0, 2);

    companion object {
        fun fromBand(band: Int): RampSpeedTier = when (band.coerceIn(0, 2)) {
            0 -> LOW_OR_STATIC
            1 -> MEDIUM
            else -> HIGH
        }
    }
}

/**
 * 地形高度采样抽象（兼容旧版轻量采样接口）。
 */
fun interface SurfaceHeightSampler {
    fun sampleTopY(bx: Int, bz: Int, refY: Double): Double
}

/**
 * 真实三维多盒地形采样抽象（推荐，支持半砖、楼梯、拱门净空与悬空桥底）。
 */
fun interface TerrainBoxSampler {
    fun collectBoxes(region: TerrainBox): List<TerrainBox>
}

/**
 * 通用三档速度梯度静态建坡规划器门面（底层完整委托给 SBW 级 [TrackedTerrainMeshPlanner] + [TrackedTerrainTiles]）。
 */
class SpeedTierRampPlanner(val config: SpeedTierRampConfig = SpeedTierRampConfig()) {
    private val compiledTerrain: CompiledTerrain = config.toCompiledTerrain()
    private val tileCache = TrackedTerrainTiles.Cache()

    private var lastAnchorX: Int = Int.MIN_VALUE
    private var lastAnchorY: Int = Int.MIN_VALUE
    private var lastAnchorZ: Int = Int.MIN_VALUE
    private var lastSpeedBand: Int = 0
    private var lastPlan: TerrainMeshPlan? = null
    private var lastTiles: Map<TrackedTerrainTiles.Key, TrackedTerrainTiles.Tile> = emptyMap()

    val currentPlan: TerrainMeshPlan? get() = lastPlan
    val currentSurface: TerrainSurfaceQuery? get() = lastPlan?.surface
    val currentTiles: Map<TrackedTerrainTiles.Key, TrackedTerrainTiles.Tile> get() = lastTiles
    val currentSpeedBand: Int get() = lastSpeedBand

    fun resolveTier(speedKmh: Double): RampSpeedTier {
        val speedMps = abs(speedKmh) / 3.6
        val band = RampGate.speedBandFor(speedMps, lastSpeedBand)
        return RampSpeedTier.fromBand(band)
    }

    /** 根据速度档位与台阶高度差计算合法底边长度（超出 2 格高墙严格返回 0.0 不建坡）。 */
    fun computeRampRun(tier: RampSpeedTier, stepHeight: Double): Double {
        if (stepHeight < config.minStepHeightBlocks || stepHeight > config.maxClimbHeightBlocks + 1.0e-4) {
            return 0.0
        }
        return compiledTerrain.targetRunFor(stepHeight, tier.speedBand)
    }

    /**
     * 完整三维碰撞盒静态建坡规划入口（带 2 m 水平移动防抖与 3 档滞回速度梯度）：
     * - 若锚点位移未超过重建距离且速度档位未变，返回 null（零开销复用静态瓦片）；
     * - 否则调用完整 [TrackedTerrainMeshPlanner]（含顶部净空、悬空桥底判定、转角圆弧、交错融合与 4×4 平地合并）。
     */
    fun planForBoxesIfDirty(
        centerX: Double,
        centerY: Double,
        centerZ: Double,
        speedKmh: Double,
        boxSampler: TerrainBoxSampler,
        forceRebuild: Boolean = false,
        rebuildDistanceBlocks: Int = 2,
    ): TerrainMeshPlan? {
        val ax = floor(centerX).toInt()
        val ay = floor(centerY).toInt()
        val az = floor(centerZ).toInt()
        val band = RampGate.speedBandFor(abs(speedKmh) / 3.6, lastSpeedBand)

        val movedFar = lastAnchorX == Int.MIN_VALUE ||
            abs(ax - lastAnchorX) >= rebuildDistanceBlocks ||
            abs(az - lastAnchorZ) >= rebuildDistanceBlocks ||
            abs(ay - lastAnchorY) >= 1
        if (!forceRebuild && !movedFar && band == lastSpeedBand && lastPlan != null) {
            return null
        }

        lastAnchorX = ax
        lastAnchorY = ay
        lastAnchorZ = az
        lastSpeedBand = band

        val r = config.sampleRadiusBlocks
        val region = TerrainBox(
            minX = (ax - r).toDouble(),
            minY = (ay - 6).toDouble(),
            minZ = (az - r).toDouble(),
            maxX = (ax + r + 1).toDouble(),
            maxY = (ay + 6).toDouble(),
            maxZ = (az + r + 1).toDouble(),
        )
        val boxes = boxSampler.collectBoxes(region)
        if (boxes.isEmpty()) {
            lastPlan = null
            lastTiles = emptyMap()
            return null
        }
        val gate = RampGate.worldForSpeedBand(band)
        val plan = TrackedTerrainMeshPlanner.build(
            boxes = boxes,
            terrain = compiledTerrain,
            originX = region.minX,
            originY = region.minY,
            originZ = region.minZ,
            contentHash = computeBoxListHash(boxes, band),
            region = region,
            rampGate = gate,
        )
        lastPlan = plan
        lastTiles = plan.splitTiles(tileCache)
        return plan
    }

    /** 兼容旧版单高度场采样入口（内部自动转为满格柱体 [TerrainBox] 并走完整 SBW 区域建坡规划器）。 */
    fun planIfDirty(
        centerX: Double,
        centerY: Double,
        centerZ: Double,
        speedKmh: Double,
        sampler: SurfaceHeightSampler,
        forceRebuild: Boolean = false,
    ): SparkShape.TriMesh? {
        val ax = floor(centerX).toInt()
        val ay = floor(centerY).toInt()
        val az = floor(centerZ).toInt()
        val tier = resolveTier(speedKmh)
        if (!forceRebuild && ax == lastAnchorX && ay == lastAnchorY && az == lastAnchorZ && tier.speedBand == lastSpeedBand) {
            return null
        }
        lastAnchorX = ax
        lastAnchorY = ay
        lastAnchorZ = az
        lastSpeedBand = tier.speedBand
        val plan = buildContinuousRampPlan(ax, ay, az, tier, sampler) ?: return null
        lastPlan = plan
        lastTiles = plan.splitTiles(tileCache)
        return plan.toSparkTriMesh()
    }

    fun invalidate() {
        lastAnchorX = Int.MIN_VALUE
        lastPlan = null
        lastTiles = emptyMap()
    }

    fun buildContinuousRampPlan(
        ax: Int,
        ay: Int,
        az: Int,
        tier: RampSpeedTier,
        sampler: SurfaceHeightSampler,
    ): TerrainMeshPlan? {
        val r = config.sampleRadiusBlocks
        val boxes = ArrayList<TerrainBox>((r * 2 + 1) * (r * 2 + 1))
        var minY = Double.POSITIVE_INFINITY
        var maxY = Double.NEGATIVE_INFINITY
        for (dz in -r..r) {
            for (dx in -r..r) {
                val gx = ax + dx
                val gz = az + dz
                val h = sampler.sampleTopY(gx, gz, ay.toDouble())
                if (!h.isFinite()) continue
                val baseFloor = minOf(ay - 4.0, h - 2.0)
                if (baseFloor < minY) minY = baseFloor
                if (h > maxY) maxY = h
                boxes.add(TerrainBox(gx.toDouble(), baseFloor, gz.toDouble(), gx + 1.0, h, gz + 1.0))
            }
        }
        if (boxes.isEmpty()) return null
        val region = TerrainBox(
            (ax - r).toDouble(), minY, (az - r).toDouble(),
            (ax + r + 1).toDouble(), maxY + 4.0, (az + r + 1).toDouble(),
        )
        return TrackedTerrainMeshPlanner.build(
            boxes = boxes,
            terrain = compiledTerrain,
            originX = region.minX,
            originY = region.minY,
            originZ = region.minZ,
            contentHash = computeBoxListHash(boxes, tier.speedBand),
            region = region,
            rampGate = RampGate.worldForSpeedBand(tier.speedBand),
        )
    }

    fun buildContinuousRampMesh(
        ax: Int,
        ay: Int,
        az: Int,
        tier: RampSpeedTier,
        sampler: SurfaceHeightSampler,
    ): SparkShape.TriMesh? = buildContinuousRampPlan(ax, ay, az, tier, sampler)?.toSparkTriMesh()

    companion object {
        private fun computeBoxListHash(boxes: List<TerrainBox>, speedBand: Int): Long {
            var h = 1125899906842597L * 31L + speedBand
            for (i in 0 until boxes.size) {
                val b = boxes[i]
                h = h * 31L + (b.minX * 1000.0).toLong()
                h = h * 31L + (b.minY * 1000.0).toLong()
                h = h * 31L + (b.minZ * 1000.0).toLong()
                h = h * 31L + (b.maxX * 1000.0).toLong()
                h = h * 31L + (b.maxY * 1000.0).toLong()
                h = h * 31L + (b.maxZ * 1000.0).toLong()
            }
            return h
        }
    }
}
