package cn.solarmoon.spark_core.physics.terrain

import cn.solarmoon.spark_core.SparkCore
import cn.solarmoon.spark_core.physics.PhysicsHost
import cn.solarmoon.spark_core.network.SparkNetwork
import cn.solarmoon.spark_core.network.TerrainUpdateMessage
import cn.solarmoon.spark_core.physics.body.CollisionGroups
import cn.solarmoon.spark_core.physics.body.clearSparkRuntime
import cn.solarmoon.spark_core.physics.body.name
import cn.solarmoon.spark_core.physics.body.owner
import cn.solarmoon.spark_core.physics.level.PhysicsLevel
import cn.solarmoon.spark_core.physics.level.PhysicsWorld
import com.jme3.bullet.MultiBodySpace
import com.jme3.bullet.PhysicsSpace
import com.jme3.bullet.objects.PhysicsRigidBody
import com.jme3.bullet.collision.PhysicsCollisionObject
import net.minecraft.core.BlockPos
import net.minecraft.core.SectionPos
import net.minecraft.server.level.ServerLevel
import net.minecraft.world.level.ChunkPos
import net.minecraft.world.level.Level
import net.minecraft.world.level.block.state.BlockState
import net.minecraft.world.level.chunk.LevelChunk
import net.minecraft.world.phys.AABB
import net.minecraftforge.network.PacketDistributor
import java.util.concurrent.*
import java.util.concurrent.atomic.AtomicReference
import kotlin.math.abs
import kotlin.math.floor

class PhysicsChunkManager(private val physicsLevel: PhysicsLevel) {
    // Immutable dimension metadata, captured once rather than read by builders.
    private val minSection = physicsLevel.mcLevel.minSection
    private val maxSection = physicsLevel.mcLevel.maxSection
    companion object {
        // Terrain physics is a local cache around dynamic bodies. One section
        // of horizontal padding covers the configured activation radius.
        const val BUILD_RADIUS_CHUNKS = 1
        const val CACHE_RETENTION_PADDING_SECTIONS = 1
        const val VERTICAL_BUILD_PADDING_SECTIONS = 1
        const val ACTIVATION_PADDING_BLOCKS = 2.0
        const val MAX_SNAPSHOTS_PER_TICK = 8
        /** Match the mesh-free box skin; the default .04 m rounds section seams. */
        const val TERRAIN_BOX_MARGIN = 0.001f
        /** Ticks an external region request keeps its sections alive without renewal. */
        const val REGION_REQUEST_TTL_TICKS = 40L
    }

    private val chunks = ConcurrentHashMap<ChunkPos, PhysicsChunk>()
    private val sections = ConcurrentHashMap<SectionPos, PhysicsChunkSection>()
    private val dirtySections = ConcurrentHashMap.newKeySet<SectionPos>()
    private val networkDirtySections = ConcurrentHashMap.newKeySet<SectionPos>()
    private val terrainRevisionSequence = java.util.concurrent.atomic.AtomicLong()
    private val readyPlans = ConcurrentLinkedQueue<TerrainShapePlan>()
    private val collisionCache = TerrainBoxCache()
    private val collisionHost = object : PhysicsHost {
        override val physicsLevel get() = this@PhysicsChunkManager.physicsLevel
        override val allPhysicsBodies = ConcurrentHashMap<String, PhysicsCollisionObject>()
    }
    // Worker-owned plans. Inactive sections retain detached data, no native bodies.
    private val installedPlans = LinkedHashMap<SectionPos, Pair<PhysicsChunkSection, TerrainShapePlan>>()
    private val collisionRetirementQueued = java.util.concurrent.atomic.AtomicBoolean()
    private val desiredActive = AtomicReference<Set<SectionPos>>(emptySet())
    private val desiredCollisionActive = AtomicReference<Set<SectionPos>>(emptySet())
    /**
     * Regions a consumer asked for explicitly, with the tick they last asked.
     *
     * Some consumers do not collide with block terrain at all and therefore never
     * produce an activation box from a body: a tracked vehicle builds its own
     * local mesh and its bodies are masked away from [CollisionGroups.TERRAIN].
     * It still needs the *geometry* of the blocks around it, so it declares the
     * region it needs instead of being visible to the activation query.
     *
     * When [requireCollisionBodies] is false, the sections are built, cached and
     * exposed via [snapshotRegion] / [revisionTokenAt], without forcing native
     * [CollisionGroups.TERRAIN] rigid bodies to be merged and installed when no
     * terrain-colliding consumer needs them.
     */
    private data class RegionRequest(
        val bounds: AABB,
        val lastTick: Long,
        val requireCollisionBodies: Boolean = true,
    )

    private val regionRequests = ConcurrentHashMap<Long, RegionRequest>()
    private val revisionLock = Any()
    private val inFlightSections = ConcurrentHashMap<SectionPos, PhysicsChunkSection>()
    private val stalePlans = java.util.concurrent.atomic.AtomicLong()
    private val rebuilds = java.util.concurrent.atomic.AtomicLong()
    private val buildNanos = java.util.concurrent.atomic.AtomicLong()
    private val cacheRequests = java.util.concurrent.atomic.AtomicLong()
    private val cacheHits = java.util.concurrent.atomic.AtomicLong()
    private val unchangedCollisions = java.util.concurrent.atomic.AtomicLong()
    private var peakBoxBodies = 0
    private var peakActiveBoxBodies = 0
    private var remainingUpdateTraces = Integer.getInteger("spark.physics.terrainTraceUpdates", 0).coerceIn(0, 2000)
    private var remainingRebuildTraces =
        Integer.getInteger("spark.physics.terrainTraceRebuilds", 0).coerceIn(0, 40000)
    private var remainingChangeTraces =
        Integer.getInteger("spark.physics.terrainTraceChanges", 0).coerceIn(0, 40000)

    /**
     * Optional `minX,minZ,maxX,maxZ` trace filter. Only terrain activity that
     * touches this block box is logged, so a diagnostic run can watch one test
     * area without burning the whole budget on world-load and fixture churn.
     */
    private val traceArea: IntArray? = System.getProperty("spark.physics.terrainTraceArea")
        ?.split(',')?.mapNotNull { it.trim().toIntOrNull() }?.takeIf { it.size == 4 }?.toIntArray()

    private fun traceAllows(pos: BlockPos): Boolean {
        val area = traceArea ?: return true
        return pos.x >= area[0] && pos.x <= area[2] && pos.z >= area[1] && pos.z <= area[3]
    }

    private fun traceAllows(section: SectionPos): Boolean {
        val area = traceArea ?: return true
        val minX = section.minBlockX()
        val minZ = section.minBlockZ()
        return minX + 15 >= area[0] && minX <= area[2] && minZ + 15 >= area[1] && minZ <= area[3]
    }

    /** Physics-thread readiness test, including empty (but successfully built) sections. */
    fun isReady(box: AABB): Boolean = readinessIssue(box) == null

    /**
     * Detached, diagnostic-only description. A finite box includes every section
     * from [TerrainSectionRange] , so an edge exactly on a section origin waits
     * for that next section too. Called on the physics worker or the server
     * thread; it only reads concurrent maps and volatile revision fields.
     */
    fun readinessIssue(box: AABB): String? {
        forEachCoveredSection(box) { key ->
            val section = sections[key] ?: return "missing:$key"
            if (!section.active) return "inactive:$key"
            if (section.appliedRevision != section.revision.get())
                return "revision:$key applied=${section.appliedRevision} requested=${section.revision.get()}"
            if (key in dirtySections) return "dirty:$key"
        }
        return null
    }

    private inline fun forEachCoveredSection(box: AABB, action: (SectionPos) -> Unit) {
        // 向下/向上多覆盖 1 格所在 Section：允许方块碰撞箱向下延伸（如贴合下层地形叠加层）
        // 或向上超出格顶（如 1.5 格高围栏）跨 Section 边界伸入当前采样窗口时不被漏采。
        // ACTIVATION_PADDING_BLOCKS = 2.0 已保证这些相邻 Section 同步构建并激活。
        for (x in TerrainSectionRange.indices(box.minX, box.maxX)) {
            for (z in TerrainSectionRange.indices(box.minZ, box.maxZ)) {
                for (y in TerrainSectionRange.indices(box.minY - 1.0, box.maxY + 1.0)) {
                    if (y < minSection || y >= maxSection) continue
                    action(SectionPos.of(x, y, z))
                }
            }
        }
    }

    /**
     * Detached geometry of every section that covers [bounds].
     *
     * This is the entry point for consumers that build their own collision from
     * block geometry (a tracked vehicle's local mesh). It deliberately never
     * touches `Level` or `BlockState`: the geometry comes from the section
     * snapshots the terrain cache already produced, so it can be read from the
     * server thread without stalling the tick on ~10^3 block shape queries.
     *
     * It is strict on purpose. A single missing, inactive, dirty or
     * revision-lagging section fails the whole region instead of silently
     * returning a partial one: a tracked vehicle must never drive on a mesh that
     * omits geometry it is standing in.
     */
    fun snapshotRegion(bounds: AABB, requireActive: Boolean = true): TerrainRegionSnapshotResult =
        synchronized(revisionLock) { snapshotRegionLocked(bounds, requireActive) }

    private fun snapshotRegionLocked(bounds: AABB, requireActive: Boolean): TerrainRegionSnapshotResult {
        if (!bounds.minX.isFinite() || !bounds.minY.isFinite() || !bounds.minZ.isFinite() ||
            !bounds.maxX.isFinite() || !bounds.maxY.isFinite() || !bounds.maxZ.isFinite()
        ) {
            return TerrainRegionSnapshotResult.Missing("non-finite region")
        }
        if (bounds.maxX <= bounds.minX || bounds.maxY <= bounds.minY || bounds.maxZ <= bounds.minZ) {
            return TerrainRegionSnapshotResult.Missing("degenerate region")
        }
        val covered = ArrayList<SectionPos>()
        forEachCoveredSection(bounds) { covered += it }
        if (covered.isEmpty()) return TerrainRegionSnapshotResult.Missing("empty region")

        val snapshots = ArrayList<SectionSnapshot>(covered.size)
        val revisions = LinkedHashMap<SectionPos, Long>(covered.size)
        for (key in covered) {
            val section = sections[key] ?: return TerrainRegionSnapshotResult.Missing("missing:$key")
            if (requireActive && !section.active) {
                return TerrainRegionSnapshotResult.Missing("inactive:$key")
            }
            val requested = section.revision.get()
            if (section.appliedRevision != requested) {
                return TerrainRegionSnapshotResult.Missing(
                    "revision:$key applied=${section.appliedRevision} requested=$requested",
                )
            }
            if (key in dirtySections) return TerrainRegionSnapshotResult.Missing("dirty:$key")
            val applied = section.appliedSnapshot
                ?: return TerrainRegionSnapshotResult.Missing("snapshot:$key")
            if (applied.revision != section.appliedRevision) {
                return TerrainRegionSnapshotResult.Missing(
                    "stale-snapshot:$key snapshot=${applied.revision} applied=${section.appliedRevision}",
                )
            }
            snapshots += applied
            revisions[key] = applied.revision
        }
        return TerrainRegionSnapshotResult.Ready(
            TerrainRegionSnapshot(bounds, snapshots, TerrainRevisionToken.of(revisions)),
        )
    }

    /**
     * Current identity of a region without copying its section geometry.
     *
     * This is safe to call from the physics thread: it reads only concurrent
     * cache metadata and never accesses Level, chunks, block states or shapes.
     * A null result means the requested region is not a complete applied cache.
     */
    fun revisionTokenAt(bounds: AABB, requireActive: Boolean = true): TerrainRevisionToken? =
        synchronized(revisionLock) { revisionTokenAtLocked(bounds, requireActive) }

    /** Hold the cache revision boundary across a short consumer-side install. */
    fun <T> withRevisionToken(
        bounds: AABB,
        expected: TerrainRevisionToken,
        requireActive: Boolean = true,
        action: () -> T,
    ): T? = synchronized(revisionLock) {
        if (revisionTokenAtLocked(bounds, requireActive) != expected) return@synchronized null
        action()
    }

    private fun revisionTokenAtLocked(bounds: AABB, requireActive: Boolean): TerrainRevisionToken? {
        if (!bounds.minX.isFinite() || !bounds.minY.isFinite() || !bounds.minZ.isFinite() ||
            !bounds.maxX.isFinite() || !bounds.maxY.isFinite() || !bounds.maxZ.isFinite() ||
            bounds.maxX <= bounds.minX || bounds.maxY <= bounds.minY || bounds.maxZ <= bounds.minZ
        ) return null

        val revisions = LinkedHashMap<SectionPos, Long>()
        forEachCoveredSection(bounds) { key ->
            if (key in revisions) return@forEachCoveredSection
            val section = sections[key] ?: return null
            if (requireActive && !section.active) return null
            val appliedRevision = section.appliedRevision
            if (section.revision.get() != appliedRevision || key in dirtySections) return null
            val snapshot = section.appliedSnapshot ?: return null
            if (snapshot.revision != appliedRevision) return null
            revisions[key] = appliedRevision
        }
        if (revisions.isEmpty()) return null
        return TerrainRevisionToken.of(revisions)
    }

    /** True when [snapshotRegion] would currently succeed; cheap enough to poll. */
    fun isRegionReady(bounds: AABB): Boolean = snapshotRegion(bounds).let { it is TerrainRegionSnapshotResult.Ready }

    private val builderExecutor: ExecutorService = Executors.newFixedThreadPool(
        (Runtime.getRuntime().availableProcessors() / 2).coerceIn(1, 2)
    ) { runnable -> Thread(runnable, "TerrainShapeBuilder-${physicsLevel.name}").apply { isDaemon = true } }

    fun onChunkLoaded(chunk: LevelChunk) {
        chunks.computeIfAbsent(chunk.pos) { PhysicsChunk(chunk.pos, physicsLevel, chunk) }
        dirtyMarginNeighbours(chunk.pos)
    }

    fun onChunkUnloaded(pos: ChunkPos) {
        val chunk = chunks.remove(pos) ?: return
        unloadSections(chunk)
        dirtyMarginNeighbours(pos)
    }

    fun unloadPhysicsChunk(pos: ChunkPos) {
        val chunk = chunks[pos] ?: return
        unloadSections(chunk)
    }

    private fun unloadSections(chunk: PhysicsChunk) {
        chunk.sections.values.forEach { section ->
            synchronized(revisionLock) {
                sections.remove(section.sectionPos)
                advanceRevision(section)
                section.appliedRevision = -1
                section.forgetSnapshots()
            }
            clearInFlight(section)
            retireLater(section)
        }
    }

    /**
     * A chunk load/unload can change contextual collision shapes on the section
     * border of its neighbours. Only cached sections can react immediately; the
     * rest are rebuilt from scratch when they enter the cache.
     */
    private fun dirtyMarginNeighbours(pos: ChunkPos) {
        val changed = sections.keys.filter {
            (it.x() != pos.x || it.z() != pos.z) &&
                abs(it.x() - pos.x) <= 1 && abs(it.z() - pos.z) <= 1
        }
        if (changed.isNotEmpty()) markDirty(changed.toSet())
    }

    fun onBlockChanged(pos: BlockPos, oldState: BlockState, newState: BlockState) {
        val traced = remainingUpdateTraces > 0 && sections.containsKey(SectionPos.of(pos)) && traceAllows(pos)
        if (traced) {
            remainingUpdateTraces--
            SparkCore.LOGGER.info("[terrain-update] {} pos={} old={} new={}", physicsLevel.name, pos, oldState, newState)
        }
        // A state change is not necessarily a collision change (leaf distance,
        // grass spread, etc.). Compare the detached geometry of just this block
        // before invalidating anything: identical boxes cannot change any section.
        val previous = collisionBoxes(physicsLevel.mcLevel, pos, oldState)
        val current = collisionBoxes(physicsLevel.mcLevel, pos, newState)
        if (previous == current) {
            unchangedCollisions.incrementAndGet()
            return
        }
        if (remainingChangeTraces > 0 && traceAllows(pos) && current.isEmpty() && previous.isNotEmpty()) {
            remainingChangeTraces--
            SparkCore.LOGGER.info(
                "[terrain-change] {} pos={} old={} new={} boxes={}->{}",
                physicsLevel.name, pos, oldState, newState, previous.size, current.size
            )
        }
        markDirty(affectedSections(pos))
    }

    private fun collisionBoxes(level: Level, pos: BlockPos, state: BlockState): List<AABB> {
        if (state.isAir) return emptyList()
        val voxel = state.getCollisionShape(level, pos)
        if (voxel.isEmpty) return emptyList()
        return voxel.toAabbs()
    }

    private fun affectedSections(pos: BlockPos): Set<SectionPos> {
        // Contextual collision shapes connect across section borders, so a change
        // on a border also invalidates the adjacent sections that can see it.
        // SectionPos.of(int, int, int) takes section coordinates, so block
        // coordinates must be shifted first.
        val affected = HashSet<SectionPos>()
        val sectionX = pos.x shr 4
        val sectionY = pos.y shr 4
        val sectionZ = pos.z shr 4
        val localX = pos.x and 15
        val localY = pos.y and 15
        val localZ = pos.z and 15
        for (dx in -1..1) for (dy in -1..1) for (dz in -1..1) {
            if (dx < 0 && localX != 0) continue
            if (dx > 0 && localX != 15) continue
            if (dy < 0 && localY != 0) continue
            // 正上方最多 5 格的上下文碰撞箱（如双格门、多格植物或贴合下方地形层下沉的方块）
            // 可能随本方块变更而改变，故在 localY >= 11 时联动标脏正上方 Section。
            if (dy > 0) {
                val verticalSupportReach = dx == 0 && dz == 0 && localY >= 11
                if (localY != 15 && !verticalSupportReach) continue
            }
            if (dz < 0 && localZ != 0) continue
            if (dz > 0 && localZ != 15) continue
            affected.add(SectionPos.of(sectionX + dx, sectionY + dy, sectionZ + dz))
        }
        return affected
    }

    fun markDirty(pos: BlockPos) {
        markDirty(affectedSections(pos))
    }

    fun markDirty(positions: Set<SectionPos>) {
        synchronized(revisionLock) {
            positions.forEach { position ->
                dirtySections.add(position)
                sections[position]?.let(::advanceRevision)
            }
        }
        if (!physicsLevel.mcLevel.isClientSide) networkDirtySections.addAll(positions)
    }

    /**
     * Declare a region whose block geometry a consumer needs this tick.
     *
     * Game thread only, and idempotent: the same box re-requested every tick keeps
     * its sections built, cached and active. A request that stops arriving expires
     * after [REGION_REQUEST_TTL_TICKS], so a removed vehicle cannot pin sections
     * (and their static bodies) forever.
     */
    @JvmOverloads
    fun requestRegion(requestId: Long, bounds: AABB, requireCollisionBodies: Boolean = true) {
        if (!bounds.minX.isFinite() || !bounds.minY.isFinite() || !bounds.minZ.isFinite() ||
            !bounds.maxX.isFinite() || !bounds.maxY.isFinite() || !bounds.maxZ.isFinite()
        ) return
        if (bounds.maxX <= bounds.minX || bounds.maxY <= bounds.minY || bounds.maxZ <= bounds.minZ) return
        regionRequests[requestId] = RegionRequest(bounds, physicsLevel.mcLevel.gameTime, requireCollisionBodies)
    }

    /** Release one consumer's region immediately; TTL remains a crash-safety net. */
    fun releaseRegion(requestId: Long) {
        regionRequests.remove(requestId)
    }

    /** Live external region requests, expired ones dropped. */
    private fun liveRegionRequests(): List<RegionRequest> {
        if (regionRequests.isEmpty()) return emptyList()
        val now = physicsLevel.mcLevel.gameTime
        regionRequests.entries.removeIf { now - it.value.lastTick > REGION_REQUEST_TTL_TICKS }
        return regionRequests.values.toList()
    }

    /** Number of live external region requests; diagnostics only. */
    fun regionRequestCount(): Int = regionRequests.size

    fun tickMainThread(activationBoxes: List<AABB>) {
        val extraRequests = liveRegionRequests()
        val extraAllBounds = if (extraRequests.isEmpty()) emptyList() else extraRequests.map { it.bounds }
        val extraCollisionBounds = if (extraRequests.isEmpty()) {
            emptyList()
        } else {
            extraRequests.filter { it.requireCollisionBodies }.map { it.bounds }
        }
        val activation = if (extraAllBounds.isEmpty()) activationBoxes else activationBoxes + extraAllBounds
        val collisionActivation = if (extraCollisionBounds.isEmpty()) activationBoxes else activationBoxes + extraCollisionBounds
        val sectionsToBuild = HashSet<SectionPos>()
        val sectionsToRetain = HashSet<SectionPos>()
        activation.forEach { box ->
            val minX = SectionPos.blockToSectionCoord(floor(box.minX).toInt()) - BUILD_RADIUS_CHUNKS
            val maxX = SectionPos.blockToSectionCoord(floor(box.maxX).toInt()) + BUILD_RADIUS_CHUNKS
            val minY = SectionPos.blockToSectionCoord(floor(box.minY).toInt()) - VERTICAL_BUILD_PADDING_SECTIONS
            val maxY = SectionPos.blockToSectionCoord(floor(box.maxY).toInt()) + VERTICAL_BUILD_PADDING_SECTIONS
            val minZ = SectionPos.blockToSectionCoord(floor(box.minZ).toInt()) - BUILD_RADIUS_CHUNKS
            val maxZ = SectionPos.blockToSectionCoord(floor(box.maxZ).toInt()) + BUILD_RADIUS_CHUNKS
            for (x in minX..maxX) for (y in minY..maxY) for (z in minZ..maxZ) {
                sectionsToBuild.add(SectionPos.of(x, y, z))
            }
            for (x in minX - CACHE_RETENTION_PADDING_SECTIONS..maxX + CACHE_RETENTION_PADDING_SECTIONS)
                for (y in minY - CACHE_RETENTION_PADDING_SECTIONS..maxY + CACHE_RETENTION_PADDING_SECTIONS)
                    for (z in minZ - CACHE_RETENTION_PADDING_SECTIONS..maxZ + CACHE_RETENTION_PADDING_SECTIONS)
                        sectionsToRetain.add(SectionPos.of(x, y, z))
        }

        cacheRequests.addAndGet(sectionsToBuild.size.toLong())
        sectionsToBuild.forEach { position ->
            if (sections.containsKey(position)) cacheHits.incrementAndGet()
            val physicsChunk = chunks[ChunkPos(position.x(), position.z())] ?: return@forEach
            val section = physicsChunk.getOrCreateSection(position.y()) ?: return@forEach
            synchronized(revisionLock) {
                if (sections.putIfAbsent(position, section) == null) dirtySections.add(position)
            }
        }

        // Do not retain native Bullet bodies for places that no dynamic body
        // can currently reach. They can be rebuilt from the loaded chunk when
        // a vehicle returns.
        sections.keys.filter { it !in sectionsToRetain }.forEach { position ->
            val section = synchronized(revisionLock) {
                sections.remove(position)?.also(::advanceRevision)
            } ?: return@forEach
            chunks[ChunkPos(position.x(), position.z())]?.sections?.remove(position.y(), section)
            synchronized(revisionLock) { dirtySections.remove(position) }
            section.let(::clearInFlight)
            retireLater(section)
        }
        // Block updates outside the local cache must not leave permanent queue
        // entries. A newly requested section is marked dirty when created.
        synchronized(revisionLock) { dirtySections.removeIf { !sections.containsKey(it) } }

        fun collectActiveSections(boxes: List<AABB>): HashSet<SectionPos> {
            val out = HashSet<SectionPos>()
            boxes.forEach { raw ->
                val box = raw.inflate(ACTIVATION_PADDING_BLOCKS)
                val minX = SectionPos.blockToSectionCoord(floor(box.minX).toInt())
                val maxX = SectionPos.blockToSectionCoord(floor(box.maxX).toInt())
                val minY = SectionPos.blockToSectionCoord(floor(box.minY).toInt())
                val maxY = SectionPos.blockToSectionCoord(floor(box.maxY).toInt())
                val minZ = SectionPos.blockToSectionCoord(floor(box.minZ).toInt())
                val maxZ = SectionPos.blockToSectionCoord(floor(box.maxZ).toInt())
                for (x in minX..maxX) for (y in minY..maxY) for (z in minZ..maxZ) {
                    val pos = SectionPos.of(x, y, z)
                    // Include both existing sections and those just created in sectionsToBuild.
                    if (sections.containsKey(pos)) out.add(pos)
                }
            }
            return out
        }

        val active = collectActiveSections(activation)
        val collisionActive = if (collisionActivation === activation) {
            active
        } else {
            collectActiveSections(collisionActivation)
        }
        desiredActive.set(active)
        desiredCollisionActive.set(collisionActive)

        // Build collision directly under a newly registered body first. An
        // unordered two-section budget could spend the whole fall building
        // distant padding sections while the active floor remained queued.
        // Distance ordering also makes boundary crossings deterministic.
        fun distanceSquared(position: SectionPos): Double = activation.minOfOrNull { box ->
            val dx = position.minBlockX() + 8.0 - (box.minX + box.maxX) * .5
            val dy = position.minBlockY() + 8.0 - (box.minY + box.maxY) * .5
            val dz = position.minBlockZ() + 8.0 - (box.minZ + box.maxZ) * .5
            dx * dx + dy * dy + dz * dz
        } ?: Double.POSITIVE_INFINITY
        val dirty = dirtySections.asSequence()
            .filter { sections.containsKey(it) }
            .filter { !inFlightSections.containsKey(it) }
            .sortedWith(compareBy<SectionPos>({ it !in active }, { distanceSquared(it) }))
            .take(MAX_SNAPSHOTS_PER_TICK)
            .toList()
        dirty.forEach { position -> sections[position]?.let(::scheduleBuild) }

        flushNetworkUpdates()
    }

    private fun scheduleBuild(section: PhysicsChunkSection) {
        val revision = synchronized(revisionLock) {
            if (sections[section.sectionPos] !== section ||
                inFlightSections.putIfAbsent(section.sectionPos, section) != null) return
            dirtySections.remove(section.sectionPos)
            advanceRevision(section)
        }
        section.buildFuture?.cancel(false)
        val started = System.nanoTime()
        val snapshot = try {
            // Read the chunk currently owned by the level. The instance captured
            // at load can be stale after a chunk is replaced without a new load event.
            val live = physicsLevel.mcLevel.chunkSource.getChunkNow(section.sectionPos.x(), section.sectionPos.z())
                ?: section.chunk
            SectionSnapshot.snapshotFromChunk(physicsLevel.mcLevel, live, section.sectionPos, revision)
        } catch (error: Exception) {
            SparkCore.LOGGER.warn("Terrain snapshot failed in {}; retrying next tick", section.sectionPos, error)
            synchronized(revisionLock) { dirtySections.add(section.sectionPos) }
            clearInFlight(section)
            return
        }
        if (remainingRebuildTraces > 0 && traceAllows(section.sectionPos)) {
            remainingRebuildTraces--
            SparkCore.LOGGER.info(
                "[terrain-rebuild] schedule {} revision={} blocks={}",
                section.sectionPos, revision, snapshot.blocks.size
            )
        }
        section.lastSnapshot = snapshot
        section.rememberSnapshot(snapshot)
        try {
            section.buildFuture = builderExecutor.submit {
                try {
                    val built = TerrainShapePlan.build(snapshot)
                    synchronized(revisionLock) {
                        if (sections[section.sectionPos] === section && section.revision.get() == revision) {
                            readyPlans.add(built)
                        } else {
                            stalePlans.incrementAndGet()
                            clearInFlight(section)
                        }
                    }
                    rebuilds.incrementAndGet()
                    buildNanos.addAndGet(System.nanoTime() - started)
                } catch (error: Throwable) {
                    SparkCore.LOGGER.error("Failed to build terrain section {}", section.sectionPos, error)
                    clearInFlight(section)
                    if (section.revision.get() == revision) markDirty(setOf(section.sectionPos))
                }
            }
        } catch (_: RejectedExecutionException) {
            clearInFlight(section)
        }
    }

    fun physicsTick(world: PhysicsWorld) = stepCollisionSpace(world)

    /**
     * The merged terrain boxes currently installed in the collision space that overlap [bounds], with the
     * revision token of the installed union (plan K4). Physics thread only, between solves, like the
     * installation itself. World coordinates, metres, double precision; see [InstalledTerrainBoxes].
     */
    fun installedBoxes(bounds: AABB): InstalledTerrainBoxes {
        physicsLevel.assertPhysicsThread()
        return InstalledTerrainBoxes(collisionCache.overlapping(bounds), collisionCache.revision)
    }

    /** Exact installed bounds in world metres for a cache-owned collider, on the physics thread. */
    fun installedBoxFor(body: PhysicsCollisionObject): ExactTerrainBox? {
        physicsLevel.assertPhysicsThread()
        return collisionCache.boxFor(body)
    }

    internal fun stepCollisionSpace(world: PhysicsSpace) {
        physicsLevel.assertPhysicsThread()
        val pending = LinkedHashMap<SectionPos, TerrainShapePlan>()
        while (true) {
            val built = readyPlans.poll() ?: break
            val section = sections[built.sectionPos]
            if (section == null) {
                inFlightSections.computeIfPresent(built.sectionPos) { _, flight ->
                    if (flight.revision.get() == built.revision) null else flight
                }
                continue
            }
            if (section.revision.get() != built.revision) {
                stalePlans.incrementAndGet()
                clearInFlight(section)
                continue
            }
            pending[built.sectionPos] = built
        }
        reconcileCollision(world, pending)
    }

    private fun reconcileCollision(world: PhysicsSpace, pending: Map<SectionPos, TerrainShapePlan> = emptyMap()) {
        // 阶段 1（短锁）：抓取本轮已就绪计划与期望激活集合，立即释放 revisionLock，
        // 避免长耗时几何合并或 Bullet 刚体操作阻塞游戏线程的 onBlockChanged / snapshotRegion。
        val next: LinkedHashMap<SectionPos, Pair<PhysicsChunkSection, TerrainShapePlan>>
        val accepted: ArrayList<Pair<PhysicsChunkSection, TerrainShapePlan>>
        val desired: Set<SectionPos>
        val desiredCollision: Set<SectionPos>
        val activeCollisionPlans: List<TerrainShapePlan>
        val sourceRevisions: Map<SectionPos, Long>
        synchronized(revisionLock) {
            next = LinkedHashMap(installedPlans.filter { (pos, entry) ->
                sections[pos] === entry.first && entry.first.appliedRevision == entry.second.revision &&
                    entry.first.appliedSnapshot != null
            })
            accepted = ArrayList()
            for ((pos, plan) in pending) {
                val section = sections[pos] ?: continue
                if (section.revision.get() != plan.revision || pos in dirtySections) {
                    clearInFlight(section)
                    continue
                }
                if (section.snapshotAt(plan.revision) == null) {
                    clearInFlight(section)
                    markDirty(setOf(pos))
                    continue
                }
                next[pos] = section to plan
                accepted += section to plan
            }
            desired = desiredActive.get()
            desiredCollision = desiredCollisionActive.get()
            activeCollisionPlans = next.filterKeys { it in desiredCollision }.values.map { it.second }
            sourceRevisions = activeCollisionPlans.associate { it.sectionPos to it.revision }
        }

        // 阶段 2（完全无锁，物理线程安全点）：执行局部增量连通分量合并，并仅增删发生变化的原生刚体。
        if (sourceRevisions != collisionCache.sources) {
            val prepared = try {
                collisionCache.prepare(activeCollisionPlans)
            } catch (error: Throwable) {
                accepted.forEach { (section, _) -> clearInFlight(section) }
                markDirty(accepted.map { it.first.sectionPos }.toSet())
                throw error
            }
            try {
                collisionCache.commit(
                    prepared = prepared,
                    configure = { body ->
                        body.name = "terrain_${body.nativeId()}"
                        body.owner = collisionHost
                        body.collisionGroup = CollisionGroups.TERRAIN
                        body.setCollideWithGroups(CollisionGroups.NONE)
                    },
                    add = world::addCollisionObject,
                    discard = { discardBody(world, it) },
                    doublePrecision = world is MultiBodySpace,
                )
            } catch (error: Throwable) {
                accepted.forEach { (section, _) -> clearInFlight(section) }
                markDirty(accepted.map { it.first.sectionPos }.toSet())
                throw error
            }
            peakBoxBodies = maxOf(peakBoxBodies, collisionCache.size)
            peakActiveBoxBodies = maxOf(peakActiveBoxBodies, collisionCache.size)
        }

        // 阶段 3（短锁）：核对无锁计算期间的版本新鲜度，仅提交仍然有效的区段状态，过期区段交由下一轮重建。
        synchronized(revisionLock) {
            val committed = LinkedHashMap<SectionPos, Pair<PhysicsChunkSection, TerrainShapePlan>>(next.size)
            for ((pos, entry) in next) {
                val (section, plan) = entry
                if (sections[pos] !== section) continue
                committed[pos] = entry
            }
            for ((section, plan) in accepted) {
                val pos = section.sectionPos
                if (sections[pos] !== section) {
                    clearInFlight(section)
                    continue
                }
                val stillFresh = section.revision.get() == plan.revision && pos !in dirtySections
                if (!stillFresh) {
                    // 无锁计算期间发生了新方块编辑：不覆盖为旧 revision，保留旧有效地形并让下次 tick 重建
                    clearInFlight(section)
                    continue
                }
                check(section.installedSnapshot(plan.revision) != null)
                section.appliedRevision = plan.revision
                dirtySections.remove(pos)
                clearInFlight(section)
                if (remainingRebuildTraces > 0 && traceAllows(pos)) {
                    remainingRebuildTraces--
                    SparkCore.LOGGER.info("[terrain-rebuild] apply {} boxes={} revision={}",
                        pos, plan.boxes.size, plan.revision)
                }
            }
            installedPlans.clear()
            installedPlans.putAll(committed)
            val latestDesired = desiredActive.get()
            sections.values.forEach { it.active = it.sectionPos in latestDesired }
        }
    }

    private fun flushNetworkUpdates() {
        if (physicsLevel.mcLevel.isClientSide || networkDirtySections.isEmpty()) return
        val update = networkDirtySections.take(4096).toSet()
        networkDirtySections.removeAll(update)
        val level = physicsLevel.mcLevel as ServerLevel
        SparkNetwork.CHANNEL.send(PacketDistributor.DIMENSION.with { level.dimension() }, TerrainUpdateMessage(update))
    }

    fun rebind(world: PhysicsWorld) = rebindCollisionSpace(world)

    internal fun rebindCollisionSpace(world: PhysicsSpace) {
        physicsLevel.assertPhysicsThread()
        collisionCache.bodies.forEach { if (!it.isInWorld) world.addCollisionObject(it) }
    }

    fun destroy(world: PhysicsWorld?) = destroyCollisionSpace(world)

    internal fun destroyCollisionSpace(world: PhysicsSpace?) {
        SparkCore.LOGGER.info("Terrain cache {}: {}", physicsLevel.name, getStats())
        collisionCache.clear { discardBody(world, it) }
        installedPlans.clear()
        sections.values.forEach { section ->
            synchronized(revisionLock) {
                advanceRevision(section)
                section.appliedRevision = -1
                section.forgetSnapshots()
            }
            section.buildFuture?.cancel(false)
            discardInstalled(section)
        }
        sections.clear()
        chunks.clear()
        inFlightSections.clear()
        readyPlans.clear()
        builderExecutor.shutdownNow()
    }

    private fun retireLater(section: PhysicsChunkSection) {
        synchronized(revisionLock) {
            advanceRevision(section)
            section.active = false
            section.appliedRevision = -1
            section.forgetSnapshots()
        }
        clearInFlight(section)
        section.buildFuture?.cancel(false)
        // Many sections can leave together. Queue one union rebuild, never one
        // native remove/recreate cycle for every section in the same eviction.
        if (collisionRetirementQueued.compareAndSet(false, true)) physicsLevel.submitImmediateTask {
            collisionRetirementQueued.set(false)
            physicsLevel.spaceOrNull()?.let { reconcileCollision(it) }
        }
    }

    /** Physics-thread cleanup shared by eviction, chunk unload and level destroy. */
    private fun discardInstalled(section: PhysicsChunkSection) {
        if (installedPlans[section.sectionPos]?.first === section) installedPlans.remove(section.sectionPos)
        synchronized(revisionLock) {
            section.active = false
            section.appliedRevision = -1
            section.forgetSnapshots()
        }
    }

    private fun clearInFlight(section: PhysicsChunkSection) {
        inFlightSections.remove(section.sectionPos, section)
    }

    /** Revisions remain monotonic when a section object is evicted and recreated. */
    private fun advanceRevision(section: PhysicsChunkSection): Long {
        val next = terrainRevisionSequence.incrementAndGet()
        section.revision.set(next)
        return next
    }

    private fun discardBody(world: PhysicsSpace?, body: PhysicsRigidBody?) {
        if (body == null) return
        if (world != null && body.isInWorld) world.removeCollisionObject(body)
        body.owner = null
        body.clearSparkRuntime()
    }

    val builtSectionCount: Int get() = sections.values.count { it.isBuilt() }
    val activeSectionCount: Int get() = sections.values.count { it.isActive() }

    /** Applied revision of the section containing [pos], or -1 when that section is not cached. */
    fun appliedRevisionAt(pos: BlockPos): Long = sections[SectionPos.of(pos)]?.appliedRevision ?: -1L

    fun getStats(): String {
        val requests = cacheRequests.get()
        val hitRate = if (requests == 0L) 0.0 else cacheHits.get().toDouble() * 100.0 / requests
        return "chunks=${chunks.size}, sections=${sections.size}, active=${sections.values.count { it.active }}, " +
            "boxBodies=${collisionCache.size}, activeBoxBodies=${collisionCache.size}, " +
            "peakBoxBodies=$peakBoxBodies, peakActiveBoxBodies=$peakActiveBoxBodies, " +
            "cacheHit=${"%.2f".format(java.util.Locale.ROOT, hitRate)}%, rebuilds=${rebuilds.get()}, " +
            "unchangedCollisions=${unchangedCollisions.get()}, " +
            "incMerges=${collisionCache.incrementalUpdates}, fullMerges=${collisionCache.fullUpdates}, " +
            "incFallbacks=${collisionCache.fallbackFullUpdates}, geomSkips=${collisionCache.unchangedGeometrySkips}, " +
            "buildMs=${buildNanos.get() / 1_000_000}, queue=${dirtySections.size + readyPlans.size}, stale=${stalePlans.get()}"
    }
}
