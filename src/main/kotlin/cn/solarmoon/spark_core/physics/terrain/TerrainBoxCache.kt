package cn.solarmoon.spark_core.physics.terrain

import cn.solarmoon.spark_core.SparkCore
import com.jme3.bullet.collision.PhysicsCollisionObject
import com.jme3.bullet.objects.PhysicsRigidBody
import net.minecraft.core.SectionPos
import net.minecraft.world.phys.AABB
import java.util.IdentityHashMap

/**
 * 精确地形盒缓存与局部增量连通分量合并器（P2）。
 *
 * 维护：
 * - 区段版本及区段 → 世界坐标源盒索引；
 * - 严格空间分离的连通分量（区段集合、源盒、合并结果、组件包围盒）；
 * - 已安装的 Bullet 刚体差量复用表。
 *
 * 支持在 `revisionLock` 之外执行纯内存 [prepare] 局部增量重算，随后在物理线程安全点以
 * [commit] 仅增删发生变化的原生刚体；异常或边界不一致时自动安全回退全量合并。
 */
internal class TerrainBoxCache {

    internal data class SectionEntry(
        val sectionPos: SectionPos,
        val revision: Long,
        val worldBoxes: List<ExactTerrainBox>,
    )

    internal class MergedComponent(
        val sections: Set<SectionPos>,
        val sourceBoxes: List<ExactTerrainBox>,
        val mergedBoxes: List<ExactTerrainBox>,
        val bounds: ExactTerrainBox,
    )

    internal class PreparedUpdate(
        val sectionEntries: Map<SectionPos, SectionEntry>,
        val components: List<MergedComponent>,
        val removedBoxes: List<ExactTerrainBox>,
        val addedBoxes: List<ExactTerrainBox>,
        val sources: Map<SectionPos, Long>,
        val incrementalHit: Boolean,
        val geometryChanged: Boolean,
        val recomputedBoxes: Int,
        val totalSourceBoxes: Int,
    )

    private var installed = linkedMapOf<ExactTerrainBox, PhysicsRigidBody>()
    private var byBody = IdentityHashMap<PhysicsCollisionObject, ExactTerrainBox>()
    private var sectionEntries: Map<SectionPos, SectionEntry> = emptyMap()
    private var components: List<MergedComponent> = emptyList()

    var sources: Map<SectionPos, Long> = emptyMap()
        private set

    /** Immutable token of [sources], frozen when the union is installed (plan K4 read-only query). */
    var revision: TerrainRevisionToken = TerrainRevisionToken.of(emptyMap())
        private set

    @Volatile
    var size: Int = 0
        private set

    var incrementalUpdates: Long = 0L
        private set
    var fullUpdates: Long = 0L
        private set
    var unchangedGeometrySkips: Long = 0L
        private set
    var fallbackFullUpdates: Long = 0L
        private set

    val bodies: Collection<PhysicsRigidBody> get() = installed.values

    /**
     * 纯几何增量规划（无 Bullet 调用，可在 `revisionLock` 之外执行）。
     *
     * 当局部区段变更时仅找出受影响的旧连通分量闭包与新增/变更源盒，保留未受影响分量的
     * 合并结果；跨区段合并的长方体通过受影响分量闭包完整重算，绝不按区段边界硬切断。
     */
    fun prepare(plans: Collection<TerrainShapePlan>): PreparedUpdate {
        val nextEntries = LinkedHashMap<SectionPos, SectionEntry>(plans.size)
        val nextSources = LinkedHashMap<SectionPos, Long>(plans.size)
        val addedSections = ArrayList<SectionEntry>()
        val changedSections = ArrayList<SectionEntry>()
        val removedPositions = HashSet<SectionPos>()

        val sortedPlans = plans.sortedWith(
            compareBy({ it.sectionPos.y() }, { it.sectionPos.z() }, { it.sectionPos.x() }),
        )
        var totalSourceBoxes = 0
        for (plan in sortedPlans) {
            val pos = plan.sectionPos
            nextSources[pos] = plan.revision
            val prev = sectionEntries[pos]
            if (prev != null && prev.revision == plan.revision) {
                nextEntries[pos] = prev
                totalSourceBoxes += prev.worldBoxes.size
                continue
            }
            val worldBoxes = if (plan.exactBoxes.isEmpty()) {
                emptyList()
            } else {
                val ox = pos.minBlockX() + 8.0
                val oy = pos.minBlockY() + 8.0
                val oz = pos.minBlockZ() + 8.0
                plan.exactBoxes.map { it.translated(ox, oy, oz) }
            }
            val entry = SectionEntry(pos, plan.revision, worldBoxes)
            nextEntries[pos] = entry
            totalSourceBoxes += worldBoxes.size
            if (prev == null) {
                addedSections += entry
            } else if (prev.worldBoxes != worldBoxes) {
                changedSections += entry
            }
        }
        for (oldPos in sectionEntries.keys) {
            if (oldPos !in nextEntries) {
                removedPositions += oldPos
            }
        }

        // 源盒集合完全没有几何变化（仅修订号刷新）时零计算复用全部组件
        if (addedSections.isEmpty() && changedSections.isEmpty() && removedPositions.isEmpty()) {
            return PreparedUpdate(
                sectionEntries = nextEntries,
                components = components,
                removedBoxes = emptyList(),
                addedBoxes = emptyList(),
                sources = nextSources,
                incrementalHit = true,
                geometryChanged = false,
                recomputedBoxes = 0,
                totalSourceBoxes = totalSourceBoxes,
            )
        }

        if (totalSourceBoxes == 0) {
            return PreparedUpdate(
                sectionEntries = nextEntries,
                components = emptyList(),
                removedBoxes = installed.keys.toList(),
                addedBoxes = emptyList(),
                sources = nextSources,
                incrementalHit = components.isNotEmpty(),
                geometryChanged = installed.isNotEmpty(),
                recomputedBoxes = 0,
                totalSourceBoxes = 0,
            )
        }

        val changedSectionCount = addedSections.size + changedSections.size + removedPositions.size
        val canTryIncremental = components.isNotEmpty() &&
            changedSectionCount * 100 <= maxOf(1, nextEntries.size) * 65

        if (canTryIncremental) {
            try {
                val inc = computeIncrementalUpdate(
                    nextEntries = nextEntries,
                    nextSources = nextSources,
                    addedSections = addedSections,
                    changedSections = changedSections,
                    removedPositions = removedPositions,
                    totalSourceBoxes = totalSourceBoxes,
                )
                if (inc != null) return inc
            } catch (error: Throwable) {
                SparkCore.LOGGER.warn("Incremental terrain box merge failed; falling back to full union", error)
                fallbackFullUpdates++
            }
        }

        return computeFullUpdate(nextEntries, nextSources, totalSourceBoxes)
    }

    private fun computeIncrementalUpdate(
        nextEntries: Map<SectionPos, SectionEntry>,
        nextSources: Map<SectionPos, Long>,
        addedSections: List<SectionEntry>,
        changedSections: List<SectionEntry>,
        removedPositions: Set<SectionPos>,
        totalSourceBoxes: Int,
    ): PreparedUpdate? {
        val invalidatedSections = HashSet<SectionPos>(removedPositions.size + changedSections.size)
        invalidatedSections.addAll(removedPositions)
        for (entry in changedSections) invalidatedSections.add(entry.sectionPos)

        val dirtyNewBoxes = ArrayList<ExactTerrainBox>()
        for (entry in addedSections) dirtyNewBoxes.addAll(entry.worldBoxes)
        for (entry in changedSections) dirtyNewBoxes.addAll(entry.worldBoxes)
        val dirtyNewBounds = if (dirtyNewBoxes.isEmpty()) null else TerrainBoxUnion.boundingBoxOf(dirtyNewBoxes)

        // 1. 标记受影响的旧组件：包含已移除/变更区段，或与新增/变更源盒存在三轴闭相交
        val affectedFlags = BooleanArray(components.size)
        val affectedSections = HashSet<SectionPos>()
        for (entry in addedSections) affectedSections.add(entry.sectionPos)
        for (entry in changedSections) affectedSections.add(entry.sectionPos)

        for (idx in components.indices) {
            val comp = components[idx]
            var hit = false
            for (sec in comp.sections) {
                if (sec in invalidatedSections) {
                    hit = true
                    break
                }
            }
            if (!hit && dirtyNewBounds != null && TerrainBoxUnion.boxesTouchClosed(comp.bounds, dirtyNewBounds)) {
                outer@ for (newBox in dirtyNewBoxes) {
                    if (!TerrainBoxUnion.boxesTouchClosed(comp.bounds, newBox)) continue
                    for (oldMerged in comp.mergedBoxes) {
                        if (TerrainBoxUnion.boxesTouchClosed(oldMerged, newBox)) {
                            hit = true
                            break@outer
                        }
                    }
                }
            }
            if (hit) {
                affectedFlags[idx] = true
                for (sec in comp.sections) {
                    if (sec !in removedPositions && sec in nextEntries) {
                        affectedSections.add(sec)
                    }
                }
            }
        }

        // 2. 检查被波及区段是否还在其他未标记组件中持有源盒，将其纳入闭包确保区段归属唯一不丢盒
        var expanded = true
        while (expanded) {
            expanded = false
            for (idx in components.indices) {
                if (affectedFlags[idx]) continue
                val comp = components[idx]
                if (comp.sections.any { it in affectedSections }) {
                    affectedFlags[idx] = true
                    for (sec in comp.sections) {
                        if (sec !in removedPositions && sec in nextEntries) {
                            if (affectedSections.add(sec)) expanded = true
                        }
                    }
                }
            }
        }

        val retainedComponents = ArrayList<MergedComponent>(components.size)
        val oldAffectedBoxes = HashSet<ExactTerrainBox>()
        for (idx in components.indices) {
            if (!affectedFlags[idx]) {
                retainedComponents.add(components[idx])
            } else {
                oldAffectedBoxes.addAll(components[idx].mergedBoxes)
            }
        }

        // 3. 收集受影响闭包内的全部最新源盒与区段归属
        val recomputeBoxes = ArrayList<ExactTerrainBox>()
        val boxOwners = HashMap<ExactTerrainBox, MutableSet<SectionPos>>()
        for (sec in affectedSections) {
            val entry = nextEntries[sec] ?: continue
            for (b in entry.worldBoxes) {
                recomputeBoxes.add(b)
                boxOwners.getOrPut(b) { HashSet(2) }.add(sec)
            }
        }

        val rebuiltComponents = buildComponents(recomputeBoxes, boxOwners)

        // 4. 防御性自检：新建组件不得与任何保留组件发生闭接触，否则自动安全回退全量合并
        if (rebuiltComponents.isNotEmpty() && retainedComponents.isNotEmpty()) {
            for (rebuilt in rebuiltComponents) {
                for (retained in retainedComponents) {
                    if (!TerrainBoxUnion.boxesTouchClosed(rebuilt.bounds, retained.bounds)) continue
                    for (rb in rebuilt.mergedBoxes) {
                        for (kb in retained.mergedBoxes) {
                            if (TerrainBoxUnion.boxesTouchClosed(rb, kb)) {
                                fallbackFullUpdates++
                                return null
                            }
                        }
                    }
                }
            }
        }

        val newAffectedBoxes = HashSet<ExactTerrainBox>()
        for (c in rebuiltComponents) newAffectedBoxes.addAll(c.mergedBoxes)

        val removedBoxes = ArrayList<ExactTerrainBox>()
        for (oldBox in oldAffectedBoxes) {
            if (oldBox !in newAffectedBoxes) removedBoxes.add(oldBox)
        }
        val addedBoxes = ArrayList<ExactTerrainBox>()
        for (newBox in newAffectedBoxes) {
            if (newBox !in oldAffectedBoxes) addedBoxes.add(newBox)
        }

        val allComponents = ArrayList<MergedComponent>(retainedComponents.size + rebuiltComponents.size)
        allComponents.addAll(retainedComponents)
        allComponents.addAll(rebuiltComponents)

        return PreparedUpdate(
            sectionEntries = nextEntries,
            components = allComponents,
            removedBoxes = removedBoxes,
            addedBoxes = addedBoxes,
            sources = nextSources,
            incrementalHit = true,
            geometryChanged = removedBoxes.isNotEmpty() || addedBoxes.isNotEmpty(),
            recomputedBoxes = recomputeBoxes.size,
            totalSourceBoxes = totalSourceBoxes,
        )
    }

    private fun computeFullUpdate(
        nextEntries: Map<SectionPos, SectionEntry>,
        nextSources: Map<SectionPos, Long>,
        totalSourceBoxes: Int,
    ): PreparedUpdate {
        val allBoxes = ArrayList<ExactTerrainBox>(totalSourceBoxes)
        val boxOwners = HashMap<ExactTerrainBox, MutableSet<SectionPos>>(totalSourceBoxes)
        for (entry in nextEntries.values) {
            for (b in entry.worldBoxes) {
                allBoxes.add(b)
                boxOwners.getOrPut(b) { HashSet(2) }.add(entry.sectionPos)
            }
        }
        val builtComponents = buildComponents(allBoxes, boxOwners)
        val nextSet = HashSet<ExactTerrainBox>(allBoxes.size)
        for (c in builtComponents) nextSet.addAll(c.mergedBoxes)
        val removedBoxes = installed.keys.filter { it !in nextSet }
        val addedBoxes = nextSet.filter { it !in installed }
        return PreparedUpdate(
            sectionEntries = nextEntries,
            components = builtComponents,
            removedBoxes = removedBoxes,
            addedBoxes = addedBoxes,
            sources = nextSources,
            incrementalHit = false,
            geometryChanged = removedBoxes.isNotEmpty() || addedBoxes.isNotEmpty(),
            recomputedBoxes = allBoxes.size,
            totalSourceBoxes = totalSourceBoxes,
        )
    }

    private fun buildComponents(
        sourceBoxes: List<ExactTerrainBox>,
        boxOwners: Map<ExactTerrainBox, Set<SectionPos>>,
    ): List<MergedComponent> {
        if (sourceBoxes.isEmpty()) return emptyList()
        val distinctBoxes = sourceBoxes.distinct()
        val rawComponents = TerrainBoxUnion.splitConnectedComponents(distinctBoxes)
        val out = ArrayList<MergedComponent>(rawComponents.size)
        for (compSources in rawComponents) {
            val compSections = HashSet<SectionPos>()
            for (b in compSources) {
                boxOwners[b]?.let { compSections.addAll(it) }
            }
            val coalesced = TerrainBoxUnion.coalesce(compSources)
            val merged = TerrainBoxUnion.mergeSingleComponent(coalesced)
            if (merged.isEmpty()) continue
            val bounds = TerrainBoxUnion.boundingBoxOf(merged)
            out.add(MergedComponent(compSections, compSources, merged, bounds))
        }
        return out
    }

    /**
     * 物理线程安全点提交：原地差量更新，零全表重建；仅创建并加入新增盒刚体、移除废弃盒刚体。
     * 若原生添加抛异常则完整回滚新建刚体，保留全部旧有效碰撞体不变。
     */
    fun commit(
        prepared: PreparedUpdate,
        configure: (PhysicsRigidBody) -> Unit,
        add: (PhysicsRigidBody) -> Unit,
        discard: (PhysicsRigidBody) -> Unit,
        doublePrecision: Boolean = false,
    ) {
        if (!prepared.geometryChanged) {
            sectionEntries = prepared.sectionEntries
            components = prepared.components
            sources = prepared.sources
            revision = TerrainRevisionToken.of(sources)
            unchangedGeometrySkips++
            return
        }

        val createdPairs = ArrayList<Pair<ExactTerrainBox, PhysicsRigidBody>>(prepared.addedBoxes.size)
        try {
            for (box in prepared.addedBoxes) {
                if (box in installed) continue
                val body = TerrainBoxBodies.create(box, doublePrecision)
                configure(body)
                createdPairs.add(box to body)
            }
            for ((_, body) in createdPairs) {
                add(body)
            }
        } catch (error: Throwable) {
            for ((_, body) in createdPairs) {
                discard(body)
            }
            throw error
        }

        for (box in prepared.removedBoxes) {
            val oldBody = installed.remove(box) ?: continue
            byBody.remove(oldBody)
            discard(oldBody)
        }
        for ((box, body) in createdPairs) {
            installed[box] = body
            byBody[body] = box
        }

        sectionEntries = prepared.sectionEntries
        components = prepared.components
        sources = prepared.sources
        revision = TerrainRevisionToken.of(sources)
        size = installed.size
        if (prepared.incrementalHit) incrementalUpdates++ else fullUpdates++
    }

    fun replace(
        plans: Collection<TerrainShapePlan>,
        configure: (PhysicsRigidBody) -> Unit,
        add: (PhysicsRigidBody) -> Unit,
        discard: (PhysicsRigidBody) -> Unit,
        doublePrecision: Boolean = false,
    ) {
        val prepared = prepare(plans)
        commit(prepared, configure, add, discard, doublePrecision)
    }

    /** Installed boxes overlapping [bounds] (closed overlap, world coordinates); same thread contract as [replace]. */
    fun overlapping(bounds: AABB): List<ExactTerrainBox> = installed.keys.filter { box ->
        box.minX <= bounds.maxX && bounds.minX <= box.maxX &&
            box.minY <= bounds.maxY && bounds.minY <= box.maxY &&
            box.minZ <= bounds.maxZ && bounds.minZ <= box.maxZ
    }

    fun boxFor(body: PhysicsCollisionObject): ExactTerrainBox? = byBody[body]

    fun clear(discard: (PhysicsRigidBody) -> Unit) {
        installed.values.forEach(discard)
        installed.clear()
        byBody.clear()
        sectionEntries = emptyMap()
        components = emptyList()
        sources = emptyMap()
        revision = TerrainRevisionToken.of(emptyMap())
        size = 0
    }
}
