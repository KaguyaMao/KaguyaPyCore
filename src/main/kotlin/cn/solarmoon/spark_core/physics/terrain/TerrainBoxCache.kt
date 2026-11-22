package cn.solarmoon.spark_core.physics.terrain

import com.jme3.bullet.objects.PhysicsRigidBody
import net.minecraft.core.SectionPos

/** One world-space box per exact union prism. Source plans retain every
 * contributing section revision; removing one always replans the entire union.
 * Only called between solves on the owning physics worker.
 */
internal class TerrainBoxCache {
    private var installed = linkedMapOf<ExactTerrainBox, PhysicsRigidBody>()
    var sources: Map<SectionPos, Long> = emptyMap()
        private set
    @Volatile var size: Int = 0
        private set
    val bodies: Collection<PhysicsRigidBody> get() = installed.values

    fun replace(
        plans: Collection<TerrainShapePlan>,
        configure: (PhysicsRigidBody) -> Unit,
        add: (PhysicsRigidBody) -> Unit,
        discard: (PhysicsRigidBody) -> Unit,
        doublePrecision: Boolean = false,
    ) {
        val boxes = plans.sortedWith(compareBy({ it.sectionPos.y() }, { it.sectionPos.z() }, { it.sectionPos.x() }))
            .flatMap { plan ->
                val p = plan.sectionPos
                plan.exactBoxes.map { it.translated(p.minBlockX() + 8.0, p.minBlockY() + 8.0, p.minBlockZ() + 8.0) }
            }
        // Coalesce first so a flat cache with thousands of source boxes reaches
        // the exact-union sweep as a handful of prisms.
        val merged = TerrainBoxUnion.merge(TerrainBoxUnion.coalesce(boxes))
        val next = LinkedHashMap<ExactTerrainBox, PhysicsRigidBody>(merged.size)
        val created = ArrayList<PhysicsRigidBody>()
        try {
            for (box in merged) {
                val body = installed[box] ?: TerrainBoxBodies.create(box, doublePrecision).also {
                    created += it
                    configure(it)
                }
                next[box] = body
            }
            created.forEach(add)
        } catch (error: Throwable) {
            created.forEach(discard)
            throw error
        }
        installed.filterKeys { it !in next }.values.forEach(discard)
        installed = next
        sources = plans.associate { it.sectionPos to it.revision }
        size = installed.size
    }

    fun clear(discard: (PhysicsRigidBody) -> Unit) {
        installed.values.forEach(discard)
        installed.clear()
        sources = emptyMap()
        size = 0
    }
}
