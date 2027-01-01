package cn.solarmoon.spark_core.physics.vehicle.ramp

import cn.solarmoon.spark_core.physics.api.SparkPhysicsBackendWorld
import cn.solarmoon.spark_core.physics.api.StaticMeshOwners
import cn.solarmoon.spark_core.physics.vehicle.ramp.TrackedTerrainTiles.Key
import cn.solarmoon.spark_core.physics.vehicle.ramp.TrackedTerrainTiles.Tile

/** One pool per server world. A tree owns at most one variant in each spatial cell. */
class TrackedTerrainTilePool(private val world: SparkPhysicsBackendWorld) {
    private class Entry(val tile: Tile, val handle: Long) {
        val owners = linkedSetOf<Long>()
        var isolated = false
    }

    private val cells = hashMapOf<Key, MutableList<Entry>>()
    private val installed = hashMapOf<Long, MutableMap<Key, Entry>>()

    internal fun variantCount(key: Key) = cells[key]?.size ?: 0

    private fun synchronizeOwners(bucket: List<Entry>, changed: Entry?) {
        val filter = world as? StaticMeshOwners ?: return
        val isolate = bucket.size > 1 || bucket.any { it.tile.hasRamps }
        for (entry in bucket) {
            if (entry.isolated == isolate && (!isolate || entry !== changed)) continue
            filter.setStaticOwners(entry.handle, if (isolate) entry.owners.toLongArray() else longArrayOf())
            entry.isolated = isolate
        }
    }

    private fun acquire(owner: Long, tile: Tile): Entry {
        val bucket = cells.getOrPut(tile.key) { arrayListOf() }
        val existing = bucket.firstOrNull { it.tile.sameGeometry(tile) }
        val entry = existing ?: run {
            val handle = world.createStaticMesh(tile.toSparkTriMesh(), tile.key.originTransform(), 1.0)
            check(handle != 0L) { "Cannot install terrain tile ${tile.key}" }
            Entry(tile, handle).also { bucket.add(it) }
        }
        check(entry.owners.add(owner))
        try {
            synchronizeOwners(bucket, entry)
        } catch (failure: Throwable) {
            runCatching { release(owner, entry) }.onFailure(failure::addSuppressed)
            throw failure
        }
        return entry
    }

    private fun release(owner: Long, entry: Entry) {
        val bucket = cells.getValue(entry.tile.key)
        check(entry.owners.remove(owner))
        if (entry.owners.isEmpty()) {
            world.removeStaticCollider(entry.handle)
            bucket.remove(entry)
            if (bucket.isEmpty()) cells.remove(entry.tile.key)
        }
        synchronizeOwners(bucket, entry)
    }

    fun install(owner: Long, plan: TerrainMeshPlan) {
        install(owner, plan.tiles, plan.surface?.ridgeCoordinates ?: doubleArrayOf())
    }

    /** No solver step can observe the transition. Roll back the old geometry if a replacement fails. */
    internal fun install(owner: Long, geometry: Map<Key, Tile>, ridges: DoubleArray = doubleArrayOf()) {
        val previous = installed.getOrPut(owner) { linkedMapOf() }
        val removed = linkedMapOf<Key, Entry>()
        val replacements = linkedMapOf<Key, Entry>()
        try {
            for ((key, old) in previous) {
                if (geometry[key]?.sameGeometry(old.tile) == true) continue
                release(owner, old)
                removed[key] = old
            }
            for ((key, next) in geometry) {
                if (previous[key]?.tile?.sameGeometry(next) == true) continue
                replacements[key] = acquire(owner, next)
            }
            (world as? StaticMeshOwners)?.setTerrainRidges(owner, ridges)
        } catch (failure: Throwable) {
            for (entry in replacements.values) {
                runCatching { release(owner, entry) }.onFailure(failure::addSuppressed)
            }
            for ((key, old) in removed) {
                runCatching { previous[key] = acquire(owner, old.tile) }.onFailure(failure::addSuppressed)
            }
            throw failure
        }
        removed.keys.forEach(previous::remove)
        previous.putAll(replacements)
    }

    fun release(owner: Long) {
        installed.remove(owner)?.values?.forEach { release(owner, it) }
    }
}
