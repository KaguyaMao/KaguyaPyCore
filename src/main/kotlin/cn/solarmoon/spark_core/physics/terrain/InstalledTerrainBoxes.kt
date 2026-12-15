package cn.solarmoon.spark_core.physics.terrain

/**
 * Read-only view of the terrain collision Core currently has installed (plan K4).
 *
 * [boxes] are the merged world-space boxes of the exact union, in metres and double precision, that
 * overlap the queried bounds (closed overlap, so boxes touching the bounds are included); they are the
 * same boxes the physics space collides with, copied out of the cache. [revision] is the immutable token
 * of the section revisions the whole installed union was planned from, frozen at installation. It names
 * what is installed, which can lag the level while a rebuild is pending ([PhysicsChunkManager.revisionTokenAt]
 * names the level's current sections). A consumer may reuse geometry derived from [boxes] while both its
 * query bounds and [revision] are unchanged.
 */
data class InstalledTerrainBoxes(
    val boxes: List<ExactTerrainBox>,
    val revision: TerrainRevisionToken,
)
