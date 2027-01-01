package cn.solarmoon.spark_core.physics.api

/** Optional collision filter for vehicle-specific variants of a shared static mesh. */
interface StaticMeshOwners {
    /** An empty set restores ordinary unfiltered collision. Update before the next step. */
    fun setStaticOwners(handle: Long, trees: LongArray)

    /** World-space line segments of the installed surface, six coordinates per true convex edge. */
    fun setTerrainRidges(tree: Long, coordinates: DoubleArray)
}
