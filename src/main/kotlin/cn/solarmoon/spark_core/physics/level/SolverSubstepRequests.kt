package cn.solarmoon.spark_core.physics.level

/** Largest live owner request subdivides each 1/60 s base step; it never speeds up simulation time. */
class SolverSubstepRequests internal constructor(default: Int, maximum: Int) {
    constructor() : this(DEFAULT, MAX)

    companion object {
        const val DEFAULT = 1
        const val MAX = 8
    }

    private val requests = SolverRequests(default, maximum)
    val current: Int get() = requests.current
    fun request(owner: Any, count: Int) = requests.request(owner, count)
    fun release(owner: Any) = requests.release(owner)
    internal fun close() = requests.close()
}
