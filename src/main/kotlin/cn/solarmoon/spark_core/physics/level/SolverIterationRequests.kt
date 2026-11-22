package cn.solarmoon.spark_core.physics.level

/** World-wide iterations: contacts and joints must receive the same solver passes. */
class SolverIterationRequests internal constructor(default: Int, maximum: Int) {
    constructor() : this(DEFAULT, MAX)

    companion object {
        const val DEFAULT = 10
        const val MAX = 200
    }

    private val requests = SolverRequests(default, maximum)
    val current: Int get() = requests.current
    fun request(owner: Any, count: Int) = requests.request(owner, count)
    fun release(owner: Any) = requests.release(owner)
    internal fun close() = requests.close()
}
