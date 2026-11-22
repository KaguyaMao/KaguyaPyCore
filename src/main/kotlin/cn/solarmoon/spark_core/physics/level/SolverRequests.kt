package cn.solarmoon.spark_core.physics.level

import java.util.IdentityHashMap

/** Thread-safe request bookkeeping only; native settings are applied by PhysicsLevel. */
internal class SolverRequests(private val default: Int, private val maximum: Int) {
    private val requests = IdentityHashMap<Any, Int>()
    private var closed = false

    val current: Int
        @Synchronized get() = requests.values.maxOrNull() ?: default

    @Synchronized
    fun request(owner: Any, count: Int) {
        require(count in default..maximum) { "solver request must be in $default..$maximum, was $count" }
        check(!closed) { "solver requests are closed" }
        requests[owner] = count
    }

    @Synchronized
    fun release(owner: Any) {
        requests.remove(owner)
    }

    @Synchronized
    fun close() {
        closed = true
        requests.clear()
    }
}
