package cn.solarmoon.spark_core.physics.level

/** One native step attempt, shared unchanged by its Pre/contact/resolved/Post callbacks. */
data class SubstepStamp(
    val epoch: Long,
    val baseStep: Long,
    val subdivision: Int,
    val subdivisions: Int,
    val substep: Long,
    val dtSeconds: Double,
    /** Simulation time at the start of this solve; independent of wall time. */
    val simulationSeconds: Double,
) {
    /** End time if this attempt integrates. */
    val completedSeconds: Double get() = simulationSeconds + dtSeconds
}

/** Worker-confined clock. Coalesced fixed steps must still all be advanced. */
internal class PhysicsSubstepClock {
    private var cumulative = 0L
    private var seconds = 0.0
    private var previous: SubstepStamp? = null
    private var active: SubstepStamp? = null

    fun begin(epoch: Long, baseStep: Long, subdivision: Int, subdivisions: Int, dtSeconds: Double): SubstepStamp {
        check(active == null)
        require(epoch >= 0 && baseStep >= 0 && subdivision in 0 until subdivisions)
        require(dtSeconds.isFinite() && dtSeconds > 0.0)
        previous?.let {
            require(epoch >= it.epoch)
            if (epoch == it.epoch) {
                require(baseStep > it.baseStep || baseStep == it.baseStep && subdivision == it.subdivision + 1)
            }
        }
        return SubstepStamp(epoch, baseStep, subdivision, subdivisions, ++cumulative, dtSeconds, seconds).also {
            active = it
            previous = it
        }
    }

    fun finish(integrated: Boolean) {
        val stamp = checkNotNull(active)
        if (integrated) {
            seconds = stamp.completedSeconds
        }
        active = null
    }
}
