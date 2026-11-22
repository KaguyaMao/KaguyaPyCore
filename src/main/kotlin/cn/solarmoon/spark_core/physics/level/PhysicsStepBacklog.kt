package cn.solarmoon.spark_core.physics.level

import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.atomic.AtomicLong
import kotlin.math.roundToLong

/** Requested and successfully completed time, including work already taken by a batch. */
data class PhysicsStepProgress(val requestedSteps: Long, val completedNanos: Long, val pendingSteps: Int) {
    val requestedSeconds: Double get() = requestedSteps / 60.0
    val completedSeconds: Double get() = completedNanos / 1e9
    val lagSeconds: Double get() = (requestedSeconds - completedSeconds).coerceAtLeast(0.0)
}

/** Game ticks contribute fixed steps even when the worker is already running. */
internal class PhysicsStepBacklog {
    private val pending = AtomicInteger()
    private val requested = AtomicLong()
    private val completed = AtomicLong()

    fun request(steps: Int = 3) {
        require(steps > 0)
        requested.addAndGet(steps.toLong())
        pending.addAndGet(steps)
    }

    /** Bound a worker batch, not its dt. Unconsumed time remains pending. */
    fun take(maxSteps: Int = 12): Int {
        require(maxSteps > 0)
        while (true) {
            val before = pending.get()
            val count = minOf(before, maxSteps)
            if (pending.compareAndSet(before, before - count)) return count
        }
    }

    /** Keep the unstarted part of a batch pending if the worker exits early. */
    inline fun runBatch(advance: () -> Unit) {
        var remaining = take()
        try {
            while (remaining > 0) {
                remaining--
                advance()
            }
        } finally {
            if (remaining > 0) {
                pending.addAndGet(remaining)
            }
        }
    }

    val size: Int get() = pending.get()

    fun completeSubstep(seconds: Double) {
        require(seconds.isFinite() && seconds > 0)
        completed.addAndGet((seconds * 1e9).roundToLong())
    }

    val progress get() = PhysicsStepProgress(requested.get(), completed.get(), pending.get())
}
