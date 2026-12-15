package cn.solarmoon.spark_core.physics.level

import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.atomic.AtomicLong
import kotlin.math.roundToLong

/** Requested and successfully completed time, including work already taken by a batch. */
data class PhysicsStepProgress @JvmOverloads constructor(
    val requestedSteps: Long,
    val completedNanos: Long,
    val pendingSteps: Int,
    val baseStepsPerSecond: Int = PhysicsLevel.TPS,
    val batchId: Long = 0L,
    val batchSize: Int = 0,
    val stepIndexInBatch: Int = 0,
    val remainingStepsInBatch: Int = 0,
    val completedSteps: Long = ((completedNanos * baseStepsPerSecond) + 500_000_000L) / 1_000_000_000L,
) {
    val requestedSeconds: Double get() = requestedSteps.toDouble() / baseStepsPerSecond
    val completedSeconds: Double get() = completedNanos / 1e9
    val lagSeconds: Double get() = (requestedSeconds - completedSeconds).coerceAtLeast(0.0)
}

/** Game ticks contribute fixed steps even when the worker is already running. */
internal class PhysicsStepBacklog(private val baseStepsPerSecond: Int = PhysicsLevel.TPS) {
    private companion object {
        const val GAME_TICKS_PER_SECOND = 20
    }

    private val pending = AtomicInteger()
    private val requested = AtomicLong()
    private val completed = AtomicLong()
    internal val nextBatchId = AtomicLong()
    @Volatile internal var activeBatchId: Long = 0L
    @Volatile internal var activeBatchSize: Int = 0
    @Volatile internal var activeStepIndexInBatch: Int = 0
    @Volatile internal var activeRemainingStepsInBatch: Int = 0
    private var stepRemainder = 0

    /** Called by the Level's game-tick thread. Each whole step consumes 20 units of credit. */
    fun requestGameTick() {
        val stepCredit = stepRemainder + baseStepsPerSecond
        val steps = stepCredit / GAME_TICKS_PER_SECOND
        stepRemainder = stepCredit % GAME_TICKS_PER_SECOND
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
        val total = take()
        if (total <= 0) return
        var remaining = total
        activeBatchId = nextBatchId.incrementAndGet()
        activeBatchSize = total
        try {
            var index = 0
            while (remaining > 0) {
                remaining--
                activeStepIndexInBatch = index
                activeRemainingStepsInBatch = remaining
                advance()
                index++
            }
        } finally {
            activeBatchSize = 0
            activeStepIndexInBatch = 0
            activeRemainingStepsInBatch = 0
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

    val progress: PhysicsStepProgress
        get() {
            val completedNs = completed.get()
            val completedStepCount = ((completedNs * baseStepsPerSecond) + 500_000_000L) / 1_000_000_000L
            return PhysicsStepProgress(
                requestedSteps = requested.get(),
                completedNanos = completedNs,
                pendingSteps = pending.get(),
                baseStepsPerSecond = baseStepsPerSecond,
                batchId = activeBatchId,
                batchSize = activeBatchSize,
                stepIndexInBatch = activeStepIndexInBatch,
                remainingStepsInBatch = activeRemainingStepsInBatch,
                completedSteps = completedStepCount,
            )
        }
}
