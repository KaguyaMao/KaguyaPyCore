package cn.solarmoon.spark_core.physics.level

import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Assertions.assertThrows
import org.junit.jupiter.api.Test

class PhysicsStepBacklogTest {
    @Test fun lagIncludesTakenButUnfinishedStepsAndCountsOnlyCompletedSubsteps() {
        val backlog = PhysicsStepBacklog()
        repeat(4) { backlog.requestGameTick() }
        assertEquals(12, backlog.take())
        assertEquals(0, backlog.size)
        assertEquals(.2, backlog.progress.lagSeconds, 1e-8)
        repeat(24) { backlog.completeSubstep(1.0 / 240) }
        assertEquals(.1, backlog.progress.lagSeconds, 1e-7)
        backlog.requestGameTick()
        assertEquals(.15, backlog.progress.lagSeconds, 1e-7)
    }

    @Test fun busyRequestsKeepAllTheirFixedStepsWithoutEnlargingDt() {
        val backlog = PhysicsStepBacklog()
        repeat(7) { backlog.requestGameTick() }
        assertEquals(12, backlog.take())
        assertEquals(9, backlog.size)
        assertEquals(9, backlog.take())
        assertEquals(0, backlog.take())
    }

    @Test fun recoveryRetainsUnstartedStepsAndConcurrentRequests() {
        val backlog = PhysicsStepBacklog()
        val seconds = 1.0 / 60
        val failure = IllegalStateException("World step interrupted")
        backlog.requestGameTick()
        var attempted = 0
        val thrown = assertThrows(IllegalStateException::class.java) {
            backlog.runBatch {
                attempted++
                if (attempted == 2) {
                    backlog.requestGameTick()
                    throw failure
                }
                backlog.completeSubstep(seconds)
            }
        }
        assertEquals(failure, thrown)
        assertEquals(2, attempted)
        assertEquals(4, backlog.size)
        assertEquals(6L, backlog.progress.requestedSteps)

        backlog.runBatch { backlog.completeSubstep(seconds) }
        assertEquals(0, backlog.size)
        assertEquals(5 * seconds, backlog.progress.completedSeconds, 1e-8)
    }

    @Test fun concurrentRequestsAndDrainsConserveTheStepBudget() {
        val backlog = PhysicsStepBacklog()
        val producer = Thread { repeat(10_000) { backlog.requestGameTick() } }
        producer.start()
        var consumed = 0
        while (producer.isAlive) consumed += backlog.take()
        producer.join()
        while (backlog.size > 0) consumed += backlog.take()
        assertEquals(30_000, consumed)
    }

    @Test fun fortyFiveStepsPerSecondAccrueAcrossGameTicksWhileTheWorkerIsBusy() {
        val backlog = PhysicsStepBacklog(45)
        for (steps in listOf(2, 2, 2, 3)) {
            backlog.requestGameTick()
            assertEquals(steps, backlog.take())
        }
        repeat(16) { backlog.requestGameTick() }
        assertEquals(45L, backlog.progress.requestedSteps)
        assertEquals(1.0, backlog.progress.requestedSeconds)
        assertEquals(36, backlog.size)
        assertEquals(12, backlog.take())
        assertEquals(24, backlog.size)
        repeat(45) { backlog.completeSubstep(1.0 / 45.0) }
        assertEquals(1.0, backlog.progress.completedSeconds, 2e-8)
        assertEquals(45L, backlog.progress.completedSteps)
    }

    @Test fun runBatchExposesExplicitBatchProgressDistinctFromUntakenPendingSteps() {
        val backlog = PhysicsStepBacklog()
        val dt = 1.0 / 60.0
        // 5 game ticks = 15 requested steps; one batch takes 12 while 3 remain untaken in pendingSteps.
        repeat(5) { backlog.requestGameTick() }
        val seen = ArrayList<PhysicsStepProgress>()
        backlog.runBatch {
            seen += backlog.progress
            backlog.completeSubstep(dt)
        }
        assertEquals(12, seen.size)
        for (i in 0 until 12) {
            val p = seen[i]
            assertEquals(1L, p.batchId)
            assertEquals(12, p.batchSize)
            assertEquals(i, p.stepIndexInBatch)
            assertEquals(11 - i, p.remainingStepsInBatch)
            assertEquals(3, p.pendingSteps, "untaken pending steps must stay distinct from remainingStepsInBatch")
            assertEquals(15L, p.requestedSteps)
            assertEquals(i.toLong(), p.completedSteps)
        }
        val afterFirst = backlog.progress
        assertEquals(1L, afterFirst.batchId)
        assertEquals(0, afterFirst.batchSize)
        assertEquals(0, afterFirst.remainingStepsInBatch)
        assertEquals(3, afterFirst.pendingSteps)
        assertEquals(12L, afterFirst.completedSteps)

        val secondSeen = ArrayList<PhysicsStepProgress>()
        backlog.runBatch {
            secondSeen += backlog.progress
            backlog.completeSubstep(dt)
        }
        assertEquals(3, secondSeen.size)
        assertEquals(2L, secondSeen.last().batchId)
        assertEquals(3, secondSeen.last().batchSize)
        assertEquals(2, secondSeen.last().stepIndexInBatch)
        assertEquals(0, secondSeen.last().remainingStepsInBatch)
        assertEquals(0, secondSeen.last().pendingSteps)
        assertEquals(15L, backlog.progress.completedSteps)
    }
}
