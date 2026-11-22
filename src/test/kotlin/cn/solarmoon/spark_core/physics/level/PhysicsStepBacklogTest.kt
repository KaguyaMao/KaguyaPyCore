package cn.solarmoon.spark_core.physics.level

import org.junit.jupiter.api.Assertions.assertEquals
import org.junit.jupiter.api.Assertions.assertThrows
import org.junit.jupiter.api.Test

class PhysicsStepBacklogTest {
    @Test fun lagIncludesTakenButUnfinishedStepsAndCountsOnlyCompletedSubsteps() {
        val backlog = PhysicsStepBacklog()
        repeat(4) { backlog.request() }
        assertEquals(12, backlog.take())
        assertEquals(0, backlog.size)
        assertEquals(.2, backlog.progress.lagSeconds, 1e-8)
        repeat(24) { backlog.completeSubstep(1.0 / 240) }
        assertEquals(.1, backlog.progress.lagSeconds, 1e-7)
        backlog.request()
        assertEquals(.15, backlog.progress.lagSeconds, 1e-7)
    }

    @Test fun busyRequestsKeepAllTheirFixedStepsWithoutEnlargingDt() {
        val backlog = PhysicsStepBacklog()
        repeat(7) { backlog.request() }
        assertEquals(12, backlog.take())
        assertEquals(9, backlog.size)
        assertEquals(9, backlog.take())
        assertEquals(0, backlog.take())
    }

    @Test fun recoveryRetainsUnstartedStepsAndConcurrentRequests() {
        val backlog = PhysicsStepBacklog()
        val seconds = 1.0 / 60
        val failure = IllegalStateException("World step interrupted")
        backlog.request()
        var attempted = 0
        val thrown = assertThrows(IllegalStateException::class.java) {
            backlog.runBatch {
                attempted++
                if (attempted == 2) {
                    backlog.request()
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
        val producer = Thread { repeat(10_000) { backlog.request() } }
        producer.start()
        var consumed = 0
        while (producer.isAlive) consumed += backlog.take()
        producer.join()
        while (backlog.size > 0) consumed += backlog.take()
        assertEquals(30_000, consumed)
    }
}
