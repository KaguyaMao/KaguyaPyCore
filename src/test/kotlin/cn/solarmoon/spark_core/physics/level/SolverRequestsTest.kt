package cn.solarmoon.spark_core.physics.level

import org.junit.jupiter.api.Assertions.*
import org.junit.jupiter.api.Test
import java.util.concurrent.CompletableFuture

class SolverRequestsTest {
    @Test
    fun subdivisionsUseLargestLiveIdentityAndReplacement() {
        val requests = SolverSubstepRequests()
        // Equal values, distinct owners: releasing one must not remove the other.
        val a = String(charArrayOf('a'))
        val b = String(charArrayOf('a'))
        assertEquals(1, requests.current)
        requests.request(a, 4)
        requests.request(b, 2)
        assertEquals(4, requests.current)
        requests.request(a, 1)
        assertEquals(2, requests.current)
        requests.release(b)
        assertEquals(1, requests.current)
        requests.release(b)
        requests.release(a)
        assertEquals(1, requests.current)
    }

    @Test
    fun iterationsReturnToDefaultAndRejectInvalidRequests() {
        val requests = SolverIterationRequests()
        val a = Any()
        val b = Any()
        requests.request(a, 60)
        requests.request(b, 120)
        assertEquals(120, requests.current)
        requests.release(b)
        assertEquals(60, requests.current)
        requests.release(a)
        assertEquals(SolverIterationRequests.DEFAULT, requests.current)
        for (invalid in listOf(Int.MIN_VALUE, 0, 9, 201, Int.MAX_VALUE)) {
            assertThrows(IllegalArgumentException::class.java) { requests.request(a, invalid) }
        }
        for (invalid in listOf(0, 9)) {
            assertThrows(IllegalArgumentException::class.java) { SolverSubstepRequests().request(a, invalid) }
        }
    }

    @Test
    fun concurrentRequestsReleaseCleanlyAndCloseCannotBeRevived() {
        val requests = SolverSubstepRequests()
        val owners = List(64) { Any() }
        CompletableFuture.allOf(*owners.mapIndexed { index, owner ->
            CompletableFuture.runAsync { requests.request(owner, index % 8 + 1) }
        }.toTypedArray()).join()
        assertEquals(8, requests.current)
        CompletableFuture.allOf(*owners.map { owner ->
            CompletableFuture.runAsync { requests.release(owner) }
        }.toTypedArray()).join()
        assertEquals(1, requests.current)
        requests.request(owners.first(), 8)
        requests.close()
        requests.release(owners.first())
        assertEquals(1, requests.current)
        assertThrows(IllegalStateException::class.java) { requests.request(Any(), 2) }
        val iterations = SolverIterationRequests()
        iterations.request(Any(), 60)
        iterations.close()
        assertEquals(10, iterations.current)
        assertThrows(IllegalStateException::class.java) { iterations.request(Any(), 60) }
    }
}
