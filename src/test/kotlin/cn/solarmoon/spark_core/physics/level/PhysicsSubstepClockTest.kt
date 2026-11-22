package cn.solarmoon.spark_core.physics.level

import org.junit.jupiter.api.Assertions.*
import org.junit.jupiter.api.Test

class PhysicsSubstepClockTest {
    @Test fun subdivisionsHaveDistinctIdentitiesWithoutChangingTheBaseClock() {
        val clock = PhysicsSubstepClock()
        val stamps = (1L..3L).flatMap { base ->
            (0..3).map { clock.begin(0, base, it, 4, 1.0 / 240).also { clock.finish(integrated = true) } }
        }
        assertEquals(12, stamps.map { it.substep }.distinct().size)
        assertEquals(3, stamps.map { it.baseStep }.distinct().size)
        assertEquals(.05, stamps.last().completedSeconds, 1e-12)
        stamps.zipWithNext().forEach { (a, b) -> assertEquals(a.completedSeconds, b.simulationSeconds, 1e-12) }
    }

    @Test fun changingSubdivisionAndWorldEpochPreservesElapsedSimulationTime() {
        val clock = PhysicsSubstepClock()
        repeat(4) {
            clock.begin(0, 1, it, 4, 1.0 / 240)
            clock.finish(integrated = true)
        }
        val changed = clock.begin(0, 2, 0, 1, 1.0 / 60)
        clock.finish(integrated = true)
        val recovered = clock.begin(1, 3, 0, 2, 1.0 / 120)
        assertEquals(1.0 / 30, recovered.simulationSeconds, 1e-12)
        assertEquals(6L, recovered.substep)
        assertEquals(1L, recovered.epoch)
        assertEquals(changed.completedSeconds, recovered.simulationSeconds, 1e-12)
    }

    @Test fun repeatedOrInvalidSubstepsAreRejected() {
        val clock = PhysicsSubstepClock()
        clock.begin(0, 1, 0, 4, 1.0 / 240)
        clock.finish(integrated = true)
        assertThrows(IllegalArgumentException::class.java) { clock.begin(0, 1, 0, 4, 1.0 / 240) }
        assertThrows(IllegalArgumentException::class.java) { clock.begin(0, 2, 4, 4, 1.0 / 240) }
        assertThrows(IllegalArgumentException::class.java) { clock.begin(0, 2, 0, 4, Double.NaN) }
    }

    @Test fun rejectedAttemptKeepsItsIdentityWithoutAdvancingIntegrationTime() {
        val clock = PhysicsSubstepClock()
        val integrated = clock.begin(0, 1, 0, 1, 1.0 / 60)
        clock.finish(integrated = true)
        val rejected = clock.begin(0, 2, 0, 1, 1.0 / 60)
        clock.finish(integrated = false)

        val resumed = clock.begin(1, 3, 0, 1, 1.0 / 60)
        assertEquals(rejected.substep + 1, resumed.substep)
        assertEquals(integrated.completedSeconds, resumed.simulationSeconds)
        clock.finish(integrated = true)
        assertThrows(IllegalStateException::class.java) { clock.finish(integrated = true) }
    }
}
