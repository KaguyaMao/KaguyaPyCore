package cn.solarmoon.spark_core.physics.level

import com.jme3.bullet.PhysicsSpace
import com.jme3.bullet.SolverMode

/** Shared production/native-test configuration; no vehicle-specific tuning. */
internal object PhysicsSolverDefaults {
    val mode: Int = SolverMode.SIMD or SolverMode.WarmStart or SolverMode.CacheFriendly or
        SolverMode.CacheDirection or SolverMode.ArticulatedWarmStart or SolverMode.Interleave or
        SolverMode.Use2Directions

    fun configure(space: PhysicsSpace, iterations: Int) {
        space.solverInfo.setMode(mode)
        space.solverInfo.setNumIterations(iterations)
    }
}
