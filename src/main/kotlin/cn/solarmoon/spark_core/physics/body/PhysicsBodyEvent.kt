package cn.solarmoon.spark_core.physics.body

import cn.solarmoon.spark_core.physics.PhysicsHost
import com.jme3.bullet.collision.PhysicsCollisionObject
import net.minecraft.world.phys.Vec3

sealed interface PhysicsBodyEvent {
    data class OwnerChanged(val oldOwner: PhysicsHost?, var newOwner: PhysicsHost?) : PhysicsBodyEvent
    data object AddedToWorld : PhysicsBodyEvent
    data object RemovedFromWorld : PhysicsBodyEvent
    data object Tick : PhysicsBodyEvent
    sealed interface PhysicsTick : PhysicsBodyEvent {
        data object Pre : PhysicsTick
        data object Post : PhysicsTick
    }
    data class Contact(
        val self: PhysicsCollisionObject,
        val other: PhysicsCollisionObject,
        val selfPoint: ManifoldPoint,
        val otherPoint: ManifoldPoint,
        val snapshot: ContactSnapshot
    ) : PhysicsBodyEvent
    /**
     * A contact point is about to enter the manifold.
     *
     * Unlike [Contact], this fires before the point exists, so per-point
     * friction and tangential motion apply to the same substep's solver.
     */
    data class ConceivedContact(
        val self: PhysicsCollisionObject,
        val other: PhysicsCollisionObject,
        val selfPoint: ManifoldPoint,
        val otherPoint: ManifoldPoint
    ) : PhysicsBodyEvent
    /**
     * Contact response sampled after Bullet has solved the current substep.
     * [otherPoint] is the detached world-space witness on [other], in metres.
     * Events constructed with the three-argument constructor have no opposite witness.
     */
    data class ResolvedContact @JvmOverloads constructor(
        val self: PhysicsCollisionObject,
        val other: PhysicsCollisionObject,
        val snapshot: ContactSnapshot,
        val otherPoint: Vec3? = null,
    ) : PhysicsBodyEvent
}
