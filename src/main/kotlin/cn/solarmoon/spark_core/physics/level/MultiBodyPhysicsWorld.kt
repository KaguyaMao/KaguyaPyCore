package cn.solarmoon.spark_core.physics.level

import cn.solarmoon.spark_core.physics.articulation.MultiBodySteps
import cn.solarmoon.spark_core.physics.body.PhysicsBodyEvent
import cn.solarmoon.spark_core.physics.body.triggerBodyEvent
import com.jme3.bullet.MultiBody
import com.jme3.bullet.MultiBodySpace
import com.jme3.bullet.PhysicsSpace
import com.jme3.bullet.collision.PhysicsCollisionObject

/** The opt-in world is owned by the same worker as a regular Level world. */
internal class MultiBodyPhysicsWorld(private val level: PhysicsLevel) : MultiBodySpace(
    levelWorldMin(),
    levelWorldMax(),
    PhysicsSpace.BroadphaseType.DBVT,
) {
    private val events = WorldContactEvents(level)

    init {
        configureLevelWorld(level)
        MultiBodySteps.validate(this)
    }

    override fun needsCollision(bodyA: PhysicsCollisionObject, bodyB: PhysicsCollisionObject): Boolean =
        events.needsCollision(bodyA, bodyB)

    override fun onContactConceived(
        manifoldPointId: Long,
        manifoldId: Long,
        bodyA: PhysicsCollisionObject,
        bodyB: PhysicsCollisionObject,
    ): Boolean = events.onContactConceived(manifoldPointId, bodyA, bodyB)

    override fun onContactProcessed(bodyA: PhysicsCollisionObject, bodyB: PhysicsCollisionObject, manifoldPointId: Long) =
        events.onContactProcessed(this, bodyA, bodyB, manifoldPointId)

    override fun addCollisionObject(body: PhysicsCollisionObject) {
        level.assertPhysicsThread()
        requireVehicleOwner(body)
        super.addCollisionObject(body)
        body.triggerBodyEvent(PhysicsBodyEvent.AddedToWorld)
    }

    override fun removeCollisionObject(body: PhysicsCollisionObject) {
        level.assertPhysicsThread()
        super.removeCollisionObject(body)
        body.triggerBodyEvent(PhysicsBodyEvent.RemovedFromWorld)
    }

    override fun addMultiBody(multiBody: MultiBody) {
        level.assertPhysicsThread()
        if (multiBodyList.contains(multiBody)) return
        val colliders = multiBody.listColliders()
        for (collider in colliders) {
            requireVehicleOwner(collider)
            require(!collider.isInWorld) { "A multibody collider is already in a physics world" }
        }
        super.addMultiBody(multiBody)
        colliders.forEach { it.triggerBodyEvent(PhysicsBodyEvent.AddedToWorld) }
    }

    override fun removeMultiBody(multiBody: MultiBody) {
        level.assertPhysicsThread()
        if (!multiBodyList.contains(multiBody)) return
        super.removeMultiBody(multiBody)
        multiBody.listColliders().forEach { it.triggerBodyEvent(PhysicsBodyEvent.RemovedFromWorld) }
    }
}
