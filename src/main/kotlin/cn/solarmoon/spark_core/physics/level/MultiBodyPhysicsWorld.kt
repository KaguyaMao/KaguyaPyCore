package cn.solarmoon.spark_core.physics.level

import cn.solarmoon.spark_core.physics.articulation.MultiBodySteps
import cn.solarmoon.spark_core.physics.body.BodyRuntime
import cn.solarmoon.spark_core.physics.body.CollisionGroups
import cn.solarmoon.spark_core.physics.body.PhysicsBodyEvent
import cn.solarmoon.spark_core.physics.body.attachedEntity
import cn.solarmoon.spark_core.physics.body.preloadContactSnapshots
import cn.solarmoon.spark_core.physics.body.triggerBodyEvent
import com.jme3.bullet.MultiBody
import com.jme3.bullet.MultiBodySpace
import com.jme3.bullet.PhysicsSpace
import com.jme3.bullet.collision.PhysicsCollisionObject

/** Physics-thread-private index avoiding per-substep `space.pcoList` TreeSet rebuilds. */
internal interface ManagedPhysicsSpace {
    val nonTerrainObjects: Collection<PhysicsCollisionObject>
    val nonTerrainObjectCount: Int
    val terrainObjectCount: Int
    val liveMultiBodyCount: Int
}

private const val TERRAIN_MESH_GROUP_BIT = 1 shl 7

internal fun isPureStaticTerrainBody(body: PhysicsCollisionObject): Boolean {
    if (!body.isStatic) return false
    val runtime = BodyRuntime.peek(body)
    val isTerrainGroup = body.collisionGroup and CollisionGroups.TERRAIN != 0 ||
        (body.collisionGroup == TERRAIN_MESH_GROUP_BIT && runtime?.owner == null)
    if (!isTerrainGroup) return false
    if (runtime != null) {
        if (runtime.attachedEntity != null) return false
        if (runtime.listeners.values.any { it.isNotEmpty() }) return false
    }
    return true
}

/** The opt-in world is owned by the same worker as a regular Level world. */
internal class MultiBodyPhysicsWorld(private val level: PhysicsLevel) : MultiBodySpace(
    levelWorldMin(),
    levelWorldMax(),
    PhysicsSpace.BroadphaseType.DBVT,
), ManagedPhysicsSpace {
    private val events = WorldContactEvents(level)
    private val trackedNonTerrain = LinkedHashSet<PhysicsCollisionObject>(64)
    private val trackedTerrain = HashSet<PhysicsCollisionObject>(256)
    private val trackedMultiBodies = LinkedHashSet<MultiBody>(16)

    @Volatile
    private var nonTerrainCountSnapshot: Int = 0

    @Volatile
    private var multiBodyCountSnapshot: Int = 0

    override val nonTerrainObjects: Collection<PhysicsCollisionObject>
        get() = trackedNonTerrain

    override val nonTerrainObjectCount: Int
        get() = nonTerrainCountSnapshot

    override val terrainObjectCount: Int
        get() = trackedTerrain.size

    override val liveMultiBodyCount: Int
        get() = multiBodyCountSnapshot

    fun activeMultiBodies(): Collection<MultiBody> = trackedMultiBodies

    init {
        configureLevelWorld(level)
        MultiBodySteps.validate(this)
        // Contact publishing first runs inside a timed step; load its snapshot functions with the world instead.
        preloadContactSnapshots()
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
        if (isPureStaticTerrainBody(body)) {
            trackedTerrain.add(body)
            trackedNonTerrain.remove(body)
        } else {
            trackedNonTerrain.add(body)
            trackedTerrain.remove(body)
        }
        nonTerrainCountSnapshot = trackedNonTerrain.size
        body.triggerBodyEvent(PhysicsBodyEvent.AddedToWorld)
    }

    override fun removeCollisionObject(body: PhysicsCollisionObject) {
        level.assertPhysicsThread()
        super.removeCollisionObject(body)
        trackedTerrain.remove(body)
        trackedNonTerrain.remove(body)
        nonTerrainCountSnapshot = trackedNonTerrain.size
        body.triggerBodyEvent(PhysicsBodyEvent.RemovedFromWorld)
    }

    override fun addMultiBody(multiBody: MultiBody) {
        level.assertPhysicsThread()
        if (!trackedMultiBodies.add(multiBody)) return
        val colliders = multiBody.listColliders()
        for (collider in colliders) {
            requireVehicleOwner(collider)
            require(!collider.isInWorld) { "A multibody collider is already in a physics world" }
        }
        try {
            super.addMultiBody(multiBody)
        } catch (error: Throwable) {
            trackedMultiBodies.remove(multiBody)
            throw error
        }
        multiBodyCountSnapshot = trackedMultiBodies.size
        for (collider in colliders) {
            trackedNonTerrain.add(collider)
        }
        nonTerrainCountSnapshot = trackedNonTerrain.size
        colliders.forEach { it.triggerBodyEvent(PhysicsBodyEvent.AddedToWorld) }
    }

    override fun removeMultiBody(multiBody: MultiBody) {
        level.assertPhysicsThread()
        if (!trackedMultiBodies.remove(multiBody)) return
        multiBodyCountSnapshot = trackedMultiBodies.size
        val colliders = multiBody.listColliders()
        super.removeMultiBody(multiBody)
        for (collider in colliders) {
            trackedNonTerrain.remove(collider)
            trackedTerrain.remove(collider)
        }
        nonTerrainCountSnapshot = trackedNonTerrain.size
        colliders.forEach { it.triggerBodyEvent(PhysicsBodyEvent.RemovedFromWorld) }
    }
}
