package cn.solarmoon.spark_core.physics.level

import cn.solarmoon.spark_core.physics.PhysicsVehicle
import cn.solarmoon.spark_core.physics.body.*
import com.jme3.bullet.CollisionConfiguration
import com.jme3.bullet.PhysicsSoftSpace
import com.jme3.bullet.PhysicsSpace
import com.jme3.bullet.collision.PhysicsCollisionObject
import com.jme3.bullet.objects.PhysicsBody
import com.jme3.math.Vector3f
import net.minecraft.world.entity.Entity

class PhysicsWorld(val level: PhysicsLevel) : PhysicsSoftSpace(
    levelWorldMin(),
    levelWorldMax(),
    PhysicsSpace.BroadphaseType.DBVT,
    CollisionConfiguration(8192, 0)
), ManagedPhysicsSpace {
    private val events = WorldContactEvents(level)
    private val trackedNonTerrain = LinkedHashSet<PhysicsCollisionObject>(64)
    private val trackedTerrain = HashSet<PhysicsCollisionObject>(256)

    @Volatile
    private var nonTerrainCountSnapshot: Int = 0

    override val nonTerrainObjects: Collection<PhysicsCollisionObject>
        get() = trackedNonTerrain

    override val nonTerrainObjectCount: Int
        get() = nonTerrainCountSnapshot

    override val terrainObjectCount: Int
        get() = trackedTerrain.size

    override val liveMultiBodyCount: Int
        get() = 0

    init {
        configureLevelWorld(level)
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

    /** Called after solver completion, while manifold pointers still belong to this substep. */
    fun dispatchResolvedContacts() = publishResolvedContacts(level)

    override fun addCollisionObject(body: PhysicsCollisionObject) {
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
        super.removeCollisionObject(body)
        trackedTerrain.remove(body)
        trackedNonTerrain.remove(body)
        nonTerrainCountSnapshot = trackedNonTerrain.size
        body.triggerBodyEvent(PhysicsBodyEvent.RemovedFromWorld)
    }
}

internal fun levelWorldMin() = Vector3f(-Int.MAX_VALUE.toFloat(), -1_000f, -Int.MAX_VALUE.toFloat())
internal fun levelWorldMax() = Vector3f(Int.MAX_VALUE.toFloat(), 15_000f, Int.MAX_VALUE.toFloat())

internal fun PhysicsSpace.configureLevelWorld(level: PhysicsLevel) {
    setGravity(Vector3f(0f, -9.81f, 0f))
    PhysicsBody.setDeactivationDeadline(3f)
    addTickListener(level)
    isForceUpdateAllAabbs = false
    PhysicsSolverDefaults.configure(this, level.solverIterations.current)
}

internal fun requireVehicleOwner(body: PhysicsCollisionObject) {
    val owner = body.owner
    require(owner !is Entity || owner is PhysicsVehicle) { "Only vehicle entities may own physics bodies" }
    val attached = body.attachedEntity
    require(attached == null || attached is PhysicsVehicle) { "Only vehicle entities may have attached physics bodies" }
}
