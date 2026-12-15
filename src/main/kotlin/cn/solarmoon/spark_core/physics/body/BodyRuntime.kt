package cn.solarmoon.spark_core.physics.body

import cn.solarmoon.spark_core.physics.PhysicsHost
import cn.solarmoon.spark_core.physics.PhysicsVehicle
import cn.solarmoon.spark_core.util.Subscription
import com.jme3.bullet.collision.PhysicsCollisionObject
import net.minecraft.world.entity.Entity
import java.util.UUID
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.CopyOnWriteArrayList
import kotlin.reflect.KClass

data class BodyRuntimeData(
    /** Stable identity, unique for the lifetime of the process. */
    val id: Long = nextBodyId.incrementAndGet(),
    @Volatile var name: String = UUID.randomUUID().toString(),
    @Volatile var owner: PhysicsHost? = null,
    @Volatile var colliding: Boolean = false,
    @Volatile var collideWithOwnerGroups: Int = CollisionGroups.NONE,
    @Volatile var showDebugWithoutMask: Boolean = false,
    @Volatile var attachedEntity: Entity? = null,
    /** 热路径接触事件监听器 O(1) 位掩码，避免每接触点做 ConcurrentHashMap<KClass> 哈希查询。 */
    @Volatile var contactListenerMask: Int = 0,
    val listeners: ConcurrentHashMap<KClass<out PhysicsBodyEvent>, CopyOnWriteArrayList<(PhysicsBodyEvent) -> Unit>> = ConcurrentHashMap()
) {
    companion object {
        internal const val MASK_CONCEIVED = 1 shl 0
        internal const val MASK_CONTACT = 1 shl 1
        internal const val MASK_RESOLVED = 1 shl 2
        private val nextBodyId = java.util.concurrent.atomic.AtomicLong(0)

        internal fun maskBitFor(clazz: KClass<out PhysicsBodyEvent>): Int = when (clazz) {
            PhysicsBodyEvent.ConceivedContact::class -> MASK_CONCEIVED
            PhysicsBodyEvent.Contact::class -> MASK_CONTACT
            PhysicsBodyEvent.ResolvedContact::class -> MASK_RESOLVED
            else -> 0
        }
    }

    @PublishedApi
    internal fun refreshContactListenerMask(clazz: KClass<out PhysicsBodyEvent>) {
        val bit = maskBitFor(clazz)
        if (bit == 0) return
        synchronized(listeners) {
            val hasAny = listeners[clazz]?.isNotEmpty() == true
            contactListenerMask = if (hasAny) contactListenerMask or bit else contactListenerMask and bit.inv()
        }
    }
}

object BodyRuntime {
    private val data = ConcurrentHashMap<PhysicsCollisionObject, BodyRuntimeData>()

    fun of(body: PhysicsCollisionObject): BodyRuntimeData = data.computeIfAbsent(body) { BodyRuntimeData() }

    /** Non-allocating lookup for hot read/dispatch paths (returns null for plain terrain bodies). */
    fun peek(body: PhysicsCollisionObject): BodyRuntimeData? = data[body]

    fun remove(body: PhysicsCollisionObject) {
        data.remove(body)?.let {
            it.contactListenerMask = 0
            it.listeners.clear()
        }
    }
}

/**
 * Stable identity of a body, usable as a cross-thread snapshot key.
 *
 * The value survives world recreation because it lives in [BodyRuntime], not in
 * the native object. Creating it on demand means a body that never had Spark
 * metadata still gets a usable id.
 */
val PhysicsCollisionObject.bodyId: Long
    get() = BodyRuntime.of(this).id

var PhysicsCollisionObject.name: String
    get() = BodyRuntime.of(this).name
    set(value) { BodyRuntime.of(this).name = value }

var PhysicsCollisionObject.owner: PhysicsHost?
    get() = BodyRuntime.peek(this)?.owner
    set(value) {
        val runtime = BodyRuntime.of(this)
        val event = PhysicsBodyEvent.OwnerChanged(runtime.owner, value)
        triggerBodyEvent(event)
        val old = runtime.owner
        val accepted = event.newOwner
        require(accepted !is Entity || accepted is PhysicsVehicle) {
            "Only vehicle entities may own physics bodies"
        }
        if (old === accepted) return
        old?.allPhysicsBodies?.remove(runtime.name, this)
        runtime.owner = accepted
        accepted?.allPhysicsBodies?.put(runtime.name, this)
        userObject = accepted
    }

var PhysicsCollisionObject.isColliding: Boolean
    get() = BodyRuntime.peek(this)?.colliding == true
    internal set(value) {
        if (!value) {
            BodyRuntime.peek(this)?.colliding = false
        } else {
            BodyRuntime.of(this).colliding = true
        }
    }

var PhysicsCollisionObject.collideWithOwnerGroups: Int
    get() = BodyRuntime.peek(this)?.collideWithOwnerGroups ?: CollisionGroups.NONE
    set(value) { BodyRuntime.of(this).collideWithOwnerGroups = value }

var PhysicsCollisionObject.shouldShowDebugBoxWhenNonColldeWith: Boolean
    get() = BodyRuntime.peek(this)?.showDebugWithoutMask == true
    set(value) { BodyRuntime.of(this).showDebugWithoutMask = value }

internal var PhysicsCollisionObject.attachedEntity: Entity?
    get() = BodyRuntime.peek(this)?.attachedEntity
    set(value) { BodyRuntime.of(this).attachedEntity = value }

inline fun <reified T : PhysicsBodyEvent> PhysicsCollisionObject.onBodyEvent(noinline handler: (T) -> Unit): Subscription {
    val runtime = BodyRuntime.of(this)
    val wrapper: (PhysicsBodyEvent) -> Unit = { handler(it as T) }
    runtime.listeners.computeIfAbsent(T::class) { CopyOnWriteArrayList() }.add(wrapper)
    runtime.refreshContactListenerMask(T::class)
    return Subscription {
        runtime.listeners[T::class]?.remove(wrapper)
        runtime.refreshContactListenerMask(T::class)
    }
}

internal fun PhysicsCollisionObject.triggerBodyEvent(event: PhysicsBodyEvent) {
    val list = BodyRuntime.peek(this)?.listeners?.get(event::class) ?: return
    if (list.isEmpty()) return
    for (handler in list) {
        handler(event)
    }
}

internal inline fun <reified T : PhysicsBodyEvent> PhysicsCollisionObject.hasBodyEventListeners(): Boolean {
    val runtime = BodyRuntime.peek(this) ?: return false
    val bit = BodyRuntimeData.maskBitFor(T::class)
    if (bit != 0) return (runtime.contactListenerMask and bit) != 0
    val list = runtime.listeners[T::class] ?: return false
    return list.isNotEmpty()
}

internal fun PhysicsCollisionObject.clearSparkRuntime() = BodyRuntime.remove(this)
