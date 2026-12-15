package cn.solarmoon.spark_core.physics.level

import cn.solarmoon.spark_core.event.NeedsCollisionEvent
import cn.solarmoon.spark_core.event.PhysicsContactConceivedEvent
import cn.solarmoon.spark_core.event.PhysicsContactEvent
import cn.solarmoon.spark_core.physics.body.*
import com.jme3.bullet.MultiBodySpace
import com.jme3.bullet.PhysicsSpace
import com.jme3.bullet.collision.PhysicsCollisionObject
import com.jme3.bullet.collision.PersistentManifolds
import net.minecraft.world.phys.Vec3
import net.minecraftforge.common.MinecraftForge
import net.minecraftforge.eventbus.EventBus
import net.minecraftforge.eventbus.ListenerList
import net.minecraftforge.eventbus.api.Event
import net.minecraftforge.eventbus.api.EventListenerHelper

/**
 * O(1) zero-allocation check for whether [MinecraftForge.EVENT_BUS] currently has any
 * registered listener for a given event type. Falls back to true if reflection is blocked.
 */
internal object ForgeBusListeners {
    private val busId: Int = runCatching {
        val bus = MinecraftForge.EVENT_BUS
        if (bus is EventBus) {
            val field = EventBus::class.java.getDeclaredField("busID")
            field.isAccessible = true
            field.getInt(bus)
        } else {
            -1
        }
    }.getOrDefault(-1)

    private val needsCollisionList: ListenerList? = listenerListOf(NeedsCollisionEvent::class.java)
    private val contactList: ListenerList? = listenerListOf(PhysicsContactEvent::class.java)
    private val conceivedList: ListenerList? = listenerListOf(PhysicsContactConceivedEvent::class.java)

    private fun listenerListOf(clazz: Class<out Event>): ListenerList? =
        if (busId < 0) null else runCatching { EventListenerHelper.getListenerList(clazz) }.getOrNull()

    fun hasNeedsCollision(): Boolean = needsCollisionList == null || needsCollisionList.getListeners(busId).isNotEmpty()
    fun hasContact(): Boolean = contactList == null || contactList.getListeners(busId).isNotEmpty()
    fun hasConceived(): Boolean = conceivedList == null || conceivedList.getListeners(busId).isNotEmpty()
}

internal class WorldContactEvents(private val level: PhysicsLevel) {
    fun needsCollision(bodyA: PhysicsCollisionObject, bodyB: PhysicsCollisionObject): Boolean {
        if (bodyA.isStatic && bodyB.isStatic) return false
        // One-way masks: terrain uses collideWithGroups=NONE, so a dynamic body
        // still hits it when its own mask contains TERRAIN.
        var result = CollisionRules.masksAllow(
            bodyA.collisionGroup, bodyA.collideWithGroups,
            bodyB.collisionGroup, bodyB.collideWithGroups,
        )
        if (result) {
            val rtA = BodyRuntime.peek(bodyA)
            val rtB = BodyRuntime.peek(bodyB)
            val ownerA = rtA?.owner
            val ownerB = rtB?.owner
            if (ownerA != null && ownerA === ownerB &&
                !CollisionRules.ownerAllows(
                    rtA.collideWithOwnerGroups, bodyB.collisionGroup,
                    rtB.collideWithOwnerGroups, bodyA.collisionGroup,
                )
            ) {
                result = false
            }
        }
        if (!ForgeBusListeners.hasNeedsCollision()) return result
        val event = NeedsCollisionEvent(bodyA, bodyB, result)
        MinecraftForge.EVENT_BUS.post(event)
        return event.shouldCollide
    }

    fun onContactConceived(
        manifoldPointId: Long,
        bodyA: PhysicsCollisionObject,
        bodyB: PhysicsCollisionObject,
    ): Boolean {
        val rtA = BodyRuntime.peek(bodyA)
        val rtB = BodyRuntime.peek(bodyB)
        val wantsA = rtA != null && (rtA.contactListenerMask and BodyRuntimeData.MASK_CONCEIVED) != 0
        val wantsB = rtB != null && (rtB.contactListenerMask and BodyRuntimeData.MASK_CONCEIVED) != 0
        val wantsBus = ForgeBusListeners.hasConceived()
        if (!wantsA && !wantsB && !wantsBus) return true
        val pointA = ManifoldPoint(manifoldPointId, 0)
        val pointB = ManifoldPoint(manifoldPointId, 1)
        if (wantsA) {
            val listA = rtA!!.listeners[PhysicsBodyEvent.ConceivedContact::class]
            if (listA != null && listA.isNotEmpty()) {
                val event = PhysicsBodyEvent.ConceivedContact(bodyA, bodyB, pointA, pointB)
                for (handler in listA) handler(event)
            }
        }
        if (wantsB) {
            val listB = rtB!!.listeners[PhysicsBodyEvent.ConceivedContact::class]
            if (listB != null && listB.isNotEmpty()) {
                val event = PhysicsBodyEvent.ConceivedContact(bodyB, bodyA, pointB, pointA)
                for (handler in listB) handler(event)
            }
        }
        if (wantsBus) {
            MinecraftForge.EVENT_BUS.post(PhysicsContactConceivedEvent(bodyA, bodyB, pointA, pointB, manifoldPointId))
        }
        return true
    }

    fun onContactProcessed(
        space: PhysicsSpace,
        bodyA: PhysicsCollisionObject,
        bodyB: PhysicsCollisionObject,
        manifoldPointId: Long,
    ) {
        val rtA = BodyRuntime.peek(bodyA)
        val rtB = BodyRuntime.peek(bodyB)
        if (!bodyA.isStatic) {
            if (rtA != null) rtA.colliding = true else bodyA.isColliding = true
        }
        if (!bodyB.isStatic) {
            if (rtB != null) rtB.colliding = true else bodyB.isColliding = true
        }
        val wantsA = rtA != null && (rtA.contactListenerMask and BodyRuntimeData.MASK_CONTACT) != 0
        val wantsB = rtB != null && (rtB.contactListenerMask and BodyRuntimeData.MASK_CONTACT) != 0
        val wantsBus = ForgeBusListeners.hasContact()
        if (!wantsA && !wantsB && !wantsBus) return
        val pointA = ManifoldPoint(manifoldPointId, 0)
        val pointB = ManifoldPoint(manifoldPointId, 1)
        val frame = level.tickCount
        val stamp = level.substepStamp
        if (wantsA) {
            val listA = rtA!!.listeners[PhysicsBodyEvent.Contact::class]
            if (listA != null && listA.isNotEmpty()) {
                val snapshot = snapshotContact(space, manifoldPointId, 0, bodyA, bodyB, frame, stamp)
                val event = PhysicsBodyEvent.Contact(bodyA, bodyB, pointA, pointB, snapshot)
                for (handler in listA) handler(event)
            }
        }
        if (wantsB) {
            val listB = rtB!!.listeners[PhysicsBodyEvent.Contact::class]
            if (listB != null && listB.isNotEmpty()) {
                val snapshot = snapshotContact(space, manifoldPointId, 1, bodyB, bodyA, frame, stamp)
                val event = PhysicsBodyEvent.Contact(bodyB, bodyA, pointB, pointA, snapshot)
                for (handler in listB) handler(event)
            }
        }
        if (wantsBus) {
            MinecraftForge.EVENT_BUS.post(PhysicsContactEvent(bodyA, bodyB, pointA, pointB, manifoldPointId))
        }
    }
}

/** Publish committed responses while the phase records and manifolds belong to this substep. */
internal fun PhysicsSpace.publishResolvedContacts(level: PhysicsLevel) {
    val frame = level.tickCount
    val stamp = level.substepStamp
    val preStepMotions = level.activePreStepMotions()
    val scratch9 = level.contactMotionScratch9()
    val phasePairs = (this as? MultiBodySpace)?.publishPhaseContacts(frame, stamp)
    for (manifold in listManifoldIds()) {
        val idA = PersistentManifolds.getBodyAId(manifold)
        val idB = PersistentManifolds.getBodyBId(manifold)
        if (phasePairs != null && contactPair(idA, idB) in phasePairs) continue
        val bodyA = PhysicsCollisionObject.findInstance(idA) ?: continue
        val bodyB = PhysicsCollisionObject.findInstance(idB) ?: continue
        if ((bodyA.isStatic || !bodyA.isActive) && (bodyB.isStatic || !bodyB.isActive)) continue
        val wantsA = bodyA.hasBodyEventListeners<PhysicsBodyEvent.ResolvedContact>()
        val wantsB = bodyB.hasBodyEventListeners<PhysicsBodyEvent.ResolvedContact>()
        if (!wantsA && !wantsB) continue
        for (point in PersistentManifolds.listPointIds(manifold)) {
            dispatchResolvedContactPoint(
                this, point, bodyA, bodyB, wantsA, wantsB, frame, stamp,
                preStepMotions, scratch9,
            )
        }
    }
}

private fun MultiBodySpace.publishPhaseContacts(frame: Long, stamp: SubstepStamp?): Set<Pair<Long, Long>>? {
    val contacts = readPhaseContacts(nativeId()) ?: return null
    val phasePairs = HashSet<Pair<Long, Long>>()
    for (index in contacts.coveredBodyIds.indices step 2) {
        phasePairs.add(contactPair(contacts.coveredBodyIds[index], contacts.coveredBodyIds[index + 1]))
    }
    for (index in contacts.bodyIds.indices step 2) {
        val carrierId = contacts.bodyIds[index]
        val partnerId = contacts.bodyIds[index + 1]
        phasePairs.add(contactPair(carrierId, partnerId))
        val carrier = PhysicsCollisionObject.findInstance(carrierId) ?: continue
        val partner = PhysicsCollisionObject.findInstance(partnerId) ?: continue
        carrier.isColliding = true
        partner.isColliding = true
        val wantsCarrier = carrier.hasBodyEventListeners<PhysicsBodyEvent.ResolvedContact>()
        val wantsPartner = partner.hasBodyEventListeners<PhysicsBodyEvent.ResolvedContact>()
        if (!wantsCarrier && !wantsPartner) continue
        val start = (index / 2) * NativePhaseContacts.VALUES_PER_POINT
        val carrierPoint = contacts.pointVector(start)
        val partnerPoint = contacts.pointVector(start + 3)
        val normal = contacts.pointVector(start + 6)
        val impulse = contacts.pointVector(start + 9)
        val normalImpulse = contacts.values[start + 12].toFloat()
        val closingSpeed = contacts.values[start + 13]
        if (wantsCarrier) {
            val snapshot = ContactSnapshot(carrierPoint, normal, impulse, closingSpeed, normalImpulse,
                carrier.bodyId, partner.bodyId, frame, stamp)
            carrier.triggerBodyEvent(PhysicsBodyEvent.ResolvedContact(carrier, partner, snapshot, partnerPoint))
        }
        if (wantsPartner) {
            val snapshot = ContactSnapshot(partnerPoint, normal.scale(-1.0), impulse.scale(-1.0),
                closingSpeed, normalImpulse, partner.bodyId, carrier.bodyId, frame, stamp)
            partner.triggerBodyEvent(PhysicsBodyEvent.ResolvedContact(partner, carrier, snapshot, carrierPoint))
        }
    }
    return phasePairs
}

private fun contactPair(first: Long, second: Long): Pair<Long, Long> =
    if (first < second) first to second else second to first

/** Buffer for the current post-tick. Contact snapshots carry Spark body ids. */
private class NativePhaseContacts(val bodyIds: LongArray, val values: DoubleArray, val coveredBodyIds: LongArray) {
    // Older opt-in native libraries carry only the sampled pairs.
    constructor(bodyIds: LongArray, values: DoubleArray) : this(bodyIds, values, longArrayOf())

    fun pointVector(start: Int) = Vec3(values[start], values[start + 1], values[start + 2])

    companion object {
        const val VALUES_PER_POINT = 14
    }
}

private external fun readPhaseContacts(spaceId: Long): NativePhaseContacts?
