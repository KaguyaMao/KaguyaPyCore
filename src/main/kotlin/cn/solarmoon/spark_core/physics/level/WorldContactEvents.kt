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

internal class WorldContactEvents(private val level: PhysicsLevel) {
    fun needsCollision(bodyA: PhysicsCollisionObject, bodyB: PhysicsCollisionObject): Boolean {
        if (bodyA.isStatic && bodyB.isStatic) return false
        // One-way masks: terrain uses collideWithGroups=NONE, so a dynamic body
        // still hits it when its own mask contains TERRAIN.
        var result = CollisionRules.masksAllow(
            bodyA.collisionGroup, bodyA.collideWithGroups,
            bodyB.collisionGroup, bodyB.collideWithGroups,
        )
        val ownerA = bodyA.owner
        val ownerB = bodyB.owner
        if (result && ownerA != null && ownerA === ownerB &&
            !CollisionRules.ownerAllows(
                bodyA.collideWithOwnerGroups, bodyB.collisionGroup,
                bodyB.collideWithOwnerGroups, bodyA.collisionGroup,
            )
        ) {
            result = false
        }
        val event = NeedsCollisionEvent(bodyA, bodyB, result)
        MinecraftForge.EVENT_BUS.post(event)
        return event.shouldCollide
    }

    fun onContactConceived(
        manifoldPointId: Long,
        bodyA: PhysicsCollisionObject,
        bodyB: PhysicsCollisionObject,
    ): Boolean {
        // Bullet calls this from btManifoldResult::addContactPoint BEFORE the
        // point enters the manifold, so a brand-new contact can be configured
        // for the same substep's solver. onContactProcessed only sees points
        // that already existed on the previous refresh.
        acceptConceivedContact(bodyA, bodyB, manifoldPointId)
        return true
    }

    fun onContactProcessed(
        space: PhysicsSpace,
        bodyA: PhysicsCollisionObject,
        bodyB: PhysicsCollisionObject,
        manifoldPointId: Long,
    ) {
        val pointA = ManifoldPoint(manifoldPointId, 0)
        val pointB = ManifoldPoint(manifoldPointId, 1)
        bodyA.isColliding = true
        bodyB.isColliding = true
        val frame = level.tickCount
        val stamp = level.substepStamp
        if (bodyA.hasBodyEventListeners<PhysicsBodyEvent.Contact>()) {
            val snapshot = snapshotContact(space, manifoldPointId, 0, bodyA, bodyB, frame, stamp)
            bodyA.triggerBodyEvent(PhysicsBodyEvent.Contact(bodyA, bodyB, pointA, pointB, snapshot))
        }
        if (bodyB.hasBodyEventListeners<PhysicsBodyEvent.Contact>()) {
            val snapshot = snapshotContact(space, manifoldPointId, 1, bodyB, bodyA, frame, stamp)
            bodyB.triggerBodyEvent(PhysicsBodyEvent.Contact(bodyB, bodyA, pointB, pointA, snapshot))
        }
        MinecraftForge.EVENT_BUS.post(PhysicsContactEvent(bodyA, bodyB, pointA, pointB, manifoldPointId))
    }

    /**
     * First-chance hook for a contact point that is about to be created.
     *
     * Runs before the point is added to the manifold, so a tangential target
     * configured here applies to the same substep's solver instead of waiting
     * for the next refresh. The point already carries its normal, local
     * positions and part indices at this stage.
     *
     * Listeners must not reject the contact by returning false: filtering here
     * would silently remove collision response that `needsCollision` already
     * approved.
     */
    private fun acceptConceivedContact(
        bodyA: PhysicsCollisionObject,
        bodyB: PhysicsCollisionObject,
        manifoldPointId: Long,
    ) {
        val pointA = ManifoldPoint(manifoldPointId, 0)
        val pointB = ManifoldPoint(manifoldPointId, 1)
        bodyA.triggerBodyEvent(PhysicsBodyEvent.ConceivedContact(bodyA, bodyB, pointA, pointB))
        bodyB.triggerBodyEvent(PhysicsBodyEvent.ConceivedContact(bodyB, bodyA, pointB, pointA))
        MinecraftForge.EVENT_BUS.post(PhysicsContactConceivedEvent(bodyA, bodyB, pointA, pointB, manifoldPointId))
    }
}

/** Publish committed responses while the phase records and manifolds belong to this substep. */
internal fun PhysicsSpace.publishResolvedContacts(level: PhysicsLevel) {
    val frame = level.tickCount
    val stamp = level.substepStamp
    val phasePairs = (this as? MultiBodySpace)?.publishPhaseContacts(frame, stamp)
    for (manifold in listManifoldIds()) {
        val idA = PersistentManifolds.getBodyAId(manifold)
        val idB = PersistentManifolds.getBodyBId(manifold)
        if (phasePairs != null && contactPair(idA, idB) in phasePairs) continue
        val bodyA = PhysicsCollisionObject.findInstance(idA) ?: continue
        val bodyB = PhysicsCollisionObject.findInstance(idB) ?: continue
        val wantsA = bodyA.hasBodyEventListeners<PhysicsBodyEvent.ResolvedContact>()
        val wantsB = bodyB.hasBodyEventListeners<PhysicsBodyEvent.ResolvedContact>()
        if (!wantsA && !wantsB) continue
        for (point in PersistentManifolds.listPointIds(manifold)) {
            if (wantsA) {
                val snapshot = snapshotContact(this, point, 0, bodyA, bodyB, frame, stamp)
                bodyA.triggerBodyEvent(PhysicsBodyEvent.ResolvedContact(bodyA, bodyB, snapshot))
            }
            if (wantsB) {
                val snapshot = snapshotContact(this, point, 1, bodyB, bodyA, frame, stamp)
                bodyB.triggerBodyEvent(PhysicsBodyEvent.ResolvedContact(bodyB, bodyA, snapshot))
            }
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
        val normal = contacts.pointVector(start + 6)
        val impulse = contacts.pointVector(start + 9)
        val normalImpulse = contacts.values[start + 12].toFloat()
        val closingSpeed = contacts.values[start + 13]
        if (wantsCarrier) {
            val snapshot = ContactSnapshot(contacts.pointVector(start), normal, impulse, closingSpeed, normalImpulse,
                carrier.bodyId, partner.bodyId, frame, stamp)
            carrier.triggerBodyEvent(PhysicsBodyEvent.ResolvedContact(carrier, partner, snapshot))
        }
        if (wantsPartner) {
            val snapshot = ContactSnapshot(contacts.pointVector(start + 3), normal.scale(-1.0), impulse.scale(-1.0),
                closingSpeed, normalImpulse, partner.bodyId, carrier.bodyId, frame, stamp)
            partner.triggerBodyEvent(PhysicsBodyEvent.ResolvedContact(partner, carrier, snapshot))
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
