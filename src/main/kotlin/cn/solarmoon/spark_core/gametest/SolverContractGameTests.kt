package cn.solarmoon.spark_core.gametest

import cn.solarmoon.spark_core.SparkCore
import cn.solarmoon.spark_core.event.PhysicsContactConceivedEvent
import cn.solarmoon.spark_core.event.PhysicsContactEvent
import cn.solarmoon.spark_core.physics.body.*
import cn.solarmoon.spark_core.physics.level.PhysicsLevel
import cn.solarmoon.spark_core.physics.level.SolverIterationRequests
import cn.solarmoon.spark_core.physics.level.SubstepStamp
import com.jme3.bullet.SolverMode
import com.jme3.bullet.collision.ContactPointFlag
import com.jme3.bullet.collision.ManifoldPoints
import com.jme3.bullet.objects.PhysicsRigidBody
import com.jme3.bullet.collision.shapes.BoxCollisionShape
import com.jme3.math.Vector3f
import net.minecraft.gametest.framework.GameTest
import net.minecraft.gametest.framework.GameTestHelper
import net.minecraftforge.common.MinecraftForge
import net.minecraftforge.eventbus.api.SubscribeEvent
import net.minecraftforge.gametest.GameTestHolder
import net.minecraftforge.gametest.PrefixGameTestTemplate
import java.util.concurrent.ConcurrentLinkedQueue
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.atomic.AtomicReference

/** Isolated levels are manually stepped once per phase; no other GameTest can alter their solver requests. */
@GameTestHolder(SparkCore.MOD_ID)
@PrefixGameTestTemplate(false)
object SolverContractGameTests {
    private data class Sample(val tick: Long, val dt: Float, val iterations: Int, val stamp: SubstepStamp?,
                              val preStamp: SubstepStamp?)

    @JvmStatic
    @GameTest(template = "empty", timeoutTicks = 200)
    fun subdivisionsKeepTimeAndReapplyForces(helper: GameTestHelper) {
        val physics = PhysicsLevel("solver-contract-test", helper.level)
        val owner = Any()
        val samples = ConcurrentLinkedQueue<Sample>()
        val removed = AtomicBoolean()
        val closed = AtomicReference<java.util.concurrent.CompletableFuture<Void>>()
        physics.start()
        helper.startSequence()
            .thenWaitUntil { helper.assertTrue(physics.isRunning, "isolated physics level did not start") }
            .thenExecute {
                physics.submitTask("solver contract setup") {
                    val body = PhysicsRigidBody(BoxCollisionShape(.1f), 12f)
                    body.collisionGroup = CollisionGroups.PHYSICS_BODY
                    body.setCollideWithGroups(CollisionGroups.NONE)
                    body.setProtectGravity(true)
                    body.setGravity(Vector3f())
                    body.setSleepingThresholds(0f, 0f)
                    var preStamp: SubstepStamp? = null
                    body.onPrePhysicsTick {
                        preStamp = physics.substepStamp
                        body.applyCentralForce(Vector3f(120f, 0f, 0f))
                    }
                    body.onPostPhysicsTick {
                        samples += Sample(physics.tickCount, physics.stepSeconds, physics.world.solverInfo.numIterations(),
                            physics.substepStamp, preStamp)
                    }
                    physics.addBody(body)
                    physics.addShutdownParticipant {
                        physics.removeBody(body)
                        removed.set(!body.isInWorld)
                    }
                    physics.solverSubsteps.request(owner, 2)
                    physics.solverIterations.request(owner, 60)
                }
                physics.requestStep()
            }
            .thenWaitUntil { helper.assertTrue(physics.latestFrame.tick >= 3, "first frame has not completed") }
            .thenExecute {
                checkFrame(helper, physics, samples.toList(), 2, 60, .5)
                samples.clear()
                physics.solverSubsteps.request(owner, 4)
                physics.solverIterations.request(owner, 120)
                physics.requestStep()
            }
            .thenWaitUntil { helper.assertTrue(physics.latestFrame.tick >= 6, "second frame has not completed") }
            .thenExecute {
                checkFrame(helper, physics, samples.toList(), 4, 120, 1.0)
                samples.clear()
                physics.solverSubsteps.release(owner)
                physics.solverIterations.release(owner)
                physics.requestStep()
            }
            .thenWaitUntil { helper.assertTrue(physics.latestFrame.tick >= 9, "default frame has not completed") }
            .thenExecute {
                checkFrame(helper, physics, samples.toList(), 1, SolverIterationRequests.DEFAULT, 1.5)
                // A live request must also be removed by Level shutdown itself.
                physics.solverSubsteps.request(owner, 8)
                physics.solverIterations.request(owner, 200)
                closed.set(physics.closeAsync())
            }
            .thenWaitUntil { helper.assertTrue(closed.get()?.isDone == true, "isolated level did not close") }
            .thenExecute {
                closed.get().join()
                helper.assertTrue(removed.get(), "shutdown participant did not remove body on the physics thread")
                helper.assertTrue(physics.solverSubsteps.current == 1 && physics.solverIterations.current == 10,
                    "Level close retained solver requests")
            }
            .thenSucceed()
    }

    private fun checkFrame(helper: GameTestHelper, physics: PhysicsLevel, samples: List<Sample>, n: Int, iterations: Int, vx: Double) {
        helper.assertTrue(samples.size == 3 * n, "expected ${3 * n} callbacks, got ${samples.size}")
        helper.assertTrue(samples.groupBy { it.tick }.values.all { it.size == n } && samples.map { it.tick }.distinct().size == 3,
            "tickCount must advance once per 60 Hz base step: $samples")
        helper.assertTrue(samples.all { kotlin.math.abs(it.dt - 1f / 60f / n) < 1e-8f && it.iterations == iterations },
            "callback dt or world iterations incorrect: $samples")
        helper.assertTrue(samples.all { it.stamp != null && it.stamp == it.preStamp &&
            it.stamp.baseStep == it.tick && it.stamp.subdivisions == n && it.stamp.dtSeconds == it.dt.toDouble() },
            "Pre/Post did not share the solve's exact stamp: $samples")
        helper.assertTrue(samples.mapNotNull { it.stamp?.substep }.distinct().size == samples.size,
            "subdivisions repeated an identity")
        helper.assertTrue(samples.groupBy { it.tick }.values.all { group ->
            group.mapNotNull { it.stamp?.subdivision } == (0 until n).toList()
        }, "subdivision indices must follow the actual native update order")
        helper.assertTrue(samples.zipWithNext().all { (a, b) ->
            kotlin.math.abs(a.stamp!!.completedSeconds - b.stamp!!.simulationSeconds) < 1e-12
        }, "native simulation clock lost or duplicated time")
        helper.assertTrue(kotlin.math.abs(samples.sumOf { it.dt.toDouble() } - .05) < 1e-7, "subdivisions changed simulation time")
        helper.assertTrue(physics.latestFrame.metrics.substepCount == 3 * n, "metrics must count actual Bullet updates")
        val frame = physics.latestFrame.bodies.values.single()
        helper.assertTrue(kotlin.math.abs(frame.linearVelocity.x - vx) < .0001,
            "constant force was not reapplied each native update: ${frame.linearVelocity.x}, expected $vx")
    }

    private class ContactProbe(private val physics: PhysicsLevel) {
        var plate: PhysicsRigidBody? = null
        var conceived = 0
        var processed = 0
        var conceivedStamp: SubstepStamp? = null
        var processedStamp: SubstepStamp? = null

        private fun configure(a: com.jme3.bullet.collision.PhysicsCollisionObject,
                              b: com.jme3.bullet.collision.PhysicsCollisionObject, point: Long) {
            if (a !== plate && b !== plate) return
            val sign = if (a === plate) 1f else -1f
            ManifoldPoints.setCombinedFriction(point, 1f)
            ManifoldPoints.setLateralFrictionDir1(point, Vector3f(0f, 0f, 1f))
            ManifoldPoints.setLateralFrictionDir2(point, Vector3f(1f, 0f, 0f))
            ManifoldPoints.setContactMotion1(point, 0f)
            ManifoldPoints.setContactMotion2(point, .5f * sign)
            ManifoldPoints.setFlags(point, ManifoldPoints.getFlags(point) or ContactPointFlag.LATERAL_FRICTION)
        }

        @SubscribeEvent fun conceived(event: PhysicsContactConceivedEvent) {
            if (event.bodyA !== plate && event.bodyB !== plate) return
            conceived++
            if (conceivedStamp == null) conceivedStamp = physics.substepStamp
            configure(event.bodyA, event.bodyB, event.pointA.nativePointId())
        }

        @SubscribeEvent fun processed(event: PhysicsContactEvent) {
            if (event.bodyA !== plate && event.bodyB !== plate) return
            processed++
            if (processedStamp == null) processedStamp = physics.substepStamp
            configure(event.bodyA, event.bodyB, event.pointA.nativePointId())
        }
    }

    @JvmStatic
    @GameTest(template = "empty", timeoutTicks = 200)
    fun firstContactUsesProductionSecondTangentAndResolvedImpulse(helper: GameTestHelper) {
        val physics = PhysicsLevel("contact-contract-test", helper.level)
        val probe = ContactProbe(physics)
        val first = AtomicReference<PhysicsBodyEvent.ResolvedContact>()
        val opposite = AtomicReference<PhysicsBodyEvent.ResolvedContact>()
        val resolved = AtomicInteger()
        val firstVelocity = AtomicReference<Float>()
        val firstPostStamp = AtomicReference<SubstepStamp>()
        val closed = AtomicReference<java.util.concurrent.CompletableFuture<Void>>()
        MinecraftForge.EVENT_BUS.register(probe)
        physics.start()
        helper.startSequence()
            .thenWaitUntil { helper.assertTrue(physics.isRunning, "contact physics level did not start") }
            .thenExecute {
                physics.submitTask("contact contract setup") {
                    helper.assertTrue(physics.world.solverInfo.mode() and SolverMode.Use2Directions != 0,
                        "production world omitted second friction direction")
                    val floor = PhysicsRigidBody(BoxCollisionShape(Vector3f(10f, .5f, 10f)), 0f)
                    floor.setPhysicsLocation(Vector3f(0f, -.5f, 0f))
                    floor.collisionGroup = CollisionGroups.TERRAIN
                    floor.setCollideWithGroups(CollisionGroups.NONE)
                    val plate = PhysicsRigidBody(BoxCollisionShape(Vector3f(.5f, .1f, .5f)), 20f)
                    plate.setPhysicsLocation(Vector3f(0f, .1f, 0f))
                    plate.collisionGroup = CollisionGroups.PHYSICS_BODY
                    plate.setCollideWithGroups(CollisionGroups.TERRAIN)
                    plate.setSleepingThresholds(0f, 0f)
                    probe.plate = plate
                    plate.onResolvedContact {
                        resolved.incrementAndGet()
                        if (it.snapshot.normalImpulse > 0f) first.compareAndSet(null, it)
                    }
                    floor.onResolvedContact {
                        if (it.snapshot.normalImpulse > 0f) opposite.compareAndSet(null, it)
                    }
                    plate.onPostPhysicsTick {
                        firstVelocity.compareAndSet(null, plate.getLinearVelocity(null).x)
                        physics.substepStamp?.let { firstPostStamp.compareAndSet(null, it) }
                    }
                    physics.addBody(floor)
                    physics.addBody(plate)
                }
                physics.requestStep()
            }
            .thenWaitUntil { helper.assertTrue(physics.latestFrame.tick >= 3, "contact frame has not completed") }
            .thenExecute {
                try {
                    helper.assertTrue(probe.conceived > 0 && probe.processed > 0, "both contact event paths must fire")
                    helper.assertTrue((firstVelocity.get() ?: 0f) > .01f, "first solve ignored conceived target")
                    val firstContact = first.get()
                    val oppositeContact = opposite.get()
                    helper.assertTrue(firstContact != null && oppositeContact != null && resolved.get() > 0,
                        "resolved contacts missing")
                    val a = firstContact.snapshot
                    val b = oppositeContact.snapshot
                    helper.assertTrue(firstContact.otherPoint == b.point && oppositeContact.otherPoint == a.point,
                        "Resolved contact witnesses were not reciprocal: $firstContact $oppositeContact")
                    helper.assertTrue(a.selfId == b.otherId && a.otherId == b.selfId, "contact body identities reversed incorrectly")
                    helper.assertTrue(a.substepStamp != null && a.substepStamp == b.substepStamp &&
                        a.substepStamp == probe.conceivedStamp && a.substepStamp == firstPostStamp.get(),
                        "conceived/resolved/opposite/Post snapshots did not share one native solve: $a $b")
                    helper.assertTrue(probe.processedStamp != null && a.physicsFrame == a.substepStamp!!.baseStep,
                        "legacy contact frame or processed stamp missing")
                    helper.assertTrue(a.normal.add(b.normal).length() < 1e-6 && a.impulse.add(b.impulse).length() < 1e-5,
                        "A/B reactions must be equal and opposite")
                    helper.assertTrue(a.normal.y > .9 && a.impulse.x > 0.0 && a.normalImpulse > 0f,
                        "resolved snapshot missed current normal/tangential impulse: $a")
                } finally {
                    MinecraftForge.EVENT_BUS.unregister(probe)
                    closed.set(physics.closeAsync())
                }
            }
            .thenWaitUntil { helper.assertTrue(closed.get()?.isDone == true, "contact world did not close") }
            .thenExecute { closed.get().join() }
            .thenSucceed()
    }
}
