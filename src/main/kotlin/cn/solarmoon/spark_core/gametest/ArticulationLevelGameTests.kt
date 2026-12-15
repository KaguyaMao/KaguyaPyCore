package cn.solarmoon.spark_core.gametest

import cn.solarmoon.spark_core.physics.SparkPhysics
import cn.solarmoon.spark_core.physics.articulation.ExactBoxShape
import cn.solarmoon.spark_core.physics.articulation.MaterialSpanShape
import cn.solarmoon.spark_core.physics.articulation.MultiBodyAttachment
import cn.solarmoon.spark_core.physics.articulation.MultiBodyDefinition
import cn.solarmoon.spark_core.physics.articulation.MultiBodyInitialState
import cn.solarmoon.spark_core.physics.articulation.MultiBodyQueries
import cn.solarmoon.spark_core.physics.articulation.Rotation3d
import cn.solarmoon.spark_core.physics.articulation.Vector3d
import cn.solarmoon.spark_core.physics.body.CollisionGroups
import cn.solarmoon.spark_core.physics.body.ContactSnapshot
import cn.solarmoon.spark_core.physics.body.PhysicsBodyEvent
import cn.solarmoon.spark_core.physics.body.bodyId
import cn.solarmoon.spark_core.physics.body.onResolvedContact
import cn.solarmoon.spark_core.physics.level.PhysicsLevel
import cn.solarmoon.spark_core.physics.level.SubstepStamp
import cn.solarmoon.spark_core.util.PPhase
import cn.solarmoon.spark_core.util.Subscription
import com.jme3.bullet.MultiBody
import com.jme3.bullet.MultiBodySpace
import com.jme3.bullet.PhysicsSpace
import com.jme3.bullet.PhysicsTickListener
import com.jme3.bullet.collision.ManifoldPoints
import com.jme3.bullet.collision.PhysicsCollisionObject
import com.jme3.bullet.collision.PersistentManifolds
import com.jme3.bullet.collision.shapes.EmptyShape
import com.jme3.bullet.objects.MultiBodyCollider
import com.jme3.bullet.objects.PhysicsRigidBody
import com.jme3.math.Vector3f
import com.simsilica.mathd.Quatd
import com.simsilica.mathd.Vec3d
import net.minecraft.core.BlockPos
import net.minecraft.gametest.framework.GameTest
import net.minecraft.gametest.framework.GameTestHelper
import net.minecraft.world.phys.Vec3
import net.minecraftforge.gametest.GameTestHolder
import net.minecraftforge.gametest.PrefixGameTestTemplate
import java.util.concurrent.CompletableFuture
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

@GameTestHolder("spark_core_articulation")
@PrefixGameTestTemplate(false)
object ArticulationLevelGameTests {
    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_terrain", timeoutTicks = 240)
    fun minecraftTerrainSharesTheArticulatedLevel(helper: GameTestHelper) {
        PhysicsGameTests.asyncTerrainCollision(helper)
    }

    @JvmStatic
    @GameTest(
        template = "empty",
        batch = "articulation_terrain_geometry",
        timeoutTicks = TerrainCacheGameTests.BORDER_TEST_TIMEOUT_TICKS,
    )
    fun doubleTerrainRetainsSubBlockGeometryAfterEdits(helper: GameTestHelper) {
        TerrainCacheGameTests.doublePrecisionPartialTerrainSurvivesCrossSectionEditsAndRelease(helper)
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_snapshot", timeoutTicks = 160)
    fun publishesCommittedDoubleMotionOnTheLevelWorker(helper: GameTestHelper) {
        val physics = SparkPhysics.get(helper.level)
        val origin = helper.absolutePos(BlockPos.ZERO)
        val installed = physics.submitTask("admit a rotating tree and a rigid control", PPhase.FRAME_PRE) {
            val space = physics.physicsSpace() as MultiBodySpace
            val material = MultiBodyDefinition.Material(2.0, Vector3d(1.0, 1.0, 1.0))
            val joint = MultiBodyDefinition.Link(
                material, MultiBodyDefinition.Joint.REVOLUTE, -1, Rotation3d.IDENTITY,
                Vector3d(0.0, 1.0, 0.0), Vector3d(.4, 0.0, 0.0), Vector3d(.2, 0.0, 0.0), true,
            )
            val tree = MultiBodyDefinition(material, false, false, listOf(joint)).create(0.0, 0.0)
            val preciseX = origin.x + .25 + Math.scalb(1.0, -32)
            MultiBodyInitialState.initialize(
                tree, Vector3d(preciseX, origin.y + 8.0, origin.z + .5), Rotation3d.IDENTITY,
                Vector3d(.125, 0.0, .03125), Vector3d(.06, .09, .125), doubleArrayOf(.2), doubleArrayOf(.4),
            )
            val base = tree.addBaseCollider(EmptyShape(false))
            tree.getLink(0).addCollider(EmptyShape(false))
            space.addMultiBody(tree)
            val control = PhysicsRigidBody(EmptyShape(false), 2f)
            control.setPhysicsLocationDp(Vec3d(preciseX + 1, origin.y + 8.0, origin.z + .5))
            control.setDamping(0f, 0f)
            physics.addBody(control).join()
            MotionFixture(tree, control, base)
        }
        val observed = CompletableFuture<Unit>()
        helper.startSequence()
            .thenWaitUntil {
                helper.assertTrue(installed.isDone, "The mixed motion fixture was admitted")
            }
            .thenWaitUntil {
                val (_, control, base) = installed.join()
                helper.assertTrue(physics.latestFrame.bodies.containsKey(base) &&
                    physics.latestFrame.bodies.containsKey(control), "A motion frame was published")
            }
            .thenExecute {
                val (tree, control) = installed.join()
                physics.submitTask("compare the committed frame with live double state", PPhase.FRAME_PRE) {
                    observed.completeWith {
                        val space = physics.physicsSpace() as MultiBodySpace
                        try {
                            checkMotionFrame(physics, space, tree, control)
                        } finally {
                            space.removeMultiBody(tree)
                            physics.removeBody(control).join()
                        }
                    }
                }.exceptionally {
                    observed.completeExceptionally(it)
                    Unit
                }
            }
            .thenWaitUntil { helper.assertTrue(observed.isDone, "The frame and live state were compared") }
            .thenExecute { observed.join() }
            .thenSucceed()
    }

    private data class MotionFixture(val tree: MultiBody, val control: PhysicsRigidBody, val base: MultiBodyCollider)

    private fun checkMotionFrame(physics: PhysicsLevel, space: MultiBodySpace, tree: MultiBody, control: PhysicsRigidBody) {
        val frame = physics.latestFrame
        check(frame.tick == physics.tickCount && frame.epoch == physics.substepStamp?.epoch)
        val errors = mutableListOf<String>()

        fun compare(body: PhysicsCollisionObject, position: Vector3d, velocity: Vector3d, angular: Vector3d) {
            val captured = frame.bodies.getValue(body)
            fun difference(actual: net.minecraft.world.phys.Vec3, expected: Vector3d): Double =
                Vector3d(actual.x, actual.y, actual.z).subtract(expected).length()

            val dx = difference(captured.position, position)
            val dv = difference(captured.linearVelocity, velocity)
            val dw = difference(captured.angularVelocity, angular)
            if (dx > 1e-12 || dv > 1e-12 || dw > 1e-12) {
                errors += "${body.javaClass.simpleName}: position=$dx m linear=$dv m/s angular=$dw rad/s"
            }
        }

        MultiBodyQueries(space, tree).use { query ->
            for (collider in tree.listColliders()) {
                val point = query.point(MultiBodyQueries.Point(collider.linkIndex(), Vector3d.ZERO))
                compare(collider, point.position(), point.velocity(), point.angularVelocity())
            }
        }
        fun vector(value: Vec3d) = Vector3d(value.x, value.y, value.z)
        compare(control, vector(control.getPhysicsLocationDp(null)), vector(control.getLinearVelocityDp(null)),
            vector(control.getAngularVelocityDp(null)))
        check(errors.isEmpty()) { errors.joinToString("\n") }
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_lifecycle", timeoutTicks = 160)
    fun mixedOwnersStepAndRebuildOnTheLevelWorker(helper: GameTestHelper) {
        val physics = SparkPhysics.get(helper.level)
        val floor = helper.absolutePos(BlockPos.ZERO)
        val mixedStep = CompletableFuture<Unit>()
        val rebuilt = CompletableFuture<Unit>()
        val resumed = CompletableFuture<Unit>()
        val retired = CompletableFuture<Unit>()
        val installed = physics.submitTask("admit multibody and ordinary rigid owner", PPhase.FRAME_PRE) {
            val space = physics.physicsSpace() as MultiBodySpace
            val base = Vector3d(floor.x + .25, floor.y + 8.0, floor.z + .25)
            val mass = MultiBodyDefinition.Material(2.0, Vector3d(1.0, 1.0, 1.0))
            val slider = MultiBodyDefinition.Link(mass, MultiBodyDefinition.Joint.PRISMATIC, -1,
                Rotation3d.IDENTITY, Vector3d(0.0, 1.0, 0.0), Vector3d.ZERO, Vector3d.ZERO, true)
            val tree = MultiBodyDefinition(mass, true, false, listOf(slider)).create(0.0, 0.0)
            MultiBodyInitialState.initialize(tree, base, Rotation3d.IDENTITY, Vector3d.ZERO,
                Vector3d.ZERO, doubleArrayOf(0.0), doubleArrayOf(0.0))
            val box = PhysicsRigidBody(EmptyShape(false), 2f)
            box.setPhysicsLocationDp(Vec3d(base.x() + 1, base.y(), base.z()))
            box.setDamping(0f, 0f)
            physics.addBody(box)
            val collider = tree.getLink(0).addCollider(EmptyShape(false))
            space.addMultiBody(tree)
            val before = MultiBodyQueries(space, tree)
            val point = MultiBodyQueries.Point(0, Vector3d.ZERO)
            val oldEpoch = physics.substepStamp?.epoch ?: 0
            physics.addPostStepListener {
                if (!mixedStep.isDone) {
                    mixedStep.completeWith {
                        val stamp = requireNotNull(physics.substepStamp)
                        val dt = 1.0 / 60
                        check(stamp.subdivisions == 1 && stamp.dtSeconds == dt && stamp.epoch == oldEpoch)
                        check(space.solverInfo.numIterations() == 20)
                        val expectedVelocity = space.getGravity(null).y * dt
                        val actual = before.point(point)
                        check(abs(actual.velocity().y() - expectedVelocity) < 1e-12)
                        check(abs(box.getLinearVelocityDp(null).y - expectedVelocity) < 1e-12)
                        check(abs(actual.position().y() - base.y() - dt * expectedVelocity) < 1e-12)
                        check(physics.physicsSpace() === space)
                    }
                }
            }
            val rebuild = physics.addPhysicsSpaceRebuildParticipant({}, { replacement ->
                rebuilt.completeWith {
                    check(replacement is MultiBodySpace && replacement !== space)
                    check(replacement.multiBodyList.contains(tree) && replacement.contains(box))
                    check(replacement.contains(collider))
                    val stale = runCatching { before.point(point) }.exceptionOrNull()
                    check(stale is IllegalStateException)
                    MultiBodyQueries(replacement, tree).use { rebound ->
                        check(rebound.point(point).velocity().y() < 0)
                    }
                    val interrupted = requireNotNull(physics.substepStamp)
                    observeStep(physics, resumed) {
                        val stamp = requireNotNull(physics.substepStamp)
                        check(stamp.epoch == interrupted.epoch + 1 && stamp.substep == interrupted.substep + 1)
                        check(stamp.simulationSeconds == interrupted.simulationSeconds) {
                            "Pre-tick rejection consumed simulation time: interrupted=$interrupted resumed=$stamp"
                        }
                    }
                }
            })
            Triple(tree, box, rebuild)
        }
        helper.startSequence()
            .thenWaitUntil { helper.assertTrue(installed.isDone && mixedStep.isDone, "Mixed world has advanced") }
            .thenExecute {
                installed.join()
                mixedStep.join()
                physics.submitTask("exercise normal pre-step recovery", PPhase.FRAME_PRE) {
                    requestRecovery(physics.physicsSpace())
                }.exceptionally {
                    rebuilt.completeExceptionally(it)
                    Unit
                }
            }
            .thenWaitUntil { helper.assertTrue(rebuilt.isDone, "Replacement world has readmitted the owners") }
            .thenExecute { rebuilt.join() }
            .thenWaitUntil {
                helper.assertTrue(resumed.isDone && physics.latestFrame.epoch > 0, "Replacement world has completed a step")
            }
            .thenExecute {
                resumed.join()
                physics.submitTask("remove both admitted owners", PPhase.FRAME_PRE) {
                    retired.completeWith {
                        val (tree, body, rebuild) = installed.join()
                        val space = physics.physicsSpace() as MultiBodySpace
                        check((physics.substepStamp?.epoch ?: 0) > 0) {
                            "Removal observed a step stamp from the original world"
                        }
                        rebuild.dispose()
                        space.removeMultiBody(tree)
                        physics.removeBody(body)
                        check(!space.multiBodyList.contains(tree) && !space.contains(body))
                    }
                }.exceptionally {
                    retired.completeExceptionally(it)
                    Unit
                }
            }
            .thenWaitUntil { helper.assertTrue(retired.isDone, "Mixed owners have retired") }
            .thenExecute { retired.join() }
            .thenSucceed()
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_loaded_owners", timeoutTicks = 160)
    fun loadedMaterialsSurviveIndependentRetirementAndRebuild(helper: GameTestHelper) {
        val physics = SparkPhysics.get(helper.level)
        val origin = helper.absolutePos(BlockPos.ZERO)
        val bothLoaded = CompletableFuture<Unit>()
        val remainingLoaded = CompletableFuture<Unit>()
        val reboundLoaded = CompletableFuture<Unit>()
        val installed = physics.submitTask("admit two loaded material owners", PPhase.FRAME_PRE) {
            val space = physics.physicsSpace() as MultiBodySpace
            val surface = origin.y + 8.0
            val support = PhysicsRigidBody(ExactBoxShape(Vector3d(3.0, .25, .5)), 0f)
            support.setPhysicsLocationDp(Vec3d(origin.x + .5, surface - .25, origin.z + .5))
            support.collisionGroup = CollisionGroups.TERRAIN
            support.setCollideWithGroups(CollisionGroups.TRACK_LINK)
            support.friction = 0f
            physics.addBody(support).join()

            val first = LoadedMaterial(space, Vector3d(origin.x - .5, surface, origin.z + .5), 2.0)
            val second = LoadedMaterial(space, Vector3d(origin.x + 1.5, surface, origin.z + .5), 3.0)
            val epoch = physics.latestFrame.epoch
            observeStep(physics, bothLoaded) {
                check(physics.substepStamp?.epoch == epoch)
                first.checkLoad(space, support)
                second.checkLoad(space, support)
            }
            val rebuild = physics.addPhysicsSpaceRebuildParticipant(
                beforeDestroy = {
                    check(!space.multiBodyList.contains(first.tree) && space.multiBodyList.contains(second.tree))
                },
                afterRebuild = { replacement ->
                    try {
                        check(replacement is MultiBodySpace && replacement !== space)
                        check(replacement.contains(support) && replacement.contains(second.collider))
                        check(!replacement.multiBodyList.contains(first.tree))
                        second.rebind(replacement)
                        observeStep(physics, reboundLoaded) {
                            check(physics.substepStamp?.epoch == epoch + 1)
                            second.checkLoad(replacement, support)
                        }
                    } catch (failure: Throwable) {
                        reboundLoaded.completeExceptionally(failure)
                        throw failure
                    }
                },
            )
            LoadedOwners(first, second, support, rebuild, epoch)
        }
        val removed = CompletableFuture<Unit>()
        helper.startSequence()
            .thenWaitUntil {
                helper.assertTrue(installed.isCompletedExceptionally || bothLoaded.isDone, "Both material owners advanced")
            }
            .thenExecute {
                val owners = installed.join()
                bothLoaded.join()
                physics.submitTask("retire only the first material owner", PPhase.FRAME_PRE) {
                    val space = physics.physicsSpace() as MultiBodySpace
                    val otherShape = owners.second.collider.collisionShape
                    space.removeMultiBody(owners.first.tree)
                    owners.first.checkRetired()
                    check(space.contains(owners.second.collider) && owners.second.collider.collisionShape === otherShape)
                    observeStep(physics, remainingLoaded) {
                        check(physics.substepStamp?.epoch == owners.epoch)
                        owners.second.checkLoad(space, owners.support)
                    }
                }.exceptionally {
                    remainingLoaded.completeExceptionally(it)
                    Unit
                }
            }
            .thenWaitUntil { helper.assertTrue(remainingLoaded.isDone, "The second owner continued in the same world") }
            .thenExecute {
                remainingLoaded.join()
                physics.submitTask("rebuild with one loaded material owner", PPhase.FRAME_PRE) {
                    requestRecovery(physics.physicsSpace())
                }.exceptionally {
                    reboundLoaded.completeExceptionally(it)
                    Unit
                }
            }
            .thenWaitUntil { helper.assertTrue(reboundLoaded.isDone, "The replacement world restored material load") }
            .thenExecute {
                reboundLoaded.join()
                val owners = installed.join()
                physics.submitTask("retire the rebound material owner", PPhase.FRAME_PRE) {
                    removed.completeWith {
                        val space = physics.physicsSpace() as MultiBodySpace
                        owners.rebuild.dispose()
                        space.removeMultiBody(owners.second.tree)
                        owners.second.checkRetired()
                        physics.removeBody(owners.support).join()
                    }
                }.exceptionally {
                    removed.completeExceptionally(it)
                    Unit
                }
            }
            .thenWaitUntil { helper.assertTrue(removed.isDone, "Rebound material owner and its support were removed") }
            .thenExecute { removed.join() }
            .thenSucceed()
    }

    private data class LoadedOwners(
        val first: LoadedMaterial,
        val second: LoadedMaterial,
        val support: PhysicsRigidBody,
        val rebuild: Subscription,
        val epoch: Long,
    )

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_material_impact", timeoutTicks = 160)
    fun twoMaterialOwnersExchangeImpulseOnTheLevelWorker(helper: GameTestHelper) {
        verifyMaterialImpact(helper, initialGap = 0.0)
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_deforming_impact", timeoutTicks = 160)
    fun separatedDeformingFoldsPublishEachImpactPatchOnce(helper: GameTestHelper) {
        verifyMaterialImpact(helper, initialGap = .0035, lowerFoldSpeed = .6, upperFoldSpeed = -.36)
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_deforming_impact_loaded", timeoutTicks = 160)
    fun crossingFoldsTransferPressureBetweenTheirContactPatches(helper: GameTestHelper) {
        verifyMaterialImpact(helper, initialGap = .0035, lowerFoldSpeed = .6, upperFoldSpeed = -.36,
            load = FoldImpactLoad(-.006, .006, -12f))
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_perpendicular_impact_loaded", timeoutTicks = 160)
    fun perpendicularFoldsUnloadAtTheirOverlapEdges(helper: GameTestHelper) {
        verifyMaterialImpact(helper, initialGap = .0035, lowerFoldSpeed = .6, upperFoldSpeed = .6,
            load = FoldImpactLoad(.245, .244, -12f, perpendicular = true))
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_bent_pair_impact", timeoutTicks = 160)
    fun opposedBentFoldsPublishCrestImpactAndContinuingPressure(helper: GameTestHelper) {
        verifyMaterialImpact(helper, initialGap = .0035, lowerFoldSpeed = 0.0, upperFoldSpeed = 0.0,
            load = FoldImpactLoad(0.0, 0.0, -12f), bendHeight = .375)
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_moving_crease_impact", timeoutTicks = 160)
    fun opposedMovingFoldsPublishCrestImpactAndContinuingPressure(helper: GameTestHelper) {
        verifyMaterialImpact(helper, initialGap = .0035, lowerFoldSpeed = .6, upperFoldSpeed = .6,
            load = FoldImpactLoad(0.0, 0.0, -12f), bendHeight = .375)
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_offset_crease_impact", timeoutTicks = 160)
    fun offsetMovingFoldsPublishCreaseFaceImpactAndPressure(helper: GameTestHelper) {
        verifyMaterialImpact(helper, initialGap = .0035, lowerFoldSpeed = .4, upperFoldSpeed = .6,
            load = FoldImpactLoad(0.0, 0.0, -12f), bendHeight = .375)
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_offset_crease_release", timeoutTicks = 160)
    fun offsetMovingFoldsPublishOnlyPressureBeforeRelease(helper: GameTestHelper) {
        verifyMaterialImpact(helper, initialGap = .0035, lowerFoldSpeed = .4, upperFoldSpeed = .6,
            load = FoldImpactLoad(0.0, 0.0, -12f), bendHeight = .375, upperReleaseForce = -300f)
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_offset_crease_recontact", timeoutTicks = 160)
    fun releasedFoldsPublishImpactAndPressureOnTheOppositeFace(helper: GameTestHelper) {
        verifyMaterialImpact(helper, initialGap = .0035, lowerFoldSpeed = .4, upperFoldSpeed = .6,
            load = FoldImpactLoad(0.0, 0.0, -12f), bendHeight = .375,
            upperReleaseForce = -300f, recontactForce = -3600f)
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_offset_crease_same_step", timeoutTicks = 160)
    fun foldedSpansPublishReleaseAndTwoImpactsInOneSubstep(helper: GameTestHelper) {
        verifyMaterialImpact(helper, initialGap = .0035, lowerFoldSpeed = .4, upperFoldSpeed = .6,
            load = FoldImpactLoad(0.0, 0.0, -12f), bendHeight = .375,
            upperReleaseForce = -300f, recontactForce = -3600f, recontactStep = 4)
    }

    private data class FoldImpactLoad(
        val lowerCut: Double, val upperCut: Double, val upperForce: Float, val perpendicular: Boolean = false,
    )

    private fun verifyMaterialImpact(
        helper: GameTestHelper, initialGap: Double, lowerFoldSpeed: Double? = null, upperFoldSpeed: Double? = null,
        load: FoldImpactLoad? = null, bendHeight: Double = 0.0, upperReleaseForce: Float = 0f,
        recontactForce: Float? = null, recontactStep: Int = 5,
    ) {
        val physics = SparkPhysics.get(helper.level)
        val origin = helper.absolutePos(BlockPos.ZERO)
        val checked = CompletableFuture<Unit>()
        val continued = CompletableFuture<Unit>()
        val retired = CompletableFuture<Unit>()
        val installed = physics.submitTask("admit two contacting material trees", PPhase.FRAME_PRE) {
            val space = physics.physicsSpace() as MultiBodySpace
            val centre = Vector3d(origin.x + .5, origin.y + 8.0, origin.z + .5)
            val crest = ImpactStrip.halfHeight * sqrt(1 + bendHeight * bendHeight)
            val separation = Vector3d(0.0, 2 * crest + initialGap, 0.0)
            // The upper span admits the lower group through Level's one-way mask.
            val lower = ImpactStrip(space, centre, 1.0, 2.0, .12,
                CollisionGroups.TRACK_LINK, CollisionGroups.NONE, lowerFoldSpeed, load?.lowerCut ?: 0.0,
                outerHeight = -bendHeight)
            val upperRotation = if (load?.perpendicular == true) {
                Rotation3d.axisAngle(Vector3d(0.0, 1.0, 0.0), Math.PI / 2)
            } else {
                Rotation3d.IDENTITY
            }
            val upper = ImpactStrip(space, centre.add(separation), 4.0, 2.0, -.30,
                CollisionGroups.PHYSICS_BODY, CollisionGroups.TRACK_LINK, upperFoldSpeed, load?.upperCut ?: 0.0,
                upperRotation, outerHeight = bendHeight)
            if (load != null) {
                upper.tree.getLink(0).addForce(Vector3f(0f, load.upperForce, 0f))
            }
            val listeners = lower.observe(upper) + upper.observe(lower)
            fun retire() {
                physics.submitTask("retire contacting material trees", PPhase.FRAME_PRE) {
                    retired.completeWith {
                        listeners.forEach { it.dispose() }
                        upper.close()
                        lower.close()
                        space.removeMultiBody(upper.tree)
                        space.removeMultiBody(lower.tree)
                        check(!space.multiBodyList.contains(upper.tree) && !space.multiBodyList.contains(lower.tree))
                    }
                }.exceptionally {
                    retired.completeExceptionally(it)
                    Unit
                }
            }
            fun followBentPair(previous: SubstepStamp, step: Int, lastStep: Int, force: Float) {
                physics.submitTask("reapply the opposed fold load", PPhase.PRE) {
                    lower.contacts.clear()
                    upper.contacts.clear()
                    val guideForce = if (step == recontactStep && recontactForce != null) recontactForce else force
                    upper.tree.getLink(0).addForce(Vector3f(0f, guideForce, 0f))
                    if (step == 3 || step == 4) {
                        upper.tree.getLink(1).addForce(Vector3f(upperReleaseForce, 0f, 0f))
                    }
                    val observed = if (step == lastStep) continued else CompletableFuture<Unit>().also { intermediate ->
                        intermediate.exceptionally {
                            continued.completeExceptionally(it)
                            Unit
                        }
                    }
                    observeStep(physics, observed) {
                        var following = false
                        try {
                            val next = requireNotNull(physics.substepStamp)
                            check(next.epoch == previous.epoch && next.substep == previous.substep + 1)
                            val changesContactTwice = step == 4 && recontactStep == 4 && recontactForce != null
                            checkBentPairStep(space, centre, lower, upper, next, crest, step, changesContactTwice)
                            if (step < lastStep) {
                                followBentPair(next, step + 1, lastStep, force)
                                following = true
                            }
                        } finally {
                            if (!following) retire()
                        }
                    }
                }.exceptionally {
                    continued.completeExceptionally(it)
                    retire()
                }
            }
            observeStep(physics, checked) {
                var following = false
                try {
                    when {
                        bendHeight != 0.0 -> {
                            val force = requireNotNull(load).upperForce
                            val first = requireNotNull(physics.substepStamp)
                            checkBentPairStep(space, centre, lower, upper, first, crest, 1)
                            val lastStep = when {
                                recontactForce != null -> recontactStep
                                upperReleaseForce != 0f -> 4
                                else -> 2
                            }
                            followBentPair(first, 2, lastStep, force)
                            following = true
                        }
                        load == null -> checkMaterialImpact(physics, space, centre, lower, upper, initialGap)
                        else -> checkLoadedMaterialImpact(physics, space, centre, lower, upper, initialGap, load)
                    }
                } finally {
                    if (!following) retire()
                }
            }
        }
        helper.startSequence()
            .thenWaitUntil {
                helper.assertTrue(installed.isCompletedExceptionally || retired.isDone, "The material impact and retirement finished")
            }
            .thenExecute {
                installed.join()
                checked.join()
                if (bendHeight != 0.0) continued.join()
                retired.join()
            }
            .thenSucceed()
    }

    private fun checkBentPairStep(
        space: MultiBodySpace, centre: Vector3d, lower: ImpactStrip, upper: ImpactStrip,
        stamp: SubstepStamp, crest: Double, step: Int, changesContactTwice: Boolean = false,
    ) {
        val dt = 1.0 / 60
        check(stamp.dtSeconds == dt && stamp.subdivisions == 1 && space.solverInfo.numIterations() == 20)
        val gravity = space.getGravity(null).y.toDouble()
        if (lower.foldSpeed != upper.foldSpeed) {
            checkOffsetCrestStep(centre, lower, upper, stamp, step, gravity, changesContactTwice)
            return
        }
        if (lower.foldSpeed != 0.0) {
            checkMovingCrestStep(centre, lower, upper, stamp, step, gravity)
            return
        }
        val upperPoint = upper.position()
        val lowerPoint = lower.position()
        val expectedLowerY = if (step == 1) -.000518518518518518 else -.00374074074074074
        val elapsed = step * dt
        val expectedVelocity = gravity * elapsed + if (step == 1) -.182222222222222 else -.204444444444444
        check(abs(upperPoint.y() - lowerPoint.y() - 2 * crest) < 1e-8 &&
            abs(lowerPoint.y() - centre.y() - .5 * gravity * elapsed * elapsed - expectedLowerY) < 1e-8 &&
            abs(lower.velocity() - expectedVelocity) < 1e-8 && abs(upper.velocity() - expectedVelocity) < 1e-8)
        val witness = lowerPoint.add(Vector3d(0.0, crest, 0.0))
        for (span in 0..1) {
            check(abs(lower.boundary(witness, span)) < 1e-8 && abs(upper.boundary(witness, span)) < 1e-8)
        }
        checkReciprocalRigidSamples(lower.contacts, upper.contacts, stamp)
        val impacts = upper.contacts.filter { it.closingSpeed > 0 }
        val sustained = upper.contacts.filter { it.closingSpeed == 0.0 }
        val pressure = if (step == 1) .906666666666667 - .872696969170857 else 4 * dt
        check(sustained.size == 4 && abs(sustained.sumOf { it.impulse.y } - pressure) < 1e-8) {
            "Bent span pressure at step $step: ${sustained.sumOf { it.impulse.y }}"
        }
        if (step == 1) {
            check(impacts.size == 4 && abs(impacts.sumOf { it.impulse.y } - .872696969170857) < 1e-8)
        } else {
            check(impacts.isEmpty())
        }
    }

    private data class OffsetCrestReference(
        val lower: Vector3d, val upper: Vector3d, val lowerVelocity: Vector3d, val upperVelocity: Vector3d,
        val crease: Vector3d, val impulse: Vector3d,
    )

    private fun checkOffsetCrestStep(
        centre: Vector3d, lower: ImpactStrip, upper: ImpactStrip, stamp: SubstepStamp, step: Int, gravity: Double,
        changesContactTwice: Boolean,
    ) {
        val first = step == 1
        val expected = when (step) {
            1 -> OffsetCrestReference(Vector3d(.00592250399614, .00072526001064, 0.0),
                Vector3d(.01074240443426, .26585970925807, 0.0),
                Vector3d(.28714097426207, -.07333775766423, 0.0),
                Vector3d(.71258787479015, -.23666445450122, 0.0),
                Vector3d(.00618245274542634, .13422557160680923, 0.0),
                Vector3d(.21619517321804, .58001327299268, 0.0))
            2 -> OffsetCrestReference(Vector3d(.01061547388065, -.00065720665427, 0.0),
                Vector3d(.02271084806375, .26171760925719, 0.0),
                Vector3d(.27601811490445, -.09259073450710, 0.0),
                Vector3d(.72360848801414, -.26037129941312, 0.0),
                Vector3d(.01108143479246565, .13284366496506150, 0.0),
                Vector3d(.02130362227437, .05775893052862, 0.0))
            3 -> OffsetCrestReference(Vector3d(.01279065331519, -.00642617583806, 0.0),
                Vector3d(.01633147022711, .25921320496020, 0.0),
                Vector3d(-.01694712094740, -.60253565332325, 0.0),
                Vector3d(-1.48678817729232, -.03873217333837, 0.0),
                foldCrest(.01279065331519, -.00642617583806),
                Vector3d(.56103019739555, 1.52983475644845, 0.0))
            4 -> if (changesContactTwice) {
                OffsetCrestReference(Vector3d(.01515275669371, -.05475333994379, 0.0),
                    Vector3d(-.03197939657734, .19437678701307, 0.0),
                    Vector3d(1.36812773103826, -5.25570935569847, 0.0),
                    Vector3d(-5.35910714166750, -7.71214532215076, 0.0),
                    foldCrest(.01515275669371, -.05475333994379),
                    Vector3d(-2.67648198286862, 13.95952110712567, 0.0))
            } else OffsetCrestReference(Vector3d(.01187387572817, -.01756395545137, 0.0),
                Vector3d(-.02864914374705, .25883765032241, 0.0),
                Vector3d(-.05773025989121, -.67296762014107, 0.0),
                Vector3d(-3.94611922391487, -.03684952326280, 0.0),
                foldCrest(.01187387572817, -.01756395545137),
                Vector3d(.07809823199568, .21129590045345, 0.0))
            5 -> OffsetCrestReference(Vector3d(.01845103078816, -.04266657955208, 0.0),
                Vector3d(-.10129536424805, .18183340681721, 0.0),
                Vector3d(2.3289306087601, -5.07640972483113, 0.0),
                Vector3d(-6.11827115441117, -7.83512847091777, 0.0),
                foldCrest(.01845103078816, -.04266657955208),
                Vector3d(-4.57476742733817, 13.21032631407018, 0.0))
            else -> error("Unexpected offset fold step $step")
        }
        val elapsed = step / 60.0
        val gravityDisplacement = Vector3d(0.0, gravity * elapsed * elapsed / 2, 0.0)
        val gravityVelocity = Vector3d(0.0, gravity * elapsed, 0.0)
        check(lower.position().subtract(centre.add(gravityDisplacement).add(expected.lower)).length() < 1e-8 &&
            upper.position().subtract(centre.add(gravityDisplacement).add(expected.upper)).length() < 1e-8) {
            "Offset fold positions at step $step are ${lower.position()} and ${upper.position()}"
        }
        check(Vector3d(lower.axialSpeed(), lower.velocity(), 0.0)
            .subtract(gravityVelocity.add(expected.lowerVelocity)).length() < 1e-8 &&
            Vector3d(upper.axialSpeed(), upper.velocity(), 0.0)
                .subtract(gravityVelocity.add(expected.upperVelocity)).length() < 1e-8)
        val witness = centre.add(gravityDisplacement).add(expected.crease)
        check(abs(lower.boundary(witness, 0)) < 1e-8 && abs(lower.boundary(witness, 1)) < 1e-8)
        val face = if (step == 5 || changesContactTwice) 1 else 0
        val activeGap = upper.boundary(witness, face)
        check(if (step == 4 && !changesContactTwice) activeGap > 1e-6 else abs(activeGap) < 1e-8)
        check(upper.boundary(witness, 1 - face) > 1e-6)
        checkReciprocalRigidSamples(lower.contacts, upper.contacts, stamp)
        if (changesContactTwice) {
            checkSameStepContactHistory(lower, upper, expected.impulse)
            return
        }
        check(upper.contacts.all { it.selfId == upper.id(face) })
        for (span in 0..1) {
            val pair = upper.contacts.filter { it.otherId == lower.id(span) }
            val impact = pair.filter { it.closingSpeed > 0 }
            check(pair.any { it.closingSpeed == 0.0 })
            check(impact.size == if (first || step == 5) 1 else 0)
            if (first) {
                val expectedImpact = Vec3(.20758647895315, .55686506419413, 0.0).scale(.5)
                check(impact.single().impulse.distanceTo(expectedImpact) < 1e-8)
            }
            if (step == 5) {
                check(abs(impact.single().impulse.length() - 10.020008798492 / 2) < 1e-8)
                check(abs(impact.single().closingSpeed - 5.5477177656117) < 1e-8)
            }
            val total = pair.fold(Vec3.ZERO) { sum, sample -> sum.add(sample.impulse) }
            val impulse = expected.impulse
            check(total.distanceTo(Vec3(impulse.x(), impulse.y(), impulse.z()).scale(.5)) < 1e-8) {
                "Offset fold contact on lower span $span at step $step has impulse $total"
            }
        }
    }

    private fun checkSameStepContactHistory(lower: ImpactStrip, upper: ImpactStrip, expectedTotal: Vector3d) {
        val samples = upper.contacts
        val firstImpact = samples.indexOfFirst { it.closingSpeed > 0 }
        check(firstImpact > 0)
        val first = samples.drop(firstImpact).takeWhile { it.closingSpeed > 0 }
        val afterFirst = firstImpact + first.size
        val secondOffset = samples.drop(afterFirst).indexOfFirst { it.closingSpeed > 0 }
        check(secondOffset > 0)
        val secondImpact = afterFirst + secondOffset
        val second = samples.drop(secondImpact).takeWhile { it.closingSpeed > 0 }
        val tail = samples.drop(secondImpact + second.size)
        check(tail.isNotEmpty() && tail.all { it.closingSpeed == 0.0 })
        check(first.size == 2 && first.all { it.otherId == lower.id(0) })
        check(second.size == 2 && second.all { it.selfId == upper.id(1) })
        check(abs(first.sumOf { it.impulse.length() } - .8505618480906) < 1e-8)
        check(abs(second.sumOf { it.impulse.length() } - .044782405164) < 1e-8)
        val total = samples.fold(Vec3.ZERO) { sum, sample -> sum.add(sample.impulse) }
        check(total.distanceTo(Vec3(expectedTotal.x(), expectedTotal.y(), expectedTotal.z())) < 1e-8)
    }

    private fun foldCrest(axial: Double, y: Double): Vector3d {
        val left = kotlin.math.atan2(.375, 1 + axial)
        val right = kotlin.math.atan2(-.375, 1 - axial)
        val mean = (left + right) / 2
        val radius = ImpactStrip.halfHeight / kotlin.math.cos((left - right) / 2)
        return Vector3d(axial - radius * kotlin.math.sin(mean), y + radius * kotlin.math.cos(mean), 0.0)
    }

    private fun checkMovingCrestStep(
        centre: Vector3d, lower: ImpactStrip, upper: ImpactStrip, stamp: SubstepStamp, step: Int, gravity: Double,
    ) {
        val elapsed = step / 60.0
        val low = lower.position()
        val high = upper.position()
        val fall = gravity * elapsed * elapsed / 2
        // Independent half-angle geometry integrated on the loaded constraint.
        val first = step == 1
        val axialPosition = if (first) .00999973077874023 else .0199991316917564
        val axialSpeed = if (first) .599967278878733 else .599960024078536
        val creaseX = if (first) .0104386593714298 else .0208771910886223
        val lowerY = if (first) -.000519480520091403 else -.00374458947629921
        val upperY = if (first) .266482079523441 else .263261300668211
        val lowerSpeed = if (first) -.182337667784046 else -.204675431725978
        val upperSpeed = if (first) -.182164499441310 else -.204328950803678
        check(abs(low.x() - centre.x() - axialPosition) < 1e-9 &&
            abs(high.x() - centre.x() - axialPosition) < 1e-9 &&
            abs(lower.axialSpeed() - axialSpeed) < 1e-9 && abs(upper.axialSpeed() - axialSpeed) < 1e-9 &&
            abs(low.y() - centre.y() - fall - lowerY) < 1e-8 && abs(high.y() - centre.y() - fall - upperY) < 1e-8 &&
            abs(lower.velocity() - gravity * elapsed - lowerSpeed) < 1e-8 &&
            abs(upper.velocity() - gravity * elapsed - upperSpeed) < 1e-8) {
            "Moving creases at step $step have states $low and $high"
        }
        val point = Vector3d(centre.x() + creaseX, (low.y() + high.y()) / 2, centre.z())
        for (span in 0..1) {
            check(abs(lower.boundary(point, span)) < 1e-8 && abs(upper.boundary(point, span)) < 1e-8)
        }
        checkReciprocalRigidSamples(lower.contacts, upper.contacts, stamp)
        for (a in 0..1) {
            for (b in 0..1) {
                val pair = upper.contacts.filter { it.selfId == upper.id(a) && it.otherId == lower.id(b) }
                val impacts = pair.filter { it.closingSpeed > 0 }
                val force = pair.filter { it.closingSpeed == 0.0 }
                val impact = if (first) .872863619691480 / 4 else 0.0
                val total = if (first) .907013003352138 / 4 else .0670132918257955 / 4
                check(impacts.size == if (first) 1 else 0)
                check(force.isNotEmpty() && abs(impacts.sumOf { it.impulse.y } - impact) < 1e-8 &&
                    abs(force.sumOf { it.impulse.y } + impact - total) < 1e-8) {
                    "Moving crease contact pair $a/$b at step $step has impulses $pair"
                }
            }
        }
    }

    private fun checkLoadedMaterialImpact(
        physics: PhysicsLevel, space: MultiBodySpace, centre: Vector3d, lower: ImpactStrip, upper: ImpactStrip,
        gap: Double, load: FoldImpactLoad,
    ) {
        val stamp = requireNotNull(physics.substepStamp)
        val dt = 1.0 / 60.0
        check(stamp.dtSeconds == dt && stamp.subdivisions == 1 && space.solverInfo.numIterations() == 20)
        val gravity = space.getGravity(null).y.toDouble()
        val approach = lower.initialSpeed - upper.initialSpeed
        val closing = sqrt(approach * approach - 2 * gap * load.upperForce / upper.mass)
        val impact = 2 * gap / (approach + closing)
        val lowerRate = requireNotNull(lower.foldSpeed)
        val upperRate = requireNotNull(upper.foldSpeed)
        val edges = if (load.perpendicular) {
            // Orthogonal strips have a common square with half width 0.25 m.
            listOf(impact, (.25 - load.lowerCut) / lowerRate, (.25 - load.upperCut) / upperRate, dt)
        } else {
            listOf(impact, (load.upperCut - load.lowerCut) / (lowerRate - upperRate), dt)
        }
        check(edges.zipWithNext().all { (start, end) -> start < end })
        val mass = lower.mass + upper.mass
        val impactImpulse = lower.mass * upper.mass * closing / mass
        val pressure = -lower.mass * load.upperForce / mass
        val commonAtImpact = lower.initialSpeed + gravity * impact - impactImpulse / lower.mass
        val tail = dt - impact
        val endSpeed = commonAtImpact + (gravity + load.upperForce / mass) * tail
        val endTravel = impact * (lower.initialSpeed + gravity * impact / 2) +
            tail * (commonAtImpact + endSpeed) / 2
        val endSpan = if (load.perpendicular) 0 else 1
        val witnessX = if (load.perpendicular) .12 else .5
        val boundary = centre.add(Vector3d(witnessX, ImpactStrip.halfHeight + endTravel, 0.0))
        check(abs(lower.velocity() - endSpeed) < 1e-8 && abs(upper.velocity() - endSpeed) < 1e-8 &&
            abs(lower.boundary(boundary, endSpan)) < 1e-8 && abs(upper.boundary(boundary, endSpan)) < 1e-8) {
            "Loaded fold velocity expected=$endSpeed actual=${lower.velocity()}/${upper.velocity()}"
        }
        check((lower.contacts + upper.contacts).all { it.substepStamp == stamp })
        for (a in 0..1) {
            for (b in 0..1) {
                fun fractionAt(time: Double): Double {
                    val cutA = load.lowerCut + lowerRate * time
                    val cutB = load.upperCut + upperRate * time
                    if (load.perpendicular) {
                        val leftA = ((cutA + .25) / .5).coerceIn(0.0, 1.0)
                        val leftB = ((cutB + .25) / .5).coerceIn(0.0, 1.0)
                        return (if (a == 0) leftA else 1 - leftA) * (if (b == 0) leftB else 1 - leftB)
                    }
                    val left = maxOf(if (a == 0) -1.0 else cutA, if (b == 0) -1.0 else cutB)
                    val right = minOf(if (a == 0) cutA else 1.0, if (b == 0) cutB else 1.0)
                    return maxOf(0.0, right - left) / 2
                }
                // In these fixtures the area fraction is at most quadratic
                // within each interval delimited by known edge crossings.
                val areaTime = edges.zipWithNext().sumOf { (start, end) ->
                    val middle = start + (end - start) / 2
                    (end - start) * (fractionAt(start) + 4 * fractionAt(middle) + fractionAt(end)) / 6
                }
                val expected = impactImpulse * fractionAt(impact) + pressure * areaTime
                val onLower = lower.contacts.filter { it.selfId == lower.id(a) && it.otherId == upper.id(b) }
                val onUpper = upper.contacts.filter { it.selfId == upper.id(b) && it.otherId == lower.id(a) }
                val sent = -onLower.sumOf { it.impulse.y }
                val received = onUpper.sumOf { it.impulse.y }
                check(expected > 0 && abs(sent - expected) < 1e-10 && abs(received - expected) < 1e-10) {
                    "Patch $a/$b expected=$expected actual=$sent/$received"
                }
            }
        }
    }

    private fun checkMaterialImpact(
        physics: PhysicsLevel, space: MultiBodySpace, centre: Vector3d, lower: ImpactStrip, upper: ImpactStrip,
        initialGap: Double,
    ) {
        val stamp = requireNotNull(physics.substepStamp)
        val dt = 1.0 / 60.0
        check(stamp.dtSeconds == dt && stamp.subdivisions == 1 && space.solverInfo.numIterations() == 20)
        val gravity = space.getGravity(null).y.toDouble()
        val approach = lower.initialSpeed - upper.initialSpeed
        val contactTime = initialGap / approach
        val sharedVelocity = (lower.mass * lower.initialSpeed + upper.mass * upper.initialSpeed) / (lower.mass + upper.mass)
        val expectedVelocity = sharedVelocity + gravity * dt
        val expectedImpulse = lower.mass * (lower.initialSpeed - sharedVelocity)
        val lowerVelocity = lower.velocity()
        val upperVelocity = upper.velocity()
        val endTravel = if (initialGap == 0.0) {
            dt * expectedVelocity
        } else {
            lower.initialSpeed * contactTime + sharedVelocity * (dt - contactTime) + .5 * gravity * dt * dt
        }
        val witness = centre.add(Vector3d(.5, ImpactStrip.halfHeight + endTravel, 0.0))
        val lowerGap = lower.boundary(witness)
        val upperGap = upper.boundary(witness)
        check(abs(lowerVelocity - expectedVelocity) < 1e-8 && abs(upperVelocity - expectedVelocity) < 1e-8 &&
            abs(lowerGap) < 1e-8 && abs(upperGap) < 1e-8) {
            "Two-tree impact velocity expected=$expectedVelocity actual=$lowerVelocity/$upperVelocity gaps=$lowerGap/$upperGap"
        }
        val reducedMass = lower.mass * upper.mass / (lower.mass + upper.mass)
        val initialFreeEnergy = lower.kinetic(lower.initialSpeed + gravity * dt) +
            upper.kinetic(upper.initialSpeed + gravity * dt)
        val dissipated = initialFreeEnergy - lower.kinetic(lowerVelocity) - upper.kinetic(upperVelocity)
        check(abs(dissipated - reducedMass * approach * approach / 2) < 1e-8)
        val lowerReaction = lower.contacts.sumOf { it.impulse.y }
        val upperReaction = upper.contacts.sumOf { it.impulse.y }
        check(lower.contacts.isNotEmpty() && upper.contacts.isNotEmpty() &&
            (lower.contacts + upper.contacts).all { it.substepStamp == stamp })
        check(abs(lowerReaction + expectedImpulse) < 1e-10 && abs(upperReaction - expectedImpulse) < 1e-10) {
            "Resolved material impulse expected=$expectedImpulse on each side actual=$lowerReaction/$upperReaction"
        }
        if (initialGap > 0.0) {
            val impactHeight = centre.y() + ImpactStrip.halfHeight +
                lower.initialSpeed * contactTime + .5 * gravity * contactTime * contactTime
            check(lower.contacts.size == 3 && upper.contacts.size == 3) {
                "Three face patches expected on both sides, actual=${lower.contacts.size}/${upper.contacts.size}"
            }
            for (contact in lower.contacts) {
                val partner = upper.contacts.single { it.selfId == contact.otherId && it.otherId == contact.selfId }
                check(abs(contact.point.y - impactHeight) < 1e-10 &&
                    contact.point.distanceTo(partner.point) < 1e-10 &&
                    contact.impulse.add(partner.impulse).length() < 1e-10 &&
                    abs(contact.closingSpeed - approach) < 1e-10 && abs(partner.closingSpeed - approach) < 1e-10)
            }
        }
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_rigid_impact", timeoutTicks = 160)
    fun deformingSpansExchangeImpulseWithARigidBodyOnTheLevelWorker(helper: GameTestHelper) {
        verifyRigidImpact(helper, 0.0)
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_rigid_impact_inside_step", timeoutTicks = 160)
    fun separatedRigidImpactPublishesBothSidesInOneSubstep(helper: GameTestHelper) {
        verifyRigidImpact(helper, .0035)
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_rigid_impact_loaded", timeoutTicks = 160)
    fun rigidImpactWithContinuingLoadPublishesBothSidesInOneSubstep(helper: GameTestHelper) {
        verifyRigidImpact(helper, .0035, -12f)
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_rotating_rigid_impact", timeoutTicks = 160)
    fun rotatingRigidImpactPublishesAnEdgeMomentOnBothSides(helper: GameTestHelper) {
        verifyRigidImpact(helper, .0035, -12f, tilt = .1)
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_rotating_rigid_span_transfer", timeoutTicks = 160)
    fun rotatingRigidLoadTransfersBetweenMaterialSpans(helper: GameTestHelper) {
        verifyRigidImpact(helper, .0035, -12f, tilt = .1, boxOffset = .7)
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_rocking_rigid_body", timeoutTicks = 160)
    fun rockingRigidBodyPublishesImpactsAndThenFacePressure(helper: GameTestHelper) {
        verifyRigidImpact(helper, .0035, -12f, tilt = .1, observeRocking = true)
    }

    private fun verifyRigidImpact(
        helper: GameTestHelper,
        initialGap: Double,
        boxForce: Float = 0f,
        tilt: Double = 0.0,
        boxOffset: Double = 0.0,
        observeRocking: Boolean = false,
    ) {
        val physics = SparkPhysics.get(helper.level)
        val origin = helper.absolutePos(BlockPos.ZERO)
        val checked = CompletableFuture<Unit>()
        val continued = CompletableFuture<Unit>()
        val rocking = CompletableFuture<Unit>()
        val retired = CompletableFuture<Unit>()
        val installed = physics.submitTask("admit deforming spans and a responsive rigid body", PPhase.FRAME_PRE) {
            val space = physics.physicsSpace() as MultiBodySpace
            val centre = Vector3d(origin.x + .5, origin.y + 8.0, origin.z + .5)
            val foldSpeed = .6
            val strip = ImpactStrip(space, centre, 1.0, 2.0, .12, CollisionGroups.TRACK_LINK,
                CollisionGroups.NONE, foldSpeed)
            val halfHeight = ImpactStrip.halfHeight
            val halfLength = .7
            val boxMass = 6f
            val boxSpeed = -.30
            val box = PhysicsRigidBody(ExactBoxShape(Vector3d(halfLength, halfHeight, .18)), boxMass)
            val initialBoxHeight = centre.y() + halfHeight + halfHeight * cos(tilt) + halfLength * sin(tilt) + initialGap
            box.setPhysicsLocationDp(Vec3d(centre.x() + boxOffset, initialBoxHeight, centre.z()))
            box.setLinearVelocityDp(Vec3d(0.0, boxSpeed, 0.0))
            box.setDamping(0f, 0f)
            if (tilt == 0.0) {
                box.setAngularFactor(0f)
            } else {
                box.setPhysicsRotationDp(Quatd(0.0, 0.0, sin(tilt / 2), cos(tilt / 2)))
                box.setAngularVelocityDp(Vec3d(0.0, 0.0, .30))
            }
            box.friction = 0f
            box.collisionGroup = CollisionGroups.PHYSICS_BODY
            box.setCollideWithGroups(CollisionGroups.TRACK_LINK)
            physics.addBody(box).join()
            if (boxForce != 0f) {
                box.applyCentralForce(Vector3f(0f, boxForce, 0f))
            }
            val onBox = ArrayList<ContactSnapshot>()
            val listeners = strip.observe { it === box } + box.onResolvedContact {
                if (strip.owns(it.other)) onBox.add(it.snapshot)
            }
            fun retire() {
                physics.submitTask("retire the two contacting owners", PPhase.FRAME_PRE) {
                    retired.completeWith {
                        listeners.forEach { it.dispose() }
                        strip.close()
                        space.removeMultiBody(strip.tree)
                        physics.removeBody(box).join()
                        check(!space.multiBodyList.contains(strip.tree) && !space.contains(box))
                    }
                }.exceptionally {
                    retired.completeExceptionally(it)
                    Unit
                }
            }
            fun followRocking(first: SubstepStamp, gravity: Double, elapsed: Int) {
                physics.submitTask<Unit>("reapply the box load before the next substep", PPhase.PRE) {
                    strip.contacts.clear()
                    onBox.clear()
                    box.applyCentralForce(Vector3f(0f, boxForce, 0f))
                    val observed = CompletableFuture<Unit>()
                    observeStep(physics, observed) {
                        val current = requireNotNull(physics.substepStamp)
                        check(current.substep == first.substep + elapsed - 1 && current.epoch == first.epoch &&
                            current.dtSeconds == 1.0 / 60 && current.subdivisions == 1 &&
                            space.solverInfo.numIterations() == 20)
                        if (elapsed >= 18) {
                            checkRockingStep(centre, strip, box, onBox, current, gravity, elapsed)
                        }
                    }
                    observed.whenComplete { _, failure ->
                        when {
                            failure != null -> {
                                rocking.completeExceptionally(failure)
                                retire()
                            }
                            elapsed == 20 -> {
                                rocking.complete(Unit)
                                retire()
                            }
                            else -> followRocking(first, gravity, elapsed + 1)
                        }
                    }
                }.exceptionally {
                    rocking.completeExceptionally(it)
                    retire()
                }
            }
            observeStep(physics, checked) {
                var observingNextStep = false
                try {
                    val stamp = requireNotNull(physics.substepStamp)
                    val dt = 1.0 / 60
                    check(stamp.dtSeconds == dt && stamp.subdivisions == 1 && space.solverInfo.numIterations() == 20)
                    val gravity = space.getGravity(null).y.toDouble()
                    if (tilt != 0.0) {
                        check(abs(box.getPhysicsLocationDp(null).x - centre.x() - boxOffset) < 1e-10)
                        checkRotatingRigidImpact(centre, strip, box, onBox, stamp, gravity)
                        observingNextStep = true
                        physics.submitTask("continue the edge load from the installed pose", PPhase.PRE) {
                            strip.contacts.clear()
                            onBox.clear()
                            box.applyCentralForce(Vector3f(0f, boxForce, 0f))
                            observeStep(physics, continued) {
                                var following = false
                                try {
                                    val next = requireNotNull(physics.substepStamp)
                                    check(next.substep == stamp.substep + 1 && next.epoch == stamp.epoch &&
                                        next.dtSeconds == dt && next.subdivisions == 1 && space.solverInfo.numIterations() == 20)
                                    checkRotatingEdgeContinuation(centre, strip, box, onBox, next, gravity)
                                    if (boxOffset != 0.0) {
                                        checkRotatingSpanLoads(strip, onBox)
                                    }
                                    if (observeRocking) {
                                        followRocking(stamp, gravity, 3)
                                        following = true
                                    }
                                } finally {
                                    if (!following) retire()
                                }
                            }
                        }.exceptionally {
                            continued.completeExceptionally(it)
                            retire()
                        }
                        return@observeStep
                    }
                    val totalMass = strip.mass + boxMass
                    val common = (strip.mass * strip.initialSpeed + boxMass * boxSpeed) / totalMass
                    val totalAcceleration = gravity + boxForce / totalMass
                    val expectedVelocity = common + totalAcceleration * dt
                    val expectedImpulse = strip.mass * (strip.initialSpeed + gravity * dt - expectedVelocity)
                    val stripSpeed = strip.velocity()
                    val rigidSpeed = box.getLinearVelocityDp(null).y
                    val rigidPosition = box.getPhysicsLocationDp(null)
                    val gap = strip.boundary(Vector3d(centre.x() + .5, rigidPosition.y - halfHeight, centre.z()))
                    check(abs(stripSpeed - expectedVelocity) < 1e-8 && abs(rigidSpeed - expectedVelocity) < 1e-8 &&
                        abs(gap) < 1e-8 && abs(strip.position().x() - centre.x() - foldSpeed * dt) < 1e-10) {
                        "Material and rigid response expected=$expectedVelocity actual=$stripSpeed/$rigidSpeed gap=$gap"
                    }
                    if (initialGap > 0) {
                        // Common gravity cancels from the pre-impact relative gap.
                        val approachSpeed = strip.initialSpeed - boxSpeed
                        val extraBoxAcceleration = boxForce.toDouble() / boxMass
                        val collisionSpeed = sqrt(approachSpeed * approachSpeed - 2 * extraBoxAcceleration * initialGap)
                        val impactTime = 2 * initialGap / (approachSpeed + collisionSpeed)
                        val loadedTime = dt - impactTime
                        val commonImpactSpeed = common + totalAcceleration * impactTime
                        val afterImpact = (commonImpactSpeed + .5 * totalAcceleration * loadedTime) * loadedTime
                        val stripBeforeImpact = (strip.initialSpeed + .5 * gravity * impactTime) * impactTime
                        val boxBeforeImpact = (boxSpeed + .5 * (gravity + extraBoxAcceleration) * impactTime) * impactTime
                        val expectedStripHeight = centre.y() + stripBeforeImpact + afterImpact
                        val expectedBoxHeight = initialBoxHeight + boxBeforeImpact + afterImpact
                        check(abs(strip.position().y() - expectedStripHeight) < 1e-8 &&
                            abs(rigidPosition.y - expectedBoxHeight) < 1e-8) {
                            "Impact trajectory expected=$expectedStripHeight/$expectedBoxHeight " +
                                "actual=${strip.position().y()}/${rigidPosition.y}"
                        }
                    }
                    val materialImpulse = strip.contacts.sumOf { it.impulse.y }
                    val rigidImpulse = onBox.sumOf { it.impulse.y }
                    check(strip.contacts.isNotEmpty() && onBox.size == strip.contacts.size &&
                        (strip.contacts + onBox).all { it.substepStamp == stamp } &&
                        abs(materialImpulse + expectedImpulse) < 1e-10 && abs(rigidImpulse - expectedImpulse) < 1e-10) {
                        "Resolved material and rigid impulses expected=$expectedImpulse actual=$materialImpulse/$rigidImpulse"
                    }
                } finally {
                    if (!observingNextStep) {
                        retire()
                    }
                }
            }
        }
        helper.startSequence()
            .thenWaitUntil {
                helper.assertTrue(installed.isCompletedExceptionally || retired.isDone, "The mixed impact and retirement finished")
            }
            .thenExecute {
                installed.join()
                checked.join()
                if (tilt != 0.0) {
                    continued.join()
                }
                if (observeRocking) rocking.join()
                retired.join()
            }
            .thenSucceed()
    }

    private fun checkRockingStep(
        centre: Vector3d,
        strip: ImpactStrip,
        box: PhysicsRigidBody,
        onBox: List<ContactSnapshot>,
        stamp: SubstepStamp,
        gravity: Double,
        step: Int,
    ) {
        val position = box.getPhysicsLocationDp(null)
        val rotation = box.getPhysicsRotationDp(null)
        val elapsed = step * stamp.dtSeconds
        val commonTravel = .5 * gravity * elapsed * elapsed
        val expectedHeight = when (step) {
            18 -> .190511227343973
            19 -> .180987423023170
            else -> .171098534134281
        }
        val expectedSpin = if (step == 18) -.00333944705356196 else 0.0
        val expectedAngle = if (step == 18) -2.26534841825168e-5 else 0.0
        for (side in listOf(-1, 1)) {
            val corner = rotation.mult(Vec3d(side * .7, -ImpactStrip.halfHeight, .18))
            val point = Vector3d(position.x + corner.x, position.y + corner.y, position.z + corner.z)
            val expectedGap = if (step == 18 && side < 0) 3.17148778528203e-5 else 0.0
            val gap = strip.boundary(point, link = if (side < 0) 0 else 1)
            check(abs(gap - expectedGap) < 1e-8) { "Step $step edge side=$side gap=$gap expected=$expectedGap" }
        }
        check(abs(position.y - centre.y() - commonTravel - expectedHeight) < 1e-8 &&
            abs(box.getAngularVelocityDp(null).z - expectedSpin) < 1e-8 &&
            abs(2 * Math.atan2(rotation.z, rotation.w) - expectedAngle) < 1e-8)
        checkReciprocalRigidSamples(strip.contacts, onBox, stamp)
        val impacts = onBox.filter { it.closingSpeed > 0 }
        val expectedImpulse = when (step) {
            18 -> .8173383728413501
            19 -> .0619914597054073
            else -> 4 * stamp.dtSeconds
        }
        check(abs(onBox.sumOf { it.impulse.y } - expectedImpulse) < 1e-8)
        when (step) {
            18 -> check(abs(impacts.single().impulse.y - .783956698799231) < 1e-8)
            19 -> check(impacts.size >= 3 && abs(impacts.first().impulse.y - .0123031496986698) < 1e-8 &&
                impacts.zipWithNext().all { (previous, next) ->
                    previous.otherId != next.otherId && previous.impulse.y > next.impulse.y
                })
            else -> check(impacts.isEmpty() && onBox.size == 2 &&
                onBox.all { abs(it.impulse.y - 2 * stamp.dtSeconds) < 1e-8 })
        }
    }

    private fun checkRotatingRigidImpact(
        centre: Vector3d,
        strip: ImpactStrip,
        box: PhysicsRigidBody,
        onBox: List<ContactSnapshot>,
        stamp: SubstepStamp,
        gravity: Double,
    ) {
        // Common gravity adds the same trajectory to both interacting bodies.
        val dt = stamp.dtSeconds
        val commonTravel = .5 * gravity * dt * dt
        val position = box.getPhysicsLocationDp(null)
        val rotation = box.getPhysicsRotationDp(null)
        val angularVelocity = box.getAngularVelocityDp(null)
        val lowestCorner = rotation.mult(Vec3d(-.7, -ImpactStrip.halfHeight, .18))
        val worldCorner = Vector3d(position.x + lowestCorner.x, position.y + lowestCorner.y, position.z + lowestCorner.z)
        val span = if (worldCorner.x() < strip.position().x()) 0 else 1
        val installedGap = strip.boundary(worldCorner, link = span)
        check(abs(strip.position().y() - centre.y() - commonTravel + .000492868132818125) < 1e-8 &&
            abs(position.y - centre.y() - commonTravel - .3187275686011642) < 1e-8 &&
            abs(strip.velocity() - gravity * dt + .108073008234816) < 1e-8 &&
            abs(box.getLinearVelocityDp(null).y - gravity * dt + .2192968292159253) < 1e-8 &&
            abs(angularVelocity.z + .1625996850554598) < 1e-8 &&
            abs(2 * Math.atan2(rotation.z, rotation.w) - .09994375155554956) < 1e-8 &&
            abs(installedGap) < 1e-8) {
            "Rotating edge response at y=${position.y}, spin=${angularVelocity.z}, installed gap=$installedGap"
        }
        check(onBox.size == strip.contacts.size && onBox.any { it.closingSpeed == 0.0 })
        checkReciprocalRigidSamples(strip.contacts, onBox, stamp)
        val impact = onBox.single { it.closingSpeed > 0 }
        val moment = onBox.sumOf { (it.point.x - position.x) * it.impulse.y }
        check(onBox.all { it.otherId == strip.id(span) } && abs(impact.closingSpeed - .6362084580303564) < 1e-10 &&
            abs(impact.impulse.y - .6611712405482467) < 1e-10 &&
            abs(onBox.sumOf { it.impulse.y } - .684219024704448) < 1e-10 &&
            abs(moment + .4678039315123337) < 1e-10)
    }

    private fun checkRotatingEdgeContinuation(
        centre: Vector3d,
        strip: ImpactStrip,
        box: PhysicsRigidBody,
        onBox: List<ContactSnapshot>,
        stamp: SubstepStamp,
        gravity: Double,
    ) {
        val elapsed = 2 * stamp.dtSeconds
        val commonTravel = .5 * gravity * elapsed * elapsed
        val height = box.getPhysicsLocationDp(null)
        val rotation = box.getPhysicsRotationDp(null)
        val spin = box.getAngularVelocityDp(null).z
        val corner = rotation.mult(Vec3d(-.7, -ImpactStrip.halfHeight, .18))
        val gap = strip.boundary(Vector3d(height.x + corner.x, height.y + corner.y, height.z + corner.z), link = 0)
        check(abs(strip.position().y() - centre.y() - commonTravel + .002389970314071038) < 1e-8 &&
            abs(height.y - centre.y() - commonTravel - .3148427863584574) < 1e-8 &&
            abs(strip.velocity() - gravity * elapsed + .1195762872279185) < 1e-8 &&
            abs(box.getLinearVelocityDp(null).y - gravity * elapsed + .2468785230527074) < 1e-8 &&
            abs(spin + .1859523742071172) < 1e-8 && abs(gap) < 1e-8) {
            "Continuing edge load at y=${height.y}, spin=$spin, installed gap=$gap"
        }
        checkReciprocalRigidSamples(strip.contacts, onBox, stamp)
        val moment = onBox.sumOf { (it.point.x - height.x) * it.impulse.y }
        check(onBox.isNotEmpty() && onBox.all { it.closingSpeed == 0.0 } &&
            abs(onBox.sumOf { it.impulse.y } - .03450983697930769) < 1e-10 &&
            abs(moment + .02361540690461356) < 1e-10)
    }

    private fun checkRotatingSpanLoads(strip: ImpactStrip, onBox: List<ContactSnapshot>) {
        val before = strip.id(1)
        val after = strip.id(0)
        val (departing, arriving) = onBox.partition { it.otherId == before }
        val initialLoad = departing.sumOf { it.impulse.y }
        val finalLoad = arriving.sumOf { it.impulse.y }
        check(arriving.all { it.otherId == after } && onBox.take(departing.size) == departing &&
            abs(initialLoad - .01952669926876034) < 1e-8 && abs(finalLoad - .01498313771054735) < 1e-8) {
            "Rotating edge load transfer before=$initialLoad after=$finalLoad"
        }
    }

    private fun checkReciprocalRigidSamples(
        onMaterial: List<ContactSnapshot>,
        onBox: List<ContactSnapshot>,
        stamp: SubstepStamp,
    ) {
        check(onMaterial.size == onBox.size)
        for ((material, rigid) in onMaterial.zip(onBox)) {
            check(material.substepStamp == stamp && rigid.substepStamp == stamp &&
                material.selfId == rigid.otherId && rigid.selfId == material.otherId &&
                material.point.distanceTo(rigid.point) < 1e-10 &&
                material.impulse.add(rigid.impulse).length() < 1e-10) {
                "Reciprocal contact mismatch material=$material rigid=$rigid"
            }
        }
    }

    private class ImpactStrip(
        space: MultiBodySpace, centre: Vector3d, carrierMass: Double, childMass: Double,
        val initialSpeed: Double, group: Int, mask: Int, val foldSpeed: Double? = null, foldPosition: Double = 0.0,
        rotation: Rotation3d = Rotation3d.IDENTITY, outerHeight: Double = 0.0,
    ) : AutoCloseable {
        companion object {
            const val halfHeight = .125
        }

        val mass = carrierMass + childMass
        val contacts = ArrayList<ContactSnapshot>()
        val tree: MultiBody
        private val carriers: List<MultiBodyCollider>
        private val query: MultiBodyQueries
        private val pair: MaterialSpanShape.FoldPair
        private val fold = MultiBodyQueries.Point(if (foldSpeed == null) 0 else 1, Vector3d.ZERO)

        init {
            val inertia = Vector3d(1.0, 1.0, 1.0)
            val plate = MultiBodyDefinition.Material(carrierMass, inertia)
            val child = MultiBodyDefinition.Material(childMass, inertia)
            val moving = MultiBodyDefinition.Link(plate, MultiBodyDefinition.Joint.PRISMATIC, -1,
                Rotation3d.IDENTITY, Vector3d(0.0, 1.0, 0.0), Vector3d.ZERO, Vector3d.ZERO, true)
            val linked = if (foldSpeed == null) {
                MultiBodyDefinition.Link(child, MultiBodyDefinition.Joint.FIXED, 0,
                    Rotation3d.IDENTITY, Vector3d.ZERO, Vector3d.ZERO, Vector3d.ZERO, true)
            } else {
                MultiBodyDefinition.Link(child, MultiBodyDefinition.Joint.PRISMATIC, 0,
                    Rotation3d.IDENTITY, Vector3d(1.0, 0.0, 0.0), Vector3d.ZERO, Vector3d.ZERO, true)
            }
            tree = MultiBodyDefinition(plate, true, false, listOf(moving, linked)).create(0.0, 0.0)
            val speeds = if (foldSpeed == null) doubleArrayOf(initialSpeed) else doubleArrayOf(initialSpeed, foldSpeed)
            val positions = if (foldSpeed == null) doubleArrayOf(0.0) else doubleArrayOf(0.0, foldPosition)
            MultiBodyInitialState.initialize(tree, centre, rotation, Vector3d.ZERO, Vector3d.ZERO,
                positions, speeds)
            carriers = List(2) { link ->
                tree.getLink(link).addCollider(EmptyShape(false)).also {
                    it.collisionGroup = group
                    it.setCollideWithGroups(mask)
                    it.friction = 0f
                }
            }
            space.addMultiBody(tree)
            query = MultiBodyQueries(space, tree)
            val a = MultiBodyQueries.Point(0, Vector3d(-1.0, outerHeight, 0.0))
            val b = MultiBodyQueries.Point(0, Vector3d(1.0, outerHeight, 0.0))
            pair = MaterialSpanShape.FoldPair(space, carriers[0], carriers[1], a, fold, b, -1,
                Vector3d(0.0, 0.0, 1.0), halfHeight, .25)
        }

        fun observe(other: ImpactStrip) = observe(other::owns)

        fun observe(matches: (PhysicsCollisionObject) -> Boolean): List<Subscription> = carriers.map { carrier ->
            carrier.onResolvedContact {
                if (matches(it.other)) contacts.add(it.snapshot)
            }
        }

        fun owns(other: PhysicsCollisionObject) = other in carriers

        fun id(link: Int) = carriers[link].bodyId

        fun velocity() = query.point(fold).velocity().y()

        fun axialSpeed() = query.point(fold).velocity().x()

        fun position() = query.point(fold).position()

        fun boundary(witness: Vector3d, link: Int = 1) = pair.pointSeparation(link, witness, 0.0).orElseThrow()

        fun kinetic(speed: Double) = mass * speed * speed / 2

        override fun close() {
            pair.close()
            query.close()
        }
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_ridge_contacts", timeoutTicks = 160)
    fun publishesRidgeImpulsesThroughTheEndOfTheSubstep(helper: GameTestHelper) {
        verifyRidgePublication(helper, listOf(Vector3d.ZERO))
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_independent_ridges", timeoutTicks = 160)
    fun publishesAllIndependentRidgeTransfersInOneSubstep(helper: GameTestHelper) {
        verifyRidgePublication(helper, listOf(Vector3d.ZERO, Vector3d(0.0, 0.0, 2.0)))
    }

    private fun verifyRidgePublication(helper: GameTestHelper, offsets: List<Vector3d>) {
        val physics = SparkPhysics.get(helper.level)
        val block = helper.absolutePos(BlockPos.ZERO)
        val origin = Vector3d(block.x + .5, block.y + 8.0, block.z + .5)
        val checked = CompletableFuture<Unit>()
        val retired = CompletableFuture<Unit>()
        val installed = physics.submitTask("admit deforming pairs and their supports", PPhase.FRAME_PRE) {
            val space = physics.physicsSpace() as MultiBodySpace
            val previousGravity = space.getGravity(null)
            // Replay the same gravity and moving-end geometry as RidgeHandoffTest.
            space.setGravity(Vector3f(0f, -10f, 0f))
            val pairs = offsets.map { RidgePublicationFixture(physics, space, origin.add(it)) }
            observeStep(physics, checked) {
                try {
                    val stamp = requireNotNull(physics.substepStamp)
                    check(stamp.dtSeconds == RidgeHandoffScene.STEP_SECONDS && stamp.subdivisions == 1)
                    check(space.solverInfo.numIterations() == 20)
                    pairs.forEach { it.verify(stamp) }
                } finally {
                    physics.submitTask("retire the pairs and their supports", PPhase.FRAME_PRE) {
                        retired.completeWith {
                            pairs.forEach { it.retire() }
                            space.setGravity(previousGravity)
                        }
                    }.exceptionally {
                        retired.completeExceptionally(it)
                        Unit
                    }
                }
            }
        }
        helper.startSequence()
            .thenWaitUntil {
                helper.assertTrue(installed.isCompletedExceptionally || retired.isDone, "The ridge handoff and retirement finished")
            }
            .thenExecute {
                installed.join()
                checked.join()
                retired.join()
            }
            .thenSucceed()
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_manifold_witnesses", timeoutTicks = 160)
    fun ordinaryManifoldPublishesBothDoubleWitnesses(helper: GameTestHelper) {
        val physics = SparkPhysics.get(helper.level)
        val floorHeight = helper.absolutePos(BlockPos.ZERO).y + 8.0
        val centreX = 1_048_576.0 + 1.0 / 16.0
        val halfWidth = .375
        val halfHeight = .125
        // Start with a known normal separation between the two witnesses. The dyadic X
        // offset is smaller than the Float spacing at this location.
        val overlap = 1.0 / 256.0
        val checked = CompletableFuture<Unit>()
        val retired = CompletableFuture<Unit>()
        val installed = physics.submitTask("admit an ordinary double manifold fixture", PPhase.FRAME_PRE) {
            val space = physics.physicsSpace() as MultiBodySpace
            val floor = PhysicsRigidBody(ExactBoxShape(Vector3d(2.0, .5, 2.0)), 0f)
            floor.setPhysicsLocationDp(Vec3d(centreX, floorHeight - .5, .5))
            floor.collisionGroup = CollisionGroups.TERRAIN
            floor.setCollideWithGroups(CollisionGroups.NONE)
            val plate = PhysicsRigidBody(ExactBoxShape(Vector3d(halfWidth, halfHeight, .25)), 2f)
            plate.setPhysicsLocationDp(Vec3d(centreX, floorHeight + halfHeight - overlap, .5))
            plate.collisionGroup = CollisionGroups.PHYSICS_BODY
            plate.setCollideWithGroups(CollisionGroups.TERRAIN)
            val onPlate = ArrayList<PhysicsBodyEvent.ResolvedContact>()
            val onFloor = ArrayList<PhysicsBodyEvent.ResolvedContact>()
            val plateListener = plate.onResolvedContact { if (it.other === floor) onPlate.add(it) }
            val floorListener = floor.onResolvedContact { if (it.other === plate) onFloor.add(it) }
            physics.addBody(floor).join()
            physics.addBody(plate).join()
            observeStep(physics, checked) {
                try {
                    val stamp = requireNotNull(physics.substepStamp)
                    check(stamp.dtSeconds == 1.0 / 60 && stamp.subdivisions == 1 && space.solverInfo.numIterations() == 20)
                    check(onPlate.isNotEmpty() && onPlate.size == onFloor.size)
                    for ((plateContact, floorContact) in onPlate.zip(onFloor)) {
                        val platePoint = plateContact.snapshot.point
                        val floorPoint = floorContact.snapshot.point
                        check(plateContact.snapshot.substepStamp == stamp && floorContact.snapshot.substepStamp == stamp)
                        check(plateContact.otherPoint == floorPoint && floorContact.otherPoint == platePoint)
                        check(abs(floorPoint.y - floorHeight) < 1e-12 && abs(floorPoint.y - platePoint.y - overlap) < 1e-12)
                        check(abs(abs(platePoint.x - centreX) - halfWidth) < 1e-9) { "Lost double witness: $platePoint" }
                    }
                } finally {
                    physics.submitTask("retire the ordinary manifold fixture", PPhase.FRAME_PRE) {
                        retired.completeWith {
                            plateListener.dispose()
                            floorListener.dispose()
                            physics.removeBody(plate).join()
                            physics.removeBody(floor).join()
                        }
                    }.exceptionally {
                        retired.completeExceptionally(it)
                        Unit
                    }
                }
            }
        }
        helper.startSequence()
            .thenWaitUntil {
                helper.assertTrue(installed.isCompletedExceptionally || retired.isDone, "Ordinary manifold observation and retirement finished")
            }
            .thenExecute {
                installed.join()
                checked.join()
                retired.join()
            }
            .thenSucceed()
    }

    private class RidgePublicationFixture(
        private val physics: PhysicsLevel,
        private val space: MultiBodySpace,
        private val origin: Vector3d,
    ) {
        private val tree = RidgeHandoffScene.assembly(false, true, RidgeHandoffScene.INITIAL_RATE,
            RidgeHandoffScene.OUTER_RELATIVE_RATE, origin)
        private val firstEdge = origin.add(RidgeHandoffScene.FIRST_EDGE)
        private val nextEdge = origin.add(RidgeHandoffScene.NEXT_EDGE)
        private val supports = listOf(
            RidgeHandoffScene.support(firstEdge, RidgeHandoffScene.NL, false),
            RidgeHandoffScene.support(nextEdge, RidgeHandoffScene.NR, false),
        )
        private val fold = MultiBodyQueries.Point(1, RidgeHandoffScene.FOLD)
        private val query: MultiBodyQueries
        private val pair: MaterialSpanShape.FoldPair
        private val onMaterial = List(2) { ArrayList<PhysicsBodyEvent.ResolvedContact>() }
        private val onTerrain = List(2) { ArrayList<PhysicsBodyEvent.ResolvedContact>() }
        private val subscriptions: List<Subscription>

        init {
            supports.forEach { body ->
                body.collisionGroup = CollisionGroups.TERRAIN
                physics.addBody(body).join()
            }
            space.addMultiBody(tree)
            val carriers = List(2) { tree.getLink(it).collider }
            val start = MultiBodyQueries.Point(1, RidgeHandoffScene.START)
            val end = MultiBodyQueries.Point(2, RidgeHandoffScene.END)
            query = MultiBodyQueries(space, tree)
            pair = MaterialSpanShape.FoldPair(space, carriers[0], carriers[1], start, fold, end, -1,
                RidgeHandoffScene.Z, RidgeHandoffScene.HALF_HEIGHT, RidgeHandoffScene.HALF_WIDTH)
            subscriptions = carriers.indices.flatMap { i ->
                listOf(
                    carriers[i].onResolvedContact {
                        if (it.other === supports[i]) onMaterial[i].add(it)
                    },
                    supports[i].onResolvedContact {
                        if (it.other === carriers[i]) onTerrain[i].add(it)
                    },
                )
            }
        }

        fun verify(stamp: SubstepStamp) {
            val deflection = query.point(fold).position().subtract(origin.add(RidgeHandoffScene.FOLD))
            val oldGap = pair.pointSeparation(0, firstEdge, 0.0).orElseThrow()
            val nextGap = pair.pointSeparation(1, nextEdge, 0.0).orElseThrow()
            // Independent trajectory and impulse reference in deforming_ridge_reference.py.
            check(abs(deflection.x() - .0951074141663103) < 1e-7 && oldGap > 0 && abs(nextGap) < 1e-8) {
                "Ridge trajectory deflection=$deflection outgoing gap=$oldGap incoming gap=$nextGap"
            }
            val expected = listOf(.14047940280725, 13.8568772223546)
            val reactions = onMaterial.map { samples -> samples.sumOf { it.snapshot.impulse.dot(it.snapshot.normal) } }
            check(reactions.zip(expected).all { (actual, reference) -> abs(actual - reference) < 1e-6 }) {
                "Resolved ridge normal impulses expected=$expected actual=$reactions"
            }
            for (i in onMaterial.indices) {
                val action = onMaterial[i]
                val reaction = onTerrain[i]
                check(action.size == reaction.size && action.isNotEmpty())
                check((action + reaction).all { it.snapshot.substepStamp == stamp })
                for ((a, b) in action.zip(reaction)) {
                    check(a.otherPoint == b.snapshot.point && b.otherPoint == a.snapshot.point) {
                        "Ridge $i witnesses were not reciprocal: $a $b"
                    }
                }
                val net = (action + reaction).fold(Vec3.ZERO) { sum, event ->
                    sum.add(event.snapshot.impulse)
                }
                check(net.length() < 1e-10) { "Ridge $i action plus reaction is $net" }
            }
        }

        fun retire() {
            subscriptions.forEach { it.dispose() }
            space.removeMultiBody(tree)
            supports.forEach { physics.removeBody(it).join() }
        }
    }

    private class LoadedMaterial(space: MultiBodySpace, private val surface: Vector3d, private val mass: Double) {
        private val centre = MultiBodyQueries.Point(0, Vector3d.ZERO)
        private val bottom = MultiBodyQueries.Surface(
            MultiBodyQueries.Point(0, Vector3d(-.375, 0.0, 0.0)),
            MultiBodyQueries.Point(0, Vector3d(.375, 0.0, 0.0)),
            -1,
            Vector3d(0.0, 0.0, 1.0),
        )
        private val halfHeight = .125
        private val material = MultiBodyDefinition.Material(mass, Vector3d(1.0, 1.0, 1.0))
        val tree: MultiBody
        private val original = EmptyShape(false)
        val collider: MultiBodyCollider

        init {
            val link = MultiBodyDefinition.Link(
                material, MultiBodyDefinition.Joint.PRISMATIC, -1, Rotation3d.IDENTITY,
                Vector3d(0.0, 1.0, 0.0), Vector3d.ZERO, Vector3d.ZERO, true,
            )
            tree = MultiBodyDefinition(material, true, false, listOf(link)).create(0.0, 0.0)
            val origin = surface.add(Vector3d(0.0, halfHeight, 0.0))
            MultiBodyInitialState.initialize(
                tree, origin, Rotation3d.IDENTITY, Vector3d.ZERO, Vector3d.ZERO,
                doubleArrayOf(0.0), doubleArrayOf(0.0),
            )
            collider = tree.getLink(0).addCollider(original)
            collider.collisionGroup = CollisionGroups.TRACK_LINK
            collider.setCollideWithGroups(CollisionGroups.TERRAIN)
            collider.friction = 0f
            space.addMultiBody(tree)
        }

        private var query = MultiBodyQueries(space, tree)
        private var spring = newSpring(space)
        private var span = newSpan(space)

        // A two-newton preload gives the surface a known additional load at q=0.
        private fun newSpring(space: MultiBodySpace) =
            MultiBodyAttachment.suspension(space, tree, 0, 80.0, 2.0, -.025, 10.0)

        private fun newSpan(space: MultiBodySpace) = MaterialSpanShape(space, collider, bottom, halfHeight, .25)

        fun checkRetired() {
            check(collider.collisionShape === original)
            check(runCatching { query.point(centre) }.exceptionOrNull() is IllegalStateException)
            check(runCatching { spring.impulses() }.exceptionOrNull() is IllegalStateException)
            check(runCatching { span.pointSeparation(surface, 0.0) }.exceptionOrNull() is IllegalStateException)
        }

        fun rebind(space: MultiBodySpace) {
            checkRetired()
            query = MultiBodyQueries(space, tree)
            spring = newSpring(space)
            span = newSpan(space)
        }

        fun checkLoad(space: MultiBodySpace, support: PhysicsRigidBody) {
            val seconds = 1.0 / 60.0
            val actual = query.point(centre)
            val gap = span.pointSeparation(surface, 0.0).orElseThrow()
            var load = 0.0
            for (manifold in space.listManifoldIds()) {
                val a = PersistentManifolds.getBodyAId(manifold)
                val b = PersistentManifolds.getBodyBId(manifold)
                if ((a == collider.nativeId() && b == support.nativeId()) ||
                    (b == collider.nativeId() && a == support.nativeId())
                ) {
                    for (point in PersistentManifolds.listPointIds(manifold)) {
                        load += ManifoldPoints.getAppliedImpulse(point)
                    }
                }
            }
            val expected = (2.0 - mass * space.getGravity(null).y) * seconds
            check(abs(gap) < 1e-8 && abs(actual.velocity().y()) < 1e-8) {
                "Material state m=$mass gap=$gap velocity=${actual.velocity()} impulse=$load"
            }
            check(abs(spring.impulses()[0] + 2 * seconds) < 1e-9 && abs(load - expected) < 2e-6) {
                "Material support m=$mass actual=${actual.velocity()} impulse=$load expected=$expected"
            }
        }
    }

    @JvmStatic
    @GameTest(template = "empty", batch = "articulation_z_shared_load", timeoutTicks = 160)
    fun publishesSustainedSharedLoadThroughTheWorker(helper: GameTestHelper) {
        val physics = SparkPhysics.get(helper.level)
        val level = helper.level
        // The recorded sweep is in world coordinates and must not touch Minecraft terrain.
        for (cursor in BlockPos.betweenClosed(-2, 157, -16, 2, 164, 16)) {
            check(level.getBlockState(cursor).getCollisionShape(level, cursor).isEmpty) {
                "Shared load fixture intersects terrain at $cursor"
            }
        }
        val verified = CompletableFuture<Unit>()
        val start = System.nanoTime()
        val installed = physics.submitTask("cold installation of shared fold suspension", PPhase.FRAME_PRE) {
            val space = physics.physicsSpace() as MultiBodySpace
            val previousGravity = space.getGravity(null)
            space.setGravity(Vector3f.ZERO)
            val placement = System.nanoTime()
            val scene = try {
                SharedLoadScene.install(physics, space, Vector3d(0.0, 160.0, 0.0))
            } catch (error: Throwable) {
                space.setGravity(previousGravity)
                throw error
            }
            val installDuration = System.nanoTime() - placement
            val contacts = scene.contactBodies()
            val action = contacts.map { ArrayList<ContactSnapshot>() }
            val reaction = contacts.map { ArrayList<ContactSnapshot>() }
            val listeners = ArrayList<Subscription>()
            val retire = AutoCloseable {
                try {
                    listeners.asReversed().forEach(Subscription::dispose)
                    scene.close()
                } finally {
                    space.setGravity(previousGravity)
                }
            }
            try {
                for ((index, sides) in contacts.withIndex()) {
                    listeners += sides.carrier.onResolvedContact {
                        if (it.other === sides.support) action[index].add(it.snapshot)
                    }
                    listeners += sides.support.onResolvedContact {
                        if (it.other === sides.carrier) reaction[index].add(it.snapshot)
                    }
                }
                val observer = object : PhysicsTickListener {
                    override fun prePhysicsTick(space: PhysicsSpace, timeStep: Float) = scene.beforeStep()
                    override fun physicsTick(space: PhysicsSpace, timeStep: Float) = Unit
                }
                space.addTickListener(observer)
                listeners += Subscription { space.removeTickListener(observer) }
                var step = 0
                lateinit var post: Subscription
                post = physics.addPostStepListener {
                    val audit = runCatching {
                        val stamp = requireNotNull(physics.substepStamp)
                        check(stamp.dtSeconds == SharedLoadScene.STEP_SECONDS && stamp.subdivisions == 1)
                        check(space.solverInfo.numIterations() == 20)
                        val observations = scene.auditStep()
                        val samples = action.sumOf { it.size }
                        check(samples > 0) { "No support contact was published at step $step" }
                        for (index in contacts.indices) {
                            check(action[index].size == reaction[index].size)
                            for ((carrier, support) in action[index].zip(reaction[index])) {
                                check(carrier.substepStamp == stamp && support.substepStamp == stamp)
                                check(carrier.impulse.add(support.impulse).length() <= 1e-10)
                            }
                        }
                        val progress = physics.stepProgress
                        println("SHARED_WORKER pairs=${SharedLoadScene.PAIR_COUNT} step=$step stamp=${stamp.substep}" +
                            " samples=$samples springErrorNs=${observations.springErrorNs} gapM=${observations.minInstalledGapM}" +
                            " lagSeconds=${progress.lagSeconds} pending=${progress.pendingSteps}" +
                            " beforeInstallNanos=${placement - start} installNanos=$installDuration")
                    }
                    action.forEach { it.clear() }
                    reaction.forEach { it.clear() }
                    if (step == 0) space.setGravity(Vector3f(0f, -10f, 0f))
                    if (step == 30 || audit.isFailure) {
                        post.dispose()
                        physics.submitTask("retire shared fold suspension", PPhase.FRAME_PRE) {
                            verified.completeWith { retire.use { audit.getOrThrow() } }
                        }.exceptionally {
                            verified.completeExceptionally(it)
                            Unit
                        }
                    }
                    step++
                }
                listeners += post
            } catch (error: Throwable) {
                retire.use { throw error }
            }
        }
        helper.startSequence()
            .thenWaitUntil {
                helper.assertTrue(verified.isDone || installed.isCompletedExceptionally, "Shared load fixture finished")
            }
            .thenExecute {
                installed.join()
                verified.join()
            }
            .thenSucceed()
    }

    private fun observeStep(physics: PhysicsLevel, future: CompletableFuture<Unit>, checks: () -> Unit) {
        lateinit var observation: Subscription
        observation = physics.addPostStepListener {
            observation.dispose()
            future.completeWith(checks)
        }
    }

    private fun requestRecovery(space: PhysicsSpace) {
        space.addTickListener(object : PhysicsTickListener {
            override fun prePhysicsTick(space: PhysicsSpace, timeStep: Float) {
                space.removeTickListener(this)
                throw IllegalStateException("GameTest requests PhysicsLevel recovery")
            }

            override fun physicsTick(space: PhysicsSpace, timeStep: Float) = Unit
        })
    }

    private inline fun CompletableFuture<Unit>.completeWith(checks: () -> Unit) {
        try {
            checks()
            complete(Unit)
        } catch (failure: Throwable) {
            completeExceptionally(failure)
        }
    }
}
