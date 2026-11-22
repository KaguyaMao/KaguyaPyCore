package cn.solarmoon.spark_core.gametest

import cn.solarmoon.spark_core.physics.articulation.ExactBoxShape
import cn.solarmoon.spark_core.physics.articulation.MaterialSpanShape
import cn.solarmoon.spark_core.physics.articulation.MultiBodyAttachment
import cn.solarmoon.spark_core.physics.articulation.MultiBodyDefinition
import cn.solarmoon.spark_core.physics.articulation.MultiBodyInitialState
import cn.solarmoon.spark_core.physics.articulation.MultiBodyQueries
import cn.solarmoon.spark_core.physics.articulation.Rotation3d
import cn.solarmoon.spark_core.physics.articulation.Vector3d
import cn.solarmoon.spark_core.physics.body.CollisionGroups
import cn.solarmoon.spark_core.physics.level.PhysicsLevel
import com.jme3.bullet.MultiBody
import com.jme3.bullet.MultiBodySpace
import com.jme3.bullet.collision.shapes.EmptyShape
import com.jme3.bullet.objects.MultiBodyCollider
import com.jme3.bullet.objects.PhysicsRigidBody
import com.simsilica.mathd.Quatd
import com.simsilica.mathd.Vec3d

/** Folded spans with opposing longitudinal slips, all coupled to the same floating chassis. */
internal class SharedLoadScene private constructor(private val physics: PhysicsLevel, private val space: MultiBodySpace) : AutoCloseable {
    data class ContactBodies(val carrier: MultiBodyCollider, val support: PhysicsRigidBody)
    data class Audit(val springErrorNs: Double, val minInstalledGapM: Double)

    private data class Edge(val point: Vector3d, val body: PhysicsRigidBody)
    private data class Span(val shape: MaterialSpanShape.FoldPair, val edges: List<Edge>)
    private data class Wheel(val arm: Vector3d, val spring: MultiBodyAttachment)

    private val cleanup = ArrayDeque<() -> Unit>()
    private val spans = ArrayList<Span>(PAIR_COUNT)
    private val wheels = ArrayList<Wheel>(2 * PAIR_COUNT)
    private lateinit var frameMotion: MultiBodyQueries
    private lateinit var beforePositions: DoubleArray
    private lateinit var belt: MultiBody

    private fun install(origin: Vector3d) {
        belt = makeBelt(origin)
        addTree(belt)

        val chassisLinks = ArrayList<MultiBodyDefinition.Link>(2 * PAIR_COUNT)
        for (pair in 0 until PAIR_COUNT) {
            val lateral = Z.multiply(lateralOffset(pair))
            val edges = List(2) { span -> addSupport(origin, lateral, span) }
            val link = pair * 3
            val shape = MaterialSpanShape.FoldPair(
                space, belt.getLink(link).collider, belt.getLink(link + 2).collider,
                center(link), center(link + 1), center(link + 2), -1, Z, HALF_HEIGHT, HALF_WIDTH,
            )
            cleanup.addFirst(shape::close)
            spans += Span(shape, edges)
            for (end in listOf(0, 2)) {
                chassisLinks += prismatic(WHEEL, CENTERS[end].add(lateral))
            }
        }

        val chassis = MultiBodyDefinition(FRAME, false, false, chassisLinks).create(0.0, 0.0)
        initialize(chassis, origin, DoubleArray(chassisLinks.size))
        for (link in chassisLinks.indices) {
            chassis.getLink(link).addCollider(EmptyShape(false))
        }
        addTree(chassis)

        for (link in chassisLinks.indices) {
            val pair = link / 2
            val side = link % 2
            val end = side * 2
            val capture = MultiBodyAttachment.capturePoints(
                space, belt, center(pair * 3 + end), chassis, center(link), 600.0, 30.0, 5.0,
            )
            cleanup.addFirst(capture::close)
            val spring = MultiBodyAttachment.suspension(
                space, chassis, link, SPRING_STIFFNESS, SPRING_DAMPING, REST[side], SPRING_LIMIT,
            )
            cleanup.addFirst(spring::close)
            wheels += Wheel(CENTERS[end].add(Z.multiply(lateralOffset(pair))), spring)
        }

        frameMotion = MultiBodyQueries(space, chassis)
        cleanup.addFirst(frameMotion::close)
    }

    private fun addTree(tree: MultiBody) {
        cleanup.addFirst {
            if (space.multiBodyList.contains(tree)) space.removeMultiBody(tree)
        }
        space.addMultiBody(tree)
    }

    private fun addSupport(origin: Vector3d, lateral: Vector3d, span: Int): Edge {
        val fraction = if (span == 0) .375 else .625
        val faceStart = UNDERSIDE[span]
        val faceEnd = UNDERSIDE[span + 1]
        val point = faceStart.add(faceEnd.subtract(faceStart).multiply(fraction)).add(lateral).add(origin)
        val normal = NORMALS[span]
        val angle = Math.atan2(-normal.x(), normal.y()) + .25
        val halfLength = .0625
        val halfDepth = .125
        // At +.25 rad to the underside, the local (+length, +depth) edge supports the span.
        val offset = Vector3d(
            halfLength * Math.cos(angle) - halfDepth * Math.sin(angle),
            halfLength * Math.sin(angle) + halfDepth * Math.cos(angle), 0.0,
        )
        val boxCenter = point.subtract(offset)
        val support = PhysicsRigidBody(ExactBoxShape(Vector3d(halfLength, halfDepth, .18)), 0f)
        support.setPhysicsLocationDp(Vec3d(boxCenter.x(), boxCenter.y(), boxCenter.z()))
        support.setPhysicsRotationDp(Quatd(0.0, 0.0, Math.sin(angle / 2), Math.cos(angle / 2)))
        support.friction = .4f
        support.collisionGroup = CollisionGroups.TERRAIN
        cleanup.addFirst { physics.removeBody(support).join() }
        physics.addBody(support).join()
        return Edge(point, support)
    }

    fun contactBodies(): List<ContactBodies> = buildList {
        for ((pair, span) in spans.withIndex()) {
            for ((side, edge) in span.edges.withIndex()) {
                add(ContactBodies(belt.getLink(3 * pair + 2 * side).collider, edge.body))
            }
        }
    }

    fun beforeStep() {
        val axis = frameMotion.direction(-1, Y)
        val origin = frameMotion.point(center(-1)).position()
        beforePositions = DoubleArray(wheels.size) { index ->
            val location = frameMotion.point(center(index)).position()
            location.subtract(origin).dot(axis) - wheels[index].arm.y()
        }
    }

    fun auditStep(): Audit {
        val afterRates = frameMotion.generalizedVelocity()
        var maximumError = 0.0
        for ((index, wheel) in wheels.withIndex()) {
            // Backward Euler spring impulse uses the end-of-step displacement and rate.
            val jointRate = afterRates[6 + index]
            val displacement = beforePositions[index] + STEP_SECONDS * jointRate - REST[index % 2]
            val expected = -STEP_SECONDS * (SPRING_STIFFNESS * displacement + SPRING_DAMPING * jointRate)
            val bound = SPRING_LIMIT * STEP_SECONDS
            maximumError = Math.max(maximumError, Math.abs(expected.coerceIn(-bound, bound) - wheel.spring.impulses()[0]))
        }
        var minimumGap = Double.POSITIVE_INFINITY
        for ((pair, span) in spans.withIndex()) {
            for ((side, edge) in span.edges.withIndex()) {
                val gap = span.shape.pointSeparation(3 * pair + 2 * side, edge.point, 0.0)
                if (gap.isPresent) minimumGap = Math.min(minimumGap, gap.asDouble)
            }
        }
        check(maximumError <= 2e-7 && minimumGap.isFinite() && minimumGap > -.005) {
            "Spring residual $maximumError N s, installed gap $minimumGap m"
        }
        return Audit(maximumError, minimumGap)
    }

    override fun close() {
        var failure: Throwable? = null
        while (cleanup.isNotEmpty()) {
            try {
                cleanup.removeFirst().invoke()
            } catch (error: Throwable) {
                if (failure == null) failure = error else if (failure !== error) failure.addSuppressed(error)
            }
        }
        failure?.let { throw it }
    }

    companion object {
        const val PAIR_COUNT = 16
        const val STEP_SECONDS = 1.0 / 60

        private const val HALF_HEIGHT = RidgeHandoffScene.HALF_HEIGHT
        private const val HALF_WIDTH = RidgeHandoffScene.HALF_WIDTH
        private const val SPRING_STIFFNESS = 300.0 // N/m
        private const val SPRING_DAMPING = 2.0 // N s/m
        private const val SPRING_LIMIT = 50.0 // N
        private val REST = doubleArrayOf(-.03125, -.0625) // m
        private val Y = RidgeHandoffScene.Y
        private val Z = RidgeHandoffScene.Z
        private val CENTERS = listOf(RidgeHandoffScene.START, RidgeHandoffScene.FOLD, RidgeHandoffScene.END)
        private val NORMALS = List(2) { side -> Z.cross(CENTERS[side + 1].subtract(CENTERS[side])).normalized() }
        private val UNDERSIDE = run {
            val miter = NORMALS[0].add(NORMALS[1]).multiply(HALF_HEIGHT / (1 + NORMALS[0].dot(NORMALS[1])))
            listOf(
                CENTERS[0].subtract(NORMALS[0].multiply(HALF_HEIGHT)),
                CENTERS[1].subtract(miter),
                CENTERS[2].subtract(NORMALS[1].multiply(HALF_HEIGHT)),
            )
        }
        private val INERTIA = Vector3d(1.0, 1.0, 1.0)
        private val WHEEL = MultiBodyDefinition.Material(2.0, INERTIA)
        private val FRAME = MultiBodyDefinition.Material(8.0, INERTIA)
        private val MIDSPAN = MultiBodyDefinition.Material(3.0, INERTIA)
        private val RIGHT_END = MultiBodyDefinition.Material(4.0, INERTIA)

        fun install(physics: PhysicsLevel, space: MultiBodySpace, origin: Vector3d): SharedLoadScene {
            val scene = SharedLoadScene(physics, space)
            try {
                scene.install(origin)
                return scene
            } catch (error: Throwable) {
                try {
                    scene.close()
                } catch (cleanupError: Throwable) {
                    if (cleanupError !== error) error.addSuppressed(cleanupError)
                }
                throw error
            }
        }

        private fun lateralOffset(pair: Int): Double = (2 * pair - PAIR_COUNT + 1).toDouble()

        private fun center(link: Int) = MultiBodyQueries.Point(link, Vector3d.ZERO)

        private fun initialize(tree: MultiBody, origin: Vector3d, rates: DoubleArray) {
            MultiBodyInitialState.initialize(
                tree, origin, Rotation3d.IDENTITY, Vector3d.ZERO, Vector3d.ZERO, DoubleArray(rates.size), rates,
            )
        }

        private fun prismatic(material: MultiBodyDefinition.Material, arm: Vector3d) = MultiBodyDefinition.Link(
            material, MultiBodyDefinition.Joint.PRISMATIC, -1, Rotation3d.IDENTITY, Y, arm, Vector3d.ZERO, true,
        )

        private fun makeBelt(origin: Vector3d): MultiBody {
            val links = ArrayList<MultiBodyDefinition.Link>(3 * PAIR_COUNT)
            val rates = DoubleArray(5 * PAIR_COUNT)
            for (pair in 0 until PAIR_COUNT) {
                val lateral = Z.multiply(lateralOffset(pair))
                links += prismatic(WHEEL, CENTERS[0].add(lateral))
                links += MultiBodyDefinition.Link(
                    MIDSPAN, MultiBodyDefinition.Joint.PLANAR, -1, Rotation3d.IDENTITY,
                    Z, CENTERS[1].add(lateral), Vector3d.ZERO, true,
                )
                links += prismatic(RIGHT_END, CENTERS[2].add(lateral))
                val longitudinalRate = if (pair % 2 == 0) .12 else -.12
                doubleArrayOf(-.35, 0.0, -.35, longitudinalRate, -.35).copyInto(rates, 5 * pair)
            }
            val tree = MultiBodyDefinition(WHEEL, true, false, links).create(0.0, 0.0)
            initialize(tree, origin, rates)
            for (link in links.indices) {
                if (link % 3 == 1) continue
                val collider = tree.getLink(link).addCollider(EmptyShape(false))
                collider.collisionGroup = CollisionGroups.TRACK_LINK
                collider.setCollideWithGroups(CollisionGroups.TERRAIN)
                collider.friction = .5f
            }
            return tree
        }
    }
}
