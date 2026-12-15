package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.PhysicsTickListener;
import com.jme3.bullet.objects.PhysicsRigidBody;
import java.util.Objects;
import java.util.function.LongSupplier;

/** Physics-thread-owned finite constraint installed in the multibody world's island solver. */
public final class MultiBodyAttachment implements AutoCloseable, PhysicsTickListener {
    private final Thread owner = Thread.currentThread();
    private final MultiBodySpace space;
    private final MultiBody tree;
    private final PhysicsRigidBody anchor;
    private final MultiBody anchorTree;
    private final ArticulationResources binding;
    private long handle;

    private MultiBodyAttachment(MultiBodySpace space, MultiBody tree, int link, PhysicsRigidBody anchor,
                                MultiBody anchorTree, int anchorLink, double[] definition) {
        this(space, tree, anchor, anchorTree, () -> anchorTree == null
                ? create(space.nativeId(), tree.nativeId(), link, anchor == null ? 0 : anchor.nativeId(), definition)
                : createTreeCapture(space.nativeId(), tree.nativeId(), link, anchorTree.nativeId(), anchorLink, definition));
    }

    private MultiBodyAttachment(MultiBodySpace space, MultiBody tree, PhysicsRigidBody anchor,
                                MultiBody anchorTree, LongSupplier install) {
        this.space = Objects.requireNonNull(space);
        this.tree = Objects.requireNonNull(tree);
        this.anchor = anchor;
        this.anchorTree = anchorTree;
        ArticulationNative.load();
        handle = install.getAsLong();
        ArticulationResources registration = null;
        try {
            long anchorTreeId = anchorTree != null ? anchorTree.nativeId() : 0;
            registration = ArticulationResources.bind(space, tree.nativeId(), anchor, anchorTreeId, this::close);
        } catch (RuntimeException | Error failure) {
            if (registration != null) {
                registration.detach();
            }
            remove(space.nativeId(), handle);
            throw failure;
        }
        binding = registration;
    }

    /** Inelastic prismatic bounds in m, with a maximum stop impulse in N s. */
    public static MultiBodyAttachment prismaticTravel(MultiBodySpace space, MultiBody tree, int link,
                                                      double lower, double upper, double maxImpulse) {
        return new MultiBodyAttachment(space, tree, null, null,
                () -> createTravel(space.nativeId(), tree.nativeId(), link, lower, upper, maxImpulse));
    }

    /** Stock Featherstone prismatic bounds in m without the coupled-travel dense solver hook. */
    public static MultiBodyAttachment prismaticLimit(MultiBodySpace space, MultiBody tree, int link,
                                                     double lower, double upper, double maxImpulse) {
        return new MultiBodyAttachment(space, tree, null, null,
                () -> createSimpleTravel(space.nativeId(), tree.nativeId(), link, lower, upper, maxImpulse));
    }

    /**
     * Stock Featherstone 1-DOF joint bounds (m for prismatic, rad for revolute), maxImpulse in N*s or N*m*s.
     * Accepts prismatic and revolute links; {@link #prismaticLimit} keeps its prismatic-only check.
     */
    public static MultiBodyAttachment jointLimit(MultiBodySpace space, MultiBody tree, int link,
                                                 double lower, double upper, double maxImpulse) {
        return new MultiBodyAttachment(space, tree, null, null,
                () -> createJointLimit(space.nativeId(), tree.nativeId(), link, lower, upper, maxImpulse));
    }

    /**
     * Apply an instantaneous 1-DOF generalized impulse (N*s for prismatic, N*m*s for revolute) to [link].
     * The response is M^-1 times the unit joint row on a private inertia snapshot, written straight into
     * the tree's velocity buffer, so linear and angular momentum of the whole tree change consistently.
     * Must run on the world's physics thread; the tree must be admitted to [space].
     */
    public static void applyJointImpulse(MultiBodySpace space, MultiBody tree, int link, double impulse) {
        requireAdmitted(space, tree);
        applyJointImpulse(space.nativeId(), tree.nativeId(), link, impulse);
    }

    /**
     * Apply an instantaneous world-space linear impulse (N*s) at [pointWorld] (m) on [link] (-1 = base).
     * Same response model as {@link #applyJointImpulse}; the tree's total linear momentum changes by exactly
     * [impulseWorld] and its angular momentum about the world origin by pointWorld x impulseWorld.
     */
    public static void applyPointImpulse(MultiBodySpace space, MultiBody tree, int link,
                                         Vector3d impulseWorld, Vector3d pointWorld) {
        requireAdmitted(space, tree);
        Objects.requireNonNull(impulseWorld, "impulseWorld");
        Objects.requireNonNull(pointWorld, "pointWorld");
        applyPointImpulse(space.nativeId(), tree.nativeId(), link,
                impulseWorld.x(), impulseWorld.y(), impulseWorld.z(),
                pointWorld.x(), pointWorld.y(), pointWorld.z());
    }

    private static void requireAdmitted(MultiBodySpace space, MultiBody tree) {
        Objects.requireNonNull(space, "space");
        Objects.requireNonNull(tree, "tree");
        if (!space.hasAssignedNativeObject() || !tree.hasAssignedNativeObject()
                || !space.getMultiBodyList().contains(tree)) {
            throw new IllegalStateException("Impulse requires a live world and a tree admitted to it");
        }
        ArticulationNative.load();
    }

    /** Single-tree mutable generalized constraint row, inactive until configured. */
    public static MultiBodyAttachment weightedRow(MultiBodySpace space, MultiBody tree) {
        return new MultiBodyAttachment(space, tree, null, null,
                () -> createWeightedRow(space.nativeId(), tree.nativeId()));
    }

    /** k in N/m, d in N s/m, rest coordinate in m, bilateral force bound in N. */
    public static MultiBodyAttachment suspension(MultiBodySpace space, MultiBody tree, int link,
            double stiffness, double damping, double restPosition, double maxForce) {
        return new MultiBodyAttachment(space, tree, link, null, null, -1,
                new double[]{stiffness, damping, maxForce, restPosition});
    }

    /** Three compliant world axes. Local anchors are in m and each axis has a bilateral impulse bound in N s. */
    public static MultiBodyAttachment capture(MultiBodySpace space, MultiBody tree, MultiBodyQueries.Point point,
            PhysicsRigidBody anchor, Vector3d localAnchor, double stiffness, double damping, double maxImpulse) {
        Objects.requireNonNull(anchor);
        return new MultiBodyAttachment(space, tree, point.link(), anchor, null, -1,
                captureDefinition(point.local(), localAnchor, stiffness, damping, maxImpulse));
    }

    /** Compliant point capture within one articulated tree or between two admitted trees. */
    public static MultiBodyAttachment capturePoints(MultiBodySpace space, MultiBody tree, MultiBodyQueries.Point point,
            MultiBody anchorTree, MultiBodyQueries.Point anchorPoint, double stiffness, double damping, double maxImpulse) {
        return new MultiBodyAttachment(space, tree, point.link(), null, Objects.requireNonNull(anchorTree),
                anchorPoint.link(), captureDefinition(point.local(), anchorPoint.local(), stiffness, damping, maxImpulse));
    }

    private static double[] captureDefinition(Vector3d a, Vector3d b, double stiffness, double damping, double limit) {
        return new double[]{stiffness, damping, limit, a.x(), a.y(), a.z(), b.x(), b.y(), b.z()};
    }

    /** Circle centred on the indicated link's COM (base = -1), with radius in metres. */
    public record Circle(int link, double radius) {}

    /**
     * Capture the lower common-tangent point on endpoint. The neighbour sets
     * the tangent direction and receives its share of the reaction. Both
     * circles use the same non-spinning frame and anchor tree as a junction.
     */
    public static MultiBodyAttachment captureTangent(MultiBodySpace space, MultiBody tree, MultiBodyQueries.Point point,
            MultiBody anchorTree, int frameLink, Circle endpoint, Circle neighbor,
            double stiffness, double damping, double maxImpulse) {
        // Reversing an edge leaves its lower normal unchanged. The equal
        // normals give the tangent point, and the two contributions to the
        // neighbour's Jacobian sum in its shared generalized coordinates.
        return captureTangent(space, tree, point, anchorTree, frameLink, neighbor, endpoint, neighbor,
                stiffness, damping, maxImpulse);
    }

    /**
     * Capture the junction of two lower external tangents to three consecutive circles.
     * Centres are projected into the frame's YZ plane (Y up, Z along the path).
     * The middle circle sets the lateral coordinate. All circles belong to anchorTree.
     */
    public static MultiBodyAttachment captureTangent(MultiBodySpace space, MultiBody tree, MultiBodyQueries.Point point,
            MultiBody anchorTree, int frameLink, Circle first, Circle middle, Circle last,
            double stiffness, double damping, double maxImpulse) {
        int[] links = {first.link(), middle.link(), last.link()};
        double[] radii = {first.radius(), middle.radius(), last.radius()};
        var capture = capturePoints(space, tree, point, anchorTree, new MultiBodyQueries.Point(frameLink, Vector3d.ZERO),
                stiffness, damping, maxImpulse);
        try {
            bindTangent(space.nativeId(), capture.handle, links, radii);
            return capture;
        } catch (RuntimeException | Error failure) {
            capture.close();
            throw failure;
        }
    }

    /** Configure a weighted row in joint space (`J[dof(link_k)] = weight_k`). */
    public void updateJointRow(int[] links, double[] weights, double gap, double stiffness, double damping,
                               double lowerImpulse, double upperImpulse, double desiredVelocity) {
        requireOwner();
        if (handle == 0) throw new IllegalStateException("Attachment is closed");
        updateWeightedJointRow(space.nativeId(), handle, links, weights, gap, stiffness, damping,
                lowerImpulse, upperImpulse, desiredVelocity);
    }

    /** Configure a weighted row as a weighted sum of world-point contact Jacobians along [direction]. */
    public void updatePointRow(int[] links, double[] pointsWorld, double[] weights, Vector3d direction,
                               double gap, double stiffness, double damping, double lowerImpulse,
                               double upperImpulse, double desiredVelocity) {
        requireOwner();
        if (handle == 0) throw new IllegalStateException("Attachment is closed");
        Objects.requireNonNull(direction, "direction");
        updateWeightedPointRow(space.nativeId(), handle, links, pointsWorld, weights,
                direction.x(), direction.y(), direction.z(), gap, stiffness, damping,
                lowerImpulse, upperImpulse, desiredVelocity);
    }

    /**
     * Group the first friction direction of the specified links on static ground
     * with weighted point contacts. The group is an otherwise inactive weighted
     * row, scoped to this tree. The budget is an impulse (N s) per fixed step.
     */
    public void configureFrictionGroup(int[] links, double maxImpulse, double longitudinal, double lateral) {
        requireOwner();
        if (handle == 0) throw new IllegalStateException("Attachment is closed");
        configureGroup(space.nativeId(), handle, links, maxImpulse, longitudinal, lateral);
    }

    /** Set zero-motion contact axes for the group's static-ground links. A zero
     * axle returns control to the contact callback. minUp is a world Y cosine. */
    public void setPassiveFrictionFrame(Vector3d axle, double minUp, double wallFriction) {
        requireOwner();
        if (handle == 0) throw new IllegalStateException("Attachment is closed");
        passiveFrame(space.nativeId(), handle, axle.x(), axle.y(), axle.z(), minUp, wallFriction);
    }

    /**
     * Restrict the group's longitudinal friction projection during active drive.
     * {@code driveSign = 0} keeps bilateral bounds [-bound, +bound]; {@code +1} or {@code -1}
     * allows full traction along that sign of the forward tangent while capping opposing
     * braking impulse at {@code rollingRatio * normal}.
     */
    public void setDriveDirection(int driveSign, double rollingRatio) {
        requireOwner();
        if (handle == 0) throw new IllegalStateException("Attachment is closed");
        driveDirection(space.nativeId(), handle, driveSign, rollingRatio);
    }

    /** Pair the two tangents with nonnegative hard and optional compliant support rows. */
    public void bindFrictionPair(MultiBodyAttachment normal, MultiBodyAttachment compliant,
                                 MultiBodyAttachment forward, MultiBodyAttachment lateral) {
        requireOwner();
        if (handle == 0) throw new IllegalStateException("Attachment is closed");
        bindPair(space.nativeId(), handle, sibling(normal), compliant == null ? 0 : sibling(compliant),
                sibling(forward), sibling(lateral));
    }

    private long sibling(MultiBodyAttachment row) {
        if (row.space != space || row.tree != tree || row.handle == 0 || row == this) {
            throw new IllegalArgumentException("Friction rows must be live siblings on the same tree");
        }
        return row.handle;
    }

    /** Deactivate a weighted row so it emits no solver row until updated again. */
    public void deactivateRow() {
        requireOwner();
        if (handle == 0) throw new IllegalStateException("Attachment is closed");
        deactivateWeightedRow(space.nativeId(), handle);
    }

    /** Row impulses in N s. Capture rows apply along negative world X, Y, Z on the tree. */
    public double[] impulses() {
        requireOwner();
        if (handle == 0) throw new IllegalStateException("Attachment is closed");
        return read(space.nativeId(), handle);
    }

    /** Stored elastic energy in joules for a suspension with an authored rest coordinate. */
    public double storedElasticEnergy() {
        requireOwner();
        if (handle == 0) {
            throw new IllegalStateException("Attachment is closed");
        }
        return readSpringEnergy(space.nativeId(), handle);
    }

    private void requireOwner() {
        if (Thread.currentThread() != owner) throw new IllegalStateException("Constraint owner thread mismatch");
    }

    private void retireRemovedOwners() {
        if (handle == 0) return;
        var trees = space.getMultiBodyList();
        if (!trees.contains(tree) || (anchorTree != null && !trees.contains(anchorTree))
                || (anchor != null && !space.contains(anchor))) {
            close();
        }
    }

    @Override
    public void prePhysicsTick(PhysicsSpace world, float dt) { retireRemovedOwners(); }

    @Override
    public void physicsTick(PhysicsSpace world, float dt) {}

    @Override
    public void close() {
        requireOwner();
        if (handle == 0) return;
        remove(space.nativeId(), handle);
        handle = 0;
        binding.detach();
    }

    private static native long createTravel(long space, long tree, int link, double lower, double upper, double maxImpulse);
    private static native long createJointLimit(long space, long tree, int link, double lower, double upper, double maxImpulse);
    private static native void applyJointImpulse(long space, long tree, int link, double impulse);
    private static native void applyPointImpulse(long space, long tree, int link,
            double ix, double iy, double iz, double px, double py, double pz);
    private static native long createSimpleTravel(long space, long tree, int link, double lower, double upper, double maxImpulse);
    private static native long createWeightedRow(long space, long tree);
    private static native void updateWeightedJointRow(long space, long handle, int[] links, double[] weights,
            double gap, double stiffness, double damping, double lowerImpulse, double upperImpulse,
            double desiredVelocity);
    private static native void updateWeightedPointRow(long space, long handle, int[] links, double[] pointsWorld,
            double[] weights, double dirX, double dirY, double dirZ, double gap, double stiffness, double damping,
            double lowerImpulse, double upperImpulse, double desiredVelocity);
    private static native void configureGroup(long space, long handle, int[] links, double maxImpulse,
                                              double longitudinal, double lateral);
    private static native void passiveFrame(long space, long handle, double x, double y, double z,
                                            double minUp, double wallFriction);
    private static native void driveDirection(long space, long handle, int driveSign, double rollingRatio);
    private static native void bindPair(long space, long handle, long normal, long compliant, long forward, long lateral);
    private static native void deactivateWeightedRow(long space, long handle);
    private static native long create(long space, long tree, int link, long anchor, double[] definition);
    private static native long createTreeCapture(long space, long tree, int link, long anchorTree,
                                                int anchorLink, double[] definition);
    private static native double[] read(long space, long handle);
    private static native double readSpringEnergy(long space, long handle);
    private static native void bindTangent(long space, long handle, int[] links, double[] radii);
    private static native void remove(long space, long handle);
}
