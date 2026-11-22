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
            long otherOwner = anchor != null ? anchor.nativeId() : anchorTree != null ? anchorTree.nativeId() : 0;
            registration = ArticulationResources.bind(space, tree.nativeId(), otherOwner, this::close);
            space.addTickListener(this);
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

    /** Row impulses in N s. Capture rows apply along negative world X, Y, Z on the tree. */
    public double[] impulses() {
        requireOwner();
        retireRemovedOwners();
        if (handle == 0) throw new IllegalStateException("Attachment is closed");
        return read(space.nativeId(), handle);
    }

    /** Stored elastic energy in joules for a suspension with an authored rest coordinate. */
    public double storedElasticEnergy() {
        requireOwner();
        retireRemovedOwners();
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
        space.removeTickListener(this);
        binding.detach();
    }

    private static native long createTravel(long space, long tree, int link, double lower, double upper, double maxImpulse);
    private static native long create(long space, long tree, int link, long anchor, double[] definition);
    private static native long createTreeCapture(long space, long tree, int link, long anchorTree,
                                                int anchorLink, double[] definition);
    private static native double[] read(long space, long handle);
    private static native double readSpringEnergy(long space, long handle);
    private static native void bindTangent(long space, long handle, int[] links, double[] radii);
    private static native void remove(long space, long handle);
}
