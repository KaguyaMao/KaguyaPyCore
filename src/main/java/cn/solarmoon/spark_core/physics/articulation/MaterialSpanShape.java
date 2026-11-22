package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.PhysicsTickListener;
import com.jme3.bullet.collision.shapes.CollisionShape;
import com.jme3.bullet.objects.MultiBodyCollider;
import java.util.Objects;
import java.util.OptionalDouble;

/** One material span on an admitted collider. Close before removing or rebinding the owner. */
public final class MaterialSpanShape extends CollisionShape implements PhysicsTickListener, AutoCloseable {
    private final Thread owner = Thread.currentThread();
    private final MultiBodySpace space;
    private final MultiBodyCollider carrier;
    private final CollisionShape original;
    private ArticulationResources binding;
    private boolean listenerRegistered;
    private boolean closed;

    public MaterialSpanShape(MultiBodySpace space, MultiBodyCollider carrier, MultiBodyQueries.Surface surface,
                             double halfHeight, double halfWidth) {
        this(space, carrier, surface, halfHeight, halfWidth, null, false, -2);
    }

    private MaterialSpanShape(MultiBodySpace space, MultiBodyCollider carrier, MultiBodyQueries.Surface surface,
                              double halfHeight, double halfWidth, MultiBodyQueries.Point neighbor, boolean atStart, int peerLink) {
        this.space = Objects.requireNonNull(space);
        this.carrier = Objects.requireNonNull(carrier);
        this.original = Objects.requireNonNull(carrier.getCollisionShape());
        Objects.requireNonNull(surface);
        var a = surface.endpointA();
        var b = surface.endpointB();
        var axis = surface.localDirector();
        ArticulationNative.load();
        double[] geometry = {a.local().x(), a.local().y(), a.local().z(), b.local().x(), b.local().y(),
                b.local().z(), axis.x(), axis.y(), axis.z(), halfHeight, halfWidth};
        if (neighbor == null) {
            setNativeId(create(space.nativeId(), carrier.nativeId(), a.link(), b.link(), surface.directorLink(), geometry));
        } else {
            var local = neighbor.local();
            setNativeId(createFoldSpan(space.nativeId(), carrier.nativeId(), a.link(), b.link(), surface.directorLink(),
                    geometry, neighbor.link(), local.x(), local.y(), local.z(), atStart, peerLink));
        }
        try {
            carrier.attachShape(this);
            refresh(space.nativeId(), carrier.nativeId(), nativeId(), true);
            if (neighbor == null) {
                binding = ArticulationResources.bind(space, carrier.getMultiBody().nativeId(), 0, this::close);
                space.addTickListener(this);
                listenerRegistered = true;
            }
        } catch (RuntimeException | Error failure) {
            if (binding != null) {
                binding.detach();
            }
            carrier.attachShape(original);
            refresh(space.nativeId(), carrier.nativeId(), original.nativeId(), true);
            throw failure;
        }
    }

    /** Two hulls on one tree with a single shared fold, section size and director. */
    public static final class FoldPair implements AutoCloseable, PhysicsTickListener {
        private final MaterialSpanShape first;
        private final MaterialSpanShape second;
        private ArticulationResources binding;
        private boolean listenerRegistered;
        private boolean closed;

        public FoldPair(MultiBodySpace space, MultiBodyCollider a, MultiBodyCollider b, MultiBodyQueries.Point start,
                        MultiBodyQueries.Point fold, MultiBodyQueries.Point end, int directorLink,
                        Vector3d director, double halfHeight, double halfWidth) {
            if (a == b || a.getMultiBody() != b.getMultiBody()) {
                throw new IllegalArgumentException("Expected distinct carriers on the same tree");
            }
            var left = new MultiBodyQueries.Surface(start, fold, directorLink, director);
            var right = new MultiBodyQueries.Surface(fold, end, directorLink, director);
            first = new MaterialSpanShape(space, a, left, halfHeight, halfWidth, end, false, b.linkIndex());
            try {
                second = new MaterialSpanShape(space, b, right, halfHeight, halfWidth, start, true, a.linkIndex());
            } catch (RuntimeException | Error failure) {
                first.close();
                throw failure;
            }
            try {
                binding = ArticulationResources.bind(space, a.getMultiBody().nativeId(), 0, this::close);
                space.addTickListener(this);
                listenerRegistered = true;
            } catch (RuntimeException | Error failure) {
                close();
                throw failure;
            }
        }

        private void refreshInstalled() {
            if (closed) return;
            if (!first.isInstalled() || !second.isInstalled()) {
                close();
                return;
            }
            refreshPair(first.space.nativeId(), first.carrier.nativeId(), first.nativeId(),
                    second.carrier.nativeId(), second.nativeId());
        }

        /** Read the installed boundary of the span carried by this link (or -1 for the base). */
        public OptionalDouble pointSeparation(int carrierLink, Vector3d worldPoint, double radius) {
            if (carrierLink == first.carrier.linkIndex()) {
                return first.pointSeparation(worldPoint, radius);
            }
            if (carrierLink == second.carrier.linkIndex()) {
                return second.pointSeparation(worldPoint, radius);
            }
            throw new IllegalArgumentException("Expected a carrier link of this fold pair");
        }

        @Override
        public void prePhysicsTick(PhysicsSpace world, float seconds) { refreshInstalled(); }

        @Override
        public void physicsTick(PhysicsSpace world, float seconds) { refreshInstalled(); }

        @Override
        public void close() {
            if (Thread.currentThread() != first.owner) throw new IllegalStateException("Fold pair owner thread mismatch");
            if (closed) return;
            if (listenerRegistered) {
                first.space.removeTickListener(this);
                listenerRegistered = false;
            }
            try {
                second.close();
            } finally {
                first.close();
            }
            closed = true;
            if (binding != null) {
                binding.detach();
            }
        }
    }

    private boolean isInstalled() {
        return space.contains(carrier) && carrier.getCollisionShape() == this;
    }

    /**
     * Read signed separation in metres from the installed hull on the owner thread.
     * Negative means overlap with the probe sphere and zero means touching.
     * An installed span of zero length returns an empty result.
     */
    public OptionalDouble pointSeparation(Vector3d worldPoint, double radius) {
        if (Thread.currentThread() != owner || closed) {
            throw new IllegalStateException("Expected a live material span on its owner thread");
        }
        Objects.requireNonNull(worldPoint);
        if (!Double.isFinite(radius) || radius < 0) {
            throw new IllegalArgumentException("Expected a finite nonnegative probe radius");
        }
        double separation = readPointSeparation(space.nativeId(), carrier.nativeId(), nativeId(),
                worldPoint.x(), worldPoint.y(), worldPoint.z(), radius);
        if (separation == Double.POSITIVE_INFINITY) {
            return OptionalDouble.empty();
        }
        return OptionalDouble.of(separation);
    }

    private void refreshInstalled() {
        if (closed) return;
        if (!isInstalled()) {
            close();
            return;
        }
        refresh(space.nativeId(), carrier.nativeId(), nativeId(), false);
    }

    @Override
    public void prePhysicsTick(PhysicsSpace world, float seconds) { refreshInstalled(); }

    @Override
    public void physicsTick(PhysicsSpace world, float seconds) { refreshInstalled(); }

    @Override
    public void close() {
        if (Thread.currentThread() != owner) throw new IllegalStateException("Material collider owner thread mismatch");
        if (closed) return;
        if (listenerRegistered) {
            space.removeTickListener(this);
            listenerRegistered = false;
        }
        if (carrier.getCollisionShape() == this) {
            carrier.attachShape(original);
            if (space.contains(carrier)) refresh(space.nativeId(), carrier.nativeId(), original.nativeId(), true);
        }
        closed = true;
        if (binding != null) {
            binding.detach();
        }
    }

    private static native long create(long space, long carrier, int a, int b, int director, double[] geometry);
    private static native long createFoldSpan(long space, long carrier, int a, int b, int director,
            double[] geometry, int neighbor, double x, double y, double z, boolean atStart, int peerLink);
    private static native void refresh(long space, long carrier, long installedShape, boolean changed);
    private static native void refreshPair(long space, long carrierA, long shapeA, long carrierB, long shapeB);
    private static native double readPointSeparation(long space, long carrier, long shape,
            double x, double y, double z, double radius);
}
