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
        this(space, carrier, surface, halfHeight, halfWidth, null, false, -2, null);
    }

    private MaterialSpanShape(MultiBodySpace space, MultiBodyCollider carrier, MultiBodyQueries.Surface surface,
                              double halfHeight, double halfWidth, MultiBodyQueries.Point neighbor, boolean atStart,
                              int peerLink, double[] crease) {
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
        } else if (crease == null) {
            var local = neighbor.local();
            setNativeId(createFoldSpan(space.nativeId(), carrier.nativeId(), a.link(), b.link(), surface.directorLink(),
                    geometry, neighbor.link(), local.x(), local.y(), local.z(), atStart, peerLink));
        } else {
            var local = neighbor.local();
            setNativeId(createCreaseSpan(space.nativeId(), carrier.nativeId(), a.link(), b.link(), surface.directorLink(),
                    geometry, neighbor.link(), local.x(), local.y(), local.z(), atStart, peerLink, crease[0], crease[1]));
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

    /**
     * Two hulls on one tree with a single shared fold, section size and director.
     *
     * <p>The fold is either a point owned by a link ({@link #FoldPair(MultiBodySpace, MultiBodyCollider,
     * MultiBodyCollider, MultiBodyQueries.Point, MultiBodyQueries.Point, MultiBodyQueries.Point, int, Vector3d,
     * double, double)}), which moves under load and supports the continuous phase steps, or an interpolated
     * crease ({@link #interpolated}) with no degree of freedom, which the owner places between steps and which
     * only takes the private trial step.
     */
    public static final class FoldPair implements AutoCloseable, PhysicsTickListener {
        /** The requested geometry could not replace the currently installed fold. */
        public static final class CreaseRejectedException extends IllegalStateException {
            private CreaseRejectedException(String message) {
                super(message);
            }
        }

        private final MaterialSpanShape first;
        private final MaterialSpanShape second;
        private final boolean interpolated;
        private double fraction = Double.NaN;
        private double height = Double.NaN;
        private ArticulationResources binding;
        private boolean listenerRegistered;
        private boolean closed;

        public FoldPair(MultiBodySpace space, MultiBodyCollider a, MultiBodyCollider b, MultiBodyQueries.Point start,
                        MultiBodyQueries.Point fold, MultiBodyQueries.Point end, int directorLink,
                        Vector3d director, double halfHeight, double halfWidth) {
            this(space, a, b, start, Objects.requireNonNull(fold), end, directorLink, director, halfHeight, halfWidth,
                    null);
        }

        /**
         * A pair whose crease is p = (1 - fraction) start + fraction end + height n, with n the unit
         * normal director x (end - start) of the chord. fraction is inside (0, 1) and height in metres
         * is finite. Contact loads on either hull reach only the owners of start and end.
         */
        public static FoldPair interpolated(MultiBodySpace space, MultiBodyCollider a, MultiBodyCollider b,
                                            MultiBodyQueries.Point start, MultiBodyQueries.Point end, int directorLink,
                                            Vector3d director, double halfHeight, double halfWidth,
                                            double fraction, double height) {
            requireCrease(fraction, height);
            return new FoldPair(space, a, b, start, null, end, directorLink, director, halfHeight, halfWidth,
                    new double[]{fraction, height});
        }

        private FoldPair(MultiBodySpace space, MultiBodyCollider a, MultiBodyCollider b, MultiBodyQueries.Point start,
                         MultiBodyQueries.Point fold, MultiBodyQueries.Point end, int directorLink,
                         Vector3d director, double halfHeight, double halfWidth, double[] crease) {
            if (a == b || a.getMultiBody() != b.getMultiBody()) {
                throw new IllegalArgumentException("Expected distinct carriers on the same tree");
            }
            interpolated = crease != null;
            // The native crease end of each span is evaluated from start and end; the point
            // passed there only fills the owner slot.
            var left = new MultiBodyQueries.Surface(start, interpolated ? end : fold, directorLink, director);
            var right = new MultiBodyQueries.Surface(interpolated ? start : fold, end, directorLink, director);
            first = new MaterialSpanShape(space, a, left, halfHeight, halfWidth, end, false, b.linkIndex(), crease);
            if (interpolated) {
                fraction = crease[0];
                height = crease[1];
            }
            try {
                second = new MaterialSpanShape(space, b, right, halfHeight, halfWidth, start, true, a.linkIndex(),
                        crease);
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

        private static void requireCrease(double fraction, double height) {
            if (!(fraction > 0 && fraction < 1) || !Double.isFinite(height)) {
                throw new IllegalArgumentException("Expected a crease fraction inside (0, 1) and a finite height");
            }
        }

        public boolean isInterpolated() { return interpolated; }

        /** Current crease fraction; NaN for a link-owned fold. */
        public double creaseFraction() { return fraction; }

        /** Current crease height in metres; NaN for a link-owned fold. */
        public double creaseHeight() { return height; }

        /**
         * Move the interpolated crease between steps on the owner thread and refresh both hulls.
         * @throws CreaseRejectedException if the requested geometry cannot replace the installed hulls
         *                                  and the previous crease is kept
         */
        public void setCrease(double fraction, double height) {
            requireLive();
            if (!interpolated) throw new IllegalStateException("A link-owned fold is moved by its link");
            requireCrease(fraction, height);
            setPairCrease(first.space.nativeId(), first.carrier.nativeId(), first.nativeId(),
                    second.carrier.nativeId(), second.nativeId(), fraction, height);
            this.fraction = fraction;
            this.height = height;
        }

        /** World position of the interpolated crease at the current tree pose, in metres. */
        public Vector3d creasePoint() {
            requireLive();
            if (!interpolated) throw new IllegalStateException("Read a link-owned fold through MultiBodyQueries");
            double[] point = new double[3];
            readCreasePoint(first.space.nativeId(), first.carrier.nativeId(), first.nativeId(), point);
            return new Vector3d(point[0], point[1], point[2]);
        }

        /** Apply the same tangential velocity target to both spans on the owner thread. */
        public void setContactMotion(Vector3d worldVelocity, double frictionLimit) {
            requireLive();
            first.configureContactMotion(second, Objects.requireNonNull(worldVelocity), frictionLimit);
        }

        /** Return both spans to their passive contact settings. */
        public void clearContactMotion() {
            requireLive();
            first.configureContactMotion(second, null, 0);
        }

        private void requireLive() {
            if (Thread.currentThread() != first.owner || closed) {
                throw new IllegalStateException("Expected a live fold pair on its owner thread");
            }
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
     * Set the desired world velocity of the material relative to a passive contact partner in m/s.
     * Touching contacts project it into their tangent plane. The limit caps the pair's combined
     * coefficient of friction. A zero target with a positive limit is a bounded sticking request.
     */
    public void setContactMotion(Vector3d worldVelocity, double frictionLimit) {
        configureContactMotion(null, Objects.requireNonNull(worldVelocity), frictionLimit);
    }

    /** Return the installed span to its passive contact settings on the owner thread. */
    public void clearContactMotion() {
        configureContactMotion(null, null, 0);
    }

    private void configureContactMotion(MaterialSpanShape peer, Vector3d worldVelocity, double frictionLimit) {
        requireLive();
        if (!Double.isFinite(frictionLimit) || frictionLimit < 0) {
            throw new IllegalArgumentException("Expected a finite nonnegative friction limit");
        }
        var velocity = worldVelocity == null ? Vector3d.ZERO : worldVelocity;
        configureContactMotion(space.nativeId(), carrier.nativeId(), nativeId(),
                peer == null ? 0 : peer.carrier.nativeId(), peer == null ? 0 : peer.nativeId(),
                worldVelocity != null, velocity.x(), velocity.y(), velocity.z(), frictionLimit);
    }

    private void requireLive() {
        if (Thread.currentThread() != owner || closed) {
            throw new IllegalStateException("Expected a live material span on its owner thread");
        }
    }

    /**
     * Read signed separation in metres from the installed hull on the owner thread.
     * Negative means overlap with the probe sphere and zero means touching.
     * An installed span of zero length returns an empty result.
     */
    public OptionalDouble pointSeparation(Vector3d worldPoint, double radius) {
        requireLive();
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
    private static native long createCreaseSpan(long space, long carrier, int a, int b, int director,
            double[] geometry, int neighbor, double x, double y, double z, boolean atStart, int peerLink,
            double fraction, double height);
    private static native void setPairCrease(long space, long carrierA, long shapeA, long carrierB, long shapeB,
            double fraction, double height);
    private static native void readCreasePoint(long space, long carrier, long shape, double[] point);
    private static native void configureContactMotion(long space, long carrier, long shape,
            long peerCarrier, long peerShape, boolean enabled, double x, double y, double z, double frictionLimit);
    private static native double readPointSeparation(long space, long carrier, long shape,
            double x, double y, double z, double radius);
}
