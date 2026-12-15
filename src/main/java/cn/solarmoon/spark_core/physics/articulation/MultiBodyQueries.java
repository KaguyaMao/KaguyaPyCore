package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.util.NativeLibrary;

import java.util.Arrays;
import java.util.List;
import java.util.Objects;

/**
 * Physics-thread-owned queries of an admitted, double-precision Bullet tree.
 * Does not own the tree or advance the world. Close before removal/rebuilding.
 */
public final class MultiBodyQueries implements AutoCloseable {
    private final Thread owner = Thread.currentThread();
    private final MultiBodySpace space;
    private final MultiBody tree;
    private final int linkCount;
    private final ArticulationResources binding;
    private boolean closed;

    public MultiBodyQueries(MultiBodySpace space, MultiBody tree) {
        this.space = Objects.requireNonNull(space, "space");
        this.tree = Objects.requireNonNull(tree, "tree");
        if (!NativeLibrary.isDoublePrecision()) {
            throw new IllegalStateException("MultiBody queries require actual double-precision Bullet");
        }
        if (Thread.currentThread() != owner || !space.hasAssignedNativeObject()
                || !tree.hasAssignedNativeObject() || !space.getMultiBodyList().contains(tree)) {
            throw new IllegalStateException("Query requires its original live admitted world and tree");
        }
        this.linkCount = tree.countConfiguredLinks();
        ArticulationNative.load();
        // Native glue records the actual world-creation thread, independently
        // of this wrapper's owner. Reject binding on an arbitrary caller thread.
        inspectVelocity(space.nativeId(), tree.nativeId());
        binding = ArticulationResources.bind(space, tree.nativeId(), 0, this::close);
    }

    /** Link -1 denotes the floating/fixed base. Local point is in metres. */
    public record Point(int link, Vector3d local) {
        public Point {
            Objects.requireNonNull(local, "local");
            if (link < -1) {
                throw new IllegalArgumentException("Link must be -1 or nonnegative");
            }
        }
    }

    /** World impulse at a local point, plus an independent world torque impulse. */
    public record Wrench(Point point, Vector3d linear, Vector3d angular) {
        public Wrench {
            Objects.requireNonNull(point, "point");
            Objects.requireNonNull(linear, "linear");
            Objects.requireNonNull(angular, "angular");
        }
    }

    /** Detached world values: metres, m/s, rad/s, kg and local kg*m^2. */
    public record PointState(Vector3d position, Vector3d velocity,
            Vector3d angularVelocity, double mass, Vector3d localInertia) {}

    /** World velocities at a body's centre of mass, in m/s and rad/s. */
    public record LinkMotion(Vector3d linear, Vector3d angular) {}

    /**
     * Detached single-JNI kinematics snapshot of the entire tree (base + all links,
     * plus 1-DOF joint positions and velocities). Pure-Java local point/direction
     * transforms match {@link #point(Point)} and {@link #direction(int, Vector3d)}.
     */
    public static final class TreeKinematics {
        private static final int STRIDE = 17;
        private final int numLinks;
        private final double[] data;
        private final int jointPosOffset;
        private final int jointVelOffset;

        private TreeKinematics(int numLinks, double[] data) {
            this.numLinks = numLinks;
            this.data = data;
            this.jointPosOffset = (numLinks + 1) * STRIDE;
            this.jointVelOffset = this.jointPosOffset + numLinks;
        }

        public int linkCount() {
            return numLinks;
        }

        private int bodyOffset(int link) {
            if (link < -1 || link >= numLinks) {
                throw new IllegalArgumentException("Link is outside the configured tree: " + link);
            }
            return (link + 1) * STRIDE;
        }

        public Vector3d position(int link) {
            int o = bodyOffset(link);
            return new Vector3d(data[o], data[o + 1], data[o + 2]);
        }

        public Vector3d pointPosition(int link, Vector3d local) {
            Objects.requireNonNull(local, "local");
            int o = bodyOffset(link);
            if (local.x() == 0.0 && local.y() == 0.0 && local.z() == 0.0) {
                return new Vector3d(data[o], data[o + 1], data[o + 2]);
            }
            double rx = rotateX(data[o + 3], data[o + 4], data[o + 5], data[o + 6], local.x(), local.y(), local.z());
            double ry = rotateY(data[o + 3], data[o + 4], data[o + 5], data[o + 6], local.x(), local.y(), local.z());
            double rz = rotateZ(data[o + 3], data[o + 4], data[o + 5], data[o + 6], local.x(), local.y(), local.z());
            return new Vector3d(data[o] + rx, data[o + 1] + ry, data[o + 2] + rz);
        }

        public Vector3d direction(int link, Vector3d local) {
            Objects.requireNonNull(local, "local");
            int o = bodyOffset(link);
            double qx = data[o + 3], qy = data[o + 4], qz = data[o + 5], qw = data[o + 6];
            return new Vector3d(
                    rotateX(qx, qy, qz, qw, local.x(), local.y(), local.z()),
                    rotateY(qx, qy, qz, qw, local.x(), local.y(), local.z()),
                    rotateZ(qx, qy, qz, qw, local.x(), local.y(), local.z()));
        }

        public PointState point(int link, Vector3d local) {
            Objects.requireNonNull(local, "local");
            int o = bodyOffset(link);
            double px = data[o], py = data[o + 1], pz = data[o + 2];
            double vx = data[o + 7], vy = data[o + 8], vz = data[o + 9];
            double wx = data[o + 10], wy = data[o + 11], wz = data[o + 12];
            if (local.x() != 0.0 || local.y() != 0.0 || local.z() != 0.0) {
                double qx = data[o + 3], qy = data[o + 4], qz = data[o + 5], qw = data[o + 6];
                double rx = rotateX(qx, qy, qz, qw, local.x(), local.y(), local.z());
                double ry = rotateY(qx, qy, qz, qw, local.x(), local.y(), local.z());
                double rz = rotateZ(qx, qy, qz, qw, local.x(), local.y(), local.z());
                px += rx;
                py += ry;
                pz += rz;
                vx += wy * rz - wz * ry;
                vy += wz * rx - wx * rz;
                vz += wx * ry - wy * rx;
            }
            return new PointState(
                    new Vector3d(px, py, pz),
                    new Vector3d(vx, vy, vz),
                    new Vector3d(wx, wy, wz),
                    data[o + 13],
                    new Vector3d(data[o + 14], data[o + 15], data[o + 16]));
        }

        public PointState point(Point point) {
            Objects.requireNonNull(point, "point");
            return point(point.link(), point.local());
        }

        public double jointPosition(int link) {
            if (link < 0 || link >= numLinks) {
                throw new IllegalArgumentException("Joint link out of range: " + link);
            }
            return data[jointPosOffset + link];
        }

        public double jointVelocity(int link) {
            if (link < 0 || link >= numLinks) {
                throw new IllegalArgumentException("Joint link out of range: " + link);
            }
            return data[jointVelOffset + link];
        }

        public double[] jointPositions() {
            return Arrays.copyOfRange(data, jointPosOffset, jointPosOffset + numLinks);
        }

        public double[] jointVelocities() {
            return Arrays.copyOfRange(data, jointVelOffset, jointVelOffset + numLinks);
        }

        private static double rotateX(double qx, double qy, double qz, double qw, double vx, double vy, double vz) {
            double tx = 2.0 * (qy * vz - qz * vy);
            double ty = 2.0 * (qz * vx - qx * vz);
            double tz = 2.0 * (qx * vy - qy * vx);
            return vx + qw * tx + (qy * tz - qz * ty);
        }

        private static double rotateY(double qx, double qy, double qz, double qw, double vx, double vy, double vz) {
            double tx = 2.0 * (qy * vz - qz * vy);
            double ty = 2.0 * (qz * vx - qx * vz);
            double tz = 2.0 * (qx * vy - qy * vx);
            return vy + qw * ty + (qz * tx - qx * tz);
        }

        private static double rotateZ(double qx, double qy, double qz, double qw, double vx, double vy, double vz) {
            double tx = 2.0 * (qy * vz - qz * vy);
            double ty = 2.0 * (qz * vx - qx * vz);
            double tz = 2.0 * (qx * vy - qy * vx);
            return vz + qw * tz + (qx * ty - qy * tx);
        }
    }

    /** Capture the entire tree's poses, velocities, inertias and 1-DOF joint states in one JNI call. */
    public TreeKinematics kinematics() {
        requireLive();
        double[] packed = inspectTreeKinematics(space.nativeId(), tree.nativeId());
        return new TreeKinematics(linkCount, packed);
    }

    /** True when Bullet's native Featherstone deactivation has put this tree to sleep. */
    public boolean isSleeping() {
        requireLive();
        return !inspectAwake(space.nativeId(), tree.nativeId());
    }

    /** Wake this tree and activate its base and all link colliders immediately. */
    public void wakeUp() {
        requireLive();
        wakeUpTree(space.nativeId(), tree.nativeId());
    }

    /** Read the base, then each link in index order, on the world's creation thread. */
    public static List<LinkMotion> linkMotions(MultiBodySpace space, MultiBody tree) {
        if (!space.hasAssignedNativeObject() || !tree.hasAssignedNativeObject()) {
            throw new IllegalStateException("Motion read requires a live world and tree");
        }
        ArticulationNative.load();
        double[] values = inspectLinkMotions(space.nativeId(), tree.nativeId());
        var motions = new java.util.ArrayList<LinkMotion>(values.length / 6);
        for (int offset = 0; offset < values.length; offset += 6) {
            motions.add(new LinkMotion(vector(values, offset), vector(values, offset + 3)));
        }
        return List.copyOf(motions);
    }

    /** Three owners in this tree. The director's local vector must be unit length. */
    public record Surface(Point endpointA, Point endpointB, int directorLink, Vector3d localDirector) {
        public Surface {
            Objects.requireNonNull(endpointA, "endpointA");
            Objects.requireNonNull(endpointB, "endpointB");
            Objects.requireNonNull(localDirector, "localDirector");
            if (directorLink < -1 || Math.abs(localDirector.length() - 1) > 1e-12) {
                throw new IllegalArgumentException("A valid director owner and unit direction are required");
            }
        }
    }

    public MaterialSurface surface(Surface owners) {
        Vector3d director = direction(owners.directorLink(), owners.localDirector());
        return new MaterialSurface(point(owners.endpointA()).position(),
                point(owners.endpointB()).position(), director);
    }

    /** Rotate a local direction directly; no subtraction of large world positions. */
    public Vector3d direction(int link, Vector3d local) {
        requirePoint(new Point(link, local));
        return vector(inspectDirection(space.nativeId(), tree.nativeId(), link,
                local.x(), local.y(), local.z()), 0);
    }

    public Vector3d surfaceVelocity(Surface owners, MaterialSurface.Coordinate coordinate) {
        MaterialSurface surface = surface(owners);
        return surface.velocity(coordinate, point(owners.endpointA()).velocity(),
                point(owners.endpointB()).velocity(),
                point(new Point(owners.directorLink(), Vector3d.ZERO)).angularVelocity());
    }

    /** All three physical reactions are aggregated before mass response. */
    public Response surfaceResponse(Surface owners, MaterialSurface.Coordinate coordinate, Vector3d impulse) {
        MaterialSurface.Reaction reaction = surface(owners).transpose(coordinate, impulse);
        return response(surfaceLoads(owners, reaction));
    }

    private static List<Wrench> surfaceLoads(Surface owners, MaterialSurface.Reaction reaction) {
        return List.of(new Wrench(owners.endpointA(), reaction.endpointA(), Vector3d.ZERO),
                new Wrench(owners.endpointB(), reaction.endpointB(), Vector3d.ZERO),
                new Wrench(new Point(owners.directorLink(), Vector3d.ZERO), Vector3d.ZERO, reaction.directorAngular()));
    }

    /** The material point's velocity change per world-axis unit impulse (1/kg). */
    public record SurfaceMobility(Vector3d alongX, Vector3d alongY, Vector3d alongZ) {
        public SurfaceMobility {
            Objects.requireNonNull(alongX);
            Objects.requireNonNull(alongY);
            Objects.requireNonNull(alongZ);
        }

        public Vector3d velocityChange(Vector3d impulse) {
            return alongX.multiply(impulse.x()).add(alongY.multiply(impulse.y())).add(alongZ.multiply(impulse.z()));
        }
    }

    /** All nine entries of J M^-1 J^T at this surface coordinate, in world axes. */
    public SurfaceMobility surfaceMobility(Surface owners, MaterialSurface.Coordinate coordinate) {
        MaterialSurface material = surface(owners);
        var axes = List.of(new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1));
        var loads = new java.util.ArrayList<Wrench>(9);
        for (var axis : axes) {
            loads.addAll(surfaceLoads(owners, material.transpose(coordinate, axis)));
        }
        var packed = pack(loads);
        double[] rows = inspectSurfaceAxes(space.nativeId(), tree.nativeId(), packed.links(), packed.values());
        int stride = rows.length / 3;
        int dofs = (stride - 2) / 2;
        Vector3d[] columns = new Vector3d[3];
        for (int column = 0; column < 3; ++column) {
            double[] values = new double[3];
            int response = stride * column + dofs;
            for (int row = 0; row < 3; ++row) {
                for (int j = 0; j < dofs; ++j) {
                    values[row] += rows[stride * row + j] * rows[response + j];
                }
            }
            columns[column] = vector(values, 0);
        }
        return new SurfaceMobility(columns[0], columns[1], columns[2]);
    }

    /** Fresh immutable response. Generalized ordering is Bullet angular3/linear3/joints. */
    public static final class Response {
        private final double[] jacobian;
        private final double[] deltaVelocity;
        private final double speed;
        private final double inverseMass;

        private Response(double[] values) {
            int count = (values.length - 2) / 2;
            jacobian = java.util.Arrays.copyOfRange(values, 0, count);
            deltaVelocity = java.util.Arrays.copyOfRange(values, count, 2 * count);
            speed = values[2 * count];
            inverseMass = values[2 * count + 1];
        }

        public double[] jacobian() {
            return jacobian.clone();
        }

        public double[] deltaVelocity() {
            return deltaVelocity.clone();
        }

        /** J*v; watts when the supplied wrench is interpreted as a force. */
        public double speed() {
            return speed;
        }

        /** J*M^-1*J^T; inverse kg only for a unit translational force row. */
        public double inverseMass() {
            return inverseMass;
        }
    }

    public PointState point(Point point) {
        requirePoint(point);
        double[] values = inspectPoint(space.nativeId(), tree.nativeId(), point.link(),
                point.local().x(), point.local().y(), point.local().z());
        return new PointState(vector(values, 0), vector(values, 3), vector(values, 6),
                values[9], vector(values, 10));
    }

    public double[] generalizedVelocity() {
        requireLive();
        return inspectVelocity(space.nativeId(), tree.nativeId());
    }

    /**
     * Joint coordinates indexed by link [0 .. numLinks-1]: m for prismatic, rad for revolute, 0.0 for fixed links.
     * For a multi-DOF joint only the first component is reported.
     */
    public double[] jointPositions() {
        requireLive();
        return inspectJointPositions(space.nativeId(), tree.nativeId());
    }

    /** Joint velocities indexed like {@link #jointPositions()}: m/s or rad/s, 0.0 for fixed links. */
    public double[] jointVelocities() {
        requireLive();
        return inspectJointVelocities(space.nativeId(), tree.nativeId());
    }

    /**
     * Sum all same-tree loads before applying inverse articulated inertia.
     * Retains cross terms and zero-rank reactions. No impulse is installed.
     */
    public Response response(List<Wrench> loads) {
        requireLive();
        List<Wrench> copy = List.copyOf(loads);
        var packed = pack(copy);
        return new Response(inspectResponse(space.nativeId(), tree.nativeId(), packed.links(), packed.values()));
    }

    private record PackedLoads(int[] links, double[] values) {}

    private PackedLoads pack(List<Wrench> copy) {
        int[] links = new int[copy.size()];
        double[] values = new double[9 * copy.size()];
        for (int index = 0; index < copy.size(); ++index) {
            Wrench load = copy.get(index);
            requirePoint(load.point());
            links[index] = load.point().link();
            put(values, 9 * index, load.point().local());
            put(values, 9 * index + 3, load.linear());
            put(values, 9 * index + 6, load.angular());
        }
        return new PackedLoads(links, values);
    }

    private void requirePoint(Point point) {
        requireLive();
        Objects.requireNonNull(point, "point");
        if (point.link() >= linkCount) {
            throw new IllegalArgumentException("Point owner is outside the configured tree");
        }
    }

    private void requireLive() {
        if (Thread.currentThread() != owner) {
            throw new IllegalStateException("MultiBody queries belong to their physics thread");
        }
        // Native owner_removal.cpp invokes binding.release (this::close) whenever the tree
        // leaves space, and C++ admitted() also verifies membership; avoid copying the world's
        // MultiBody list on every query call.
        if (closed || !space.hasAssignedNativeObject() || !tree.hasAssignedNativeObject()) {
            close();
            throw new IllegalStateException("Query requires its original live admitted world and tree");
        }
    }

    @Override
    public void close() {
        if (Thread.currentThread() != owner) {
            throw new IllegalStateException("MultiBody queries belong to their physics thread");
        }
        closed = true;
        if (binding != null) {
            binding.detach();
        }
    }

    private static Vector3d vector(double[] values, int offset) {
        return new Vector3d(values[offset], values[offset + 1], values[offset + 2]);
    }

    private static void put(double[] values, int offset, Vector3d vector) {
        values[offset] = vector.x();
        values[offset + 1] = vector.y();
        values[offset + 2] = vector.z();
    }

    private static native double[] inspectTreeKinematics(long space, long tree);
    private static native boolean inspectAwake(long space, long tree);
    private static native void wakeUpTree(long space, long tree);
    private static native double[] inspectPoint(long space, long tree, int link,
            double x, double y, double z);
    private static native double[] inspectVelocity(long space, long tree);
    private static native double[] inspectJointPositions(long space, long tree);
    private static native double[] inspectJointVelocities(long space, long tree);
    private static native double[] inspectLinkMotions(long space, long tree);
    private static native double[] inspectDirection(long space, long tree, int link,
            double x, double y, double z);
    private static native double[] inspectSurfaceAxes(long space, long tree, int[] links, double[] loads);
    private static native double[] inspectResponse(long space, long tree, int[] links, double[] loads);
}
