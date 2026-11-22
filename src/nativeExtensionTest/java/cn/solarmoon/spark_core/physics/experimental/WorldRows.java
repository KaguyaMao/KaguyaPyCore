package cn.solarmoon.spark_core.physics.experimental;

import com.jme3.bullet.PhysicsSoftSpace;
import com.jme3.bullet.objects.PhysicsRigidBody;

import java.util.ArrayList;
import java.util.Collections;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;

/** Experimental world-owned solver, rather than nested per-vehicle replacements.
 * Call only between native updates, on the constructing physics thread. A single
 * block currently joins all registered mechanisms into one island; correctness
 * and lifecycle can be checked before introducing a per-island optimization.
 * This deliberately remains outside the production source set and artifact. */
final class WorldRows implements AutoCloseable {
    private final PhysicsSoftSpace space;
    private final Thread thread = Thread.currentThread();
    private final Map<Object,Mechanism> owners = new IdentityHashMap<>();
    private final ArrayList<Mechanism> mechanisms = new ArrayList<>();
    private List<PhysicsRigidBody> bodies = List.of();
    private MultiBodyRows nativeRows;
    private boolean closed;

    WorldRows(PhysicsSoftSpace space) { this.space = java.util.Objects.requireNonNull(space); }

    final class Mechanism implements AutoCloseable {
        private final Object owner;
        private final List<PhysicsRigidBody> bodies;
        private float[] coefficients = new float[0],bounds = new float[0],compliance = new float[0];
        private boolean removed;

        private Mechanism(Object owner,List<PhysicsRigidBody> bodies) {
            this.owner = owner; this.bodies = List.copyOf(bodies);
        }

        /** One atomic detached velocity-row snapshot. No native state changes
         * until the world owner prepares the combined block. */
        void update(float[] coefficients,float[] bounds,float[] compliance) {
            requireLive();
            if (removed) throw new IllegalStateException("Mechanism is closed");
            if (bounds.length%3 != 0 || compliance.length != bounds.length/3
                    || coefficients.length != compliance.length*bodies.size()*6)
                throw new IllegalArgumentException("Six coefficients per body and three bounds per row required");
            for (float value : coefficients) if (!Float.isFinite(value)) throw new IllegalArgumentException("Finite row coefficients required");
            for (float value : bounds) if (!Float.isFinite(value)) throw new IllegalArgumentException("Finite row bounds required");
            for (int row = 0; row < compliance.length; ++row)
                if (!Float.isFinite(compliance[row]) || compliance[row] < 0 || bounds[row*3+1] > bounds[row*3+2])
                    throw new IllegalArgumentException("Ordered bounds and nonnegative finite compliance required");
            this.coefficients = coefficients.clone(); this.bounds = bounds.clone(); this.compliance = compliance.clone();
        }

        @Override public void close() {
            requireThread();
            if (removed) return;
            if (closed) { removed = true; return; }
            owners.remove(owner); mechanisms.remove(this); removed = true; rebuild();
        }
    }

    Mechanism attach(Object owner,List<PhysicsRigidBody> participants) {
        requireLive();
        if (owner == null || owners.containsKey(owner) || participants.size() < 2)
            throw new IllegalArgumentException("Distinct owner and live participants required");
        Set<PhysicsRigidBody> distinct = Collections.newSetFromMap(new IdentityHashMap<>());
        for (var body : participants) {
            if (body == null || body.getCollisionSpace() != space || !body.isDynamic() || body.isKinematic()
                    || !distinct.add(body) || bodies.contains(body))
                throw new IllegalArgumentException("Each live dynamic body has exactly one mechanism owner");
            for (var factor : List.of(body.getLinearFactor(null),body.getAngularFactor(null)))
                if (factor.x != 1 || factor.y != 1 || factor.z != 1)
                    throw new IllegalArgumentException("Unit dynamic factors required");
        }
        var mechanism = new Mechanism(owner,participants); mechanisms.add(mechanism); owners.put(owner,mechanism);
        rebuild(); return mechanism;
    }

    private void rebuild() {
        if (nativeRows != null) { nativeRows.close(); nativeRows = null; }
        bodies = mechanisms.stream().flatMap(m -> m.bodies.stream()).toList();
        if (!bodies.isEmpty()) {
            if (bodies.size() < 2) throw new IllegalStateException("A live world block requires at least two bodies");
            nativeRows = new MultiBodyRows(space,bodies);
            nativeRows.setEqualityBlock(true); nativeRows.setProjectedContacts(true);
            prepare();
        }
    }

    void prepare() {
        requireLive();
        if (nativeRows == null) return;
        int rowCount = mechanisms.stream().mapToInt(m -> m.compliance.length).sum(),count = bodies.size(),rowOffset = 0,bodyOffset = 0;
        var coefficients = new float[rowCount*count*6]; var bounds = new float[rowCount*3]; var compliance = new float[rowCount];
        for (var mechanism : mechanisms) {
            int localCount = mechanism.bodies.size(),localRows = mechanism.compliance.length;
            for (int row = 0; row < localRows; ++row)
                System.arraycopy(mechanism.coefficients,row*localCount*6,coefficients,((rowOffset+row)*count+bodyOffset)*6,localCount*6);
            System.arraycopy(mechanism.bounds,0,bounds,rowOffset*3,localRows*3);
            System.arraycopy(mechanism.compliance,0,compliance,rowOffset,localRows);
            rowOffset += localRows; bodyOffset += localCount;
        }
        nativeRows.update(coefficients,bounds); nativeRows.setCompliance(compliance);
    }

    double[] momentumAudit() { requireLive(); return nativeRows == null ? new double[0] : nativeRows.momentumAudit(); }

    private void requireThread() {
        if (Thread.currentThread() != thread) throw new IllegalStateException("World rows belong to the owning physics thread");
    }
    private void requireLive() {
        requireThread(); if (closed) throw new IllegalStateException("World rows are closed");
    }
    @Override public void close() {
        requireThread(); if (closed) return;
        if (nativeRows != null) { nativeRows.close(); nativeRows = null; }
        for (var mechanism : mechanisms) mechanism.removed = true;
        mechanisms.clear(); owners.clear(); bodies = List.of(); closed = true;
    }
}
