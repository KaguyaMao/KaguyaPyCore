package cn.solarmoon.spark_core.physics.constraint;

import com.jme3.bullet.PhysicsSoftSpace;
import com.jme3.bullet.objects.PhysicsRigidBody;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;

/** Physics-thread confined mechanism blocks in one native world service.
 * Each commit installs a complete detached row/contact snapshot. Mechanisms
 * share contacts, not custom equations or body ownership. Close before removing
 * bodies, locking factors or destroying the world. The last close restores the
 * world's original solver. Current island links join all admitted participants;
 * independent block Jacobians remain disjoint and retain sparse factorization.
 */
public final class WorldConstraintRows implements AutoCloseable {
    private static final Map<PhysicsSoftSpace, Service> SERVICES = new IdentityHashMap<>();
    private final Service service;
    private final List<PhysicsRigidBody> bodies;
    private State pending, committed;
    private int bodyOffset, rowOffset;
    private boolean closed;

    private static final class State {
        float[] coefficients = {}, bounds = {}, compliance = {};
        double[] coefficientsDouble, boundsDouble, complianceDouble;
        float[] geometry, sections, normals, outer, stationPivots, capPivots, capNormals, previousAxes, nextAxes, staticPivots;
        int[] sources, caps, capFrames, previous, next;
        State(int count) {
            geometry = new float[count*11]; sections = new float[count*2];
            normals = new float[count*3]; outer = new float[count*3];
            stationPivots = new float[count*3]; capPivots = new float[count*3]; capNormals = new float[count*3];
            previousAxes = new float[count*9]; nextAxes = new float[count*9]; staticPivots = new float[count*3];
            sources = missing(count); caps = missing(count); capFrames = missing(count);
            previous = missing(count*3); next = missing(count*3);
            for (int i=0;i<count;++i) { normals[i*3+2]=1; outer[i*3+2]=1; sections[i*2]=.32f; sections[i*2+1]=.025f; }
        }
        State copy() {
            State result = new State(sources.length);
            // Setters always validate/copy and replace complete arrays. Sharing
            // these immutable values keeps committed snapshots detached without
            // copying the dense Jacobian once more on every substep.
            result.coefficients=coefficients; result.bounds=bounds; result.compliance=compliance;
            result.coefficientsDouble=coefficientsDouble; result.boundsDouble=boundsDouble; result.complianceDouble=complianceDouble;
            result.geometry=geometry; result.sections=sections; result.normals=normals; result.outer=outer;
            result.stationPivots=stationPivots; result.capPivots=capPivots; result.capNormals=capNormals;
            result.previousAxes=previousAxes; result.nextAxes=nextAxes; result.staticPivots=staticPivots;
            result.sources=sources; result.caps=caps; result.capFrames=capFrames;
            result.previous=previous; result.next=next; return result;
        }
    }

    private static int[] missing(int size) { int[] result=new int[size]; Arrays.fill(result,-1); return result; }
    private static float[] finite(float[] values,int size) {
        if (values.length!=size) throw new IllegalArgumentException("Unexpected mechanism array size");
        for (float value:values) if (!Float.isFinite(value)) throw new IllegalArgumentException("Finite mechanism data required");
        return values.clone();
    }
    private int[] indices(int[] values,int size) {
        if(values.length!=size) throw new IllegalArgumentException("Unexpected mechanism index size");
        for(int value:values) if(value < -1 || value >= bodies.size()) throw new IllegalArgumentException("Mechanism-local source index required");
        return values.clone();
    }

    public static WorldConstraintRows attach(PhysicsSoftSpace space,List<PhysicsRigidBody> bodies) {
        Objects.requireNonNull(space);
        synchronized(SERVICES) {
            Service service=SERVICES.get(space);
            if(service==null) { service=new Service(space); SERVICES.put(space,service); }
            service.requireThread();
            try { return new WorldConstraintRows(service,bodies); }
            catch(RuntimeException|Error failure) {
                if(service.blocks.isEmpty()) SERVICES.remove(space);
                throw failure;
            }
        }
    }

    private WorldConstraintRows(Service service,List<PhysicsRigidBody> participants) {
        this.service=service;
        if(participants.size()<2) throw new IllegalArgumentException("At least two participants required");
        var distinct=new IdentityHashMap<PhysicsRigidBody,Boolean>();
        for(var body:participants) {
            if(body==null || body.getCollisionSpace()!=service.space || !body.isDynamic() || body.isKinematic() || distinct.put(body,true)!=null)
                throw new IllegalArgumentException("Distinct live dynamic participants required");
            for(var factor:List.of(body.getLinearFactor(null),body.getAngularFactor(null)))
                if(factor.x!=1 || factor.y!=1 || factor.z!=1) throw new IllegalArgumentException("Unit dynamic factors required");
            for(var block:service.blocks) if(block.bodies.contains(body)) throw new IllegalArgumentException("A body already owns a mechanism block");
        }
        bodies=List.copyOf(participants); committed=new State(bodies.size()); pending=committed.copy();
        service.blocks.add(this);
        try { service.rebuild(); }
        catch(RuntimeException|Error failure) {
            service.blocks.remove(this);
            try { service.rebuild(); } catch(RuntimeException|Error restore) { failure.addSuppressed(restore); }
            throw failure;
        }
    }

    private void requireLive() { service.requireThread(); if(closed) throw new IllegalStateException("Mechanism block is closed"); }
    public void update(float[] coefficients,float[] bounds) {
        requireLive();
        if(bounds.length%3!=0) throw new IllegalArgumentException("Three bounds per row required");
        float[] b=finite(bounds,bounds.length),j=finite(coefficients,bounds.length/3*bodies.size()*6);
        for(int r=0;r<b.length/3;++r) if(b[r*3+1]>b[r*3+2]) throw new IllegalArgumentException("Ordered impulse bounds required");
        pending.coefficients=j; pending.bounds=b; pending.compliance=new float[b.length/3];
        pending.coefficientsDouble=pending.boundsDouble=pending.complianceDouble=null;
    }
    private static double[] finite(double[] values,int size) {
        if(values.length!=size) throw new IllegalArgumentException("Unexpected mechanism array size");
        for(double value:values) if(!Double.isFinite(value)) throw new IllegalArgumentException("Finite mechanism data required");
        return values.clone();
    }
    /** Retains actual double Jacobians and bounds through shared-world commits. */
    public void updateDouble(double[] coefficients,double[] bounds) {
        requireLive();
        if(!com.jme3.bullet.util.NativeLibrary.isDoublePrecision()) throw new IllegalArgumentException("Double Bullet scalar ABI required");
        if(bounds.length%3!=0) throw new IllegalArgumentException("Three bounds per row required");
        double[] b=finite(bounds,bounds.length),j=finite(coefficients,bounds.length/3*bodies.size()*6);
        for(int r=0;r<b.length/3;++r) if(b[r*3+1]>b[r*3+2]) throw new IllegalArgumentException("Ordered impulse bounds required");
        pending.coefficientsDouble=j;pending.boundsDouble=b;pending.complianceDouble=new double[b.length/3];
        pending.coefficients=new float[j.length];pending.bounds=new float[b.length];pending.compliance=new float[b.length/3];
    }
    public void setComplianceDouble(double[] values) {
        requireLive();
        if(pending.boundsDouble==null) throw new IllegalStateException("Double rows required");
        double[] data=finite(values,pending.boundsDouble.length/3);
        for(double value:data) if(value<0) throw new IllegalArgumentException("Nonnegative compliance required");
        pending.complianceDouble=data;
    }
    public void setCompliance(float[] values) {
        requireLive(); float[] data=finite(values,pending.bounds.length/3);
        for(float value:data) if(value<0) throw new IllegalArgumentException("Nonnegative compliance required");
        pending.compliance=data;
        if(pending.boundsDouble!=null) pending.complianceDouble=toDouble(data,false);
    }
    public void setExtensibleContacts(float[] values) { requireLive(); pending.geometry=values.length==0 ? new float[bodies.size()*11] : finite(values,bodies.size()*11); }
    public void setSectionHalfExtents(float[] values) { requireLive(); pending.sections=finite(values,bodies.size()*2); }
    public void setStationNormals(float[] values) { requireLive(); pending.normals=finite(values,bodies.size()*3); }
    public void setOuterNormals(float[] values) { requireLive(); pending.outer=finite(values,bodies.size()*3); }
    public void setMovingStations(int[] sources,float[] pivots) {
        requireLive(); int[] s=indices(sources,bodies.size()); float[] p=finite(pivots,bodies.size()*3);
        pending.sources=s; pending.stationPivots=p;
    }
    public void setStationFrames(int[] sources,float[] normals,float[] pivots) {
        requireLive();
        if(Arrays.stream(sources).anyMatch(i -> i!=-1)) throw new IllegalArgumentException("Use shared material cuts for moving frames");
        indices(sources,bodies.size()); finite(normals,bodies.size()*3); pending.staticPivots=finite(pivots,bodies.size()*3);
    }
    public void setIntervalCaps(int[] sources,float[] pivots,int[] frames,float[] normals) {
        requireLive(); int[] s=indices(sources,bodies.size()),f=indices(frames,bodies.size());
        float[] p=finite(pivots,bodies.size()*3),n=finite(normals,bodies.size()*3);
        pending.caps=s; pending.capFrames=f; pending.capPivots=p; pending.capNormals=n;
    }
    public void setSharedCutNormals(int[] previous,float[] previousAxes,int[] next,float[] nextAxes) {
        requireLive(); int[] p=indices(previous,bodies.size()*3),n=indices(next,bodies.size()*3);
        float[] pa=finite(previousAxes,bodies.size()*9),na=finite(nextAxes,bodies.size()*9);
        pending.previous=p; pending.next=n; pending.previousAxes=pa; pending.nextAxes=na;
    }

    /** Commit only after all local validation; rejection restores every owner's
     * previous native snapshot before returning the exception. */
    public void commit() {
        requireLive(); State old=committed; committed=pending.copy();
        try { service.install(); }
        catch(RuntimeException|Error failure) {
            committed=old; pending=old.copy();
            try { service.rebuild(); } catch(RuntimeException|Error restore) { failure.addSuppressed(restore); }
            throw failure;
        }
    }
    public long[] blockStats() { requireLive(); return service.nativeRows.blockStats(); }
    public float[] contactRows() { requireLive(); return service.nativeRows.contactRows(); }
    /** World-wide work totals; local body wrenches/row impulses below remain owner-scoped. */
    public float[] solveWork() { requireLive(); return service.nativeRows.solveWork(); }
    public float[] physicalWork() { requireLive(); return service.nativeRows.physicalWork(); }
    public double[] contactSolveState() { requireLive(); return service.nativeRows.contactSolveState(); }
    public double[] preciseWork() { requireLive(); return service.nativeRows.preciseWork(); }
    public double[] momentumAudit() { requireLive(); return service.nativeRows.momentumAudit(); }
    /** Uses committed geometry and this owner's participant order. Must be
     * called on the physics thread, outside native solving. */
    public com.jme3.math.Vector3f surfaceVelocity(int participant,com.jme3.math.Vector3f worldPoint) {
        requireLive();
        if(participant<0 || participant>=bodies.size()) throw new IllegalArgumentException("Owner-local surface participant required");
        return service.nativeRows.surfaceVelocity(bodyOffset+participant,worldPoint);
    }
    /** Read-only installed collision query using this owner's participant order. */
    public float pointSeparation(int participant,com.jme3.math.Vector3f worldPoint,float radius) {
        requireLive();
        if(participant<0 || participant>=bodies.size()) throw new IllegalArgumentException("Owner-local surface participant required");
        return service.nativeRows.pointSeparation(bodyOffset+participant,worldPoint,radius);
    }
    public float[] impulses() {
        requireLive(); float[] all=service.nativeRows.impulses(); int rows=committed.bounds.length/3;
        float[] result=new float[bodies.size()*6+rows];
        System.arraycopy(all,bodyOffset*6,result,0,bodies.size()*6);
        System.arraycopy(all,service.count*6+rowOffset,result,bodies.size()*6,rows); return result;
    }
    public float[] contactImpulses() {
        requireLive(); float[] all=service.nativeRows.contactImpulses(),result=new float[bodies.size()*6+4];
        System.arraycopy(all,bodyOffset*6,result,0,bodies.size()*6);
        System.arraycopy(all,service.count*6,result,bodies.size()*6,4); return result;
    }
    public double[] impulsesDouble() {
        requireLive(); double[] all=service.nativeRows.impulsesDouble(); int rows=committed.bounds.length/3;
        double[] result=new double[bodies.size()*6+rows];
        System.arraycopy(all,bodyOffset*6,result,0,bodies.size()*6);
        System.arraycopy(all,service.count*6+rowOffset,result,bodies.size()*6,rows); return result;
    }
    public double[] contactImpulsesDouble() {
        requireLive(); double[] all=service.nativeRows.contactImpulsesDouble(),result=new double[bodies.size()*6+4];
        System.arraycopy(all,bodyOffset*6,result,0,bodies.size()*6);
        System.arraycopy(all,service.count*6,result,bodies.size()*6,4); return result;
    }
    @Override public void close() {
        service.requireThread(); if(closed) return;
        service.blocks.remove(this); closed=true;
        try { service.rebuild(); }
        finally { if(service.blocks.isEmpty()) synchronized(SERVICES) { SERVICES.remove(service.space); } }
    }

    private static final class Service {
        final PhysicsSoftSpace space;
        final Thread thread=Thread.currentThread();
        final ArrayList<WorldConstraintRows> blocks=new ArrayList<>();
        NativeConstraintRows nativeRows;
        int count;
        Service(PhysicsSoftSpace space) { this.space=space; }
        void requireThread() { if(Thread.currentThread()!=thread) throw new IllegalStateException("World rows belong to the owning physics thread"); }
        void rebuild() {
            requireThread(); if(nativeRows!=null) { nativeRows.close(); nativeRows=null; }
            count=blocks.stream().mapToInt(b -> b.bodies.size()).sum();
            if(count==0) return;
            List<PhysicsRigidBody> all=blocks.stream().flatMap(b -> b.bodies.stream()).toList();
            nativeRows=new NativeConstraintRows(space,all);
            nativeRows.setEqualityBlock(true); nativeRows.setProjectedBounds(true);
            nativeRows.setProjectedContacts(true); nativeRows.setMarginFaceContacts(true);
            nativeRows.setCoupledFriction(true);
            install();
        }
        void install() {
            if (blocks.size()==1) {
                var block=blocks.get(0); block.bodyOffset=block.rowOffset=0;
                State s=block.committed;
                install(s.coefficients,s.bounds,s.compliance,s); return;
            }
            int rowCount=blocks.stream().mapToInt(b -> b.committed.bounds.length/3).sum();
            float[] j=new float[rowCount*count*6],bounds=new float[rowCount*3],compliance=new float[rowCount];
            State merged=new State(count); int bo=0,ro=0;
            for(var block:blocks) {
                State s=block.committed; int n=block.bodies.size(),nr=s.bounds.length/3;
                block.bodyOffset=bo; block.rowOffset=ro;
                for(int r=0;r<nr;++r) System.arraycopy(s.coefficients,r*n*6,j,((ro+r)*count+bo)*6,n*6);
                System.arraycopy(s.bounds,0,bounds,ro*3,nr*3); System.arraycopy(s.compliance,0,compliance,ro,nr);
                copy(s.geometry,merged.geometry,bo,11); copy(s.sections,merged.sections,bo,2);
                copy(s.normals,merged.normals,bo,3); copy(s.outer,merged.outer,bo,3);
                copy(s.stationPivots,merged.stationPivots,bo,3); copy(s.capPivots,merged.capPivots,bo,3);
                copy(s.capNormals,merged.capNormals,bo,3); copy(s.staticPivots,merged.staticPivots,bo,3);
                copy(s.previousAxes,merged.previousAxes,bo,9); copy(s.nextAxes,merged.nextAxes,bo,9);
                remap(s.sources,merged.sources,bo,bo); remap(s.caps,merged.caps,bo,bo); remap(s.capFrames,merged.capFrames,bo,bo);
                remap(s.previous,merged.previous,bo*3,bo); remap(s.next,merged.next,bo*3,bo);
                bo+=n; ro+=nr;
            }
            install(j,bounds,compliance,merged);
        }
        void install(float[] j,float[] bounds,float[] compliance,State merged) {
            if(blocks.stream().anyMatch(b -> b.committed.boundsDouble!=null)) {
                int rowCount=blocks.stream().mapToInt(b -> b.committed.bounds.length/3).sum(),ro=0,bo=0;
                double[] jd=new double[rowCount*count*6],bd=new double[rowCount*3],cd=new double[rowCount];
                for(var block:blocks) {
                    State s=block.committed;int n=block.bodies.size(),nr=s.bounds.length/3;
                    double[] localJ=s.coefficientsDouble==null ? toDouble(s.coefficients,false) : s.coefficientsDouble;
                    double[] localB=s.boundsDouble==null ? toDouble(s.bounds,true) : s.boundsDouble;
                    double[] localC=s.complianceDouble==null ? toDouble(s.compliance,false) : s.complianceDouble;
                    for(int r=0;r<nr;++r) System.arraycopy(localJ,r*n*6,jd,((ro+r)*count+bo)*6,n*6);
                    System.arraycopy(localB,0,bd,ro*3,nr*3);System.arraycopy(localC,0,cd,ro,nr);
                    bo+=n;ro+=nr;
                }
                nativeRows.updateDouble(jd,bd);nativeRows.setComplianceDouble(cd);
            } else {nativeRows.update(j,bounds); nativeRows.setCompliance(compliance);}
            nativeRows.setExtensibleContacts(new float[0]);
            nativeRows.setSectionHalfExtents(merged.sections);
            nativeRows.setStationNormals(merged.normals); nativeRows.setOuterNormals(merged.outer);
            nativeRows.setExtensibleContacts(merged.geometry);
            nativeRows.setMovingStations(merged.sources,merged.stationPivots);
            nativeRows.setSharedCutNormals(merged.previous,merged.previousAxes,merged.next,merged.nextAxes);
            nativeRows.setStationFrames(missing(count),new float[count*3],merged.staticPivots);
            nativeRows.setIntervalCaps(merged.caps,merged.capPivots,merged.capFrames,merged.capNormals);
        }
        static void copy(float[] from,float[] to,int offset,int width) { System.arraycopy(from,0,to,offset*width,from.length); }
        static void remap(int[] from,int[] to,int offset,int bodyOffset) {
            for(int i=0;i<from.length;++i) to[offset+i]=from[i]<0 ? -1 : from[i]+bodyOffset;
        }
    }
    private static double[] toDouble(float[] values,boolean bounds) {
        double[] result=new double[values.length];
        for(int i=0;i<values.length;++i) result[i]=bounds && i%3!=0 && Math.abs(values[i])==Float.MAX_VALUE
            ? Math.copySign(Double.MAX_VALUE,values[i]) : values[i];
        return result;
    }
}
