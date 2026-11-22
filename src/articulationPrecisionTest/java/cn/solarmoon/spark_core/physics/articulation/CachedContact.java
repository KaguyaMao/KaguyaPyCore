package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.collision.ManifoldPoints;
import com.jme3.bullet.collision.PersistentManifolds;
import com.jme3.math.Vector3f;
import com.simsilica.mathd.Vec3d;

import java.util.ArrayList;
import java.util.List;

/** Read the installed Bullet contact cache on the world's owner thread. */
record CachedContact(long manifold, long bodyA, long bodyB, long point,
                     Vector3f localA, Vector3f localB, Vec3d worldA, Vec3d worldB, Vector3f normal,
                     Vector3f tangentA, Vector3f tangentB, float distance, int flags, int lifetime,
                     float normalLoad, float tangentLoadA, float tangentLoadB) {
    static List<CachedContact> read(long[] manifolds) {
        var contacts = new ArrayList<CachedContact>();
        for (long manifold : manifolds) {
            long bodyA = PersistentManifolds.getBodyAId(manifold);
            long bodyB = PersistentManifolds.getBodyBId(manifold);
            for (long point : PersistentManifolds.listPointIds(manifold)) {
                var localA = new Vector3f();
                var localB = new Vector3f();
                var worldA = new Vec3d();
                var worldB = new Vec3d();
                var normal = new Vector3f();
                var tangentA = new Vector3f();
                var tangentB = new Vector3f();
                ManifoldPoints.getLocalPointA(point, localA);
                ManifoldPoints.getLocalPointB(point, localB);
                ManifoldPoints.getPositionWorldOnADp(point, worldA);
                ManifoldPoints.getPositionWorldOnBDp(point, worldB);
                ManifoldPoints.getNormalWorldOnB(point, normal);
                ManifoldPoints.getLateralFrictionDir1(point, tangentA);
                ManifoldPoints.getLateralFrictionDir2(point, tangentB);
                contacts.add(new CachedContact(manifold, bodyA, bodyB, point, localA, localB, worldA, worldB,
                        normal, tangentA, tangentB, ManifoldPoints.getDistance1(point), ManifoldPoints.getFlags(point),
                        ManifoldPoints.getLifeTime(point), ManifoldPoints.getAppliedImpulse(point),
                        ManifoldPoints.getAppliedImpulseLateral1(point), ManifoldPoints.getAppliedImpulseLateral2(point)));
            }
        }
        return contacts;
    }
}
