package cn.solarmoon.spark_core.physics.articulation;

import cn.solarmoon.spark_core.physics.body.ContactSnapshot;
import cn.solarmoon.spark_core.physics.body.ContactSnapshotKt;
import cn.solarmoon.spark_core.physics.body.PhysicsBodyEvent;
import cn.solarmoon.spark_core.physics.body.PhysicsBodyExtensionsKt;
import cn.solarmoon.spark_core.physics.body.PreStepBodyMotion;
import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.StepFlag;
import com.jme3.bullet.collision.PersistentManifolds;
import com.jme3.bullet.collision.PhysicsCollisionObject;
import com.jme3.bullet.collision.shapes.BoxCollisionShape;
import com.jme3.bullet.objects.MultiBodyCollider;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Vector3f;
import com.simsilica.mathd.Vec3d;
import kotlin.Unit;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * 回归测试：验证双精度 MultiBody 高速撞地时 ResolvedContact 的 closingSpeed
 * 使用求解前速度与多体连杆速度查询，不再归零。
 */
final class MultiBodyResolvedContactClosingSpeedTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
        String apiLib = System.getProperty("spark.physics.articulation.api.library");
        if (apiLib != null && !apiLib.isEmpty()) {
            System.load(apiLib);
        }
    }

    @Test
    void multibodyHighSpeedGroundImpactReportsPreStepClosingSpeed() {
        MultiBodySpace space = new MultiBodySpace(
                new Vector3f(-100f, -100f, -100f),
                new Vector3f(100f, 100f, 100f),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f(0f, -9.81f, 0f));

            PhysicsRigidBody ground = new PhysicsRigidBody(new BoxCollisionShape(new Vector3f(50f, 1f, 50f)), 0f);
            ground.setPhysicsLocation(new Vector3f(0f, -1f, 0f));
            space.addCollisionObject(ground);

            MultiBody tree = new MultiBody(0, 5000f, new Vector3f(4000f, 4000f, 4000f), false, false);
            tree.setBaseLocation(new Vector3f(0f, 0.8f, 0f));
            tree.addBaseCollider(new BoxCollisionShape(new Vector3f(1f, 0.5f, 1f)));
            tree.setBaseVelocity(new Vector3f(0f, -24f, 0f));
            space.addMultiBody(tree);

            MultiBodyCollider baseCollider = tree.getBaseCollider();
            List<ContactSnapshot> snapshots = new ArrayList<>();
            PhysicsBodyExtensionsKt.onResolvedContact(baseCollider, event -> {
                snapshots.add(event.getSnapshot());
                return Unit.INSTANCE;
            });

            double[] scratch9 = new double[9];
            Vec3d dpOrigin = new Vec3d();
            Vec3d dpLin = new Vec3d();
            Vec3d dpAng = new Vec3d();
            Vector3f spOrigin = new Vector3f();
            Vector3f spLin = new Vector3f();
            Vector3f spAng = new Vector3f();

            double maxClosing = 0.0;
            double maxStepTotalImpulse = 0.0;
            for (int step = 0; step < 5; step++) {
                int beforeSize = snapshots.size();
                Map<Long, PreStepBodyMotion> preMotions = new HashMap<>();
                PreStepBodyMotion motion = new PreStepBodyMotion();
                if (ContactSnapshotKt.capturePreStepBodyMotion(
                        baseCollider, true, motion, scratch9,
                        dpOrigin, dpLin, dpAng, spOrigin, spLin, spAng)) {
                    preMotions.put(baseCollider.nativeId(), motion);
                }
                MultiBodySteps.stepLevel(space, StepFlag.contactProcessed | StepFlag.contactConceived);
                for (long manifold : space.listManifoldIds()) {
                    long idA = PersistentManifolds.getBodyAId(manifold);
                    long idB = PersistentManifolds.getBodyBId(manifold);
                    PhysicsCollisionObject a = PhysicsCollisionObject.findInstance(idA);
                    PhysicsCollisionObject b = PhysicsCollisionObject.findInstance(idB);
                    if (a == null || b == null) continue;
                    boolean wantsA = a == baseCollider;
                    boolean wantsB = b == baseCollider;
                    if (!wantsA && !wantsB) continue;
                    for (long pt : PersistentManifolds.listPointIds(manifold)) {
                        ContactSnapshotKt.dispatchResolvedContactPoint(
                                space, pt, a, b, wantsA, wantsB, step, null, preMotions, scratch9);
                    }
                }
                double stepTotalImpulse = 0.0;
                for (int i = beforeSize; i < snapshots.size(); i++) {
                    ContactSnapshot snap = snapshots.get(i);
                    maxClosing = Math.max(maxClosing, snap.getClosingSpeed());
                    stepTotalImpulse += snap.getNormalImpulse();
                }
                maxStepTotalImpulse = Math.max(maxStepTotalImpulse, stepTotalImpulse);
            }

            assertFalse(snapshots.isEmpty(), "Expected resolved contact snapshots for multibody impact");
            assertTrue(maxClosing > 20.0 && maxClosing < 28.0,
                    "Expected pre-step closingSpeed near 24 m/s, got " + maxClosing);
            assertTrue(maxStepTotalImpulse > 100_000.0,
                    "Expected aggregated step impulse matching m*v (~120000 N*s), got " + maxStepTotalImpulse);
        } finally {
            space.destroy();
        }
    }
}
