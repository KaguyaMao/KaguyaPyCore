package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace.BroadphaseType;
import com.jme3.bullet.collision.shapes.EmptyShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Vector3f;
import java.util.List;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class ArticulationLifecycleTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    @Test
    void treeReadmissionInvalidatesPriorQueryAndConstraint() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10), BroadphaseType.DBVT);
        try {
            var tree = slider(space);
            var point = new MultiBodyQueries.Point(0, Vector3d.ZERO);
            try (var old = new MultiBodyQueries(space, tree);
                 var suspension = MultiBodyAttachment.suspension(space, tree, 0, 800, 90, 0, 35)) {
                assertEquals(0, old.point(point).position().y());
                space.removeMultiBody(tree);
                space.addMultiBody(tree);
                assertThrows(IllegalStateException.class, () -> old.point(point));
                assertThrows(IllegalStateException.class, suspension::impulses);
                try (var current = new MultiBodyQueries(space, tree)) {
                    assertEquals(0, current.point(point).position().y());
                    MultiBodySteps.step60(space, 0);
                    assertTrue(current.point(point).velocity().y() < 0);
                }
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void removingRigidAnchorRetiresCaptureAndOtherBodiesContinue() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10), BroadphaseType.DBVT);
        try {
            var slider = slider(space);
            var anchor = new PhysicsRigidBody(new EmptyShape(false), 0);
            space.addCollisionObject(anchor);
            var point = new MultiBodyQueries.Point(0, Vector3d.ZERO);
            try (var query = new MultiBodyQueries(space, slider);
                 var capture = MultiBodyAttachment.capture(space, slider, point, anchor, Vector3d.ZERO, 600, 30, 5)) {
                space.removeCollisionObject(anchor);
                space.addCollisionObject(anchor);
                assertThrows(IllegalStateException.class, capture::impulses);
                double gravity = space.getGravity(null).y;
                MultiBodySteps.step60(space, 0);
                assertEquals(gravity / 60, query.point(point).velocity().y(), 1e-12);
                try (var replacement = MultiBodyAttachment.capture(space, slider, point, anchor, Vector3d.ZERO, 600, 30, 5)) {
                    MultiBodySteps.step60(space, 0);
                    assertTrue(replacement.impulses()[1] < 0);
                    assertThrows(IllegalStateException.class, capture::impulses);
                }
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void destroyingWorldRestoresPriorMaterialShapeAndClosesQueriesAndConstraints() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10), BroadphaseType.DBVT);
        var tree = slider(space);
        var collider = tree.getLink(0).getCollider();
        var previousShape = collider.getCollisionShape();
        var start = new MultiBodyQueries.Point(0, Vector3d.ZERO);
        var end = new MultiBodyQueries.Point(0, new Vector3d(1, 0, 0));
        var surface = new MultiBodyQueries.Surface(start, end, -1, new Vector3d(0, 0, 1));
        try (var query = new MultiBodyQueries(space, tree);
             var span = new MaterialSpanShape(space, collider, surface, .125, .25);
             var spring = MultiBodyAttachment.suspension(space, tree, 0, 800, 90, 0, 35)) {
            assertSame(span, collider.getCollisionShape());
            space.destroy();
            assertSame(previousShape, collider.getCollisionShape());
            assertEquals(0, space.countMultiBodies());
            assertThrows(IllegalStateException.class, () -> query.point(start));
            assertThrows(IllegalStateException.class, spring::storedElasticEnergy);
        } finally {
            space.destroy();
        }
    }

    private static MultiBody slider(MultiBodySpace space) {
        var material = new MultiBodyDefinition.Material(2, new Vector3d(1, 1, 1));
        var link = new MultiBodyDefinition.Link(material, MultiBodyDefinition.Joint.PRISMATIC, -1,
                Rotation3d.IDENTITY, new Vector3d(0, 1, 0), Vector3d.ZERO, Vector3d.ZERO, true);
        var tree = new MultiBodyDefinition(material, true, false, List.of(link)).create(0, 0);
        tree.getLink(0).addCollider(new EmptyShape(false));
        space.addMultiBody(tree);
        return tree;
    }
}
