package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.math.Vector3f;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class MultiBodyDefinitionTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    @Test
    void allJointTypesRetainDoubleMaterialGeometryAndInitialState() {
        var base = new MultiBodyDefinition.Material(1000.00000003, new Vector3d(200.00000001, 300, 400));
        var material = new MultiBodyDefinition.Material(100.00000003, new Vector3d(10.00000001, 12, 15));
        var links = new ArrayList<MultiBodyDefinition.Link>();
        for (var type : MultiBodyDefinition.Joint.values()) {
            links.add(new MultiBodyDefinition.Link(material, type, -1,
                    Rotation3d.axisAngle(new Vector3d(.2, .4, -.3), .230000003),
                    new Vector3d(-1, 0, 0), new Vector3d(.200000003, -.4, .3),
                    type == MultiBodyDefinition.Joint.PLANAR ? Vector3d.ZERO : new Vector3d(.03, -.07, .04), true));
        }
        var tree = new MultiBodyDefinition(base, false, false, links).create();
        double[] positions = {.130000003, -.090000003, 0, 0, 0, 1, .31, .13, -.09};
        double[] velocities = {.170000003, -.230000003, .11, -.07, .03, .27, -.23, .31};
        assertEquals(positions.length, tree.countPositionVariables());
        assertEquals(velocities.length, tree.countDofs());
        var initial = new Vector3d(.400000003, 2, -.7);
        MultiBodyInitialState.initialize(tree, initial, Rotation3d.IDENTITY,
                new Vector3d(.400000003, -.3, .2), new Vector3d(.17, -.11, .21), positions, velocities);
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.addMultiBody(tree);
            try (var queries = new MultiBodyQueries(space, tree)) {
                var state = queries.point(new MultiBodyQueries.Point(-1, Vector3d.ZERO));
                assertEquals(base.mass(), state.mass(), 0);
                assertEquals(base.inertia(), state.localInertia());
                assertEquals(initial, state.position());
                double[] actualVelocity = queries.generalizedVelocity();
                for (int dof = 0; dof < velocities.length; ++dof) {
                    assertEquals(velocities[dof], actualVelocity[6 + dof], 0);
                }
                var motions = MultiBodyQueries.linkMotions(space, tree);
                assertEquals(links.size() + 1, motions.size());
                assertEquals(state.velocity(), motions.get(0).linear());
                assertEquals(state.angularVelocity(), motions.get(0).angular());
                var point = new Vector3d(.12, -.07, .04);
                var force = new Vector3d(2, -3, 5);
                var torque = new Vector3d(-.7, .4, 1.3);
                for (int link = 0; link < links.size(); ++link) {
                    var center = queries.point(new MultiBodyQueries.Point(link, Vector3d.ZERO));
                    var motion = motions.get(link + 1);
                    assertEquals(0, center.velocity().subtract(motion.linear()).length(), 1e-12);
                    assertEquals(0, center.angularVelocity().subtract(motion.angular()).length(), 1e-12);
                    var owner = new MultiBodyQueries.Point(link, point);
                    var body = queries.point(owner);
                    assertEquals(material.mass(), body.mass(), 0);
                    assertEquals(material.inertia(), body.localInertia());
                    var response = queries.response(List.of(new MultiBodyQueries.Wrench(owner, force, torque)));
                    assertEquals(force.dot(body.velocity()) + torque.dot(body.angularVelocity()), response.speed(), 1e-8);
                    assertTrue(response.inverseMass() > 0);
                }
                // Installation while admitted must reject without changing q/v.
                assertThrows(IllegalArgumentException.class,
                        () -> MultiBodyInitialState.initialize(tree, Vector3d.ZERO, Rotation3d.IDENTITY,
                                Vector3d.ZERO, Vector3d.ZERO, positions, velocities));
                assertEquals(state, queries.point(new MultiBodyQueries.Point(-1, Vector3d.ZERO)));
                assertArrayEquals(actualVelocity, queries.generalizedVelocity(), 0);
            }
            space.removeMultiBody(tree);
            double[] invalidPositions = positions.clone();
            // Spherical quaternion begins after prismatic and revolute q.
            invalidPositions[5] = 0;
            assertThrows(IllegalArgumentException.class,
                    () -> MultiBodyInitialState.initialize(tree, Vector3d.ZERO, Rotation3d.IDENTITY,
                            Vector3d.ZERO, Vector3d.ZERO, invalidPositions, velocities));
            space.addMultiBody(tree);
            try (var queries = new MultiBodyQueries(space, tree)) {
                assertEquals(initial, queries.point(new MultiBodyQueries.Point(-1, Vector3d.ZERO)).position());
            }
            space.removeMultiBody(tree);
        } finally {
            space.destroy();
        }
    }

    @Test
    void definitionRejectsInvalidTopologyMaterialsAndPlanarOffsets() {
        var material = new MultiBodyDefinition.Material(1, new Vector3d(1, 1, 1));
        assertThrows(IllegalArgumentException.class,
                () -> new MultiBodyDefinition.Material(0, new Vector3d(1, 1, 1)));
        assertThrows(IllegalArgumentException.class,
                () -> new MultiBodyDefinition.Material(1, new Vector3d(-1, 1, 1)));
        assertThrows(IllegalArgumentException.class, () -> new Rotation3d(0, 0, 0, 0));
        assertThrows(IllegalArgumentException.class,
                () -> new MultiBodyDefinition.Link(material, MultiBodyDefinition.Joint.PLANAR, -1,
                        Rotation3d.IDENTITY, new Vector3d(1, 0, 0), Vector3d.ZERO, new Vector3d(0, 1, 0), true));
        var invalidParent = new MultiBodyDefinition.Link(material, MultiBodyDefinition.Joint.FIXED, 0,
                Rotation3d.IDENTITY, Vector3d.ZERO, Vector3d.ZERO, Vector3d.ZERO, true);
        assertThrows(IllegalArgumentException.class,
                () -> new MultiBodyDefinition(material, false, false, List.of(invalidParent)));
    }
}
