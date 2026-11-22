package cn.solarmoon.spark_core.gametest;

import cn.solarmoon.spark_core.physics.articulation.ExactBoxShape;
import cn.solarmoon.spark_core.physics.articulation.MultiBodyDefinition;
import cn.solarmoon.spark_core.physics.articulation.MultiBodyInitialState;
import cn.solarmoon.spark_core.physics.articulation.Rotation3d;
import cn.solarmoon.spark_core.physics.articulation.Vector3d;

import cn.solarmoon.spark_core.physics.body.CollisionGroups;
import com.jme3.bullet.MultiBody;
import com.jme3.bullet.collision.shapes.EmptyShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.simsilica.mathd.Quatd;
import com.simsilica.mathd.Vec3d;

import java.util.ArrayList;
import java.util.List;

/** The shared pair of material spans and two independently oriented terrain ridges. */
public final class RidgeHandoffScene {
    private RidgeHandoffScene() {}

    public static final double STEP_SECONDS = 1.0 / 60;
    public static final double HALF_HEIGHT = .125;
    public static final double HALF_WIDTH = .25;
    public static final double MU = (double) .4f * .5f;
    public static final double MASS_X = 7;
    public static final double MASS_Y = 5;
    public static final Vector3d GRAVITY = new Vector3d(0, -10, 0);
    public static final Vector3d X = new Vector3d(1, 0, 0);
    public static final Vector3d Y = new Vector3d(0, 1, 0);
    public static final Vector3d Z = new Vector3d(0, 0, 1);

    public static final Vector3d START = new Vector3d(-1, 0, 0);
    public static final Vector3d FOLD = new Vector3d(-.25, -.375, 0);
    public static final Vector3d END = new Vector3d(1, 0, 0);
    public static final Vector3d TL = FOLD.subtract(START).normalized();
    public static final Vector3d TR = END.subtract(FOLD).normalized();
    public static final Vector3d NL = Z.cross(TL);
    public static final Vector3d NR = Z.cross(TR);
    public static final Vector3d LOWER_LEFT = START.subtract(NL.multiply(HALF_HEIGHT));
    public static final Vector3d LOWER_RIGHT = END.subtract(NR.multiply(HALF_HEIGHT));
    public static final Vector3d FIRST_EDGE = LOWER_LEFT.add(TL.multiply(.025));
    public static final Vector3d NEXT_EDGE = LOWER_RIGHT.subtract(TR.multiply(.4)).subtract(Y.multiply(.06));
    public static final Vector3d INITIAL_RATE = new Vector3d(6, -3, 0);

    public static final Rotation3d MIRROR_ABOUT_UP = new Rotation3d(0, 1, 0, 0);

    // A half turn preserves gravity and reverses the longitudinal and lateral axes.
    public static Vector3d orient(Vector3d point, boolean mirrored) {
        return mirrored ? new Vector3d(-point.x(), point.y(), -point.z()) : point;
    }

    public static PhysicsRigidBody support(Vector3d edge, Vector3d normal, boolean mirrored) {
        double inclination = Math.atan2(-normal.x(), normal.y()) + .25;
        double halfLength = .0625;
        double halfDepth = .125;
        var offset = new Vector3d(halfLength * Math.cos(inclination) - halfDepth * Math.sin(inclination),
                halfLength * Math.sin(inclination) + halfDepth * Math.cos(inclination), 0);
        var center = orient(edge.subtract(offset), mirrored);
        var body = new PhysicsRigidBody(new ExactBoxShape(new Vector3d(halfLength, halfDepth, .18)), 0);
        body.setPhysicsLocationDp(new Vec3d(center.x(), center.y(), center.z()));
        double sine = Math.sin(inclination / 2);
        double cosine = Math.cos(inclination / 2);
        body.setPhysicsRotationDp(mirrored ? new Quatd(sine, cosine, 0, 0) : new Quatd(0, 0, sine, cosine));
        body.setFriction(.4f);
        body.setCollideWithGroups(CollisionGroups.TRACK_LINK);
        return body;
    }

    public static final double OUTER_MASS = 1;
    public static final double OUTER_RELATIVE_RATE = -.8;

    public static MultiBody assembly(boolean mirrored, boolean movingOuterEnd) {
        return assembly(mirrored, movingOuterEnd, INITIAL_RATE, OUTER_RELATIVE_RATE);
    }

    public static MultiBody assembly(boolean mirrored, boolean movingOuterEnd, Vector3d initialRate, double outerRelativeRate) {
        return assembly(mirrored, movingOuterEnd, initialRate, outerRelativeRate, Vector3d.ZERO);
    }

    public static MultiBody assembly(boolean mirrored, boolean movingOuterEnd, Vector3d initialRate,
                                     double outerRelativeRate, Vector3d origin) {
        var inertia = new Vector3d(1, 1, 1);
        var mX = new MultiBodyDefinition.Material(MASS_X - MASS_Y, inertia);
        var mY = new MultiBodyDefinition.Material(MASS_Y - (movingOuterEnd ? OUTER_MASS : 0), inertia);
        var links = new ArrayList<>(List.of(
                new MultiBodyDefinition.Link(mX, MultiBodyDefinition.Joint.PRISMATIC, -1,
                        Rotation3d.IDENTITY, X, Vector3d.ZERO, Vector3d.ZERO, true),
                new MultiBodyDefinition.Link(mY, MultiBodyDefinition.Joint.PRISMATIC, 0,
                        Rotation3d.IDENTITY, Y, Vector3d.ZERO, Vector3d.ZERO, true)));
        if (movingOuterEnd) {
            var material = new MultiBodyDefinition.Material(OUTER_MASS, inertia);
            links.add(new MultiBodyDefinition.Link(material, MultiBodyDefinition.Joint.PRISMATIC, 1,
                    Rotation3d.IDENTITY, Y, Vector3d.ZERO, Vector3d.ZERO, true));
        }
        var tree = new MultiBodyDefinition(mX, true, false, links).create(0, 0);
        var baseRotation = mirrored ? MIRROR_ABOUT_UP : Rotation3d.IDENTITY;
        var rates = movingOuterEnd ? new double[]{initialRate.x(), initialRate.y(), outerRelativeRate}
                                   : new double[]{initialRate.x(), initialRate.y()};
        MultiBodyInitialState.initialize(tree, origin, baseRotation, Vector3d.ZERO, Vector3d.ZERO,
                new double[rates.length], rates);
        for (int link = 0; link < 2; ++link) {
            var collider = tree.getLink(link).addCollider(new EmptyShape(false));
            collider.setCollisionGroup(CollisionGroups.TRACK_LINK);
            collider.setCollideWithGroups(CollisionGroups.TERRAIN);
            collider.setFriction(.5f);
        }
        return tree;
    }

}
