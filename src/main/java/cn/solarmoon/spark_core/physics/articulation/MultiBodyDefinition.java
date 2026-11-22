package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodyLink;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

/** Double definition installed before world admission or collider creation. */
public record MultiBodyDefinition(Material base, boolean fixedBase, boolean canSleep, List<Link> links) {
    public MultiBodyDefinition {
        Objects.requireNonNull(base, "base");
        links = List.copyOf(links);
        for (int index = 0; index < links.size(); ++index) {
            if (links.get(index).parent() >= index) {
                throw new IllegalArgumentException("Parent must precede its child");
            }
        }
    }

    /** kg and COM principal kg*m^2. Massless coordinate carriers are not admitted here. */
    public record Material(double mass, Vector3d inertia) {
        public Material {
            Objects.requireNonNull(inertia, "inertia");
            if (!(mass > 0) || !Double.isFinite(mass)
                    || !(inertia.x() > 0) || !(inertia.y() > 0) || !(inertia.z() > 0)) {
                throw new IllegalArgumentException("Finite positive material mass and inertia required");
            }
        }
    }

    public enum Joint {
        FIXED, PRISMATIC, REVOLUTE, SPHERICAL, PLANAR
    }

    /**
     * Rotation maps parent frame to child frame at zero coordinate. Axis is
     * child-local. Pivot offsets use Bullet's parent/child COM convention.
     * PLANAR uses parentOffset as its zero-coordinate COM offset and childOffset=0.
     */
    public record Link(Material material, Joint joint, int parent, Rotation3d parentToChild,
            Vector3d axis, Vector3d parentOffset, Vector3d childOffset, boolean disableParentCollision) {
        public Link {
            Objects.requireNonNull(material, "material");
            Objects.requireNonNull(joint, "joint");
            Objects.requireNonNull(parentToChild, "parentToChild");
            Objects.requireNonNull(axis, "axis");
            Objects.requireNonNull(parentOffset, "parentOffset");
            Objects.requireNonNull(childOffset, "childOffset");
            if (parent < -1) {
                throw new IllegalArgumentException("Invalid parent link");
            }
            if (joint == Joint.PRISMATIC || joint == Joint.REVOLUTE || joint == Joint.PLANAR) {
                axis = axis.normalized();
            }
            if (joint == Joint.PLANAR && childOffset.length() != 0) {
                throw new IllegalArgumentException("Planar child COM offset must be zero");
            }
        }
    }

    /** Detached creation only; native owners retain the standard Libbulletjme lifecycle. */
    public MultiBody create() {
        ArticulationNative.load();
        // Java creates the ordinary tracked owners using exactly representable
        // placeholders. JNI installs every physical value before returning.
        var tree = new MultiBody(links.size(), 1, new Vector3f(1, 1, 1), fixedBase, canSleep);
        List<MultiBodyLink> configured = new ArrayList<>();
        for (Link link : links) {
            MultiBodyLink parent = link.parent() < 0 ? null : configured.get(link.parent());
            var inertia = new Vector3f(1, 1, 1);
            var rotation = new Quaternion();
            var zero = new Vector3f();
            MultiBodyLink created = switch (link.joint()) {
                case FIXED -> tree.configureFixedLink(1, inertia, parent, rotation, zero, zero);
                case PRISMATIC -> tree.configurePrismaticLink(1, inertia, parent, rotation,
                        Vector3f.UNIT_X, zero, zero, link.disableParentCollision());
                case REVOLUTE -> tree.configureRevoluteLink(1, inertia, parent, rotation,
                        Vector3f.UNIT_X, zero, zero, link.disableParentCollision());
                case SPHERICAL -> tree.configureSphericalLink(1, inertia, parent, rotation,
                        zero, zero, link.disableParentCollision());
                case PLANAR -> tree.configurePlanarLink(1, inertia, parent, rotation,
                        Vector3f.UNIT_X, zero, link.disableParentCollision());
            };
            configured.add(created);
        }
        double[] values = new double[4 + links.size() * 17];
        putMaterial(values, 0, base);
        for (int index = 0; index < links.size(); ++index) {
            Link link = links.get(index);
            int offset = 4 + 17 * index;
            putMaterial(values, offset, link.material());
            values[offset + 4] = link.parentToChild().x();
            values[offset + 5] = link.parentToChild().y();
            values[offset + 6] = link.parentToChild().z();
            values[offset + 7] = link.parentToChild().w();
            putVector(values, offset + 8, link.axis());
            putVector(values, offset + 11, link.parentOffset());
            putVector(values, offset + 14, link.childOffset());
        }
        ArticulationNative.installDefinition(tree.nativeId(), values);
        return tree;
    }

    /** Create a detached tree with explicit Bullet linear and angular drag coefficients. */
    public MultiBody create(double linearDamping, double angularDamping) {
        if (!Double.isFinite(linearDamping) || !Double.isFinite(angularDamping)
                || linearDamping < 0 || angularDamping < 0) {
            throw new IllegalArgumentException("Expected nonnegative finite damping");
        }
        var tree = create();
        ArticulationNative.setDamping(tree.nativeId(), linearDamping, angularDamping);
        return tree;
    }

    private static void putMaterial(double[] values, int offset, Material material) {
        values[offset] = material.mass();
        putVector(values, offset + 1, material.inertia());
    }

    private static void putVector(double[] values, int offset, Vector3d vector) {
        values[offset] = vector.x();
        values[offset + 1] = vector.y();
        values[offset + 2] = vector.z();
    }

}
