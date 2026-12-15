package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.PhysicsTickListener;
import com.jme3.bullet.objects.PhysicsRigidBody;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;

/** Resources scoped to the current admission of their owners to a native world. */
final class ArticulationResources {
    private static final ThreadLocal<Map<Long, WorldBindings>> WORLDS = new ThreadLocal<>();

    private static final class WorldBindings implements PhysicsTickListener {
        final long nativeWorld;
        final MultiBodySpace space;
        final List<ArticulationResources> subscriptions = new ArrayList<>();
        final HashSet<Long> liveTreeIds = new HashSet<>();
        boolean hasRigidAnchors;

        WorldBindings(long nativeWorld, MultiBodySpace space) {
            this.nativeWorld = nativeWorld;
            this.space = space;
        }

        @Override
        public void prePhysicsTick(PhysicsSpace ignored, float dt) {
            if (subscriptions.isEmpty()) return;
            liveTreeIds.clear();
            for (MultiBody body : space.getMultiBodyList()) {
                if (body.hasAssignedNativeObject()) {
                    liveTreeIds.add(body.nativeId());
                }
            }
            List<ArticulationResources> toClose = null;
            for (int i = 0; i < subscriptions.size(); ++i) {
                ArticulationResources binding = subscriptions.get(i);
                boolean alive = liveTreeIds.contains(binding.firstOwner);
                if (alive && binding.secondTreeOwner != 0) {
                    alive = liveTreeIds.contains(binding.secondTreeOwner);
                }
                if (alive && binding.secondRigidAnchor != null) {
                    alive = space.contains(binding.secondRigidAnchor);
                }
                if (!alive) {
                    if (toClose == null) toClose = new ArrayList<>();
                    toClose.add(binding);
                }
            }
            if (toClose != null) {
                for (int i = toClose.size() - 1; i >= 0; --i) {
                    toClose.get(i).release.run();
                }
            }
        }

        @Override
        public void physicsTick(PhysicsSpace ignored, float dt) {}
    }

    private final long world;
    private final long firstOwner;
    private final long secondOwner;
    private final long secondTreeOwner;
    private final PhysicsRigidBody secondRigidAnchor;
    private final Runnable release;

    private ArticulationResources(
            long world,
            long firstOwner,
            long secondOwner,
            long secondTreeOwner,
            PhysicsRigidBody secondRigidAnchor,
            Runnable release) {
        this.world = world;
        this.firstOwner = firstOwner;
        this.secondOwner = secondOwner;
        this.secondTreeOwner = secondTreeOwner;
        this.secondRigidAnchor = secondRigidAnchor;
        this.release = release;
    }

    static ArticulationResources bind(MultiBodySpace space, long firstOwner, long secondOwner, Runnable release) {
        return bind(space, firstOwner, secondOwner, secondOwner, null, release);
    }

    static ArticulationResources bind(
            MultiBodySpace space,
            long firstOwner,
            PhysicsRigidBody rigidAnchor,
            long secondTreeOwner,
            Runnable release) {
        long secondOwner = rigidAnchor != null ? rigidAnchor.nativeId() : secondTreeOwner;
        return bind(space, firstOwner, secondOwner, secondTreeOwner, rigidAnchor, release);
    }

    private static ArticulationResources bind(
            MultiBodySpace space,
            long firstOwner,
            long secondOwner,
            long secondTreeOwner,
            PhysicsRigidBody rigidAnchor,
            Runnable release) {
        long nativeWorld = space.nativeId();
        var worlds = WORLDS.get();
        if (worlds == null) {
            worlds = new HashMap<>();
            WORLDS.set(worlds);
        }
        var wb = worlds.get(nativeWorld);
        if (wb == null) {
            wb = new WorldBindings(nativeWorld, space);
            worlds.put(nativeWorld, wb);
            observeRemoval(nativeWorld, true);
            space.addTickListener(wb);
        }
        if (rigidAnchor != null) {
            wb.hasRigidAnchors = true;
        }
        var binding = new ArticulationResources(nativeWorld, firstOwner, secondOwner, secondTreeOwner, rigidAnchor, release);
        wb.subscriptions.add(binding);
        return binding;
    }

    void detach() {
        var worlds = WORLDS.get();
        if (worlds == null) {
            return;
        }
        var wb = worlds.get(world);
        if (wb == null || !wb.subscriptions.remove(this)) {
            return;
        }
        if (wb.subscriptions.isEmpty()) {
            worlds.remove(world);
            if (wb.space.hasAssignedNativeObject()) {
                wb.space.removeTickListener(wb);
            }
            observeRemoval(world, false);
        }
        if (worlds.isEmpty()) {
            WORLDS.remove();
        }
    }

    // Called by the native removal entry before it removes the owner or its
    // colliders. Work from a copy since each close detaches its registration.
    private static void beforeRemoval(long world, long owner) {
        var worlds = WORLDS.get();
        if (worlds == null) {
            return;
        }
        var wb = worlds.get(world);
        if (wb == null) {
            return;
        }
        var subscriptions = List.copyOf(wb.subscriptions);
        Throwable first = null;
        for (int i = subscriptions.size() - 1; i >= 0; --i) {
            var binding = subscriptions.get(i);
            if (binding.firstOwner != owner && binding.secondOwner != owner) {
                continue;
            }
            try {
                binding.release.run();
            } catch (RuntimeException | Error failure) {
                if (first == null) {
                    first = failure;
                } else if (first != failure) {
                    first.addSuppressed(failure);
                }
            }
        }
        if (first instanceof RuntimeException failure) {
            throw failure;
        }
        if (first instanceof Error failure) {
            throw failure;
        }
    }

    private static native void observeRemoval(long world, boolean enabled);
}
