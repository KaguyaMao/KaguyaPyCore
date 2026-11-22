package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBodySpace;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/** Resources scoped to the current admission of their owners to a native world. */
final class ArticulationResources {
    private static final ThreadLocal<Map<Long, List<ArticulationResources>>> WORLDS = new ThreadLocal<>();

    private final long world;
    private final long firstOwner;
    private final long secondOwner;
    private final Runnable release;

    private ArticulationResources(long world, long firstOwner, long secondOwner, Runnable release) {
        this.world = world;
        this.firstOwner = firstOwner;
        this.secondOwner = secondOwner;
        this.release = release;
    }

    static ArticulationResources bind(MultiBodySpace space, long firstOwner, long secondOwner, Runnable release) {
        long nativeWorld = space.nativeId();
        var worlds = WORLDS.get();
        if (worlds == null) {
            worlds = new HashMap<>();
            WORLDS.set(worlds);
        }
        var subscriptions = worlds.computeIfAbsent(nativeWorld, ignored -> new ArrayList<>());
        var binding = new ArticulationResources(nativeWorld, firstOwner, secondOwner, release);
        if (subscriptions.isEmpty()) {
            observeRemoval(nativeWorld, true);
        }
        subscriptions.add(binding);
        return binding;
    }

    void detach() {
        var worlds = WORLDS.get();
        if (worlds == null) {
            return;
        }
        var subscriptions = worlds.get(world);
        if (subscriptions == null || !subscriptions.remove(this)) {
            return;
        }
        if (subscriptions.isEmpty()) {
            worlds.remove(world);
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
        if (worlds == null || !worlds.containsKey(world)) {
            return;
        }
        var subscriptions = List.copyOf(worlds.get(world));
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
