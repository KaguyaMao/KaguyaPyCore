#pragma once

#include "material_contact_collider.h"
#include "BulletCollision/NarrowPhaseCollision/btManifoldPoint.h"
#include "BulletDynamics/Featherstone/btMultiBodySolverConstraint.h"
#include <vector>

class btMultiBodyDynamicsWorld;

namespace material_surface {
// One solved point at the phase configuration. World impulses act on the
// named carrier, in N s. Continuous phases retain their live partner through
// the post-tick callback. Detached solver histories only store the values.
struct MaterialImpulse {
    int carrier;
    Coordinates coordinate;
    btVector3 materialPoint;
    btVector3 otherPoint;
    btVector3 normal;
    btVector3 normalImpulse;
    btVector3 frictionImpulse;
    btScalar separation;
    btScalar friction;
    const btCollisionObject* phasePartner = nullptr;
    btScalar closingSpeed = 0;
};

// Identity of one record in a solve's own output: the manifold point it was read from and its index in
// the observation's output. Valid only while the solving world keeps that manifold point, so a detached
// trial can map its solved points back to their records; it never travels with the
// values, which stay detached.
struct MaterialImpulseSource {
    const btManifoldPoint* point;
    size_t record;
};

// Publish a view of a committed phase result during the live world's
// post-tick. The transaction owns the samples and restores the scope on exit.
class InstalledPhaseContacts {
public:
    struct View {
        const btMultiBody* owner;
        const std::vector<MaterialImpulse>* points;
    };

    struct ReplacedPair {
        const btCollisionObject* carrier;
        const btCollisionObject* partner;
    };

private:
    inline static thread_local const InstalledPhaseContacts* current = nullptr;
    const InstalledPhaseContacts* previous = current;
    const btMultiBodyDynamicsWorld* world = nullptr;
    View single{};
    const View* views = nullptr;
    size_t count = 0;
    std::vector<ReplacedPair> replaced;

public:
    InstalledPhaseContacts() = default;
    InstalledPhaseContacts(const InstalledPhaseContacts&) = delete;
    InstalledPhaseContacts& operator=(const InstalledPhaseContacts&) = delete;

    ~InstalledPhaseContacts() {
        if (current == this) {
            current = previous;
        }
    }

    // Final-pose detection seeds the next manifold even when a covered pair
    // carried no solved pressure during this step.
    void cover(const btCollisionObject& carrier, const std::vector<const btCollisionObject*>& supports) {
        for (const auto* support : supports) {
            replaced.push_back({&carrier, support});
        }
    }

    void publish(const btMultiBodyDynamicsWorld& space, const btMultiBody& tree,
                 const std::vector<MaterialImpulse>& samples) {
        single = {&tree, &samples};
        publish(space, &single, samples.empty() ? 0 : 1);
    }

    void publish(const btMultiBodyDynamicsWorld& space, const View* sources, size_t size) {
        if (size != 0 || !replaced.empty()) {
            world = &space;
            views = sources;
            count = size;
            current = this;
        }
    }

    const View* begin() const { return views; }
    const View* end() const { return count == 0 ? views : views + count; }
    const std::vector<ReplacedPair>& replacedPairs() const { return replaced; }

    static const InstalledPhaseContacts* find(const btMultiBodyDynamicsWorld& space) {
        return current && current->world == &space ? current : nullptr;
    }
};

// One synchronous solver invocation on the owner thread. The caller owns
// the interval and the samples so rejected trials can discard both together.
class MaterialImpulseHistory {
public:
    struct Observation {
        const btMultiBody* tree;
        std::vector<MaterialImpulse>* output;
        // Optional: receives the identity of every record appended to `output` during this scope.
        std::vector<MaterialImpulseSource>* sources = nullptr;
    };

private:
    inline static thread_local MaterialImpulseHistory* current = nullptr;
    MaterialImpulseHistory* previous;
    Observation single;
    const Observation* observations;
    size_t count;

    static const Observation* observation(const btMultiBody* tree) {
        if (!current || !tree) {
            return nullptr;
        }
        for (size_t i = 0; i < current->count; ++i) {
            const auto& observe = current->observations[i];
            if (observe.tree == tree) {
                return &observe;
            }
        }
        return nullptr;
    }

    static std::vector<MaterialImpulse>* destination(const btMultiBody* tree) {
        const auto* observe = observation(tree);
        return observe ? observe->output : nullptr;
    }

    static void append(btMultiBody* tree, int link, bool first, const btManifoldPoint& point,
                       const btVector3& normalImpulse, const btVector3& frictionImpulse) {
        const auto* observe = observation(tree);
        if (!observe || !observe->output) {
            return;
        }
        auto* output = observe->output;
        const auto* map = ContactCollider::lookup(*tree, link);
        if (!map) {
            return;
        }
        const auto& a = point.getPositionWorldOnA();
        const auto& b = point.getPositionWorldOnB();
        const auto& materialPoint = first ? a : b;
        const auto frame = map->frame(*tree, btTransform::getIdentity());
        const auto* stored = lookupWitnessCoordinates(point, first ? 0 : 1);
        const auto located = stored ? *stored : frame.locate(materialPoint);
        output->push_back({link, located, materialPoint, first ? b : a,
                           first ? point.m_normalWorldOnB : -point.m_normalWorldOnB,
                           normalImpulse, frictionImpulse, point.getDistance(), point.m_combinedFriction});
        if (observe->sources) {
            observe->sources->push_back({&point, output->size() - 1});
        }
    }

public:
    MaterialImpulseHistory(const btMultiBody& owner, std::vector<MaterialImpulse>& destination)
        : previous(current), single{&owner, &destination}, observations(&single), count(1) {
        current = this;
    }

    // The detached solve records both sides of a cross-tree contact in one
    // scope. The caller keeps the destinations alive through the solve.
    explicit MaterialImpulseHistory(const std::vector<Observation>& observed)
        : previous(current), single{}, observations(observed.data()), count(observed.size()) {
        current = this;
    }
    MaterialImpulseHistory(const MaterialImpulseHistory&) = delete;
    MaterialImpulseHistory& operator=(const MaterialImpulseHistory&) = delete;
    ~MaterialImpulseHistory() { current = previous; }

    // Reserve before committing scene changes. Trial histories stay private
    // until the step has installed both spans and the old manifold can retire.
    static void reserve(const btMultiBody& owner, size_t count) {
        if (auto* output = destination(&owner)) {
            if (count > output->max_size() - output->size()) {
                throw std::length_error("Material contact history exceeds capacity");
            }
            output->reserve(output->size() + count);
        }
    }

    static void publish(const btMultiBody& owner, const std::vector<MaterialImpulse>& points) {
        if (auto* output = destination(&owner)) {
            output->insert(output->end(), points.begin(), points.end());
        }
    }

    static void record(const btMultiBodySolverConstraint& row, const btManifoldPoint& point) {
        if (!current) {
            return;
        }
        const auto normal = point.m_normalWorldOnB * point.m_appliedImpulse;
        const auto friction = point.m_lateralFrictionDir1 * point.m_appliedImpulseLateral1
                            + point.m_lateralFrictionDir2 * point.m_appliedImpulseLateral2;
        append(row.m_multiBodyA, row.m_linkA, true, point, normal, friction);
        append(row.m_multiBodyB, row.m_linkB, false, point, -normal, -friction);
    }
};
} // namespace material_surface
