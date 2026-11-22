#pragma once

#include <unordered_set>

#include "../../../main/native/articulation/phase_constraint_copy.h"
#include "material_span_hull.h"
#include "../../../main/native/articulation/inertia_snapshot.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyJointLimitConstraint.h"
#include <memory>
#include <unordered_map>

namespace material_surface {
// Cold impulse evaluation in a small admitted multibody world. A participant
// is always a private body. Ordinary collision shapes are borrowed read-only.
// Indices in the returned state refer to the order in the source world.
struct PhaseValues {
    int sourceIndex;
    std::vector<btScalar> values;
};
struct PhaseTreeState {
    int sourceIndex;
    btTransform basePose;
    std::vector<btScalar> positions;
    std::vector<btScalar> velocities;

    void apply(btMultiBody& tree) const {
        if (positions.size() != size_t(tree.getNumPosVars()) || velocities.size() != size_t(6 + tree.getNumDofs())) {
            throw std::logic_error("Phase attachment topology changed");
        }
        tree.setBaseWorldTransform(basePose);
        tree.setBaseOmega(btVector3(velocities[0], velocities[1], velocities[2]));
        tree.setBaseVel(btVector3(velocities[3], velocities[4], velocities[5]));
        for (int i = 0; i < tree.getNumLinks(); ++i) {
            const auto& link = tree.getLink(i);
            if (link.m_posVarCount) {
                tree.setJointPosMultiDof(i, positions.data() + link.m_cfgOffset);
            }
            if (link.m_dofCount) {
                tree.setJointVelMultiDof(i, velocities.data() + 6 + link.m_dofOffset);
            }
        }
    }
};
struct AttachmentResult {
    std::vector<PhaseTreeState> trees;
    std::vector<PhaseValues> impulses;
};

class PhaseAttachments {
    btMultiBodyDynamicsWorld& world;
    template<class T> struct Copy {
        int index;
        std::unique_ptr<T> object;
    };
    std::vector<Copy<btMultiBody>> trees;
    std::vector<std::unique_ptr<btMultiBodyLinkCollider>> colliders;
    std::vector<Copy<btMultiBodyConstraint>> constraints;
    std::unordered_map<const btMultiBody*, btMultiBody*> owners;

    void addTree(const btMultiBody& source, int index) {
        auto clone = articulation::dynamicsSnapshot(source);
        owners.emplace(&source, clone.get());
        trees.push_back({index, std::move(clone)});
        world.addMultiBody(trees.back().object.get());
    }

    void addCollider(const btMultiBodyLinkCollider& source) {
        if (ContactCollider::lookup(*source.m_multiBody, source.m_link)) {
            throw std::domain_error("Additional deforming span requires its own candidate hull");
        }
        auto* tree = owners.at(source.m_multiBody);
        auto collider = std::make_unique<btMultiBodyLinkCollider>(tree, source.m_link);
        collider->setCollisionShape(const_cast<btCollisionShape*>(source.getCollisionShape()));
        collider->setCollisionFlags(source.getCollisionFlags());
        collider->setFriction(source.getFriction());
        collider->setRestitution(source.getRestitution());
        collider->setRollingFriction(source.getRollingFriction());
        collider->setSpinningFriction(source.getSpinningFriction());
        collider->setContactProcessingThreshold(source.getContactProcessingThreshold());
        collider->setWorldTransform(spanCarrierPose(*tree, source.m_link));
        collider->setActivationState(source.getActivationState());
        if (source.m_link < 0) {
            tree->setBaseCollider(collider.get());
        } else {
            tree->getLink(source.m_link).m_collider = collider.get();
        }
        const auto* proxy = source.getBroadphaseHandle();
        colliders.push_back(std::move(collider));
        world.addCollisionObject(colliders.back().get(), proxy->m_collisionFilterGroup, proxy->m_collisionFilterMask);
    }

    void addConstraint(btMultiBodyConstraint& source, int index, const btRigidBody& support, btRigidBody& ground) {
        auto& a = *owners.at(source.getMultiBodyA());
        auto* b = source.getMultiBodyB() ? owners.at(source.getMultiBodyB()) : nullptr;
        const auto* capture = dynamic_cast<const FiniteCapture*>(&source);
        auto* anchor = capture && capture->rigidB() == &support ? &ground : nullptr;
        auto result = copyPhaseConstraint(source, a, b, anchor);
        constraints.push_back({index, std::move(result)});
        world.addMultiBodyConstraint(constraints.back().object.get());
    }

public:
    explicit PhaseAttachments(btMultiBodyDynamicsWorld& candidate) : world(candidate) {}
    ~PhaseAttachments() {
        for (const auto& c : constraints) {
            world.removeMultiBodyConstraint(c.object.get());
        }
        for (const auto& collider : colliders) {
            world.removeCollisionObject(collider.get());
        }
        for (const auto& tree : trees) {
            world.removeMultiBody(tree.object.get());
        }
    }

    void populate(btMultiBodyDynamicsWorld& source, const btMultiBody& original, btMultiBody& material,
                  const btCollisionObject& left, const btCollisionObject& right,
                  const btRigidBody& support, btRigidBody& ground, int stoppedLink, const AttachmentResult* initial, bool impact,
                  const std::unordered_set<const btCollisionObject*>* isolatedTerrain) {
        if (source.getNumConstraints()) {
            throw std::domain_error("Rigid constraints require phase copies");
        }
        owners.emplace(&original, &material);
        for (int i = 0; i < source.getNumMultibodies(); ++i) {
            const auto& tree = *source.getMultiBody(i);
            if (&tree != &original) {
                addTree(tree, i);
            }
        }
        if (initial) {
            if (initial->trees.size() != trees.size()) {
                throw std::logic_error("Missing attachment continuation state");
            }
            for (size_t i = 0; i < trees.size(); ++i) {
                if (initial->trees[i].sourceIndex != trees[i].index) {
                    throw std::logic_error("Phase attachment order changed");
                }
                initial->trees[i].apply(*trees[i].object);
            }
        }
        world.forwardKinematics();
        for (int i = 0; i < source.getNumCollisionObjects(); ++i) {
            const auto* object = source.getCollisionObjectArray()[i];
            if (object == &left || object == &right || object == &support) {
                continue;
            }
            if (isolatedTerrain && isolatedTerrain->count(object) != 0) {
                continue;
            }
            if (const auto* carrier = btMultiBodyLinkCollider::upcast(object)) {
                addCollider(*carrier);
            } else {
                throw std::domain_error("Additional rigid contact requires a phase participant");
            }
        }
        bool foundStop = false;
        for (int i = 0; i < source.getNumMultiBodyConstraints(); ++i) {
            auto& c = *source.getMultiBodyConstraint(i);
            if (!foundStop && dynamic_cast<btMultiBodyJointLimitConstraint*>(&c) && c.getMultiBodyA() == &original &&
                c.getLinkA() == stoppedLink) {
                foundStop = true;
            } else {
                // A finite Kelvin-Voigt force integrates to zero across a
                // velocity jump of zero duration. Hard constraints remain.
                const auto* capture = dynamic_cast<const FiniteCapture*>(&c);
                if (impact && (dynamic_cast<const ImplicitSpring*>(&c) || (capture && capture->compliant))) {
                    continue;
                }
                addConstraint(c, i, support, ground);
            }
        }
    }

    AttachmentResult result(double duration) const {
        AttachmentResult state;
        for (const auto& [index, tree] : trees) {
            const auto* v = tree->getVelocityVector();
            // Transport the private suspension coordinates with the implicit
            // end rate used to compute the spring and capture impulses.
            if (duration > 0) {
                tree->stepPositionsMultiDof(duration);
            }
            PhaseTreeState end{index, tree->getBaseWorldTransform(), {}, {v, v + 6 + tree->getNumDofs()}};
            end.positions.resize(tree->getNumPosVars());
            for (int i = 0; i < tree->getNumLinks(); ++i) {
                const auto& link = tree->getLink(i);
                if (link.m_posVarCount) {
                    std::copy_n(tree->getJointPosMultiDof(i), link.m_posVarCount, end.positions.begin() + link.m_cfgOffset);
                }
            }
            state.trees.push_back(std::move(end));
        }
        for (const auto& [index, c] : constraints) {
            PhaseValues sample{index, {}};
            for (int row = 0; row < c->getNumRows(); ++row) {
                sample.values.push_back(c->getAppliedImpulse(row));
            }
            state.impulses.push_back(std::move(sample));
        }
        return state;
    }
};
} // namespace material_surface
