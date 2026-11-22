#pragma once

#include <unordered_set>

#include "fold_suspended_step.h"
#include "floating_fold_suspension.h"
#include "guided_fold_geometry.h"
#include "material_island_step.h"
#include "swept_prismatic_limit.h"

namespace material_surface {
// The fold model can share its normal reaction with independent
// sliders. Their point-capture Jacobians are constant during the step.
class GuidedFoldSuspension {
    btMultiBodyDynamicsWorld& world;
    btMultiBody& guide;

    struct Attachment {
        int index;
        btMultiBodyConstraint& constraint;
        std::vector<btScalar> impulse;
    };
    std::vector<Attachment> attachments;
    std::vector<int> wheelIndices;

    std::unique_ptr<FloatingFoldSuspension> floating;

    static bool parallelSliders(const btMultiBody& tree, const btVector3& normal) {
        if (tree.isUsingRK4Integration() || tree.getCanSleep() ||
            tree.getLinearDamping() || tree.getAngularDamping() || tree.getBaseCollider()) {
            return false;
        }
        for (int i = 0; i < tree.getNumLinks(); ++i) {
            const auto& link = tree.getLink(i);
            const auto* collider = tree.getLinkCollider(i);
            const bool fixedToFreeBase = !tree.hasFixedBase() && link.m_jointType == btMultibodyLink::eFixed;
            if ((!fixedToFreeBase && link.m_jointType != btMultibodyLink::ePrismatic) || link.m_parent != -1 ||
                (tree.hasFixedBase() && tree.localDirToWorld(i, link.getAxisBottom(0)).distance(normal) > guidedDirectionTolerance) ||
                !collider || !collider->getBroadphaseHandle() || !collider->isActive() ||
                collider->getCollisionShape()->getShapeType() != EMPTY_SHAPE_PROXYTYPE ||
                (link.m_dofCount && tree.getJointTorque(i)) || !tree.getLinkForce(i).isZero() || !tree.getLinkTorque(i).isZero()) {
                return false;
            }
        }
        return tree.getNumLinks() > 0;
    }

    MaterialTreeLoad& loadFor(std::vector<MaterialTreeLoad>& loads, btMultiBody& tree) const {
        const auto found = std::find_if(loads.begin(), loads.end(), [&](const auto& load) {
            return &load.tree == &tree;
        });
        if (found == loads.end()) {
            throw std::logic_error("Missing suspended fold participant");
        }
        return *found;
    }

    static void accumulateNormal(MaterialTreeLoad& load, int link, btScalar impulse) {
        load.impulse[6 + load.tree.getLink(link).m_dofOffset] += impulse;
    }

public:
    GuidedFoldSuspension(btMultiBodyDynamicsWorld& source, btMultiBody& material)
        : world(source), guide(material) {}

    bool bind(SweptPrismaticLimit& limit, const btMultiBodyLinkCollider& left,
              const btMultiBodyLinkCollider& right, const std::vector<const btCollisionObject*>& supports,
              const btVector3& normal,
              const std::unordered_set<const btCollisionObject*>& isolatedTerrain, bool stationary) {
        for (int i = 0; i < world.getNumMultibodies(); ++i) {
            const auto& tree = *world.getMultiBody(i);
            if (&tree != &guide) {
                if (!parallelSliders(tree, normal)) {
                    return false;
                }
                if (!tree.hasFixedBase()) {
                    if (!stationary || world.getNumMultibodies() != 2) {
                        return false;
                    }
                    floating = std::make_unique<FloatingFoldSuspension>(*world.getMultiBody(i));
                }
                wheelIndices.push_back(i);
            }
        }
        for (int i = 0; i < world.getNumCollisionObjects(); ++i) {
            const auto* object = world.getCollisionObjectArray()[i];
            if (object == &left || object == &right ||
                std::find(supports.begin(), supports.end(), object) != supports.end()) {
                continue;
            }
            if (isolatedTerrain.count(object) != 0) {
                continue;
            }
            const auto* collider = btMultiBodyLinkCollider::upcast(object);
            if (!collider || collider->m_multiBody == &guide || collider->m_link < 0 ||
                collider != collider->m_multiBody->getLinkCollider(collider->m_link) ||
                collider->isStaticOrKinematicObject() ||
                collider->getCollisionShape()->getShapeType() != EMPTY_SHAPE_PROXYTYPE) {
                return false;
            }
        }

        std::vector<const btMultiBody*> captured;
        const auto isWheel = [&](const btMultiBody* tree) {
            return std::any_of(wheelIndices.begin(), wheelIndices.end(), [&](int i) {
                return world.getMultiBody(i) == tree;
            });
        };
        for (int i = 0; i < world.getNumMultiBodyConstraints(); ++i) {
            auto& constraint = *world.getMultiBodyConstraint(i);
            if (&constraint == &limit) {
                continue;
            }
            auto* a = constraint.getMultiBodyA();
            auto* b = constraint.getMultiBodyB();
            if (const auto* capture = dynamic_cast<const FiniteCapture*>(&constraint)) {
                const bool guideFirst = a == &guide;
                const auto* wheel = guideFirst ? b : a;
                const bool tangent = capture->tangentAnchor().has_value();
                if (!capture->compliant || (tangent && (!floating || !guideFirst)) ||
                    (guideFirst ? constraint.getLinkA() : constraint.getLinkB()) != 0 ||
                    (!tangent && (guideFirst ? constraint.getLinkB() : constraint.getLinkA()) < 0) ||
                    (!guideFirst && b != &guide) || !isWheel(wheel)) {
                    return false;
                }
                if (floating) {
                    floating->capture(i, static_cast<FiniteCapture&>(constraint), guide);
                }
                captured.push_back(wheel);
            } else if (!dynamic_cast<ImplicitSpring*>(&constraint) || !isWheel(a) ||
                       constraint.getLinkA() < 0) {
                return false;
            }
            if (floating) {
                if (auto* spring = dynamic_cast<ImplicitSpring*>(&constraint)) {
                    floating->spring(i, *spring);
                }
            }
            attachments.push_back({i, constraint, std::vector<btScalar>(constraint.getNumRows())});
        }
        return !wheelIndices.empty() && std::all_of(wheelIndices.begin(), wheelIndices.end(), [&](int index) {
            return std::find(captured.begin(), captured.end(), world.getMultiBody(index)) != captured.end();
        });
    }

    FloatingFoldSuspension* floatingTree() const { return floating.get(); }

    void recordFloating(const AttachmentResult& feedback, const btVector3& normal, MaterialTreeLoad& guideLoad) {
        for (const auto& row : feedback.impulses) {
            auto entry = std::find_if(attachments.begin(), attachments.end(), [&](const auto& item) {
                return item.index == row.sourceIndex;
            });
            if (entry == attachments.end() || row.values.size() != entry->impulse.size()) {
                throw std::logic_error("Unregistered floating suspension feedback");
            }
            for (size_t i = 0; i < row.values.size(); ++i) {
                entry->impulse[i] += row.values[i];
            }
            if (dynamic_cast<FiniteCapture*>(&entry->constraint)) {
                const btVector3 impulse(row.values[0], row.values[1], row.values[2]);
                const auto sign = entry->constraint.getMultiBodyA() == &guide ? -1 : 1;
                accumulateNormal(guideLoad, 0, sign * impulse.dot(normal));
            }
        }
    }

    void addConstraints(std::vector<btMultiBodyConstraint*>& constraints) const {
        for (const auto& attachment : attachments) {
            constraints.push_back(&attachment.constraint);
        }
    }

    void addWheelLoads(std::vector<MaterialTreeLoad>& loads) const {
        for (const auto index : wheelIndices) {
            loads.emplace_back(*world.getMultiBody(index));
        }
    }

    void accumulate(const AttachmentResult& phase, btScalar seconds, const btVector3& normal,
                    std::vector<MaterialTreeLoad>& loads) {
        for (const auto& sample : phase.impulses) {
            const auto entry = std::find_if(attachments.begin(), attachments.end(), [&](const auto& attachment) {
                return attachment.index == sample.sourceIndex;
            });
            if (entry == attachments.end() || entry->impulse.size() != sample.values.size()) {
                throw std::logic_error("Unexpected suspended fold reaction");
            }
            auto& constraint = entry->constraint;
            for (size_t row = 0; row < sample.values.size(); ++row) {
                entry->impulse[row] += sample.values[row];
            }

            auto& a = loadFor(loads, *constraint.getMultiBodyA());
            if (dynamic_cast<const FiniteCapture*>(&constraint)) {
                // The capture rows act in world axes with opposite signs on
                // the two owners. Only their guide-normal projection moves a slider.
                auto& b = loadFor(loads, *constraint.getMultiBodyB());
                const btVector3 impulse(sample.values.at(0), sample.values.at(1), sample.values.at(2));
                const auto normalImpulse = impulse.dot(normal);
                accumulateNormal(a, constraint.getLinkA(), -normalImpulse);
                accumulateNormal(b, constraint.getLinkB(), normalImpulse);
            } else {
                // The spring is a one-DOF motor. Bullet stores the same
                // tree in A and B, but only its A Jacobian is nonzero.
                accumulateNormal(a, constraint.getLinkA(), sample.values.at(0));
            }
        }
        for (const auto& state : phase.trees) {
            const auto& tree = *world.getMultiBody(state.sourceIndex);
            for (auto& load : loads) {
                if (&load.tree == &tree) {
                    for (int dof = 6; dof < int(load.transportRate.size()); ++dof) {
                        load.transportRate[dof] += seconds * state.velocities[dof];
                    }
                }
            }
        }
    }

    void verifyMomentum(const AttachmentResult& finalState, btScalar dt, btScalar gravityAlongNormal,
                        std::vector<MaterialTreeLoad>& loads) const {
        for (const auto& final : finalState.trees) {
            const auto& tree = *world.getMultiBody(final.sourceIndex);
            for (auto& load : loads) {
                if (&load.tree != &tree) {
                    continue;
                }
                for (int link = 0; link < tree.getNumLinks(); ++link) {
                    const int dof = 6 + tree.getLink(link).m_dofOffset;
                    const auto rate = tree.getJointVel(link) + dt * gravityAlongNormal +
                                      load.impulse[dof] / tree.getLinkMass(link);
                    load.transportRate[dof] /= dt;
                    const auto split = load.transportRate[dof] - rate;
                    const auto transport = rate + split;
                    const auto end = tree.getJointPos(link) + dt * transport;
                    if (btFabs(tree.getLinkMass(link) * (transport - split - final.velocities[dof])) > 1e-12 ||
                        btFabs(end - final.positions[tree.getLink(link).m_cfgOffset]) > 1e-12) {
                        throw std::domain_error("Suspension phase impulses do not reproduce integrated travel");
                    }
                }
            }
        }
    }

    void publish() const {
        for (const auto& attachment : attachments) {
            for (size_t row = 0; row < attachment.impulse.size(); ++row) {
                attachment.constraint.internalSetAppliedImpulse(int(row), attachment.impulse[row]);
            }
        }
    }
};
} // namespace material_surface
