#pragma once

#include "distributed_patch_friction.h"
#include "material_contact_collider.h"
#include "material_face_patch.h"
#include "BulletDynamics/Featherstone/btMultiBodyConstraint.h"

namespace material_surface {
// For a prescribed translating plane and a guided strip, tangential virtual
// work has a single movable coordinate. At a candidate slip rate, integrating
// a unit normal load gives the tangential column of the same impulse update.
struct PhaseSlidingColumn {
    const btMultiBodySolverConstraint* normal;
    int carrier;
    btVector3 tangent;
    PatchTraction perNormal;
    PatchTraction applied;
    std::vector<btScalar> velocityPerNormal;
};

struct PhaseSlidingResponse {
    btMultiBody& tree;
    int joint;
    double candidateRate;
    std::vector<PhaseSlidingColumn> columns;
    int velocityIndex = -1;

    void verifyDecoupling(const std::vector<btMultiBodySolverConstraint*>& rows,
                          const btMultiBodyJacobianData& data, const std::vector<btScalar>& response,
                          btScalar directionRoundoff) {
        // Only a triangular system admits this substitution. Contract the
        // actual friction response against both signed ends of every row.
        double responseNorm = 0;
        for (const double value : response) {
            responseNorm = std::hypot(responseNorm, value);
        }
        for (const auto* constraint : rows) {
            double coupling = 0;
            double rowScale = 0;
            for (const bool first : {true, false}) {
                if ((first ? constraint->m_multiBodyA : constraint->m_multiBodyB) != &tree) {
                    continue;
                }
                const int j = first ? constraint->m_jacAindex : constraint->m_jacBindex;
                velocityIndex = first ? constraint->m_deltaVelAindex : constraint->m_deltaVelBindex;
                double endNorm = 0;
                for (size_t k = 0; k < response.size(); ++k) {
                    const double jacobian = data.m_jacobians[j + k];
                    endNorm = std::hypot(endNorm, jacobian);
                    coupling += jacobian * response[k];
                }
                rowScale += endNorm;
            }
            // The verified guide is orthogonal. Rotation and contraction
            // can leave roundoff in its actual response. The installed row
            // audit remains authoritative for the final physical state.
            if (!(std::abs(coupling) <= directionRoundoff * rowScale * responseNorm)) {
                throw std::domain_error("Sliding response couples to an original constraint row");
            }
        }
    }

    void assemble(btPersistentManifold** manifolds, int count, const btMultiBodyConstraintArray& normals,
                  const std::vector<btMultiBodySolverConstraint*>& rows, btMultiBodyJacobianData& data,
                  btScalar directionRoundoff) {
        const auto& link = tree.getLink(joint);
        if (!tree.hasFixedBase() || link.m_jointType != btMultibodyLink::ePrismatic || !columns.empty()) {
            throw std::domain_error("Sliding column requires a cold guided prismatic tree");
        }
        const int axial = 6 + link.m_dofOffset;
        const int dofs = 6 + tree.getNumDofs();
        const auto axis = tree.localDirToWorld(joint, link.getAxisBottom(0));
        std::vector<btScalar> row(dofs);
        btAlignedObjectArray<btMatrix3x3> matrices;
        for (int i = 0; i < count; ++i) {
            const auto& manifold = *manifolds[i];
            if (manifold.getNumContacts() == 0) {
                continue;
            }
            const bool first = dynamic_cast<const ContactCollider*>(manifold.getBody0()) != nullptr;
            const auto* plate = dynamic_cast<const ContactCollider*>(first ? manifold.getBody0() : manifold.getBody1());
            const auto* support = btRigidBody::upcast(first ? manifold.getBody1() : manifold.getBody0());
            if (!plate || plate->m_multiBody != &tree || !support || !support->isStaticOrKinematicObject() ||
                !support->getAngularVelocity().isZero() || manifold.getNumContacts() != 1) {
                throw std::domain_error("Unsupported contact in guided sliding block");
            }
            const auto& point = manifold.getContactPoint(0);
            const auto normal = first ? point.m_normalWorldOnB : -point.m_normalWorldOnB;
            const auto face = materialFacePatch(*plate, *support, normal);
            const auto velocity = support->getLinearVelocity();
            // The support velocity is formed by scaling the axis. The
            // component products and cross difference can leave a few ulps.
            const auto crossRoundoff = 8 * std::numeric_limits<btScalar>::epsilon() * velocity.length() * axis.length();
            if (!face || btFabs(axis.dot(normal)) > directionRoundoff * axis.length() ||
                velocity.cross(axis).length() > crossRoundoff) {
                throw std::domain_error("Sliding block requires a coplanar axial patch");
            }
            const auto tangent = axis.normalized();
            AxialSlipPatch patch{{}, face->area, point.m_combinedFriction, face->origin};
            for (const auto& offset : face->offsets) {
                plate->mapping().fill(face->origin + offset, tangent, row.data(), data.scratch_r, data.scratch_v, matrices);
                double bias = -velocity.dot(tangent);
                for (int k = 6; k < dofs; ++k) {
                    if (k != axial) {
                        bias += row[k] * tree.getVelocityVector()[k];
                    }
                }
                patch.polygon.push_back({offset, row[axial], bias});
            }
            for (int j = 0; j < normals.size(); ++j) {
                if (normals[j].m_originalContactPoint == &point) {
                    auto traction = patch.integrate(tree.getJointVel(joint), candidateRate);
                    std::vector<btScalar> generalized(dofs);
                    for (const auto& region : traction.regions) {
                        if (region.impulse == 0) {
                            continue;
                        }
                        // Uniform pressure on each slip region acts at its
                        // area centroid. Retain its complete material reaction.
                        plate->mapping().fill(region.center, region.impulse * tangent, row.data(),
                                              data.scratch_r, data.scratch_v, matrices);
                        for (int k = 0; k < dofs; ++k) {
                            generalized[k] += row[k];
                        }
                    }
                    if (std::abs(generalized[axial] - traction.jointImpulse) > 1e-12) {
                        throw std::domain_error("Distributed sliding does not reproduce axial impulse");
                    }
                    std::vector<btScalar> response(dofs);
                    tree.calcAccelerationDeltasMultiDof(generalized.data(), response.data(),
                                                      data.scratch_r, data.scratch_v);
                    verifyDecoupling(rows, data, response, directionRoundoff);
                    columns.push_back({&normals[j], plate->m_link, tangent, std::move(traction), {},
                                       std::move(response)});
                    break;
                }
            }
        }
        if (velocityIndex < 0 || columns.empty() || columns.size() != size_t(normals.size())) {
            throw std::domain_error("Incomplete sliding response block");
        }
    }

    PatchTraction installed(const PhaseSlidingColumn& column) const {
        const double load = column.normal->m_appliedImpulse;
        auto result = column.perNormal;
        result.scale(load);
        return result;
    }
};
} // namespace material_surface
