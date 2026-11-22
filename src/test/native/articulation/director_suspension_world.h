// Native constrained-tree and registered material/capture validation. No
// contact/friction implementation; participants outside this domain reject.
#pragma once

#include "director_planar.h"
#ifdef DIRECTOR_COMMON
#include "common_suspension_trial.h"
using SuspensionTrial = CommonSuspensionTrial;
#elif defined(DIRECTOR_REDUCED)
#include "reduced_suspension_trial.h"
using SuspensionTrial = ReducedSuspensionTrial;
#else
using SuspensionTrial = director_planar::World;
#endif
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "finite_capture.h"
#include "btBulletDynamicsCommon.h"

#include <memory>
#include <cstdio>

class DirectorSuspensionWorld final : public btMultiBodyDynamicsWorld {
    btMultiBody& tree;
    std::vector<double> stiffness;
    std::vector<double> damping;
    std::unique_ptr<SuspensionTrial> accepted;
    std::unique_ptr<SuspensionTrial> pending;
    std::vector<director_planar::Prismatic> joints;
    std::vector<btRigidBody*> materials;
    std::vector<FiniteCapture*> captures;

    static btTransform transform(const implicit_planar::Body& body) {
        return btTransform(btQuaternion(btVector3(1, 0, 0), body.q[2]),
                           btVector3(0, body.q[0], body.q[1]));
    }

    static implicit_planar::Body readBody(const btTransform& pose,
                                           const btVector3& velocity,
                                           const btVector3& omega,
                                           double mass,
                                           double inertia) {
        if (pose.getBasis().getColumn(0).distance(btVector3(1, 0, 0)) > 1e-12 ||
            std::abs(double(pose.getOrigin().x())) > 1e-12 ||
            std::abs(double(velocity.x())) > 1e-12 ||
            std::abs(double(omega.y())) + std::abs(double(omega.z())) > 1e-12) {
            throw std::invalid_argument("Prismatic oracle requires planar state");
        }
        const auto axis = pose.getBasis().getColumn(1);
        return {mass, inertia,
                {double(pose.getOrigin().y()), double(pose.getOrigin().z()),
                 std::atan2(double(axis.z()), double(axis.y()))},
                {double(velocity.y()), double(velocity.z()), double(omega.x())}};
    }

    implicit_planar::World readDefinition() {
        implicit_planar::World result;
        result.support = false;
        result.gravity = getGravity().y();
        if (getGravity().x() != 0 || getGravity().z() != 0 || tree.hasFixedBase() ||
            tree.getLinearDamping() != 0 || tree.getAngularDamping() != 0 ||
            tree.getBaseForce().length2() != 0 || tree.getBaseTorque().length2() != 0) {
            throw std::invalid_argument("Prismatic oracle cannot drop unsupported forces or coordinates");
        }
        if (getNumMultibodies() != 1 || getNumConstraints() != 0 ||
            getNumMultiBodyConstraints() != int(captures.size())) {
            throw std::invalid_argument("Prismatic oracle cannot omit other world participants");
        }
        for (int index = 0; index < getNumCollisionObjects(); ++index) {
            const auto* collider = btMultiBodyLinkCollider::upcast(getCollisionObjectArray()[index]);
            const auto* rigid = btRigidBody::upcast(getCollisionObjectArray()[index]);
            const bool ownedLink = collider && collider->m_multiBody == &tree;
            const bool ownedMaterial = rigid && std::find(materials.begin(), materials.end(), rigid) != materials.end();
            if ((!ownedLink && !ownedMaterial) ||
                getCollisionObjectArray()[index]->getBroadphaseHandle()->m_collisionFilterMask != 0) {
                throw std::invalid_argument("Prismatic oracle has no native contact implementation");
            }
        }
        btAlignedObjectArray<btQuaternion> rotations;
        btAlignedObjectArray<btVector3> origins;
        tree.forwardKinematics(rotations, origins);
        std::vector<btVector3> angular(tree.getNumLinks() + 1);
        std::vector<btVector3> linear(angular.size());
        tree.compTreeLinkVelocities(angular.data(), linear.data());
        result.bodies.push_back(readBody(tree.getBaseWorldTransform(), tree.getBaseVel(),
                                         tree.getBaseOmega(), tree.getBaseMass(), tree.getBaseInertia().x()));
        joints.clear();
        for (int index = 0; index < tree.getNumLinks(); ++index) {
            const auto& link = tree.getLink(index);
            if (link.m_jointType != btMultibodyLink::ePrismatic ||
                link.m_zeroRotParentToThis != btQuaternion::getIdentity() ||
                link.getAxisBottom(0).x() != 0 || link.m_eVector.x() != 0 || link.m_dVector.x() != 0 ||
                tree.getLinkForce(index).length2() != 0 || tree.getLinkTorque(index).length2() != 0 ||
                tree.getJointTorque(index) != 0) {
                throw std::invalid_argument("Prismatic oracle requires aligned unforced slider links");
            }
            const auto axis = link.getAxisBottom(0);
            const auto offset = link.m_eVector + link.m_dVector;
            joints.push_back({link.m_parent + 1, index + 1,
                              {double(axis.y()), double(axis.z())},
                              {double(offset.y()), double(offset.z())},
                              stiffness[index], damping[index]});
            const btTransform pose(tree.localFrameToWorld(index, btMatrix3x3::getIdentity()),
                                    tree.localPosToWorld(index, btVector3(0, 0, 0)));
            result.bodies.push_back(readBody(pose, tree.localDirToWorld(index, linear[index + 1]),
                                             tree.localDirToWorld(index, angular[index + 1]),
                                             link.m_mass, link.m_inertiaLocal.x()));
        }
        for (const auto* material : materials) {
            if (!(material->getInvMass() > 0) || !(material->getInvInertiaDiagLocal().x() > 0) ||
                material->getLinearDamping() != 0 || material->getAngularDamping() != 0 ||
                material->getTotalForce().length2() != 0 || material->getTotalTorque().length2() != 0) {
                throw std::invalid_argument("Common suspension requires unforced finite planar rigid materials");
            }
            result.bodies.push_back(readBody(material->getWorldTransform(), material->getLinearVelocity(),
                                             material->getAngularVelocity(), 1 / material->getInvMass(),
                                             1 / material->getInvInertiaDiagLocal().x()));
        }
        for (auto* capture : captures) {
            if (!capture->compliant || capture->stiffness != result.stiffness || capture->damping != result.damping ||
                capture->pivotA().x() != 0 || capture->getPivotInB().x() != 0) {
                throw std::invalid_argument("Common suspension capture law/plane changed");
            }
            auto owner = [&](const btMultiBody* body, int link, const btRigidBody* rigid) {
                if (body == &tree && link >= -1 && link < tree.getNumLinks()) {
                    return link + 1;
                }
                const auto found = std::find(materials.begin(), materials.end(), rigid);
                if (!body && rigid && found != materials.end()) {
                    return tree.getNumLinks() + 1 + int(found - materials.begin());
                }
                throw std::invalid_argument("Capture owner is outside the registered common world");
            };
            const auto a = capture->pivotA();
            const auto b = capture->getPivotInB();
            result.captures.push_back({owner(capture->getMultiBodyA(), capture->getLinkA(), nullptr),
                                       owner(capture->getMultiBodyB(), capture->getLinkB(), capture->rigidB()),
                                       {double(a.y()), double(a.z())}, {double(b.y()), double(b.z())}});
        }
        return result;
    }

public:
    double maxReadbackError = 0;

    DirectorSuspensionWorld(btDispatcher* dispatcher, btBroadphaseInterface* broadphase,
                            btMultiBodyConstraintSolver* solver, btCollisionConfiguration* config,
                            btMultiBody& tree, std::vector<double> stiffness, std::vector<double> damping,
                            std::vector<btRigidBody*> materials = {})
        : btMultiBodyDynamicsWorld(dispatcher, broadphase, solver, config), tree(tree),
          stiffness(std::move(stiffness)), damping(std::move(damping)), materials(std::move(materials)) {
        if (this->stiffness.size() != size_t(tree.getNumLinks()) ||
            this->damping.size() != size_t(tree.getNumLinks())) {
            throw std::invalid_argument("One spring/damper definition per prismatic coordinate required");
        }
    }

    void addCapture(FiniteCapture& capture) {
        if (accepted || pending || std::find(captures.begin(), captures.end(), &capture) != captures.end()) {
            throw std::logic_error("Register each capture once before stepping the common world");
        }
        capture.finalizeMultiDof();
        addMultiBodyConstraint(&capture);
        captures.push_back(&capture);
    }

    void applyGravity() override {}

    void predictUnconstraintMotion(btScalar) override {}

    void solveConstraints(btContactSolverInfo& info) override {
        if (pending || info.m_numIterations != 20) {
            throw std::logic_error("Prismatic oracle solve sequencing/iteration contract");
        }
        const auto definition = readDefinition();
        auto trial = accepted ? std::make_unique<SuspensionTrial>(*accepted)
                              : std::make_unique<SuspensionTrial>(
                                    definition, director_planar::ContactRule::StageVelocity, joints);
        if (accepted) {
            for (size_t body = 0; body < definition.bodies.size(); ++body) {
                for (int axis = 0; axis < 3; ++axis) {
                    const auto& old = accepted->model.bodies[body];
                    if (std::abs(definition.bodies[body].q[axis] - old.q[axis]) > 1e-10 ||
                        std::abs(definition.bodies[body].v[axis] - old.v[axis]) > 1e-10) {
                        std::printf("prismatic_readback_mismatch body=%zu axis=%d "
                                    "actualQ=%.17g expectedQ=%.17g actualV=%.17g expectedV=%.17g "
                                    "maximumReadbackError=%.17g\n", body, axis,
                                    definition.bodies[body].q[axis], old.q[axis],
                                    definition.bodies[body].v[axis], old.v[axis], maxReadbackError);
                        throw std::invalid_argument("Prismatic oracle cannot silently reinitialize active state");
                    }
                }
            }
        }
        trial->step(info.m_timeStep);
        if (trial->suspensionCoordinateError > 1e-12 || trial->transverseConstraintError > 1e-12 ||
            trial->directorError > 1e-12 || trial->workError > 1e-6 || trial->angularError > 1e-8) {
            throw std::runtime_error("Prismatic physical/coordinate audit rejected before installation");
        }
#ifdef DIRECTOR_COMMON
        for (size_t capture = 0; capture < captures.size(); ++capture) {
            for (double impulse : trial->captureImpulses[capture]) {
                if (std::abs(impulse) > captures[capture]->getMaxAppliedImpulse()) {
                    throw std::runtime_error("Common suspension finite capture impulse exceeds authored bound");
                }
            }
        }
#endif
        pending = std::move(trial);
    }

    void integrateTransforms(btScalar) override {
        if (!pending) {
            throw std::logic_error("Prismatic oracle missing accepted trial");
        }
        const auto& bodies = pending->model.bodies;
        const auto solvedStates = pending->states();
        tree.setBaseWorldTransform(transform(bodies[0]));
        tree.setBaseVel(btVector3(0, bodies[0].v[0], bodies[0].v[1]));
        tree.setBaseOmega(btVector3(bodies[0].v[2], 0, 0));
        for (size_t index = 0; index < joints.size(); ++index) {
            const auto& joint = joints[index];
            const auto value = director_planar::prismaticKinematics(solvedStates[joint.parent],
                                                                    solvedStates[joint.child], joint);
            // Invert the authored prismatic map at the commonly solved state;
            // the geometric consistency invariant is checked before installation.
            tree.setJointPos(index, value.coordinate);
            tree.setJointVel(index, value.coordinateSpeed);
        }
        for (size_t index = 0; index < materials.size(); ++index) {
            const auto& body = bodies[tree.getNumLinks() + 1 + index];
            materials[index]->setWorldTransform(transform(body));
            materials[index]->setLinearVelocity(btVector3(0, body.v[0], body.v[1]));
            materials[index]->setAngularVelocity(btVector3(body.v[2], 0, 0));
            materials[index]->updateInertiaTensor();
        }
#ifdef DIRECTOR_COMMON
        for (size_t index = 0; index < captures.size(); ++index) {
            captures[index]->internalSetAppliedImpulse(0, 0);
            for (int axis = 0; axis < 2; ++axis) {
                captures[index]->internalSetAppliedImpulse(axis + 1, -pending->captureImpulses[index][axis]);
            }
        }
#endif
        accepted = std::move(pending);
        btAlignedObjectArray<btQuaternion> rotations;
        btAlignedObjectArray<btVector3> origins;
        tree.forwardKinematics(rotations, origins);
        tree.updateCollisionObjectWorldTransforms(rotations, origins);
        const auto actual = readDefinition();
        for (size_t body = 0; body < bodies.size(); ++body) {
            for (int axis = 0; axis < 3; ++axis) {
                maxReadbackError = std::max({maxReadbackError,
                    std::abs(actual.bodies[body].q[axis] - bodies[body].q[axis]),
                    std::abs(actual.bodies[body].v[axis] - bodies[body].v[axis])});
            }
        }
    }

    const SuspensionTrial& diagnostics() const {
        return *accepted;
    }
};
