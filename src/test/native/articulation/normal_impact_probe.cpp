// Fixed-configuration impact evidence on an actual Bullet slider tree and rigid
// material owner. No collision-time/position integration claim follows.
#include "normal_impact.h"
#include "../../../main/native/articulation/inertia_snapshot.h"
#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "btBulletDynamicsCommon.h"

#include <cstdio>

namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

struct PointRow {
    int link;
    btVector3 local;
    btVector3 rigidLocal;
};

std::vector<double> inertia(btMultiBody& tree, double materialMass,
                             const btVector3& materialInertia) {
    constexpr size_t dofs = 14;
    std::vector<double> matrix(dofs * dofs, 0);
    const std::array<btVector3, 3> axes = {
        btVector3(1, 0, 0), btVector3(0, 1, 0), btVector3(0, 0, 1)
    };
    for (int body = -1; body < tree.getNumLinks(); ++body) {
        const double mass = body < 0 ? tree.getBaseMass() : tree.getLinkMass(body);
        const auto localInertia = body < 0 ? tree.getBaseInertia() : tree.getLinkInertia(body);
        const auto frame = body < 0 ? tree.getBaseWorldTransform().getBasis()
                                    : tree.localFrameToWorld(body, btMatrix3x3::getIdentity());
        const auto physicalInertia = frame * btMatrix3x3(localInertia.x(), 0, 0,
                                                        0, localInertia.y(), 0,
                                                        0, 0, localInertia.z()) * frame.transpose();
        const auto arm = tree.localPosToWorld(body, btVector3(0, 0, 0)) - tree.getBasePos();
        std::array<btVector3, dofs> linear;
        std::array<btVector3, dofs> angular;
        for (size_t dof = 0; dof < dofs; ++dof) {
            linear[dof].setZero();
            angular[dof].setZero();
            if (dof < 3) {
                angular[dof] = axes[dof];
                linear[dof] = axes[dof].cross(arm);
            } else if (dof < 6) {
                linear[dof] = axes[dof - 3];
            } else if (body >= 0 && dof == size_t(6 + body)) {
                linear[dof] = tree.localDirToWorld(body, tree.getLink(body).getAxisBottom(0));
            }
        }
        for (size_t row = 0; row < dofs; ++row) {
            for (size_t column = 0; column < dofs; ++column) {
                matrix[row * dofs + column] += mass * linear[row].dot(linear[column]) +
                                              angular[row].dot(physicalInertia * angular[column]);
            }
        }
    }
    for (int axis = 0; axis < 3; ++axis) {
        matrix[(8 + axis) * dofs + 8 + axis] = materialInertia[axis];
        matrix[(11 + axis) * dofs + 11 + axis] = materialMass;
    }
    return matrix;
}

double actualKinetic(const btMultiBody& tree, const btRigidBody& material) {
    std::vector<btVector3> angular(tree.getNumLinks() + 1);
    std::vector<btVector3> linear(angular.size());
    tree.compTreeLinkVelocities(angular.data(), linear.data());
    double result = 0;
    for (int body = -1; body < tree.getNumLinks(); ++body) {
        const double mass = body < 0 ? tree.getBaseMass() : tree.getLinkMass(body);
        const auto localInertia = body < 0 ? tree.getBaseInertia() : tree.getLinkInertia(body);
        result += .5 * mass * linear[body + 1].length2() +
                  .5 * angular[body + 1].dot(localInertia * angular[body + 1]);
    }
    result += .5 * material.getLinearVelocity().length2() / material.getInvMass();
    const auto omega = material.getAngularVelocity();
    result += .5 * omega.dot(btVector3(1 / material.getInvInertiaDiagLocal().x(),
                                       1 / material.getInvInertiaDiagLocal().y(),
                                       1 / material.getInvInertiaDiagLocal().z()) * omega);
    return result;
}

void run(double restitution) {
    btMultiBody tree(2, 1000, btVector3(200, 300, 400), false, false);
    for (int link = 0; link < 2; ++link) {
        tree.setupPrismatic(link, 100, btVector3(10, 12, 15), -1,
                            btQuaternion::getIdentity(), btVector3(0, 1, 0),
                            btVector3(0, -.5, link == 0 ? -.7 : .7), btVector3(0, 0, 0), true);
    }
    tree.finalizeMultiDof();
    tree.setBaseWorldTransform(btTransform(btQuaternion(btVector3(1, 0, 0), .37),
                                           btVector3(.2, .3, -.1)));
    tree.setBaseOmega(btVector3(.2, -.1, .13));
    tree.setBaseVel(btVector3(.03, -.7, -.05));
    tree.setJointPos(0, .013);
    tree.setJointPos(1, -.021);
    tree.setJointVel(0, -.12);
    tree.setJointVel(1, .09);
    btBoxShape shape(btVector3(.1, .1, .1));
    const btVector3 materialInertia(1. / 3, .4, .5);
    btRigidBody::btRigidBodyConstructionInfo info(50, nullptr, &shape, materialInertia);
    btRigidBody material(info);
    material.setWorldTransform(btTransform(btQuaternion::getIdentity(), btVector3(0, -.4, .1)));
    material.setLinearVelocity(btVector3(.01, -.1, .02));
    material.setAngularVelocity(btVector3(.07, .03, -.02));
    btAlignedObjectArray<btQuaternion> rotations;
    btAlignedObjectArray<btVector3> origins;
    tree.forwardKinematics(rotations, origins);
    const std::array<PointRow, 5> points = {{
        {0, {-.05, -.1, .2}, {-.05, .1, -.1}},
        {0, {.05, -.1, .2}, {.05, .1, -.1}},
        {1, {-.05, -.1, -.2}, {-.05, .1, .1}},
        {1, {.05, -.1, -.2}, {.05, .1, .1}},
        {0, {-.05, -.1, .2}, {-.05, .1, -.1}}
    }};
    constexpr size_t dofs = 14;
    std::vector<double> jacobian(points.size() * dofs, 0);
    const btVector3 normal(0, 1, 0);
    for (size_t row = 0; row < points.size(); ++row) {
        const auto& point = points[row];
        const auto arm = tree.localPosToWorld(point.link, point.local) - tree.getBasePos();
        const auto moment = arm.cross(normal);
        const auto rigidMoment = -point.rigidLocal.cross(normal);
        for (int axis = 0; axis < 3; ++axis) {
            jacobian[row * dofs + axis] = moment[axis];
            jacobian[row * dofs + 3 + axis] = normal[axis];
            jacobian[row * dofs + 8 + axis] = rigidMoment[axis];
            jacobian[row * dofs + 11 + axis] = -normal[axis];
        }
        jacobian[row * dofs + 6 + point.link] =
            normal.dot(tree.localDirToWorld(point.link, tree.getLink(point.link).getAxisBottom(0)));
    }
    std::vector<double> before(tree.getVelocityVector(), tree.getVelocityVector() + 8);
    for (int axis = 0; axis < 3; ++axis) {
        before.push_back(material.getAngularVelocity()[axis]);
    }
    for (int axis = 0; axis < 3; ++axis) {
        before.push_back(material.getLinearVelocity()[axis]);
    }
    const auto matrix = inertia(tree, 50, materialInertia);
    const double energyBefore = actualKinetic(tree, material);
    const auto trial = normal_impact::solve(matrix, before, jacobian, restitution);
    require(std::vector<double>(tree.getVelocityVector(), tree.getVelocityVector() + 8) ==
                std::vector<double>(before.begin(), before.begin() + 8),
            "Detached impact trial installed an impulse prematurely");
    std::vector<double> aggregate(dofs, 0);
    for (size_t row = 0; row < points.size(); ++row) {
        for (size_t dof = 0; dof < dofs; ++dof) {
            aggregate[dof] += jacobian[row * dofs + dof] * trial.impulse[row];
        }
    }
    auto snapshot = articulation::inertiaSnapshot(tree);
    btAlignedObjectArray<btScalar> scalars;
    btAlignedObjectArray<btVector3> vectors;
    btAlignedObjectArray<btMatrix3x3> matrices;
    snapshot->computeAccelerationsArticulatedBodyAlgorithmMultiDof(0, scalars, vectors, matrices,
                                                                   false, false, false);
    std::vector<double> delta(8, 0);
    snapshot->calcAccelerationDeltasMultiDof(aggregate.data(), delta.data(), scalars, vectors);
    tree.applyDeltaVeeMultiDof(delta.data(), 1);
    material.applyCentralImpulse(btVector3(aggregate[11], aggregate[12], aggregate[13]));
    material.applyTorqueImpulse(btVector3(aggregate[8], aggregate[9], aggregate[10]));
    double maximumResponse = 0;
    for (size_t dof = 0; dof < 8; ++dof) {
        maximumResponse = std::max(maximumResponse,
            std::abs(double(tree.getVelocityVector()[dof]) - trial.velocity[dof]));
    }
    double maximumRestitution = 0;
    for (size_t row = 0; row < points.size(); ++row) {
        const double value = trial.normalAfter[row] + restitution * trial.normalBefore[row];
        maximumRestitution = std::max(maximumRestitution,
            trial.impulse[row] > 0 ? std::abs(value) : std::max(0., -value));
    }
    const double actualWorkError = std::abs(actualKinetic(tree, material) - energyBefore - trial.work);
    std::printf("normal_impact restitution=%.17g responseError=%.17g actualWorkErrorJ=%.17g "
                "restitutionErrorMps=%.17g residualMps=%.17g workJ=%.17g updates=%d\n",
                restitution, maximumResponse, actualWorkError, maximumRestitution,
                trial.residual, trial.work, trial.updates);
    require(maximumResponse <= 1e-10 && actualWorkError <= 1e-6 &&
                maximumRestitution <= 1e-8 && trial.residual <= 1e-8 && trial.work <= 1e-6,
            "Native mixed normal impact response or kinetic-work gate failed");
}

} // namespace

int main() {
    try {
        static_assert(sizeof(btScalar) == 8, "Actual double-precision Bullet required");
        for (double restitution : {0., .5, 1.}) {
            run(restitution);
        }
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
