#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "coupled_normals.h"
#include "material_contact_collider.h"
#include <string>

namespace {
constexpr double dt = 1.0 / 60;
constexpr double tolerance = 1e-8;
const btVector3 zero(0, 0, 0);
const btVector3 up(0, 1, 0);
const btVector3 lateral(0, 0, 1);
const btVector3 travel = btVector3(1, 2, 3).normalized();
const btVector3 witness(.3, -.2, .1);  // Relative to the coincident initial COMs, metres.

struct Scene {
    btDefaultCollisionConfiguration config;
    btCollisionDispatcher dispatcher{&config};
    btDbvtBroadphase broadphase;
    CoupledNormals solver;
    btMultiBodyDynamicsWorld world{&dispatcher, &broadphase, &solver, &config};
    btStaticPlaneShape plane{up, 0};
    btRigidBody ground{0, nullptr, &plane};
    btSphereShape sphere{.2};
    btCompoundShape shape;
    btMultiBody tree{1, 4, btVector3(2, 2, 2), false, false};
    material_surface::ContactCollider collider;

    Scene(const btVector3& velocity)
        : collider(tree, -1, {-1, btVector3(-1, 0, 0)}, {0, btVector3(1, 0, 0)}, 0, lateral) {
        tree.setupPrismatic(0, 2, btVector3(1, 1, 1), -1, btQuaternion::getIdentity(),
                            travel, zero, zero, true);
        tree.finalizeMultiDof();
        tree.setBasePos(btVector3(0, .2, 0));
        tree.setBaseVel(velocity);
        tree.setLinearDamping(0);
        tree.setAngularDamping(0);
        shape.addChildShape(btTransform(btQuaternion::getIdentity(), btVector3(.3, 0, .1)), &sphere);
        collider.setCollisionShape(&shape);
        collider.setWorldTransform(tree.getBaseWorldTransform());
        tree.setBaseCollider(&collider);
        ground.setFriction(.8);
        collider.setFriction(.75);
        solver.enabled = true;
        solver.boundedRows = CoupledContactSolver::BoundedRows::PointContact;
        solver.stickingFriction = true;
        world.setGravity(zero);
        world.getSolverInfo().m_numIterations = 20;
        world.addRigidBody(&ground);
        world.addMultiBody(&tree);
        world.addCollisionObject(&collider, btBroadphaseProxy::DefaultFilter, btBroadphaseProxy::AllFilter);
        world.forwardKinematics();
    }

    ~Scene() {
        world.removeCollisionObject(&collider);
        world.removeMultiBody(&tree);
        world.removeRigidBody(&ground);
    }
};

double responseError(const CoupledNormals& solver, const btManifoldPoint& point, const btVector3& derivative) {
    const auto& matrix = solver.lastResponseMatrix();
    if (matrix.size() != 9) return SIMD_INFINITY;
    const btVector3 directions[]{point.m_normalWorldOnB, point.m_lateralFrictionDir1, point.m_lateralFrictionDir2};
    double error = 0;
    for (int column = 0; column < 3; ++column) {
        const auto unit = directions[column];
        // Eliminate the shared translation from p_base and p_slider. The
        // remaining inverse mass of the relative coordinate is 1/2 + 1/4.
        const auto rate = .75 * (derivative - travel / 3).dot(unit);
        const auto translation = unit / 6 - travel * rate / 3;
        const auto spin = witness.cross(unit) / 3;
        const auto velocity = translation + spin.cross(witness) + derivative * rate;
        for (int row = 0; row < 3; ++row) {
            const auto expected = directions[row].dot(velocity);
            error = std::max(error, btFabs(matrix[row * 3 + column] - expected));
        }
    }
    return error;
}

bool audit(Scene& scene, const btVector3& initial, bool sliding) {
    const auto* carrier = scene.collider.getBroadphaseHandle();
    const auto* ground = scene.ground.getBroadphaseHandle();
    std::printf("manifolds=%d broadphasePairs=%d carrier=%d/%d ground=%d/%d\n",
                scene.dispatcher.getNumManifolds(), scene.broadphase.getOverlappingPairCache()->getNumOverlappingPairs(),
                carrier->m_collisionFilterGroup, carrier->m_collisionFilterMask,
                ground->m_collisionFilterGroup, ground->m_collisionFilterMask);
    if (scene.dispatcher.getNumManifolds() != 1) return false;
    const auto* manifold = scene.dispatcher.getManifoldByIndexInternal(0);
    if (manifold->getNumContacts() != 1) return false;
    const auto& point = manifold->getContactPoint(0);
    const bool first = manifold->getBody0() == &scene.collider;
    const auto position = first ? point.getPositionWorldOnA() : point.getPositionWorldOnB();
    const auto impulse = (first ? 1 : -1) * (point.m_normalWorldOnB * point.m_appliedImpulse
        + point.m_lateralFrictionDir1 * point.m_appliedImpulseLateral1
        + point.m_lateralFrictionDir2 * point.m_appliedImpulseLateral2);
    const auto tangent = impulse - up * impulse.y();
    const auto& tree = scene.tree;
    const auto translation = tree.getBaseVel() - initial;
    const auto spin = tree.getBaseOmega();
    const auto rate = tree.getJointVel(0);

    // Differentiate the authored point directly at q=0. The distal end
    // translates along travel and the unit surface normal tilts toward -X.
    const auto fraction = (witness.x() + 1) / 2;
    const btVector3 x(1, 0, 0);
    const auto derivative = fraction * travel - witness.y() * travel.y() * x / 2;
    const double matrixError = responseError(scene.solver, point, derivative);
    const auto endSpeed = tree.getBaseVel() + spin.cross(witness) + derivative * rate;
    const auto slip = endSpeed - up * endSpeed.y();
    const auto frictionWork = .5 * tangent.dot(initial + endSpeed);
    // p_base, L_COM and p_slider follow from the two separate mass centres
    // and their spherical inertias at the instant of contact.
    const auto momentumError = (6 * translation + 2 * travel * rate - impulse).length();
    const auto angularError = (3 * spin - witness.cross(impulse)).length();
    const auto jointError = btFabs(2 * (travel.dot(translation) + rate) - derivative.dot(impulse));
    const auto childImpulse = fraction * impulse - .5 * witness.y() * impulse.x() * up;
    const auto directorTorque = witness.z() * lateral.cross(impulse) + witness.y() * impulse.z() * x;
    const auto childTorque = x.cross(childImpulse) + directorTorque;
    const auto forceError = (dt * tree.getLink(0).m_appliedConstraintForce - childImpulse).length();
    const auto torqueError = (dt * tree.getLink(0).m_appliedConstraintTorque - childTorque).length();
    const auto radius = point.m_combinedFriction * impulse.y();
    const bool disk = sliding ? slip.length() > tolerance &&
        (tangent + radius * slip.normalized()).length() < tolerance :
        slip.length() < tolerance && tangent.length() < radius - tolerance;
    std::printf("slide=%d impulseNs=(%.12g,%.12g,%.12g) normalMps=%.12g slipMps=%.12g "
                "workJ=%.12g momentum=%.12g angular=%.12g joint=%.12g feedback=(%.12g,%.12g) "
                "common=%zu/%zu disks=%zu updates=%d matrixError=%.12g\n", sliding, impulse.x(), impulse.y(), impulse.z(),
                endSpeed.y(), slip.length(), frictionWork, momentumError, angularError, jointError,
                forceError, torqueError, scene.solver.successes, scene.solver.attempts, scene.solver.checkedDisks,
                1 + scene.solver.lastSweeps, matrixError);
    return (position - witness - btVector3(0, .2, 0)).length() < tolerance && impulse.y() > 0 &&
           btFabs(impulse.x()) > tolerance && btFabs(impulse.z()) > tolerance &&
           btFabs(endSpeed.y()) < tolerance && disk && frictionWork < 0 &&
           momentumError < tolerance && angularError < tolerance && jointError < tolerance &&
           forceError < tolerance && torqueError < tolerance && scene.solver.checkedDisks > 0 &&
           scene.solver.successes == 1 && scene.solver.attempts == 1 &&
           matrixError < tolerance && scene.solver.maxInstalledResidual < tolerance && 1 + scene.solver.lastSweeps <= 20;
}
}

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    const std::string mode = argv[1];
    if (mode != "slide" && mode != "stick") return 2;
    const bool sliding = mode == "slide";
    const btVector3 initial = sliding ? btVector3(2, -1, -1.5) : btVector3(.12, -1, -.08);
    Scene scene(initial);
    if (scene.world.stepSimulation(dt, 1, dt) != 1) return 1;
    return audit(scene, initial, sliding) ? 0 : 1;
}
