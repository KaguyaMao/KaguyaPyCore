// Contract of articulation::removeInternalFaceContacts (SuperbWarfare decision D8).
//
// 1. Narrow-phase generation with the 99A first-contact numbers: a belt plate yawed 41.8 deg sinks
//    73 mm into a flat floor made of two static boxes that share the face z = 0, with one corner
//    61 mm past that face. Bullet reports the shared face of the box beyond the seam as a contact
//    normal; the filter removes it and keeps the floor-top contacts of both boxes. The same pose with
//    the front box moved 1e-10 m away (the thinnest gap TerrainBoxUnionTest keeps) or 2^-48 m away
//    (exactly representable, below 4 ulp of 6 m) leaves a real exposed face, so the same side contacts
//    must stay (Codex review, exchange messages 0003, 0005 and 0007).
// 2. Hand-built witnesses on the same face: a partly covered face (a 5 cm step), a 1/16 m gap, a real
//    and a 1e-10 m gap, a real outer wall, swapped body order, an edge normal and a repeated call.
//
// The plate is a plain collision object (not a rigid body), like a link collider for the filter.
// Plate: half extents 0.25 m (width), 0.05 m (thickness), 0.566 m (half of the 1.13 m interval chord).
// Units: metres. Limitation: the plate is a box, not the crease hull, and only the narrow phase runs.
#include "../../../main/native/articulation/internal_face_contacts.h"

#include "btBulletCollisionCommon.h"
#include "BulletDynamics/Dynamics/btRigidBody.h"

#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>

namespace {
int failures = 0;

void check(bool condition, const char* name) {
    std::printf("%s %s\n", condition ? "PASS" : "FAIL", name);
    if (!condition) {
        ++failures;
    }
}

// Zero-mass rigid floor box with zero margin, as Core installs double precision terrain (ExactBoxShape).
struct StaticBox {
    btBoxShape shape;
    btRigidBody object;

    StaticBox(const btVector3& minimum, const btVector3& maximum)
        : shape((maximum - minimum) * 0.5), object(0, nullptr, &shape) {
        shape.setMargin(0);
        btTransform transform;
        transform.setIdentity();
        transform.setOrigin((minimum + maximum) * 0.5);
        object.setWorldTransform(transform);
    }
};

struct Plate {
    btBoxShape shape{btVector3(0.25, 0.05, 0.566)};
    btCollisionObject object;

    // Yaw about +y in degrees; the lowest face sits `depth` below y = 0 and the corner with the
    // smallest z sits `pastSeam` below z = 0.
    Plate(btScalar yawDegrees, btScalar depth, btScalar pastSeam) {
        shape.setMargin(0);
        object.setCollisionShape(&shape);
        const btScalar yaw = yawDegrees * SIMD_PI / 180;
        const auto half = shape.getHalfExtentsWithMargin();
        // Extent of the yawed footprint along z: |x| sin(yaw) + |z| cos(yaw).
        const btScalar reachZ = half.x() * std::sin(yaw) + half.z() * std::cos(yaw);
        btTransform transform;
        transform.setIdentity();
        transform.setRotation(btQuaternion(btVector3(0, 1, 0), yaw));
        transform.setOrigin(btVector3(0, half.y() - depth, reachZ - pastSeam));
        object.setWorldTransform(transform);
    }
};

struct Contact {
    const btCollisionObject* box;
    btVector3 outward;
};

// Contacts between the plate and a floor box, with the box's outward normal.
std::vector<Contact> boxContacts(btCollisionDispatcher& dispatcher) {
    std::vector<Contact> contacts;
    for (int index = 0; index < dispatcher.getNumManifolds(); ++index) {
        const auto* manifold = dispatcher.getManifoldByIndexInternal(index);
        const bool boxFirst = manifold->getBody0()->getInternalType() == btCollisionObject::CO_RIGID_BODY;
        const bool boxSecond = manifold->getBody1()->getInternalType() == btCollisionObject::CO_RIGID_BODY;
        // A plain collision world also pairs the two floor boxes; only plate contacts matter here.
        if (boxFirst == boxSecond) {
            continue;
        }
        for (int point = 0; point < manifold->getNumContacts(); ++point) {
            const auto& contact = manifold->getContactPoint(point);
            contacts.push_back({boxFirst ? manifold->getBody0() : manifold->getBody1(),
                                boxFirst ? -contact.m_normalWorldOnB : contact.m_normalWorldOnB});
        }
    }
    return contacts;
}

void narrowPhase(btScalar frontGap) {
    btDefaultCollisionConfiguration configuration;
    btCollisionDispatcher dispatcher(&configuration);
    btDbvtBroadphase broadphase;
    btCollisionWorld world(&dispatcher, &broadphase, &configuration);
    StaticBox front(btVector3(-6, -1, frontGap), btVector3(6, 0, 6));
    StaticBox back(btVector3(-6, -1, -6), btVector3(6, 0, 0));
    Plate plate(41.8, 0.073, 0.061);
    const bool closed = frontGap == 0;
    std::printf("front box gap %.17g m\n", double(front.object.getWorldTransform().getOrigin().z() -
                                                  front.shape.getHalfExtentsWithMargin().z()));
    world.addCollisionObject(&front.object);
    world.addCollisionObject(&back.object);
    world.addCollisionObject(&plate.object);
    world.performDiscreteCollisionDetection();

    const auto before = boxContacts(dispatcher);
    int sharedFace = 0;
    for (const auto& contact : before) {
        sharedFace += contact.box == &back.object && contact.outward.z() > 0.999;
    }
    std::printf("narrow phase: %zu contacts, %d on the shared face of the back box\n", before.size(), sharedFace);
    check(sharedFace > 0, "the narrow phase reports the shared face z = 0 of the box beyond the seam");

    std::vector<btPersistentManifold*> manifolds;
    for (int index = 0; index < dispatcher.getNumManifolds(); ++index) {
        manifolds.push_back(dispatcher.getManifoldByIndexInternal(index));
    }
    const int removed = articulation::removeInternalFaceContacts(manifolds.data(), int(manifolds.size()));
    const auto after = boxContacts(dispatcher);
    bool horizontal = false;
    int frontTop = 0;
    int backTop = 0;
    for (const auto& contact : after) {
        horizontal = horizontal || std::abs(contact.outward.y()) < 0.999;
        frontTop += contact.box == &front.object && contact.outward.y() > 0.999;
        backTop += contact.box == &back.object && contact.outward.y() > 0.999;
    }
    std::printf("filter removed %d, kept %zu (front top %d, back top %d)\n", removed, after.size(), frontTop, backTop);
    if (closed) {
        check(removed == sharedFace, "exactly the shared-face contacts are removed");
        check(!horizontal, "every kept contact has the floor-top normal");
    } else {
        check(removed == 0 && horizontal, "an exposed face across a real gap keeps its contacts");
    }
    check(frontTop > 0, "the covering box keeps its floor-top support");
    check(articulation::removeInternalFaceContacts(manifolds.data(), int(manifolds.size())) == 0,
          "a repeated call removes nothing");
    for (btCollisionObject* object : {static_cast<btCollisionObject*>(&plate.object),
                                      static_cast<btCollisionObject*>(&back.object),
                                      static_cast<btCollisionObject*>(&front.object)}) {
        world.removeCollisionObject(object);
    }
}

// One hand-built witness on the +z face of `box` (or an edge when `edge`), paired with `plate`.
int filterOne(StaticBox& box, StaticBox& neighbour, btCollisionObject& plate, btScalar height, bool boxFirst,
              bool edge = false) {
    const auto top = box.object.getWorldTransform().getOrigin() + box.shape.getHalfExtentsWithMargin();
    const btVector3 onBox(0, height, top.z());
    btVector3 outward(0, 0, 1);
    if (edge) {
        outward = btVector3(0, 1, 1).normalized();
    }
    const btVector3 onPlate = onBox - outward * 0.05;
    // Libbulletjme manifolds take the dispatcher's callback table; this one has no callbacks.
    static const btContactCallbacks noCallbacks{};
    btPersistentManifold manifold(&noCallbacks, boxFirst ? &box.object : &plate, boxFirst ? &plate : &box.object, 0,
                                  0.02, 0.02);
    btPersistentManifold support(&noCallbacks, &plate, &neighbour.object, 0, 0.02, 0.02);
    // m_normalWorldOnB points from body 1 towards body 0, so it is the box's outward normal when the
    // box is body 1.
    btManifoldPoint point(btVector3(), btVector3(), boxFirst ? -outward : outward, -0.05, false, false);
    point.m_positionWorldOnA = boxFirst ? onBox : onPlate;
    point.m_positionWorldOnB = boxFirst ? onPlate : onBox;
    manifold.addManifoldPoint(point);
    btPersistentManifold* group[] = {&manifold, &support};
    return articulation::removeInternalFaceContacts(group, 2);
}

void handBuiltWitnesses() {
    btBoxShape plateShape(btVector3(0.25, 0.05, 0.566));
    btCollisionObject plate;
    plate.setCollisionShape(&plateShape);
    StaticBox back(btVector3(-6, -1, -6), btVector3(6, 0, 0));
    StaticBox front(btVector3(-6, -1, 0), btVector3(6, 0, 6));
    StaticBox step(btVector3(-6, -1, 0), btVector3(6, -0.05, 6));
    StaticBox gapped(btVector3(-6, -1, 0.0625), btVector3(6, 0, 6));
    StaticBox thinGap(btVector3(-6, -1, 1e-10), btVector3(6, 0, 6));
    StaticBox far(btVector3(-6, -1, 2), btVector3(6, 0, 6));

    check(filterOne(back, front, plate, -0.067, false) == 1, "a fully covered face is removed");
    check(filterOne(back, front, plate, -0.067, true) == 1, "the same face is removed with the box as body 0");
    check(filterOne(back, front, plate, 0, false) == 1, "a witness on the top edge of a covered face is removed");
    check(filterOne(back, step, plate, -0.02, false) == 0, "a 5 cm step keeps the uncovered upper part of the face");
    check(filterOne(back, step, plate, -0.067, false) == 1, "a 5 cm step removes the covered lower part of the face");
    check(filterOne(back, gapped, plate, -0.067, false) == 0, "a 1/16 m gap keeps the face");
    check(filterOne(back, thinGap, plate, -0.067, false) == 0, "a 1e-10 m gap keeps the face");
    check(filterOne(back, far, plate, -0.067, false) == 0, "a real outer wall keeps the face");
    check(filterOne(back, front, plate, -0.067, false, true) == 0, "an edge normal is kept");
}
} // namespace

int main() {
    narrowPhase(0);
    narrowPhase(1e-10);
    narrowPhase(std::ldexp(1.0, -48));
    handBuiltWitnesses();
    std::printf("%d failure(s)\n", failures);
    return failures == 0 ? 0 : 1;
}
