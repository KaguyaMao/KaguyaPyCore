// Isolated contact adapter for an installed, noncollapsed straight segment.
#pragma once

#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletCollision/CollisionShapes/btCollisionShape.h"
#include "material_span_frame.h"
#include <array>
#include <optional>

namespace material_surface {
struct AdjacentSpan {
    OwnerPoint outer;
    bool atStart;
    int carrierLink;
};

class ContactMap {
    btMultiBody* m_multiBody;
    int carrierLink;
    OwnerPoint first;
    OwnerPoint second;
    int directorLink;
    btVector3 directorLocal;
    std::optional<AdjacentSpan> adjacent;

    static btVector3 pointInBase(const btMultiBody& tree, const OwnerPoint& point) {
        auto local = point.local;
        for (int link = point.link; link >= 0; link = tree.getParent(link)) {
            local = quatRotate(tree.getParentToLocalRot(link).inverse(), local + tree.getRVector(link));
        }
        return local;
    }

    static bool samePoint(const OwnerPoint& a, const OwnerPoint& b) {
        return a.link == b.link && a.local == b.local;
    }

    static btVector3 directionFromBase(const btMultiBody& tree, const btTransform& fromWorld,
            const btVector3& local) {
        return fromWorld.getBasis() * tree.localDirToWorld(-1, local);
    }

    static SpanFrame spanFromBase(const btMultiBody& tree, const btTransform& fromWorld,
            const btVector3& start, const btVector3& end, const btVector3& axis) {
        // Subtract endpoints before applying the common rotation and translation.
        return SpanFrame::fromSpan(fromWorld * tree.localPosToWorld(-1, start),
                                   directionFromBase(tree, fromWorld, end - start), axis);
    }

    bool sharesFoldWith(const ContactMap& other) const {
        if (!adjacent || !other.adjacent || adjacent->atStart == other.adjacent->atStart ||
            directorLink != other.directorLink || directorLocal != other.directorLocal) {
            return false;
        }
        const auto& crease = adjacent->atStart ? first : second;
        const auto& outer = adjacent->atStart ? second : first;
        const auto& otherCrease = other.adjacent->atStart ? other.first : other.second;
        const auto& otherOuter = other.adjacent->atStart ? other.second : other.first;
        return samePoint(crease, otherCrease) && samePoint(outer, other.adjacent->outer) &&
                samePoint(adjacent->outer, otherOuter);
    }

    template<class Apply>
    btVector3 distribute(const btVector3& point, const btVector3& load, Apply apply) const {
        const auto geometry = frame(*m_multiBody, btTransform::getIdentity());
        const auto reaction = geometry.reaction(geometry.locate(point), load);
        apply(first, reaction.first);
        apply(second, reaction.second);
        if (adjacent) apply(adjacent->outer, reaction.neighbor);
        return reaction.torque;
    }

    void addWrench(int link, const btVector3& force, const btVector3& torque) const {
        if (link < 0) {
            m_multiBody->addBaseConstraintForce(force);
            m_multiBody->addBaseConstraintTorque(torque);
        } else {
            m_multiBody->addLinkConstraintForce(link, force);
            m_multiBody->addLinkConstraintTorque(link, torque);
        }
    }

public:
    ContactMap(btMultiBody& tree, int carrier, OwnerPoint a, OwnerPoint b,
                    int axisLink, const btVector3& axisLocal, std::optional<AdjacentSpan> neighbor = std::nullopt)
        : m_multiBody(&tree), carrierLink(carrier), first(a), second(b),
          directorLink(axisLink), directorLocal(axisLocal), adjacent(neighbor) {
        for (int link : {carrier, a.link, b.link, axisLink}) {
            if (link < -1 || link >= tree.getNumLinks()) {
                throw std::invalid_argument("Material contact owner outside the tree");
            }
        }
        validate(a.local, b.local, axisLocal, 0, 0, 0, btVector3(0, 0, 0));
        if (adjacent) {
            if (adjacent->carrierLink < -1 || adjacent->carrierLink >= tree.getNumLinks() ||
                adjacent->carrierLink == carrier) throw std::invalid_argument("Invalid adjacent carrier");
            if (adjacent->outer.link < -1 || adjacent->outer.link >= tree.getNumLinks()) {
                throw std::invalid_argument("Adjacent span owner outside the tree");
            }
            requireFinite(adjacent->outer.local);
        }
    }

    bool owns(const btMultiBody& tree, int link) const {
        return m_multiBody == &tree && carrierLink == link;
    }

    int neighborLink() const { return adjacent ? adjacent->carrierLink : -2; }

    bool translatesWith(int link) const {
        return first.link == link && second.link == link && (!adjacent || adjacent->outer.link == link);
    }

    ContactMap forTrial(btMultiBody& tree) const {
        return ContactMap(tree, carrierLink, first, second, directorLink, directorLocal, adjacent);
    }

    bool internalEndNormal(const btVector3& point, const btVector3& outward) const {
        if (!adjacent) return false;
        // Form both directions before adding the common world translation.
        // Normalizing a short span amplifies errors in world endpoints.
        const auto start = pointInBase(*m_multiBody, first);
        const auto end = pointInBase(*m_multiBody, second);
        const auto outer = pointInBase(*m_multiBody, adjacent->outer);
        const auto pin = adjacent->atStart ? start : end;
        const auto edge = end - start;
        const auto extension = outer - pin;
        const auto length = edge.length();
        const auto neighborLength = extension.length();
        if (!(length > 0 && neighborLength > 0)) return false;
        const auto localTangent = (adjacent->atStart ? -edge : edge) / length;
        const auto tangent = m_multiBody->localDirToWorld(-1, localTangent);
        constexpr btScalar epsilon = 128 * std::numeric_limits<btScalar>::epsilon();
        // At an internal cut of two collinear solids, both directions along
        // the strip are feasible. A purely axial outward normal cannot be a
        // separating normal for their union, including at a top/bottom edge.
        if (outward.distance2(tangent) > epsilon * epsilon ||
            (extension / neighborLength).distance2(localTangent) > epsilon * epsilon) return false;
        const auto axis = m_multiBody->localDirToWorld(directorLink, directorLocal);
        const auto transverse = tangent - axis * tangent.dot(axis);
        if (transverse.length2() <= epsilon * epsilon) return false;
        const auto worldPin = m_multiBody->localPosToWorld(-1, pin);
        return btFabs((point - worldPin).dot(transverse)) <= epsilon * length;
    }

    std::pair<btVector3, btVector3> endpoints(const btMultiBody& tree) const {
        return {tree.localPosToWorld(first.link, first.local), tree.localPosToWorld(second.link, second.local)};
    }

    std::pair<int, int> endpointLinks() const {
        return {first.link, second.link};
    }

    std::optional<int> adjacentOuterLink() const {
        return adjacent ? std::optional<int>(adjacent->outer.link) : std::nullopt;
    }

    bool collapsed(const btMultiBody& tree) const {
        return pointInBase(tree, first) == pointInBase(tree, second);
    }

    SpanFrame frame(const btMultiBody& tree, const btTransform& fromWorld) const {
        const auto start = pointInBase(tree, first);
        const auto end = pointInBase(tree, second);
        const auto axis = fromWorld.getBasis() * tree.localDirToWorld(directorLink, directorLocal);
        auto result = spanFromBase(tree, fromWorld, start, end, axis);
        if (adjacent) {
            const auto outer = pointInBase(tree, adjacent->outer);
            const auto edge = adjacent->atStart ? start - outer : outer - end;
            result.shareFace(adjacent->atStart, directionFromBase(tree, fromWorld, edge));
        }
        return result;
    }

    // Reciprocal attachments have three owner points and two edge normals.
    // Evaluate them once at the supplied pose and keep the caller's order.
    std::array<SpanFrame, 2> foldFrames(const ContactMap& other, const btMultiBody& tree,
            const btTransform& fromWorld) const {
        if (!sharesFoldWith(other)) {
            return {frame(tree, fromWorld), other.frame(tree, fromWorld)};
        }

        const auto start = pointInBase(tree, first);
        const auto end = pointInBase(tree, second);
        const auto outer = pointInBase(tree, adjacent->outer);
        const auto axis = fromWorld.getBasis() * tree.localDirToWorld(directorLink, directorLocal);
        const auto& otherStart = adjacent->atStart ? outer : end;
        const auto& otherEnd = adjacent->atStart ? start : outer;
        std::array frames{spanFromBase(tree, fromWorld, start, end, axis),
                          spanFromBase(tree, fromWorld, otherStart, otherEnd, axis)};
        frames[0].shareFace(adjacent->atStart, frames[1]);
        frames[1].shareFace(other.adjacent->atStart, frames[0]);
        return frames;
    }

    void fill(const btVector3& point, const btVector3& direction, btScalar* destination,
              btAlignedObjectArray<btScalar>& scalars, btAlignedObjectArray<btVector3>& vectors,
              btAlignedObjectArray<btMatrix3x3>& matrices) const {
        const auto geometry = frame(*m_multiBody, btTransform::getIdentity());
        fillAtCoordinates(geometry, geometry.locate(point), direction, destination, scalars, vectors, matrices);
    }

    void fillAtCoordinates(const SpanFrame& geometry, Coordinates coordinate, const btVector3& direction,
                           btScalar* destination, btAlignedObjectArray<btScalar>& scalars,
                           btAlignedObjectArray<btVector3>& vectors, btAlignedObjectArray<btMatrix3x3>& matrices) const {
        const btVector3 zero(0, 0, 0);
        const auto count = 6 + m_multiBody->getNumDofs();
        const auto reaction = geometry.reaction(coordinate, direction);
        const auto pointRow = [&](OwnerPoint owner, const btVector3& load, btScalar* out) {
            m_multiBody->fillConstraintJacobianMultiDof(owner.link, m_multiBody->localPosToWorld(owner.link, owner.local),
                                                       zero, load, out, scalars, vectors, matrices);
        };
        // Sum endpoint wrenches in the first endpoint's translating frame.
        // Its common translation does work against the total load. Each
        // other endpoint contributes only through its relative velocity.
        pointRow(first, direction, destination);
        std::vector<btScalar> part(count);
        std::vector<btScalar> reference(count);
        const auto relativeRow = [&](OwnerPoint owner, const btVector3& load) {
            pointRow(owner, load, part.data());
            pointRow(first, load, reference.data());
            for (int i = 0; i < count; ++i) {
                destination[i] += part[i] - reference[i];
            }
        };
        relativeRow(second, reaction.second);
        if (adjacent) {
            relativeRow(adjacent->outer, reaction.neighbor);
        }
        directorRow(*m_multiBody, directorLink, reaction.torque, part.data(), scalars, vectors, matrices);
        for (int i = 0; i < count; ++i) {
            destination[i] += part[i];
        }
    }

    void recordForce(const btVector3& point, const btVector3& force) const {
        const btVector3 zero(0, 0, 0);
        const auto torque = distribute(point, force, [&](OwnerPoint owner, const btVector3& load) {
            addWrench(owner.link, load, m_multiBody->localDirToWorld(owner.link, owner.local).cross(load));
        });
        addWrench(directorLink, zero, torque);
    }
};

// Ordinary Java multibody colliders use this carrier with an empty mapping.
// Binding material owners only changes contacts on that specific collider.
class ContactCollider final : public btMultiBodyLinkCollider {
    std::optional<ContactMap> material;

public:
    ContactCollider(btMultiBody* tree, int carrier) : btMultiBodyLinkCollider(tree, carrier) {}

    ContactCollider(btMultiBody& trial, const btMultiBodyLinkCollider& source)
        : btMultiBodyLinkCollider(&trial, source.m_link), material(installedMap(source).forTrial(trial)) {
        setFriction(source.getFriction());
    }

    ContactCollider(btMultiBody& tree, int carrier, OwnerPoint a, OwnerPoint b,
                    int axisLink, const btVector3& axisLocal) : ContactCollider(&tree, carrier) {
        bind(a, b, axisLink, axisLocal);
    }

    void bind(OwnerPoint a, OwnerPoint b, int axisLink, const btVector3& axisLocal,
              std::optional<AdjacentSpan> neighbor = std::nullopt) {
        if (material) throw std::logic_error("Collider already has material owners");
        material.emplace(*m_multiBody, m_link, a, b, axisLink, axisLocal, neighbor);
    }

    void unbind() { material.reset(); }
    const ContactMap& mapping() const { return material.value(); }

    static const ContactMap& installedMap(const btMultiBodyLinkCollider& carrier) {
        const auto* map = lookup(*carrier.m_multiBody, carrier.m_link);
        if (!map) {
            throw std::domain_error("Material trial requires an installed surface mapping");
        }
        return *map;
    }

    static const ContactMap* lookup(btMultiBody& tree, int link) {
        const auto* carrier = link < 0 ? tree.getBaseCollider() : tree.getLinkCollider(link);
        const auto* contact = dynamic_cast<const ContactCollider*>(carrier);
        if (contact && contact->material) return &*contact->material;
        const auto* shapeMap = carrier ? dynamic_cast<const ContactMap*>(carrier->getCollisionShape()) : nullptr;
        return shapeMap && shapeMap->owns(tree, link) ? shapeMap : nullptr;
    }
};

inline bool insideSharedFace(const btMultiBodyLinkCollider* carrier, const btVector3& point, const btVector3& outward) {
    if (!carrier) return false;
    auto& tree = *carrier->m_multiBody;
    const auto* map = ContactCollider::lookup(tree, carrier->m_link);
    if (!map || map->neighborLink() < -1) return false;
    const int link = map->neighborLink();
    const auto* peer = link < 0 ? tree.getBaseCollider() : tree.getLinkCollider(link);
    if (!peer || !peer->getBroadphaseHandle()) return false;
    const auto* other = ContactCollider::lookup(tree, link);
    return other && other->neighborLink() == carrier->m_link && map->internalEndNormal(point, outward);
}

inline void fillContactRow(btMultiBody& tree, int link, const btVector3& point,
                           const btVector3& direction, btScalar* destination,
                           btAlignedObjectArray<btScalar>& scalars, btAlignedObjectArray<btVector3>& vectors,
                           btAlignedObjectArray<btMatrix3x3>& matrices) {
    if (const auto* material = ContactCollider::lookup(tree, link)) {
        material->fill(point, direction, destination, scalars, vectors, matrices);
        return;
    }
    tree.fillContactJacobianMultiDof(link, point, direction, destination, scalars, vectors, matrices);
}
}
