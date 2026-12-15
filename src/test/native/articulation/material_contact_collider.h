// Isolated contact adapter for an installed, noncollapsed straight segment.
#pragma once

#include "BulletDynamics/Featherstone/btMultiBodyLinkCollider.h"
#include "BulletCollision/NarrowPhaseCollision/btManifoldPoint.h"
#include "BulletCollision/CollisionShapes/btCollisionShape.h"
#include "material_span_frame.h"
#include <array>
#include <optional>

namespace material_surface {
// The manifold point whose solver row or feedback is being assembled.
inline thread_local const btManifoldPoint* fillWitness = nullptr;
// Side of fillWitness being filled or recorded: 0 for the manifold's body 0, 1 for body 1. Set explicitly
// by the generated solver next to fillWitness (Codex review 0092: positions cannot tell A from B at zero gap).
inline thread_local int fillWitnessSide = 0;

// Expose the current manifold point only for a row setup or force feedback call.
class WitnessRowScope {
public:
    WitnessRowScope(const btManifoldPoint& point, int side)
        : previousPoint(fillWitness), previousSide(fillWitnessSide) {
        fillWitness = &point;
        fillWitnessSide = side;
    }

    WitnessRowScope(const WitnessRowScope&) = delete;
    WitnessRowScope& operator=(const WitnessRowScope&) = delete;

    ~WitnessRowScope() {
        fillWitness = previousPoint;
        fillWitnessSide = previousSide;
    }

private:
    const btManifoldPoint* previousPoint;
    int previousSide;
};

// Material coordinates held by the active solve batch for manifold witnesses (decision D8-A, see
// material_witness_coordinates.h). Side 0 is the manifold's body 0, side 1 its body 1.
struct WitnessCoordinateLookup {
    // Coordinates held for the side, or nullptr. `rejected` is set when the batch claimed the side but its
    // generation frame rejected the witness: the caller must then report, never relocate.
    virtual const Coordinates* find(const btManifoldPoint* point, int side, bool& rejected) const = 0;

protected:
    ~WitnessCoordinateLookup() = default;
};
inline thread_local WitnessCoordinateLookup* witnessCoordinates = nullptr;

inline const Coordinates* lookupWitnessCoordinates(const btManifoldPoint& point, int side) {
    if (!witnessCoordinates) {
        return nullptr;
    }
    bool rejected = false;
    const auto* located = witnessCoordinates->find(&point, side, rejected);
    if (rejected) {
        throw std::domain_error("Manifold witness lies beyond the installed material span");
    }
    return located;
}

struct AdjacentSpan {
    OwnerPoint outer;
    bool atStart;
    int carrierLink;
};

// Fold point of a pair that has no owner link of its own (an interpolated crease).
// With a the start of the first span and b the end of the second span,
//   p = (1 - fraction) a + fraction b + height n,  n = unit(director x (b - a)),
// the same normal SpanFrame uses for that chord, so a positive height follows the
// material height offset. The owner sets both values between steps; within a step
// the crease moves only with a and b. Loads on it are transposed to a, b and the
// director by material_surface::map, so the crease has no degree of freedom or mass.
// Units: fraction is dimensionless, height is in metres.
struct CreaseCoordinates {
    btScalar fraction;
    btScalar height;
};

inline void validateCrease(const CreaseCoordinates& crease) {
    if (!std::isfinite(double(crease.fraction)) || !std::isfinite(double(crease.height)) ||
        !(crease.fraction > 0) || !(crease.fraction < 1)) {
        throw std::invalid_argument("An interpolated crease needs a fraction inside (0, 1) and a finite height");
    }
}

struct ContactMotion {
    // Desired world velocity of this surface relative to its partner (m/s).
    btVector3 velocity;
    btScalar frictionLimit;
};

class ContactMap {
    btMultiBody* m_multiBody;
    int carrierLink;
    OwnerPoint first;
    OwnerPoint second;
    int directorLink;
    btVector3 directorLocal;
    std::optional<AdjacentSpan> adjacent;
    // Present only for an interpolated crease. The crease end of this span then stores the
    // pair's start point (see the constructor); its position always comes from creaseInBase.
    std::optional<CreaseCoordinates> crease;
    std::optional<ContactMotion> motion;

    // Outer points of the pair in material order: start of the first span, end of the second.
    const OwnerPoint& creaseStart() const { return adjacent->atStart ? adjacent->outer : first; }
    const OwnerPoint& creaseEnd() const { return adjacent->atStart ? second : adjacent->outer; }

    btVector3 creaseInBase(const btMultiBody& tree) const {
        const auto a = pointInBase(tree, creaseStart());
        const auto b = pointInBase(tree, creaseEnd());
        const auto axis = quatRotate(tree.getWorldToBaseRot(), tree.localDirToWorld(directorLink, directorLocal));
        return map(a, b, axis, crease->fraction, crease->height, 0, btVector3(0, 0, 0)).point;
    }

    // Endpoint of this span in the base frame; the crease end is evaluated from the pair.
    btVector3 endInBase(const btMultiBody& tree, bool firstEnd) const {
        if (crease && adjacent->atStart == firstEnd) {
            return creaseInBase(tree);
        }
        return pointInBase(tree, firstEnd ? first : second);
    }

    // Loads of one material reaction on the pair's two outer points and the director.
    struct OuterLoads {
        btVector3 start, end, torque;
    };

    OuterLoads outerLoads(const SpanFrame::Reaction& reaction) const {
        const auto& tree = *m_multiBody;
        const auto a = tree.localPosToWorld(creaseStart().link, creaseStart().local);
        const auto b = tree.localPosToWorld(creaseEnd().link, creaseEnd().local);
        const auto axis = tree.localDirToWorld(directorLink, directorLocal);
        const bool atFirst = adjacent->atStart;
        const auto split = map(a, b, axis, crease->fraction, crease->height, 0,
                               atFirst ? reaction.first : reaction.second);
        // The second span's own end is the pair end and its neighbour the pair start;
        // the first span's own start is the pair start and its neighbour the pair end.
        if (atFirst) {
            return {reaction.neighbor + split.forceA, reaction.second + split.forceB, reaction.torque + split.axisTorque};
        }
        return {reaction.first + split.forceA, reaction.neighbor + split.forceB, reaction.torque + split.axisTorque};
    }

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
        if (crease.has_value() != other.crease.has_value() ||
            (crease && (crease->fraction != other.crease->fraction || crease->height != other.crease->height))) {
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
        const auto* stored = fillWitness ? lookupWitnessCoordinates(*fillWitness, fillWitnessSide) : nullptr;
        const auto reaction = geometry.reaction(stored ? *stored : geometry.locate(point), load);
        if (crease) {
            const auto loads = outerLoads(reaction);
            apply(creaseStart(), loads.start);
            apply(creaseEnd(), loads.end);
            return loads.torque;
        }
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
                    int axisLink, const btVector3& axisLocal, std::optional<AdjacentSpan> neighbor = std::nullopt,
                    std::optional<CreaseCoordinates> interpolatedCrease = std::nullopt)
        : m_multiBody(&tree), carrierLink(carrier), first(a), second(b),
          directorLink(axisLink), directorLocal(axisLocal), adjacent(neighbor), crease(interpolatedCrease) {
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
        if (crease) {
            if (!adjacent) throw std::invalid_argument("An interpolated crease belongs to a fold pair");
            validateCrease(*crease);
            // Store the pair start at the crease end so that both spans of a pair hold equal
            // owner points for sharesFoldWith and translatesWith.
            (adjacent->atStart ? first : second) = creaseStart();
        }
    }

    bool hasInterpolatedCrease() const { return crease.has_value(); }

    const std::optional<CreaseCoordinates>& creaseCoordinates() const { return crease; }

    // Owner update between steps; the caller refreshes the installed hulls of both spans.
    void setCrease(const CreaseCoordinates& coordinates) {
        if (!crease) throw std::logic_error("Only an interpolated crease can be moved by its owner");
        validateCrease(coordinates);
        crease = coordinates;
    }

    btVector3 creasePoint(const btMultiBody& tree) const {
        if (!crease) throw std::logic_error("Expected an interpolated crease");
        return tree.localPosToWorld(-1, creaseInBase(tree));
    }

    bool owns(const btMultiBody& tree, int link) const {
        return m_multiBody == &tree && carrierLink == link;
    }

    int neighborLink() const { return adjacent ? adjacent->carrierLink : -2; }

    bool translatesWith(int link) const {
        return first.link == link && second.link == link && (!adjacent || adjacent->outer.link == link);
    }

    const std::optional<ContactMotion>& contactMotion() const { return motion; }

    void setContactMotion(std::optional<ContactMotion> target) { motion = target; }

    ContactMap forTrial(btMultiBody& tree) const {
        ContactMap copy(tree, carrierLink, first, second, directorLink, directorLocal, adjacent, crease);
        copy.setContactMotion(motion);
        return copy;
    }

    bool internalEndNormal(const btVector3& point, const btVector3& outward) const {
        if (!adjacent) return false;
        // Form both directions before adding the common world translation.
        // Normalizing a short span amplifies errors in world endpoints.
        const auto start = endInBase(*m_multiBody, true);
        const auto end = endInBase(*m_multiBody, false);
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
        if (crease) {
            return {tree.localPosToWorld(-1, endInBase(tree, true)), tree.localPosToWorld(-1, endInBase(tree, false))};
        }
        return {tree.localPosToWorld(first.link, first.local), tree.localPosToWorld(second.link, second.local)};
    }

    // Link owners for the continuous phase steps, which require a fold owned by a link.
    // FoldPairStep never stages phases with an interpolated crease; fail loudly if reached.
    std::pair<int, int> endpointLinks() const {
        if (crease) throw std::logic_error("Phase geometry requires a link-owned fold point");
        return {first.link, second.link};
    }

    std::optional<int> adjacentOuterLink() const {
        if (crease) throw std::logic_error("Phase geometry requires a link-owned fold point");
        return adjacent ? std::optional<int>(adjacent->outer.link) : std::nullopt;
    }

    bool collapsed(const btMultiBody& tree) const {
        if (crease) return endInBase(tree, true) == endInBase(tree, false);
        return pointInBase(tree, first) == pointInBase(tree, second);
    }

    SpanFrame frame(const btMultiBody& tree, const btTransform& fromWorld) const {
        const auto start = endInBase(tree, true);
        const auto end = endInBase(tree, false);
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

        const auto start = endInBase(tree, true);
        const auto end = endInBase(tree, false);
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
        const auto* stored = fillWitness ? lookupWitnessCoordinates(*fillWitness, fillWitnessSide) : nullptr;
        fillAtCoordinates(geometry, stored ? *stored : geometry.locate(point), direction, destination,
                          scalars, vectors, matrices);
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
        if (crease) {
            // Every load ends on the pair's outer points. Use the same translating-frame form as
            // below with the pair start as reference: its row carries the whole load, the end
            // contributes through its relative velocity, the director through its couple.
            const auto loads = outerLoads(reaction);
            std::vector<btScalar> part(count);
            std::vector<btScalar> reference(count);
            pointRow(creaseStart(), direction, destination);
            pointRow(creaseEnd(), loads.end, part.data());
            pointRow(creaseStart(), loads.end, reference.data());
            for (int i = 0; i < count; ++i) {
                destination[i] += part[i] - reference[i];
            }
            directorRow(*m_multiBody, directorLink, loads.torque, part.data(), scalars, vectors, matrices);
            for (int i = 0; i < count; ++i) {
                destination[i] += part[i];
            }
            return;
        }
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
