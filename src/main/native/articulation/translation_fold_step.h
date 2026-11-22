#pragma once

#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "inertia_snapshot.h"
#include "material_impulse_history.h"
#include "material_span_hull.h"
#include "translated_convex_contact.h"

namespace material_surface {

// Exact constant-acceleration phases for material sections carried by the
// same two independent translation axes. Phase impulses are accumulated for
// one Bullet step and positions use the time integral of the phase rates.
class TranslatingFoldStep {
public:
    struct Result {
        std::array<btScalar, 2> travel;
        std::array<btScalar, 2> impulse;
        std::vector<MaterialImpulse> witnesses;
        std::vector<const btCollisionObject*> supports;
    };

    static std::optional<Result> prepare(
            btMultiBodyDynamicsWorld& world, const btMultiBody& tree,
            const std::vector<btMultiBodyLinkCollider*>& carriers, const std::vector<SpanHull*>& hulls,
            const std::vector<const btCollisionObject*>& terrain, btScalar seconds) {
        if (!tree.hasFixedBase() || tree.getNumLinks() != 2 || tree.getLinearDamping() ||
            world.getNumMultibodies() != 1 || world.getNumMultiBodyConstraints() != 0 ||
            tree.getLink(0).m_jointType != btMultibodyLink::ePrismatic || tree.getLink(0).m_parent != -1 ||
            tree.getLink(1).m_jointType != btMultibodyLink::ePrismatic || tree.getLink(1).m_parent != 0) {
            return std::nullopt;
        }
        TranslatingFoldStep step(tree);
        if (btFabs(step.axes[0].dot(step.axes[1])) > contactAxisRoundoff) {
            return std::nullopt;
        }
        for (const auto* carrier : carriers) {
            if (!ContactCollider::installedMap(*carrier).translatesWith(1)) {
                return std::nullopt;
            }
        }
        if (!step.collectContacts(world, carriers, hulls, terrain)) {
            return std::nullopt;
        }
        return step.solve(seconds, world.getSolverInfo().m_numIterations);
    }

private:
    struct Contact {
        const btMultiBodyLinkCollider& carrier;
        const SpanHull& hull;
        const btCollisionObject& terrain;
        TranslationContact geometry;
        btScalar friction;
    };

    struct Active {
        const Contact* contact;
        size_t plane;

        const btVector3& normal() const {
            return contact->geometry.planes[plane].normal;
        }
    };

    struct Force {
        btScalar normal;
        btVector3 tangent;
    };

    struct DeferredContact {
        btDbvtAabbMm material;
        btDbvtAabbMm terrain;
    };

    const btMultiBody& tree;
    std::array<btVector3, 2> axes;
    std::array<btScalar, 2> mass;
    btVector3 lateral;
    btVector3 freeAcceleration{0, 0, 0};
    std::vector<Contact> contacts;
    std::vector<DeferredContact> deferredContacts;
    std::unique_ptr<btMultiBody> trial;
    Result result{};
    btVector3 sumImpulse{0, 0, 0};
    btScalar contactWork = 0; // J
    static constexpr btScalar speedRoundoff = 1e-10; // m/s

    explicit TranslatingFoldStep(const btMultiBody& owner) : tree(owner),
        axes{axis(owner, 0), axis(owner, 1)},
        mass{owner.getLinkMass(0) + owner.getLinkMass(1), owner.getLinkMass(1)},
        lateral(axes[0].cross(axes[1])) {}

    static btVector3 axis(const btMultiBody& owner, int link) {
        return owner.localDirToWorld(link, owner.getLink(link).getAxisBottom(0)).normalized();
    }

    btVector3 acceleration(const btVector3& force) const {
        return (axes[0].dot(force) / mass[0]) * axes[0] + (axes[1].dot(force) / mass[1]) * axes[1];
    }

    btScalar energy(const btVector3& velocity) const {
        btScalar energy = 0;
        for (size_t i = 0; i < axes.size(); ++i) {
            const auto rate = velocity.dot(axes[i]);
            energy += mass[i] * rate * rate / 2;
        }
        return energy;
    }

    static btDbvtAabbMm bounds(const btCollisionObject& object) {
        btVector3 low, high;
        object.getCollisionShape()->getAabb(object.getWorldTransform(), low, high);
        requireFinite(low);
        requireFinite(high);
        return btDbvtAabbMm::FromMM(low, high);
    }

    bool clearOfDeferredContacts(const TranslationalPath& path, btScalar seconds) const {
        if (deferredContacts.empty()) {
            return true;
        }
        const auto motion = path.bounds(seconds);
        for (const auto& contact : deferredContacts) {
            const auto swept = btDbvtAabbMm::FromMM(contact.material.Mins() + motion.Mins(),
                                                   contact.material.Maxs() + motion.Maxs());
            if (Intersect(swept, contact.terrain)) {
                return false;
            }
        }
        return true;
    }

    bool collectContacts(btMultiBodyDynamicsWorld& world, const std::vector<btMultiBodyLinkCollider*>& carriers,
                         const std::vector<SpanHull*>& hulls, const std::vector<const btCollisionObject*>& terrain) {
        for (int link = 0; link < 2; ++link) {
            const auto force = link == 0 ? tree.getLinkForce(0) + tree.getLinkForce(1) : tree.getLinkForce(1);
            const auto external = (axes[link].dot(force) + tree.getJointTorque(link)) / mass[link];
            freeAcceleration += (world.getGravity().dot(axes[link]) + external) * axes[link];
        }
        const auto origin = tree.getBasePos();
        const btVector3 contactPadding(gContactBreakingThreshold, gContactBreakingThreshold, gContactBreakingThreshold);
        for (size_t i = 0; i < carriers.size(); ++i) {
            const auto& carrier = *carriers[i];
            const auto section = ExtrudedSection::span(carrier, lateral, origin);
            if (!section || carrier.hasAnisotropicFriction() || carrier.getRestitution()) {
                return false;
            }
            for (const auto* support : terrain) {
                if (!carrier.checkCollideWith(support) || !support->checkCollideWith(&carrier) ||
                    !world.getPairCache()->needsBroadphaseCollision(carriers[i]->getBroadphaseHandle(),
                            const_cast<btBroadphaseProxy*>(support->getBroadphaseHandle())) ||
                    !world.getDispatcher()->needsResponse(&carrier, support)) {
                    continue;
                }
                const auto box = ExtrudedSection::box(*support, lateral, origin);
                if (!box || support->hasAnisotropicFriction()) {
                    auto terrainBounds = bounds(*support);
                    terrainBounds.Expand(contactPadding);
                    deferredContacts.push_back({bounds(carrier), terrainBounds});
                    continue;
                }
                if (section->sharesWidth(*box)) {
                    auto friction = btClamped(carrier.getFriction() * support->getFriction(), btScalar(0), btScalar(10));
                    contacts.push_back({carrier, *hulls[i], *support, TranslationContact(*section, *box, lateral), friction});
                }
            }
        }
        return !contacts.empty();
    }

    bool findInitialContact(const btVector3& velocity, std::optional<Active>& support) const {
        const btVector3 zero(0, 0, 0);
        for (const auto& contact : contacts) {
            const auto plane = contact.geometry.separatingPlane(zero);
            if (plane && contact.geometry.planes[*plane].normal.dot(velocity) <= speedRoundoff) {
                if (support) {
                    return false;
                }
                support = Active{&contact, *plane};
            } else if (contact.geometry.gap(zero) < -contactPlaneRoundoff) {
                return false;
            }
        }
        return true;
    }

    bool record(const Active& support, const btVector3& displacement, const Force& force, btScalar closingSpeed = 0) {
        if (force.normal == 0) {
            return true;
        }
        if (!trial) {
            trial = articulation::inertiaSnapshot(tree);
        }
        for (int link = 0; link < 2; ++link) {
            trial->setJointPos(link, tree.getJointPos(link) + displacement.dot(axes[link]));
        }
        btAlignedObjectArray<btQuaternion> rotations;
        btAlignedObjectArray<btVector3> positions;
        trial->forwardKinematics(rotations, positions);
        const auto& normal = support.normal();
        const auto& contact = *support.contact;
        std::optional<btVector3> witness;
        if (const auto edge = materialSupportEdge(contact.terrain, normal)) {
            if (const auto patch = contact.hull.edgeAt(*trial, *edge, normal)) {
                witness = patch->center;
            }
        } else if (const auto patch = contact.hull.faceAt(*trial, contact.terrain, normal)) {
            witness = patch->center;
        }
        if (!witness) {
            return false;
        }
        const auto frame = ContactCollider::installedMap(contact.carrier).frame(*trial, btTransform::getIdentity());
        const auto coordinate = frame.locate(*witness);
        result.witnesses.push_back({contact.carrier.m_link, coordinate, *witness, *witness, normal,
                                   force.normal * normal, force.tangent, 0, contact.friction,
                                   &contact.terrain, closingSpeed});
        sumImpulse += force.normal * normal + force.tangent;
        if (std::find(result.supports.begin(), result.supports.end(), &contact.terrain) == result.supports.end()) {
            result.supports.push_back(&contact.terrain);
        }
        return true;
    }

    std::optional<Force> impact(const Active& contact, const btVector3& velocity) const {
        const auto& normal = contact.normal();
        const auto approach = normal.dot(velocity);
        if (approach >= -speedRoundoff) {
            return std::nullopt;
        }
        const auto tangent = lateral.cross(normal).normalized();
        // Try sticking in the original metric. If its impulse lies outside
        // the Coulomb interval, solve the sliding direction and verify it.
        const auto nn = normal.dot(acceleration(normal));
        const auto nt = normal.dot(acceleration(tangent));
        const auto tt = tangent.dot(acceleration(tangent));
        const auto slip = tangent.dot(velocity);
        const auto determinant = nn * tt - nt * nt;
        const auto stickingNormal = (-approach * tt + nt * slip) / determinant;
        const auto stickingTangent = (-nn * slip + nt * approach) / determinant;
        const auto friction = contact.contact->friction;
        if (stickingNormal > 0 && btFabs(stickingTangent) <= friction * stickingNormal) {
            return Force{stickingNormal, stickingTangent * tangent};
        }
        for (const btScalar sign : {-1, 1}) {
            const auto denominator = nn - sign * friction * nt;
            if (!(denominator > 0)) {
                continue;
            }
            const auto reaction = -approach / denominator;
            const auto after = slip + reaction * (nt - sign * friction * tt);
            if (sign * after > 0) {
                return Force{reaction, -sign * friction * reaction * tangent};
            }
        }
        return std::nullopt;
    }

    std::optional<Force> pressure(const Active& contact, const btVector3& velocity) const {
        const auto& normal = contact.normal();
        const auto tangent = lateral.cross(normal).normalized();
        const auto slip = tangent.dot(velocity);
        const auto into = normal.dot(freeAcceleration);
        if (into >= 0) {
            return Force{0, btVector3(0, 0, 0)};
        }
        const auto friction = contact.contact->friction;
        const auto ratio = btFabs(slip) < speedRoundoff
                ? -tangent.dot(freeAcceleration - into * normal) : -std::copysign(btScalar(1), slip);
        if (btFabs(slip) < speedRoundoff) {
            const auto normalLoad = -(axes[0].dot(freeAcceleration) * mass[0] * axes[0] +
                    axes[1].dot(freeAcceleration) * mass[1] * axes[1]);
            const auto pn = normal.dot(normalLoad);
            const auto pt = tangent.dot(normalLoad);
            if (pn > 0 && btFabs(pt) <= friction * pn) {
                return Force{pn, pt * tangent};
            }
        }
        const auto direction = normal + (ratio > 0 ? friction : -friction) * tangent;
        const auto denominator = normal.dot(acceleration(direction));
        if (!(denominator > 0)) {
            return std::nullopt;
        }
        const auto load = -into / denominator;
        return Force{load, (direction - normal) * load};
    }

    std::optional<Result> solve(btScalar seconds, int budget) {
        const auto initialVelocity = tree.getJointVel(0) * axes[0] + tree.getJointVel(1) * axes[1];
        auto velocity = initialVelocity;
        btVector3 displacement(0, 0, 0);
        std::optional<Active> active;
        // A clear initial pose can enter contact later in this step.
        if (!findInitialContact(velocity, active)) {
            return std::nullopt;
        }
        auto remaining = seconds;
        bool boundaryChanged = false;
        for (int update = 0; remaining > 0; ++update) {
            if (update >= budget) {
                return std::nullopt;
            }
            Force load{0, btVector3(0, 0, 0)};
            if (active) {
                const auto& normal = active->normal();
                const auto closingSpeed = -normal.dot(velocity);
                if (closingSpeed > speedRoundoff) {
                    const auto impulse = impact(*active, velocity);
                    if (!impulse || !record(*active, displacement, *impulse, closingSpeed)) {
                        return std::nullopt;
                    }
                    const auto applied = impulse->normal * normal + impulse->tangent;
                    const auto delta = acceleration(applied);
                    contactWork += applied.dot(velocity + delta / 2);
                    velocity += delta;
                    if (++update >= budget) {
                        return std::nullopt;
                    }
                }
                const auto force = pressure(*active, velocity);
                if (!force || btFabs(normal.dot(velocity)) > speedRoundoff) {
                    return std::nullopt;
                }
                load = *force;
                if (load.normal == 0) {
                    active.reset();
                    boundaryChanged = true;
                }
            }

            const auto applied = active ? load.normal * active->normal() + load.tangent : btVector3(0, 0, 0);
            const TranslationalPath path{displacement, velocity, freeAcceleration + acceleration(applied)};
            auto duration = remaining;
            if (active) {
                const auto stay = active->contact->geometry.firstOverlap(path, duration, active->plane);
                if (!stay || stay->enter != 0) {
                    return std::nullopt;
                }
                duration = stay->exit;
                if (load.tangent.dot(path.velocity + duration * path.acceleration) > speedRoundoff) {
                    return std::nullopt; // a slip reversal requires another phase
                }
            }
            const Contact* incoming = nullptr;
            for (const auto& contact : contacts) {
                if (active && active->contact == &contact) {
                    continue;
                }
                const auto hit = contact.geometry.firstOverlap(path, duration);
                if (hit && hit->enter < duration) {
                    if (active) {
                        return std::nullopt; // concurrent independent normals require a joint solve
                    }
                    incoming = &contact;
                    duration = hit->enter;
                }
            }
            // This phase can bypass a shape outside the planar model only when
            // its swept material AABB is disjoint throughout the phase.
            if (!clearOfDeferredContacts(path, duration)) {
                return std::nullopt;
            }
            const auto destination = path.at(duration);
            const auto endVelocity = velocity + duration * path.acceleration;
            if (active) {
                if (!record(*active, path.at(duration / 2), {duration * load.normal, duration * load.tangent})) {
                    return std::nullopt;
                }
                contactWork += applied.dot(destination - displacement);
            }
            remaining -= duration;
            displacement = destination;
            velocity = endVelocity;
            if (remaining > 0) {
                boundaryChanged = true;
                active.reset();
                if (incoming) {
                    const auto plane = incoming->geometry.separatingPlane(displacement);
                    if (!plane || incoming->geometry.planes[*plane].normal.dot(velocity) >= -speedRoundoff) {
                        return std::nullopt;
                    }
                    active = Active{incoming, *plane};
                }
            }
        }
        if (!boundaryChanged) {
            return std::nullopt;
        }
        const auto external = axes[0] * (freeAcceleration.dot(axes[0]) * mass[0])
                            + axes[1] * (freeAcceleration.dot(axes[1]) * mass[1]);
        const auto energyError = energy(velocity) - energy(initialVelocity) - external.dot(displacement) - contactWork;
        if (btFabs(energyError) > 1e-6 || contactWork > 1e-6 ||
            (velocity - initialVelocity - seconds * freeAcceleration - acceleration(sumImpulse)).length() > 1e-8) {
            throw std::domain_error("Moving material support failed momentum or work balance");
        }
        for (const auto& contact : contacts) {
            if (contact.geometry.gap(displacement) < -contactPlaneRoundoff) {
                throw std::domain_error("Moving material support would install overlapping sections");
            }
        }
        for (size_t i = 0; i < mass.size(); ++i) {
            result.travel[i] = displacement.dot(axes[i]);
            result.impulse[i] = sumImpulse.dot(axes[i]);
        }
        return std::move(result);
    }
};

} // namespace material_surface
