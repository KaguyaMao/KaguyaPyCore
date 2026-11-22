#pragma once

#include "flat_fold_impact.h"
#include "planar_box_edge.h"

namespace material_surface {

// A straight strip and a rotating box exchange a normal impulse at a
// supporting edge. The rigid translation and strip guide have constant
// inverse masses. The angular part of the normal row varies with the edge.
class RotatingFoldImpact {
    using State = PrismaticFoldMotion::State;
    using Result = FlatFoldImpact::Result;

    struct Rotation {
        btScalar angle; // radians relative to the installed orientation
        btScalar spin; // rad/s about the box edge axis

        Rotation advanced(btScalar seconds, const Rotation& rate) const {
            return {angle + seconds * rate.angle, spin + seconds * rate.spin};
        }
    };

    struct SupportedImpulse {
        btScalar seconds;
        btVector3 edgeOffset;
        btScalar impulse;
        size_t span;
        btScalar closingSpeed = 0;
    };

    struct SupportedMotion {
        Rotation end;
        btScalar impulse = 0;
        std::vector<SupportedImpulse> samples;

        void append(SupportedMotion next) {
            end = next.end;
            impulse += next.impulse;
            samples.insert(samples.end(), next.samples.begin(), next.samples.end());
        }
    };

    struct NormalMotion {
        const PlanarBoxEdge& edge;
        btVector3 normal; // direction of force on the box
        btScalar startingGap;
        btScalar freeSpeed;
        btScalar freeAcceleration;
        btScalar translationMobility;

        btScalar gap(btScalar seconds, const btVector3& edgeOffset) const {
            return startingGap + seconds * (freeSpeed + seconds * freeAcceleration / 2)
                    + normal.dot(edgeOffset - edge.startOffset);
        }

        btScalar rate(btScalar seconds, Rotation rotation) const {
            return freeSpeed + seconds * freeAcceleration + rotation.spin * edge.lever(normal, rotation.angle);
        }

        btScalar mobility(btScalar arm) const {
            return translationMobility + arm * arm * edge.inverseInertia;
        }

        NormalMotion withEdge(const PlanarBoxEdge& other) const {
            return {other, normal, startingGap + normal.dot(other.startOffset - edge.startOffset),
                    freeSpeed, freeAcceleration, translationMobility};
        }

        btScalar bearingAngularAccelerationBound() const {
            // For a compressive contact below the centre, pressure is at
            // most -a / (W + I^-1 * arm²). Maximizing its moment over arm
            // gives this bound in rad/s², with W the translation mobility.
            return -freeAcceleration * btSqrt(edge.inverseInertia / translationMobility) / 2;
        }

        std::optional<btScalar> firstImpact(btScalar spin, btScalar seconds) const {
            // The curvature of the edge's free path is bounded by radius
            // times spin squared. Prove that the first root is closing.
            const auto accelerationBound = btMax(btScalar(0), freeAcceleration + edge.radius * spin * spin);
            if (!(startingGap > contactPlaneRoundoff && gap(seconds, edge.offset(spin * seconds)) <= 0 &&
                  rate(0, {0, spin}) + seconds * accelerationBound < 0)) {
                return std::nullopt;
            }
            btScalar lower = 0;
            btScalar upper = seconds;
            for (int i = 0; i < 48; ++i) {
                const auto mid = lower + (upper - lower) / 2;
                if (gap(mid, edge.offset(spin * mid)) > 0) {
                    lower = mid;
                } else {
                    upper = mid;
                }
            }
            return lower + (upper - lower) / 2;
        }

        // Recover the two translations from zero edge gap and conserved
        // relative impulse response. This is the time integral of normal
        // impulse, in N s², used to advance each centre.
        btScalar supportedTravel(btScalar seconds, const btVector3& edgeOffset, btScalar targetGap) const {
            return (targetGap - gap(seconds, edgeOffset)) / translationMobility;
        }
    };

    struct MaterialCut {
        const FlatFoldFootprint& strip;
        const PlanarBoxEdge& edge;
        btScalar axialCenter;
        TranslationalPath path;

        btScalar separation(btScalar seconds, btScalar angle) const {
            return axialCenter + strip.axis.dot(edge.offset(angle)) - path.at(seconds).x();
        }

        size_t span(btScalar separation) const {
            return separation < 0 ? strip.leftCarrier : 1 - strip.leftCarrier;
        }

        std::optional<size_t> fixedSpan(btScalar seconds, btScalar angularTravel) const {
            const auto bounds = path.bounds(seconds);
            const auto axial = axialCenter + strip.axis.dot(edge.startOffset);
            const auto sweep = edge.radius * angularTravel;
            if (axial + sweep < bounds.Mins().x() - contactPlaneRoundoff) {
                return strip.leftCarrier;
            }
            if (axial - sweep > bounds.Maxs().x() + contactPlaneRoundoff) {
                return 1 - strip.leftCarrier;
            }
            return std::nullopt;
        }

        bool crossesAtMostOnce(btScalar start, btScalar end, btScalar spinBound) const {
            // The cut must outrun the largest possible axial edge speed
            // (radius in m times spin in rad/s) during the pressure interval.
            const auto initialSpeed = path.velocity.x() + start * path.acceleration.x();
            const auto finalSpeed = path.velocity.x() + end * path.acceleration.x();
            const auto edgeSpeedBound = edge.radius * spinBound;
            return btMin(initialSpeed, finalSpeed) > edgeSpeedBound ||
                   btMax(initialSpeed, finalSpeed) < -edgeSpeedBound;
        }
    };

    PrismaticFoldMotion motion;
    const std::vector<btMultiBodyLinkCollider*>& carriers;
    const std::vector<SpanHull*>& hulls;
    const btRigidBody& box;

    RotatingFoldImpact(const btMultiBody& tree, const btVector3& gravity,
            const std::vector<btMultiBodyLinkCollider*>& carriers, const std::vector<SpanHull*>& hulls,
            const btRigidBody& box)
        : motion(tree, gravity), carriers(carriers), hulls(hulls), box(box) {}

    static std::optional<SupportedMotion> integratePressure(const NormalMotion& normal, Rotation start,
            btScalar impactTime, btScalar duration, int intervals, std::optional<size_t> span = std::nullopt) {
        SupportedMotion result{start, 0, {}};
        const auto h = duration / intervals;
        const auto& edge = normal.edge;
        auto pressure = [&](const Rotation& state) {
            const auto arm = edge.lever(normal.normal, state.angle);
            const auto depth = edge.offset(state.angle).dot(normal.normal);
            return (-normal.freeAcceleration + state.spin * state.spin * depth) / normal.mobility(arm);
        };
        for (int step = 0; step < intervals; ++step) {
            const auto startTime = impactTime + step * h;
            auto pose = result.end;
            Rotation average{};
            // Classical RK4. The same quadrature advances angular momentum
            // and records the normal impulses at their actual edge witnesses.
            constexpr std::array<btScalar, 4> weights{1, 2, 2, 1};
            constexpr std::array<btScalar, 4> times{0, .5, .5, 1};
            for (size_t stage = 0; stage < weights.size(); ++stage) {
                const auto force = pressure(pose);
                if (!(force > 0 && std::isfinite(force))) {
                    return std::nullopt;
                }
                const auto arm = edge.lever(normal.normal, pose.angle);
                const Rotation rate{pose.spin, edge.inverseInertia * arm * force};
                const auto weight = h * weights[stage] / 6;
                const auto impulse = weight * force;
                if (span) {
                    result.samples.push_back({startTime + times[stage] * h, edge.offset(pose.angle), impulse, *span});
                }
                result.impulse += impulse;
                average = average.advanced(weight, rate);
                if (stage + 1 < times.size()) {
                    pose = result.end.advanced(h * times[stage + 1], rate);
                }
            }
            result.end = result.end.advanced(1, average);
        }
        return result;
    }

    static std::optional<SupportedMotion> continueBearing(const NormalMotion& normal,
            Rotation start, btScalar impact, btScalar duration, std::optional<size_t> span = std::nullopt) {
        // Convergence tolerances for radians, radians/s and N s respectively.
        constexpr btScalar tolerance = 1e-10;
        auto previous = integratePressure(normal, start, impact, duration, 2);
        for (int intervals = 4; previous && intervals <= 16; intervals *= 2) {
            auto candidate = integratePressure(normal, start, impact, duration, intervals, span);
            if (candidate && btFabs(candidate->end.angle - previous->end.angle) < tolerance &&
                btFabs(candidate->end.spin - previous->end.spin) < tolerance &&
                btFabs(candidate->impulse - previous->impulse) < tolerance) {
                return candidate;
            }
            previous = std::move(candidate);
        }
        return std::nullopt;
    }

    static std::optional<SupportedMotion> bearingAcrossCut(const NormalMotion& normal, const MaterialCut& cut,
            Rotation start, btScalar impact, btScalar duration, btScalar spinBound, btScalar angularTravel) {
        const auto end = impact + duration;
        if (const auto span = cut.fixedSpan(end, angularTravel)) {
            return continueBearing(normal, start, impact, duration, span);
        }
        if (!cut.crossesAtMostOnce(impact, end, spinBound)) {
            return std::nullopt;
        }

        // Both spans have the same normal row. The supported orbit can be
        // evaluated independently of the span carrying the pressure.
        const auto orbit = continueBearing(normal, start, impact, duration);
        if (!orbit) {
            return std::nullopt;
        }
        const auto before = cut.separation(impact, start.angle);
        const auto after = cut.separation(end, orbit->end.angle);
        if (btFabs(before) <= contactPlaneRoundoff) {
            if (btFabs(after) <= contactPlaneRoundoff) {
                return std::nullopt;
            }
            return continueBearing(normal, start, impact, duration, cut.span(after));
        }
        if (btFabs(after) <= contactPlaneRoundoff || cut.span(before) == cut.span(after)) {
            return continueBearing(normal, start, impact, duration, cut.span(before));
        }

        btScalar lower = 0;
        btScalar upper = duration;
        for (int iteration = 0; iteration < 40; ++iteration) {
            const auto middle = lower + (upper - lower) / 2;
            const auto prefix = continueBearing(normal, start, impact, middle);
            if (!prefix) {
                return std::nullopt;
            }
            if (cut.span(cut.separation(impact + middle, prefix->end.angle)) == cut.span(before)) {
                lower = middle;
            } else {
                upper = middle;
            }
        }
        const auto crossing = lower + (upper - lower) / 2;
        auto departure = continueBearing(normal, start, impact, crossing, cut.span(before));
        if (!departure) {
            return std::nullopt;
        }
        auto arrival = continueBearing(normal, departure->end, impact + crossing,
                duration - crossing, cut.span(after));
        if (!arrival) {
            return std::nullopt;
        }
        departure->append(std::move(*arrival));
        return departure;
    }

    static std::optional<btScalar> alignmentTime(const NormalMotion& contact, Rotation start,
            btScalar seconds, btScalar angle, btScalar direction) {
        btScalar lower = 0;
        btScalar upper = seconds;
        auto time = direction * start.spin > 0 ? btMin(seconds, angle / start.spin) : seconds / 2;
        const auto tolerance = btMin(contactAxisRoundoff, contactPlaneRoundoff / contact.edge.radius);
        for (int iteration = 0; iteration < 16; ++iteration) {
            const auto orbit = continueBearing(contact, start, 0, time);
            if (!orbit) {
                return std::nullopt;
            }
            const auto error = orbit->end.angle - angle;
            if (btFabs(error) <= tolerance) {
                return time;
            }
            if (direction * error < 0) {
                lower = time;
            } else {
                upper = time;
            }
            const auto next = time - error / orbit->end.spin;
            time = next > lower && next < upper ? next : lower + (upper - lower) / 2;
        }
        return std::nullopt;
    }

    struct EdgeHandoff {
        PlanarBoxEdge edge;
        SupportedMotion motion;
        btScalar impactLoss;
    };

    static std::optional<SupportedMotion> facePressure(const NormalMotion& contact, const MaterialCut& cut,
            PlanarBoxEdge::Boundary face, btScalar start, btScalar end) {
        const auto duration = end - start;
        SupportedMotion pressure{{face.angle, 0}, 0, {}};
        if (duration <= 0) {
            return pressure;
        }
        if (!(contact.freeAcceleration < 0)) {
            return std::nullopt;
        }
        const TranslationalPath remainingCut{cut.path.at(start),
                cut.path.velocity + start * cut.path.acceleration, cut.path.acceleration};
        const auto bounds = remainingCut.bounds(duration);
        const auto edgeLoad = -contact.freeAcceleration * duration / (2 * contact.translationMobility);
        // The normal force passes through the centre. Symmetric witnesses
        // on the two edges yield this force and zero angular impulse.
        for (const auto& edge : {contact.edge, contact.edge.across(face)}) {
            const auto offset = edge.offset(face.angle);
            const auto x = cut.axialCenter + cut.strip.axis.dot(offset);
            if (x >= bounds.Mins().x() - contactPlaneRoundoff && x <= bounds.Maxs().x() + contactPlaneRoundoff) {
                return std::nullopt;
            }
            pressure.samples.push_back({start + duration / 2, offset, edgeLoad, cut.span(x - bounds.Mins().x())});
            pressure.impulse += edgeLoad;
        }
        return pressure;
    }

    static std::optional<btScalar> rockingPeriod(const NormalMotion& contact, Rotation atFace) {
        const auto normalForce = -contact.freeAcceleration / contact.translationMobility;
        const auto arm = contact.edge.lever(contact.normal, atFace.angle);
        const auto inertia = 1 / contact.edge.inverseInertia;
        const auto energy = (inertia + arm * arm / contact.translationMobility) * atFace.spin * atFace.spin / 2;
        const auto depth = contact.normal.dot(contact.edge.offset(atFace.angle));
        const auto excursion = energy / normalForce;
        if (!(normalForce > 0 && depth < 0 && -depth + excursion < contact.edge.radius)) {
            return std::nullopt;
        }

        // Integrate one symmetric excursion. Substituting the normalized
        // speed parameter u removes the square-root singularity at the turn.
        const auto integrand = [&](btScalar u) {
            const auto atDepth = depth - excursion * (1 - u * u);
            const auto radius = contact.edge.radius;
            const auto armSquared = (radius + atDepth) * (radius - atDepth);
            return btSqrt(inertia / armSquared + 1 / contact.translationMobility);
        };
        const auto period = [&](int panels) {
            auto sum = integrand(0) + integrand(1);
            for (int i = 1; i < panels; ++i) {
                sum += (i % 2 == 0 ? 2 : 4) * integrand(btScalar(i) / panels);
            }
            return 2 * btSqrt(2 * energy) * sum / (3 * panels * normalForce);
        };
        const auto refined = period(8);
        constexpr btScalar timeTolerance = 1e-12; // seconds
        return btFabs(refined - period(4)) < timeTolerance ? std::optional<btScalar>(refined) : std::nullopt;
    }

    static bool transferAtFace(const NormalMotion& contact, const MaterialCut& cut,
            PlanarBoxEdge::Boundary face, btScalar time, btScalar driftRate, EdgeHandoff& result) {
        const auto angle = result.motion.end.angle;
        const auto spin = result.motion.end.spin;
        const auto other = result.edge.across(face);
        const auto arrivingOffset = other.offset(angle);
        const auto departingOffset = result.edge.offset(angle);
        if (btFabs(contact.normal.dot(arrivingOffset - departingOffset)) > contactPlaneRoundoff) {
            return false;
        }
        const MaterialCut arrivingCut{cut.strip, other, cut.axialCenter, cut.path};
        const auto separation = arrivingCut.separation(time, angle);
        if (btFabs(separation) <= contactPlaneRoundoff) {
            return false;
        }

        const auto arrivingArm = other.lever(contact.normal, angle);
        const auto departingArm = result.edge.lever(contact.normal, angle);
        const auto closing = (departingArm - arrivingArm) * spin;
        const auto impulse = closing / contact.mobility(arrivingArm);
        const auto crossResponse = contact.translationMobility + departingArm * arrivingArm * other.inverseInertia;
        if (!(closing > 0 && driftRate + crossResponse * impulse > 0)) {
            return false;
        }

        result.motion.end.spin += other.inverseInertia * arrivingArm * impulse;
        result.motion.impulse += impulse;
        result.motion.samples.push_back({time, arrivingOffset, impulse, arrivingCut.span(separation), closing});
        result.edge = other;
        result.impactLoss += closing * impulse / 2;
        return true;
    }

    static std::optional<EdgeHandoff> finishRocking(const NormalMotion& initial, const MaterialCut& cut,
            PlanarBoxEdge::Boundary face, btScalar time, btScalar end, btScalar driftRate, EdgeHandoff result) {
        for (int event = 0; event < 20; ++event) {
            const auto contact = initial.withEdge(result.edge);
            const MaterialCut activeCut{cut.strip, result.edge, cut.axialCenter, cut.path};
            const auto atFace = result.motion.end;
            const auto remaining = end - time;
            if (remaining <= 0) {
                return result;
            }
            const auto period = rockingPeriod(contact, atFace);
            if (!period) {
                return std::nullopt;
            }
            const auto arm = result.edge.lever(contact.normal, atFace.angle);
            if (!(arm * atFace.spin < 0 &&
                    btFabs(atFace.spin) * *period < SIMD_HALF_PI - contactAxisRoundoff)) {
                return std::nullopt;
            }
            const auto maxTime = btMin(remaining, *period);
            const auto spinBound = btFabs(atFace.spin) + maxTime * contact.bearingAngularAccelerationBound();
            const auto travelBound = btFabs(face.angle) + spinBound * maxTime;
            // At this scale the geometric tail's remaining time, momentum
            // and excursion all round away in the contact solve.
            const auto tangentMobility = arm * arm * result.edge.inverseInertia;
            const auto ratio = (contact.translationMobility - tangentMobility) /
                    (contact.translationMobility + tangentMobility);
            const auto spin = btFabs(atFace.spin);
            if (ratio > 0 && ratio < 1 && *period / (1 - ratio) < 1e-12 &&
                spin / (1 - ratio) < contactAxisRoundoff && result.edge.radius * spin * *period < contactPlaneRoundoff) {
                auto pressure = facePressure(contact, activeCut, face, time, end);
                if (!pressure) {
                    return std::nullopt;
                }
                const auto effectiveInertia = 1 / result.edge.inverseInertia + arm * arm / contact.translationMobility;
                result.impactLoss += effectiveInertia * spin * spin / 2;
                result.motion.append(std::move(*pressure));
                return result;
            }

            auto excursion = bearingAcrossCut(contact, activeCut, atFace, time, maxTime, spinBound, travelBound);
            if (!excursion) {
                return std::nullopt;
            }
            if (*period >= remaining) {
                result.motion.append(std::move(*excursion));
                return result;
            }
            // At the return, the same conservative relative orbit reaches
            // the same face at the opposite spin. Check the pressure integral
            // against that endpoint before using the energy invariant there.
            const auto returningSpin = -atFace.spin;
            const auto pressureRate = -2 * arm * atFace.spin + contact.freeAcceleration * *period
                    + contact.translationMobility * excursion->impulse;
            if (btFabs(excursion->end.angle - atFace.angle) > contactAxisRoundoff ||
                btFabs(excursion->end.spin - returningSpin) > 1e-10 || btFabs(pressureRate) > 1e-10) {
                return std::nullopt;
            }
            excursion->end = {atFace.angle, returningSpin};
            result.motion.append(std::move(*excursion));
            time += *period;
            if (!transferAtFace(initial, cut, face, time, driftRate, result)) {
                return std::nullopt;
            }
        }
        return std::nullopt;
    }

    static std::optional<EdgeHandoff> continueAcrossEdge(const NormalMotion& contact, const MaterialCut& cut,
            const btVector3& relativeCenter, btScalar stripHalfWidth, btScalar spin, btScalar seconds) {
        const auto accelerationBound = contact.bearingAngularAccelerationBound();
        const auto spinBound = btFabs(spin) + seconds * accelerationBound;
        const auto angularTravel = spinBound * seconds;
        const auto forward = contact.edge.nextBoundary(contact.normal, 1);
        const auto backward = contact.edge.nextBoundary(contact.normal, -1);
        const auto boundary = forward.angle < -backward.angle ? forward : backward;
        const auto direction = boundary.angle > 0 ? btScalar(1) : btScalar(-1);
        const auto otherBoundary = direction > 0 ? backward : forward;
        const auto arm = contact.edge.lever(contact.normal, 0);
        // The torque must keep pointing toward the only reachable face.
        // There can then be an initial opening and a single return.
        if (!(angularTravel < btFabs(otherBoundary.angle) && direction * arm > contact.edge.radius * angularTravel)) {
            return std::nullopt;
        }
        const Rotation start{0, spin};
        const auto orbit = continueBearing(contact, start, 0, seconds);
        if (!orbit) {
            return std::nullopt;
        }
        if (direction * orbit->end.angle < direction * boundary.angle - contactAxisRoundoff) {
            auto steady = bearingAcrossCut(contact, cut, start, 0, seconds, spinBound, angularTravel);
            if (!steady) {
                return std::nullopt;
            }
            return EdgeHandoff{contact.edge, std::move(*steady), 0};
        }
        const auto time = alignmentTime(contact, start, seconds, boundary.angle, direction);
        if (!time) {
            return std::nullopt;
        }
        auto departing = bearingAcrossCut(contact, cut, start, 0, *time, spinBound, angularTravel);
        if (!departing) {
            return std::nullopt;
        }

        const auto edge = contact.edge.across(boundary);
        if (!edge.fitsFootprint(cut.strip, relativeCenter, stripHalfWidth, angularTravel)) {
            return std::nullopt;
        }
        const auto installedRate = contact.rate(0, start);
        EdgeHandoff result{contact.edge, std::move(*departing), 0};
        if (!transferAtFace(contact, cut, boundary, *time, installedRate, result)) {
            return std::nullopt;
        }
        return finishRocking(contact, cut, boundary, *time, seconds, installedRate, std::move(result));
    }

    void record(const State& state, size_t index, const btVector3& point, const btVector3& normal,
            btScalar impulse, btScalar closingSpeed, Result& result) {
        motion.pose(state);
        const auto& carrier = *carriers[index];
        const auto& map = ContactCollider::installedMap(carrier);
        const auto frame = map.frame(motion.posedTree(), btTransform::getIdentity());
        result.witnesses.push_back({carrier.m_link, frame.locate(point), point, point,
                -normal, -impulse * normal, btVector3(0, 0, 0), 0, 0, &box, closingSpeed});
    }

    std::optional<Result> solve(btMultiBodyDynamicsWorld& world, const btBoxShape& shape, btScalar seconds) {
        const auto initial = motion.initial();
        const auto footprint = FlatFoldFootprint::measure(motion, initial, carriers, hulls, seconds);
        if (!footprint) {
            return std::nullopt;
        }
        const auto& strip = *footprint;
        const auto& guide = motion.axes()[0];
        const auto& center = box.getWorldTransform().getOrigin();
        const auto relativeCenter = center - strip.origin;
        const auto sign = relativeCenter.dot(guide) > 0 ? btScalar(1) : btScalar(-1);
        const auto normal = sign * guide;
        const auto& boxVelocity = box.getLinearVelocity();
        const auto boxAcceleration = box.getGravity() + box.getInvMass() * box.getTotalForce();
        const auto edge = PlanarBoxEdge::measure(box, shape, strip.lateral, normal);
        if (!edge || !parallelFoldAxis(boxVelocity, normal) || !parallelFoldAxis(boxAcceleration, normal)) {
            return std::nullopt;
        }
        const auto& stripAcceleration = motion.gravityAndForceAcceleration();
        const auto stripResponse = motion.acceleration({-sign, 0});
        const auto translationMobility = box.getInvMass() - sign * stripResponse[0];
        if (!(translationMobility > 0 && -sign * stripResponse[0] > 0) ||
            btFabs(stripResponse[1]) > contactAxisRoundoff * translationMobility) {
            return std::nullopt;
        }
        const NormalMotion contact{*edge, normal,
                normal.dot(relativeCenter + edge->startOffset) - hulls[0]->sectionHalfHeight(),
                normal.dot(boxVelocity) - sign * initial.velocity[0],
                normal.dot(boxAcceleration) - sign * stripAcceleration[0], translationMobility};
        const auto spin = edge->axis.dot(box.getAngularVelocity());
        const auto startRate = contact.rate(0, {0, spin});
        const auto driftWithinRoundoff = btFabs(contact.startingGap) <= contactPlaneRoundoff &&
                btFabs(contact.startingGap + seconds * startRate) <= contactPlaneRoundoff;
        const auto impact = driftWithinRoundoff ? std::optional<btScalar>(0) : contact.firstImpact(spin, seconds);
        if (!impact) {
            return std::nullopt;
        }
        const auto impactAngle = *impact * spin;
        const auto arm = edge->lever(normal, impactAngle);
        const auto closingSpeed = driftWithinRoundoff ? btScalar(0) : -contact.rate(*impact, {impactAngle, spin});
        const auto impactImpulse = closingSpeed / contact.mobility(arm);
        const Rotation afterImpact{impactAngle, spin + impactImpulse * arm * edge->inverseInertia};
        const auto remaining = seconds - *impact;

        if (edge->faceAligned() && !(driftWithinRoundoff && btFabs(spin) <= contactAxisRoundoff)) {
            return std::nullopt;
        }

        // Convex gap after unloading, or a compressive force over the
        // entire remaining arc. Bound spin while that force is positive.
        const bool releases = contact.freeAcceleration + afterImpact.spin * afterImpact.spin * edge->minimumDepth >= 0;
        const auto forceBound = btMax(btScalar(0), -contact.freeAcceleration) / translationMobility;
        const auto spinBound = btFabs(afterImpact.spin) + (releases ? 0 :
                remaining * edge->radius * edge->inverseInertia * forceBound);
        if (!releases && contact.freeAcceleration + edge->radius * spinBound * spinBound >= 0) {
            return std::nullopt;
        }
        const auto angularTravel = btFabs(impactAngle) + spinBound * remaining;
        const auto stripHalfWidth = hulls[0]->sectionHalfWidth();
        if (!edge->fitsFootprint(strip, relativeCenter, stripHalfWidth, angularTravel)) {
            return std::nullopt;
        }
        const TranslationalPath freeCut{btVector3(strip.fold, 0, 0),
                btVector3(strip.orientation * initial.velocity[1], 0, 0),
                btVector3(strip.orientation * stripAcceleration[1], 0, 0)};
        const MaterialCut cut{strip, *edge, strip.axis.dot(relativeCenter), freeCut};
        const auto impactSide = cut.separation(*impact, impactAngle);
        if (impactImpulse > 0 && btFabs(impactSide) <= contactPlaneRoundoff) {
            return std::nullopt;
        }

        SupportedMotion pressure{{impactAngle + remaining * afterImpact.spin, afterImpact.spin}, 0, {}};
        auto finalEdge = *edge;
        auto impactLoss = closingSpeed * impactImpulse / 2;
        if (edge->faceAligned()) {
            const PlanarBoxEdge::Boundary face{0, edge->faceSide(normal)};
            if (!edge->across(face).fitsFootprint(strip, relativeCenter, stripHalfWidth, 0)) {
                return std::nullopt;
            }
            auto aligned = facePressure(contact, cut, face, 0, seconds);
            if (!aligned) {
                return std::nullopt;
            }
            pressure = std::move(*aligned);
        } else if (!edge->keepsSupporting(angularTravel)) {
            if (releases || !driftWithinRoundoff) {
                return std::nullopt;
            }
            auto handoff = continueAcrossEdge(contact, cut, relativeCenter, stripHalfWidth, spin, seconds);
            if (!handoff) {
                return std::nullopt;
            }
            finalEdge = handoff->edge;
            pressure = std::move(handoff->motion);
            impactLoss += handoff->impactLoss;
        } else if (!releases && remaining > 0) {
            auto sustained = bearingAcrossCut(contact, cut, afterImpact, *impact, remaining, spinBound, angularTravel);
            if (!sustained) {
                return std::nullopt;
            }
            pressure = std::move(*sustained);
        }
        const auto impulse = impactImpulse + pressure.impulse;
        // Pressure cancels normal acceleration. Preserve the installed
        // gap and rate when their entire linear drift fits within roundoff.
        const auto supportedGap = [&](btScalar time) {
            return driftWithinRoundoff ? contact.startingGap + time * startRate : btScalar(0);
        };
        const auto endOffset = finalEdge.offset(pressure.end.angle);
        const auto travel = releases ? remaining * impactImpulse
                : contact.supportedTravel(seconds, endOffset, supportedGap(seconds));
        const auto finalGap = contact.gap(seconds, endOffset) + translationMobility * travel;
        const auto expectedRate = driftWithinRoundoff ? startRate : btScalar(0);
        const auto rateResidual = contact.withEdge(finalEdge).rate(seconds, pressure.end)
                + translationMobility * impulse - expectedRate;
        if (!(finalGap >= -contactPlaneRoundoff) ||
            (!releases && btFabs(rateResidual) > 1e-8)) {
            return std::nullopt;
        }
        auto end = motion.freePath(initial, seconds);
        for (size_t i = 0; i < end.position.size(); ++i) {
            end.position[i] += travel * stripResponse[i];
            end.velocity[i] += impulse * stripResponse[i];
        }
        const auto boxResponse = box.getInvMass() * normal;
        const auto displacement = seconds * (boxVelocity + seconds * boxAcceleration / 2) + travel * boxResponse;
        const auto endBoxVelocity = boxVelocity + seconds * boxAcceleration + impulse * boxResponse;
        const auto energy = motion.kineticEnergy(end.velocity) - motion.kineticEnergy(initial.velocity)
                + box.getMass() * (endBoxVelocity.length2() - boxVelocity.length2()) / 2
                + (pressure.end.spin * pressure.end.spin - spin * spin) / (2 * edge->inverseInertia);
        const auto work = motion.externalWork(initial, end) + box.getMass() * boxAcceleration.dot(displacement);
        if (!(btFabs(energy - work + impactLoss) <= 1e-6)) {
            return std::nullopt;
        }
        motion.pose(end);
        for (const auto* hull : hulls) {
            if (!hull->preflight(world, motion.posedTree())) {
                return std::nullopt;
            }
        }

        Result result{{end.position[0] - initial.position[0], end.position[1] - initial.position[1]},
                {-sign * impulse, 0}, displacement, impulse * boxResponse, {}, {&box},
                (pressure.end.spin - spin) * edge->axis,
                btQuaternion(edge->axis, pressure.end.angle) * box.getWorldTransform().getRotation()};
        if (impactImpulse > 0) {
            const auto impactCenter = center + *impact * (boxVelocity + *impact * boxAcceleration / 2);
            record(motion.freePath(initial, *impact), cut.span(impactSide), impactCenter + edge->offset(impactAngle),
                    normal, impactImpulse, closingSpeed, result);
        }
        for (const auto& sample : pressure.samples) {
            const auto time = sample.seconds;
            const auto sampleTravel = contact.supportedTravel(time, sample.edgeOffset, supportedGap(time));
            auto sampleState = motion.freePath(initial, time);
            sampleState.position[0] += sampleTravel * stripResponse[0];
            const auto sampleCenter = center + time * (boxVelocity + time * boxAcceleration / 2)
                                    + sampleTravel * boxResponse;
            record(sampleState, sample.span, sampleCenter + sample.edgeOffset,
                    normal, sample.impulse, sample.closingSpeed, result);
        }
        return result;
    }

public:
    static std::optional<Result> prepare(btMultiBodyDynamicsWorld& world, const btMultiBody& tree,
            const std::vector<btMultiBodyLinkCollider*>& carriers, const std::vector<SpanHull*>& hulls,
            const btRigidBody& box, btScalar seconds) {
        if (!FlatFoldFootprint::supports(tree) || box.getAngularFactor() != btVector3(1, 1, 1) ||
            box.getAngularDamping() != 0 || !box.getTotalTorque().isZero()) {
            return std::nullopt;
        }
        const auto* shape = frictionlessFoldBox(box, carriers);
        if (!shape) {
            return std::nullopt;
        }
        RotatingFoldImpact solve(tree, world.getGravity(), carriers, hulls, box);
        return solve.solve(world, *shape, seconds);
    }
};

} // namespace material_surface
