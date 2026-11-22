#pragma once

#include "BulletDynamics/Featherstone/btMultiBodyDynamicsWorld.h"
#include "flat_fold_overlap.h"
#include "material_impulse_history.h"
#include "moving_fold_pair_step.h"
#include "paired_fold_edge_contact.h"
#include "paired_fold_face_step.h"

namespace material_surface {

// Two frictionless folds with parallel guides. The admitted face patches
// or aligned extrusion edges must share one normal row. Its response
// includes the inverse mass of both trees.
class FlatFoldPairImpact {
public:
    struct Binding {
        const btMultiBody& tree;
        std::vector<btMultiBodyLinkCollider*> carriers;
        std::vector<SpanHull*> hulls;
    };

    struct OwnerResult {
        std::array<btScalar, 2> travel{};
        std::array<btScalar, 2> impulse{};
        std::vector<MaterialImpulse> witnesses;
        std::vector<const btCollisionObject*> supports;
    };

    using Result = std::array<OwnerResult, 2>;

    static std::optional<Result> prepare(btMultiBodyDynamicsWorld& world,
            const std::array<Binding, 2>& folds, btScalar seconds) {
        for (const auto& fold : folds) {
            if (fold.carriers.size() != 2 || !FlatFoldFootprint::supports(fold.tree)) {
                return std::nullopt;
            }
            for (const auto* carrier : fold.carriers) {
                if (carrier->getCollisionFlags() & btCollisionObject::CF_HAS_CONTACT_STIFFNESS_DAMPING) {
                    return std::nullopt;
                }
            }
        }
        for (const auto* first : folds[0].carriers) {
            for (const auto* second : folds[1].carriers) {
                if (first->getFriction() * second->getFriction() ||
                    first->getRestitution() * second->getRestitution()) {
                    return std::nullopt;
                }
            }
        }
        FlatFoldPairImpact step(folds, world.getGravity());
        return step.solve(world, seconds);
    }

private:
    using State = PrismaticFoldMotion::State;

    struct SupportedPhase {
        State start;
        PrismaticFoldMotion::JointVector acceleration;

        State at(btScalar seconds) const {
            return PrismaticFoldMotion::acceleratedPath(start, acceleration, seconds);
        }
    };

    const std::array<Binding, 2>& folds;
    std::array<PrismaticFoldMotion, 2> motion;

    FlatFoldPairImpact(const std::array<Binding, 2>& folds, const btVector3& gravity)
        : folds(folds), motion{PrismaticFoldMotion(folds[0].tree, gravity),
                              PrismaticFoldMotion(folds[1].tree, gravity)} {}

    SpanFrame witnessFrame(size_t owner, size_t index, const btMultiBody& tree) const {
        const auto* carrier = folds[owner].carriers[index];
        return ContactCollider::installedMap(*carrier).frame(tree, btTransform::getIdentity());
    }

    MaterialImpulse witness(size_t owner, size_t index, size_t peerIndex, const SpanFrame& frame,
            const btVector3& point, const btVector3& normal, btScalar impulse, btScalar closingSpeed) const {
        const auto* carrier = folds[owner].carriers[index];
        const auto* partner = folds[1 - owner].carriers[peerIndex];
        return {carrier->m_link, frame.locate(point), point, point, normal, impulse * normal,
                btVector3(0, 0, 0), 0, 0, partner, closingSpeed};
    }

    MaterialImpulse witness(size_t owner, size_t index, size_t peerIndex, const btVector3& point,
            const btVector3& normal, btScalar impulse, btScalar closingSpeed) {
        return witness(owner, index, peerIndex, witnessFrame(owner, index, motion[owner].posedTree()),
                point, normal, impulse, closingSpeed);
    }

    bool recordNormalImpulse(Result& result, const btVector3& normal, btScalar impulse, btScalar closingSpeed) {
        std::array<std::array<std::optional<FacePatch>, 2>, 2> patches;
        btScalar totalArea = 0;
        for (size_t a = 0; a < patches.size(); ++a) {
            for (size_t b = 0; b < patches[a].size(); ++b) {
                auto& patch = patches[a][b];
                patch = folds[0].hulls[a]->faceAt(motion[0].posedTree(), *folds[1].hulls[b],
                                                 motion[1].posedTree(), normal);
                if (patch) {
                    totalArea += patch->area;
                }
            }
        }
        if (!(totalArea > 0) || !std::isfinite(totalArea)) {
            return false;
        }
        for (size_t a = 0; a < patches.size(); ++a) {
            for (size_t b = 0; b < patches[a].size(); ++b) {
                if (const auto& patch = patches[a][b]) {
                    const auto share = impulse * patch->area / totalArea;
                    result[0].witnesses.push_back(witness(0, a, b, patch->center, normal, share, closingSpeed));
                    result[1].witnesses.push_back(witness(1, b, a, patch->center, -normal, share, closingSpeed));
                }
            }
        }
        return true;
    }

    void recordEdgeImpulse(Result& result, const PairedFoldEdgeContact& edge, const btVector3& normal,
            btScalar guideTravel, btScalar impulse, btScalar closingSpeed) {
        if (impulse == 0) {
            return;
        }
        btScalar totalWidth = 0;
        for (const auto& sample : edge.witnesses) {
            totalWidth += sample.width;
        }
        // Both copies of a crease belong to the same support row. The
        // symmetric split by overlap width leaves its total reaction intact.
        for (const auto& sample : edge.witnesses) {
            const auto point = sample.point + guideTravel * motion[0].axes()[0];
            const auto share = impulse * (sample.width / totalWidth);
            result[0].witnesses.push_back(witness(0, sample.first, sample.second, point, normal, share, closingSpeed));
            result[1].witnesses.push_back(witness(1, sample.second, sample.first, point, -normal, share, closingSpeed));
        }
    }

    std::optional<Result> movingEdgeStep(btMultiBodyDynamicsWorld& world, const std::array<State, 2>& initial,
            const btVector3& origin, const btVector3& normal, const btVector3& lateral, btScalar seconds) {
        const std::array carriers{&folds[0].carriers, &folds[1].carriers};
        const std::array hulls{&folds[0].hulls, &folds[1].hulls};
        const MovingFoldPairStep::State start{PrismaticFoldMotion::fixedState<2>(initial[0]),
                                             PrismaticFoldMotion::fixedState<2>(initial[1])};
        const auto crease = MovingFoldPairStep::solve(motion, start, carriers, hulls, origin, normal, lateral, seconds);
        const auto face = crease ? std::nullopt :
                PairedFoldFaceStep::solve(motion, start, carriers, hulls, origin, lateral, seconds);
        if (!crease && !face) {
            return std::nullopt;
        }
        const auto& solve = crease ? *crease : face->step;
        Result result;
        for (size_t owner = 0; owner < folds.size(); ++owner) {
            motion[owner].pose(solve.end[owner]);
            for (const auto* hull : folds[owner].hulls) {
                if (!hull->preflight(world, motion[owner].posedTree())) {
                    return std::nullopt;
                }
            }
            for (size_t coordinate = 0; coordinate < result[owner].travel.size(); ++coordinate) {
                result[owner].travel[coordinate] = solve.end[owner].position[coordinate] - initial[owner].position[coordinate];
            }
            result[owner].impulse = solve.impulse[owner];
            result[owner].supports.assign(folds[1 - owner].carriers.begin(), folds[1 - owner].carriers.end());
        }

        const auto record = [&](const auto& witnesses, size_t begin, size_t end) {
            const auto totalWidth = std::accumulate(witnesses.begin(), witnesses.end(), btScalar(0),
                [](btScalar total, const auto& sample) { return total + sample.width; });
            if (!(totalWidth > 0)) {
                return false;
            }
            std::array<std::array<bool, 2>, 2> usedSpans{};
            for (const auto& sample : witnesses) {
                usedSpans[0][sample.firstSpan] = true;
                usedSpans[1][sample.secondSpan] = true;
            }
            const auto pointCount = (end - begin) * witnesses.size();
            for (auto& owner : result) {
                owner.witnesses.reserve(owner.witnesses.size() + pointCount);
            }

            const auto worldCoordinates = btTransform::getIdentity();
            for (size_t index = begin; index < end; ++index) {
                const auto& load = solve.loads[index];
                const auto& loadNormal = face ? face->normals[index] : normal;
                std::array<std::array<std::optional<SpanFrame>, 2>, 2> frames;
                for (size_t owner = 0; owner < folds.size(); ++owner) {
                    const auto& tree = motion[owner].trialGeometry(load.state[owner]);
                    if (usedSpans[owner][0] && usedSpans[owner][1]) {
                        const auto& first = ContactCollider::installedMap(*folds[owner].carriers[0]);
                        const auto& second = ContactCollider::installedMap(*folds[owner].carriers[1]);
                        auto pair = first.foldFrames(second, tree, worldCoordinates);
                        for (size_t span = 0; span < pair.size(); ++span) {
                            frames[owner][span] = std::move(pair[span]);
                        }
                    } else {
                        const size_t span = usedSpans[owner][0] ? 0 : 1;
                        frames[owner][span] = witnessFrame(owner, span, tree);
                    }
                }
                const auto firstOffset = lateral.dot(load.points[0] - origin);
                const auto secondOffset = lateral.dot(load.points[1] - origin);
                for (const auto& sample : witnesses) {
                    const auto firstPoint = load.points[0] + lateral * (sample.lateralPosition - firstOffset);
                    const auto secondPoint = load.points[1] + lateral * (sample.lateralPosition - secondOffset);
                    const auto share = load.impulse * sample.width / totalWidth;
                    auto first = witness(0, sample.firstSpan, sample.secondSpan, *frames[0][sample.firstSpan],
                            firstPoint, loadNormal, share, load.closingSpeed);
                    auto second = witness(1, sample.secondSpan, sample.firstSpan, *frames[1][sample.secondSpan],
                            secondPoint, -loadNormal, share, load.closingSpeed);
                    first.otherPoint = secondPoint;
                    second.otherPoint = firstPoint;
                    result[0].witnesses.push_back(first);
                    result[1].witnesses.push_back(second);
                }
            }
            return true;
        };
        if (face) {
            for (size_t index = 0; index < face->patches.size(); ++index) {
                const auto& patch = face->patches[index];
                const auto end = index + 1 < face->patches.size() ? face->patches[index + 1].firstLoad : solve.loads.size();
                if (!record(patch.witnesses, patch.firstLoad, end)) {
                    return std::nullopt;
                }
            }
        } else {
            std::vector<PairedFoldFaceGeometry::Witness> witnesses;
            const auto& widths = solve.widths;
            for (size_t first = 0; first < widths[0].size(); ++first) {
                for (size_t second = 0; second < widths[1].size(); ++second) {
                    const auto low = btMax(widths[0][first].first, widths[1][second].first);
                    const auto high = btMin(widths[0][first].second, widths[1][second].second);
                    if (high > low) {
                        witnesses.push_back({first, second, low + (high - low) / 2, high - low});
                    }
                }
            }
            if (!record(witnesses, 0, solve.loads.size())) {
                return std::nullopt;
            }
        }
        return result;
    }

    bool recordPressure(Result& result, const std::array<FlatFoldFootprint, 2>& footprints,
            const std::array<State, 2>& initial, const std::array<SupportedPhase, 2>& phases,
            const btVector3& normal, btScalar force, btScalar duration) {
        const auto& reference = footprints[0].origin;
        auto overlap = flatFoldRectangle(footprints[0], folds[0].hulls[0]->sectionHalfWidth(), reference, normal);
        const auto peer = flatFoldRectangle(footprints[1], folds[1].hulls[0]->sectionHalfWidth(), reference, normal);
        clipMaterialFace(overlap, peer, normal);
        if (overlap.size() < 3) {
            return false;
        }

        std::array<FoldCutPath, 2> paths;
        for (size_t i = 0; i < phases.size(); ++i) {
            const auto& foot = footprints[i];
            const auto& phase = phases[i];
            paths[i] = {foot.axis, foot.axis.dot(foot.origin - reference) + foot.fold +
                    foot.orientation * (phase.start.position[1] - initial[i].position[1]),
                    foot.orientation * duration * phase.start.velocity[1],
                    foot.orientation * duration * duration * phase.acceleration[1] / 2};
        }
        const auto intervals = flatFoldOverlapEvents(overlap, paths, normal);

        // On an interval with fixed topology, vertices are at most quadratic
        // in time. Patch area has degree <= 4 and first moments degree <= 6.
        constexpr std::array<btScalar, 4> nodes{
            -.8611363115940526, -.3399810435848563, .3399810435848563, .8611363115940526};
        constexpr std::array<btScalar, 4> weights{
            .3478548451374539, .6521451548625461, .6521451548625461, .3478548451374539};
        for (size_t interval = 1; interval < intervals.size(); ++interval) {
            const auto half = (intervals[interval] - intervals[interval - 1]) / 2;
            if (half == 0) {
                continue;
            }
            const auto center = intervals[interval - 1] + half;
            for (size_t sample = 0; sample < nodes.size(); ++sample) {
                const auto time = duration * (center + half * nodes[sample]);
                for (size_t i = 0; i < phases.size(); ++i) {
                    motion[i].pose(phases[i].at(time));
                }
                if (!recordNormalImpulse(result, normal, force * duration * half * weights[sample], 0)) {
                    return false;
                }
            }
        }
        return true;
    }

    std::optional<Result> solve(btMultiBodyDynamicsWorld& world, btScalar seconds) {
        const std::array initial{motion[0].initial(), motion[1].initial()};
        std::array<std::optional<FlatFoldFootprint>, 2> footprints;
        for (size_t i = 0; i < folds.size(); ++i) {
            footprints[i] = FlatFoldFootprint::measure(motion[i], initial[i], folds[i].carriers,
                                                       folds[i].hulls, seconds);
        }

        const auto& guide = motion[0].axes()[0];
        if (!parallelFoldAxis(guide, motion[1].axes()[0])) {
            return std::nullopt;
        }
        const bool faces = footprints[0] && footprints[1];
        const auto& origin = folds[0].tree.getBasePos();
        const auto offset = faces ? footprints[0]->origin - footprints[1]->origin
                                  : origin - folds[1].tree.getBasePos();
        const auto normal = offset.dot(guide) >= 0 ? guide : -guide;
        btScalar gap;
        std::optional<PairedFoldEdgeContact> edge;
        if (faces) {
            gap = normal.dot(offset) - folds[0].hulls[0]->sectionHalfHeight() - folds[1].hulls[0]->sectionHalfHeight();
        } else {
            const auto axis = normal.cross(motion[0].axes()[1]);
            if (axis.length2() <= contactAxisRoundoff) {
                return std::nullopt;
            }
            edge = PairedFoldEdgeContact::measure(normal, axis.normalized(), origin, motion, initial,
                    {&folds[0].carriers, &folds[1].carriers});
            if (!edge) {
                return movingEdgeStep(world, initial, origin, normal, axis.normalized(), seconds);
            }
            gap = edge->gap;
        }
        const std::array jacobian{normal.dot(guide), -normal.dot(motion[1].axes()[0])};
        const auto relativeSpeed = jacobian[0] * initial[0].velocity[0] + jacobian[1] * initial[1].velocity[0];
        const auto relativeAcceleration = jacobian[0] * motion[0].gravityAndForceAcceleration()[0]
                                        + jacobian[1] * motion[1].gravityAndForceAcceleration()[0];
        const bool alreadyBearing = edge && relativeAcceleration < 0 && btFabs(gap) <= contactPlaneRoundoff &&
                btFabs(gap + seconds * relativeSpeed) <= contactPlaneRoundoff;
        const auto time = alreadyBearing ? std::optional<btScalar>(0)
                                         : flatFoldImpactTime(gap, relativeSpeed, relativeAcceleration, seconds);
        if (!time) {
            return std::nullopt;
        }

        // Closing speed and inverse mass are projected onto the same row
        // that applies the impulse. The axial coordinates are orthogonal.
        const std::array response{motion[0].acceleration({jacobian[0], 0}),
                                  motion[1].acceleration({jacobian[1], 0})};
        const auto mobility = jacobian[0] * response[0][0] + jacobian[1] * response[1][0];
        const auto closingSpeed = alreadyBearing ? btScalar(0) : -(relativeSpeed + *time * relativeAcceleration);
        if (!(mobility > 0 && (alreadyBearing || closingSpeed > 0)) ||
            btFabs(response[0][1]) > contactAxisRoundoff * mobility ||
            btFabs(response[1][1]) > contactAxisRoundoff * mobility) {
            return std::nullopt;
        }
        const auto impulse = closingSpeed / mobility;
        const auto duration = seconds - *time;
        const auto pressure = btMax(btScalar(0), -relativeAcceleration / mobility);
        const auto totalImpulse = impulse + pressure * duration;
        Result result;
        std::array<SupportedPhase, 2> phases;
        btScalar endGap = gap;
        btScalar energyAfterExternalWork = 0;
        for (size_t i = 0; i < folds.size(); ++i) {
            auto& phase = phases[i];
            phase.start = motion[i].freePath(initial[i], *time);
            phase.acceleration = motion[i].gravityAndForceAcceleration();
            for (size_t axis = 0; axis < response[i].size(); ++axis) {
                phase.start.velocity[axis] += impulse * response[i][axis];
                phase.acceleration[axis] += pressure * response[i][axis];
            }
            if (faces) {
                const auto& footprint = *footprints[i];
                const auto cutAtImpact = footprint.fold + footprint.orientation *
                        (phase.start.position[1] - initial[i].position[1]);
                const TranslationalPath cut{btVector3(cutAtImpact, 0, 0),
                        btVector3(footprint.orientation * phase.start.velocity[1], 0, 0),
                        btVector3(footprint.orientation * phase.acceleration[1], 0, 0)};
                const auto bounds = cut.bounds(duration);
                if (!(bounds.Mins().x() > contactPlaneRoundoff &&
                        bounds.Maxs().x() < footprint.length - contactPlaneRoundoff)) {
                    return std::nullopt;
                }
            }
            const auto end = phase.at(duration);
            auto& owner = result[i];
            for (size_t axis = 0; axis < owner.travel.size(); ++axis) {
                owner.travel[axis] = end.position[axis] - initial[i].position[axis];
            }
            owner.impulse[0] = jacobian[i] * totalImpulse;
            endGap += jacobian[i] * owner.travel[0];
            energyAfterExternalWork += motion[i].kineticEnergy(end.velocity) -
                    motion[i].kineticEnergy(initial[i].velocity) - motion[i].externalWork(initial[i], end);

            motion[i].pose(end);
            for (const auto* hull : folds[i].hulls) {
                if (!hull->preflight(world, motion[i].posedTree())) {
                    return std::nullopt;
                }
            }
            motion[i].pose(phase.start);
            owner.supports.assign(folds[1 - i].carriers.begin(), folds[1 - i].carriers.end());
        }

        // Contact pressure is unilateral. The gap rate is zero just after
        // impact, and the accepted acceleration keeps the gap nonnegative.
        const auto energyResidual = energyAfterExternalWork + closingSpeed * impulse / 2;
        if (!(endGap >= -contactPlaneRoundoff) || !std::isfinite(energyResidual) ||
            btFabs(energyResidual) > 1e-6) {
            return std::nullopt;
        }
        if (edge) {
            recordEdgeImpulse(result, *edge, normal, phases[0].start.position[0] - initial[0].position[0],
                    impulse, closingSpeed);
            if (pressure > 0 && duration > 0) {
                const auto middle = duration / 2;
                const auto first = phases[0].at(middle);
                motion[0].pose(first);
                motion[1].pose(phases[1].at(middle));
                recordEdgeImpulse(result, *edge, normal, first.position[0] - initial[0].position[0],
                        pressure * duration, 0);
            }
            return result;
        }
        if (!recordNormalImpulse(result, normal, impulse, closingSpeed) ||
            (pressure > 0 && duration > 0 &&
             !recordPressure(result, {*footprints[0], *footprints[1]}, initial, phases, normal, pressure, duration))) {
            return std::nullopt;
        }
        return result;
    }
};

} // namespace material_surface
