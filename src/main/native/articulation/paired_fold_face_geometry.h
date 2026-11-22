#pragma once

#include "moving_fold_pair_step.h"

namespace material_surface {

// Cross sections are expressed in a common nearby origin. In a fixed-base
// prismatic tree, the centreline and extrusion axis are affine and constant,
// respectively. Only the outward normals and the miter have curvature.
class PairedFoldFaceGeometry {
    struct SpeedBounds {
        btScalar guide;
        btScalar axial;
    };
    using VelocityBounds = std::array<SpeedBounds, 2>;

public:
    using State = MovingFoldPairStep::State;
    using Bindings = std::array<const std::vector<btMultiBodyLinkCollider*>*, 2>;
    using Hulls = std::array<const std::vector<SpanHull*>*, 2>;

    struct Chart {
        size_t owner;
        size_t span;
    };

    struct Corner {
        Chart chart;
        bool atStart;
        int side;
    };

    struct Face {
        Chart chart;
        int side;
    };

    struct Feature {
        Face face;
        Corner corner;
    };

    struct Derivatives {
        btVector3 first;
        btVector3 second;
    };

    enum class FlightBoundary { Impact, Release };
    enum class FaceDomain { Interior, Closed };

    struct Sample {
        btScalar gap;
        btVector3 normal;
        btVector3 facePoint;
        btVector3 edgePoint;
        std::array<std::array<btScalar, 2>, 2> rows{};
    };

    struct PressureBounds {
        btScalar driveRate;
        std::array<std::array<btScalar, 2>, 2> acceleration;
        VelocityBounds speed;
    };

    struct GuideConstraint {
        std::array<btScalar, 2> row;
        btScalar gap; // metres
    };

    struct Witness {
        size_t firstSpan;
        size_t secondSpan;
        btScalar lateralPosition;
        btScalar width;
    };

    static std::optional<PairedFoldFaceGeometry> create(std::array<PrismaticFoldMotion, 2>& motion,
            const Bindings& carriers, const Hulls& hulls, const btVector3& origin, const btVector3& lateral,
            const State& initial, btScalar seconds) {
        PairedFoldFaceGeometry geometry(motion, origin, seconds);
        // Bound velocities in a translating frame. The two parallel guides
        // admit the same rigid translation, which does no work on the gap.
        // Impact dissipates relative energy and persistent contact does no
        // work, so the remaining constant loads bound the velocity norm.
        const auto guideAxis = motion[0].axes()[0];
        const auto guideAcceleration = motion[0].gravityAndForceAcceleration()[0];
        btScalar forceNorm2 = 0;
        for (size_t owner = 0; owner < motion.size(); ++owner) {
            auto& body = motion[owner];
            if (!parallelFoldAxis(guideAxis, body.axes()[0]) ||
                btFabs(body.axes()[0].dot(body.axes()[1])) > contactAxisRoundoff ||
                btFabs(lateral.dot(body.axes()[0])) > contactAxisRoundoff ||
                btFabs(lateral.dot(body.axes()[1])) > contactAxisRoundoff) {
                return std::nullopt;
            }
            body.pose(initial[owner]);
            geometry.rowProjection[owner].emplace(body.posedTree());
            const auto direction = guideAxis.dot(body.axes()[0]);
            auto acceleration = body.gravityAndForceAcceleration();
            acceleration[0] -= direction * guideAcceleration;
            geometry.frameAcceleration[owner] = {acceleration[0], acceleration[1]};
            const auto guideInverseMass = body.acceleration({1, 0})[0];
            const auto axialInverseMass = body.acceleration({0, 1})[1];
            if (!(guideInverseMass > 0 && axialInverseMass > 0)) {
                return std::nullopt;
            }
            geometry.mobility[owner] = {guideInverseMass, axialInverseMass};
            forceNorm2 += acceleration[0] * acceleration[0] / guideInverseMass +
                    acceleration[1] * acceleration[1] / axialInverseMass;
        }
        geometry.freeAccelerationNorm = std::sqrt(forceNorm2);
        geometry.stepSpeeds = geometry.velocityBounds(initial, seconds);
        for (size_t owner = 0; owner < motion.size(); ++owner) {
            auto& body = motion[owner];
            const auto [guideSpeed, axialSpeed] = geometry.stepSpeeds[owner];
            for (size_t span = 0; span < 2; ++span) {
                const auto* carrier = (*carriers[owner])[span];
                const auto* hull = (*hulls[owner])[span];
                const auto& installed = ContactCollider::installedMap(*carrier);
                const auto section = ExtrudedSection::span(*carrier, lateral, origin);
                if (!section || installed.collapsed(body.posedTree())) {
                    return std::nullopt;
                }
                const auto frame = installed.frame(body.posedTree(), geometry.local);
                const auto links = installed.endpointLinks();
                if (!frame.fold || installed.adjacentOuterLink() != 0 || links.first == links.second ||
                    (frame.fold->atStart ? links.first : links.second) != 1 ||
                    !parallelFoldAxis(frame.axis, lateral) || btFabs(lateral.dot(frame.span)) > contactPlaneRoundoff ||
                    btFabs(lateral.dot(frame.fold->neighborSpan)) > contactPlaneRoundoff) {
                    return std::nullopt;
                }
                const auto height = hull->sectionHalfHeight();
                for (size_t corner = 0; corner < section->corners.size(); ++corner) {
                    const auto p = frame.point(coordinate(corner, height));
                    const auto offset = section->corners[corner] - p;
                    if ((offset - lateral * offset.dot(lateral)).length() > contactPlaneRoundoff) {
                        return std::nullopt;
                    }
                }
                auto limits = bound(frame, body.axes()[1], height, seconds * axialSpeed);
                if (!limits) {
                    return std::nullopt;
                }
                geometry.cards[owner][span].emplace(installed.forTrial(body.posedTree()), frame, height,
                        section->lateralMin, section->lateralMax, *limits, guideSpeed, axialSpeed);
            }
            const auto& first = geometry.card({owner, 0}).initial;
            const auto& second = geometry.card({owner, 1}).initial;
            const auto crease = [](const SpanFrame& frame) {
                return frame.start + (frame.fold->atStart ? btVector3(0, 0, 0) : frame.span);
            };
            if (first.fold->atStart == second.fold->atStart ||
                (crease(first) - crease(second)).length() > contactPlaneRoundoff ||
                (first.fold->neighborSpan - second.span).length() > contactPlaneRoundoff ||
                (second.fold->neighborSpan - first.span).length() > contactPlaneRoundoff ||
                (first.axis - second.axis).length() > contactAxisRoundoff ||
                geometry.card({owner, 0}).height != geometry.card({owner, 1}).height) {
                return std::nullopt;
            }
        }
        return geometry;
    }

    const auto& inverseMass() const { return mobility; }

    GuideConstraint guideConstraint(Feature feature, const State& state) {
        const auto faceChart = feature.face.chart;
        const auto cornerChart = feature.corner.chart;
        const auto& faceTrial = motion[faceChart.owner].trialGeometry(state[faceChart.owner]);
        const auto& cornerTrial = motion[cornerChart.owner].trialGeometry(state[cornerChart.owner]);

        // Position projection uses only a plane and its opposing corner.
        const auto face = mappedFrame(faceChart, faceTrial);
        const auto corner = mappedFrame(cornerChart, cornerTrial);
        const auto normal = feature.face.side * face.normal;
        const auto point = corner.point(coordinate(feature.corner));
        return {guideRow(feature.face, normal),
                normal.dot(point - face.start) - card(faceChart).height};
    }

    void pose(const State& state) {
        for (size_t owner = 0; owner < motion.size(); ++owner) {
            const auto& tree = motion[owner].trialGeometry(state[owner]);
            const auto& sections = cards[owner];
            auto frames = sections[0]->map.foldFrames(sections[1]->map, tree, local);
            for (size_t span = 0; span < frames.size(); ++span) {
                auto& geometry = *cards[owner][span];
                geometry.setFrame(std::move(frames[span]));
            }
        }
    }

    btScalar gap(Feature feature) const {
        const auto& face = card(feature.face.chart);
        return outward(feature.face).dot(point(feature.corner) - face.frame.start) - face.height;
    }

    // The plane must separate every corner throughout the free interval.
    // For a corner near the plane, prove that its minimum gap is at the
    // supplied boundary by bounding how much its normal speed can change.
    bool clearsFlight(Face face, const State& state, btScalar seconds,
            FlightBoundary boundary = FlightBoundary::Impact) const {
        for (const auto& corner : corners(1 - face.chart.owner)) {
            const auto clearance = gap({face, corner});
            if (clearance < -contactPlaneRoundoff) {
                return false;
            }
            const auto acceleration = flightGapAcceleration(face, corner, seconds);
            const auto boundaryRate = rate({face, corner}, state);
            const auto inwardRate = boundary == FlightBoundary::Impact ? -boundaryRate : boundaryRate;
            const auto closeEnough = clearance <= seconds * (btFabs(boundaryRate) + seconds * acceleration);
            if (closeEnough && !(inwardRate > seconds * acceleration)) {
                return false;
            }
        }
        return true;
    }

    bool atSharedCrease(Corner corner) const {
        return corner.atStart == card(corner.chart).initial.fold->atStart;
    }

    std::array<Feature, 2> reciprocalFeatures(Feature feature) const {
        const auto end = Corner{feature.face.chart, card(feature.face.chart).initial.fold->atStart, feature.face.side};
        const auto owner = feature.corner.chart.owner;
        const auto side = feature.corner.side;
        return {{{{{owner, 0}, side}, end}, {{{owner, 1}, side}, end}}};
    }

    btScalar sharedEndMargin(Feature feature) const {
        const auto& face = card(feature.face.chart);
        const auto atStart = face.initial.fold->atStart;
        const auto tangent = face.frame.normal.cross(face.frame.axis);
        const Corner end{feature.face.chart, atStart, feature.face.side};
        return (atStart ? 1 : -1) * tangent.dot(point(feature.corner) - point(end));
    }

    bool opensAt(Face face, Corner corner, const State& state, btScalar speedTolerance) const {
        const Feature feature{face, corner};
        return btFabs(gap(feature)) <= contactPlaneRoundoff && rate(feature, state) > speedTolerance;
    }

    std::optional<Sample> sample(Feature feature, FaceDomain domain = FaceDomain::Interior) const {
        const auto faceChart = feature.face.chart;
        const auto& face = card(faceChart);
        const auto normal = outward(feature.face);
        const auto tip = point(feature.corner);
        const auto distance = gap(feature);
        const auto plate = tip - distance * normal;
        const auto tangent = face.frame.normal.cross(face.frame.axis);
        const auto start = face.frame.point({0, feature.face.side * face.height, 0});
        const auto length = face.frame.axialExtent(feature.face.side * face.height);
        const auto along = tangent.dot(plate - start);
        const auto minimum = domain == FaceDomain::Closed ? -contactPlaneRoundoff : contactPlaneRoundoff;
        // Every pressure sample is mapped to a real material point. The
        // distance allowance for the plane test cannot extend the face.
        if (!(along >= 0 && along <= length && along > minimum && length - along > minimum)) {
            return std::nullopt;
        }
        auto result = differential(feature, distance, normal, tip, plate);

        // Both facing half-plane tests cover the complete four hulls,
        // including the reciprocal miter vertices. The face witness must
        // also stay inside the loaded face's finite length. At a closed
        // boundary, permit only the same signed-distance roundoff as flight.
        if (!provesOwnerHull(feature.face, minimum)) {
            return std::nullopt;
        }
        for (const auto& corner : corners(feature.corner.chart.owner)) {
            if (sameCorner(corner, feature.corner)) {
                continue;
            }
            const auto offset = point(corner) - tip;
            if (!(normal.dot(offset) > minimum)) {
                return std::nullopt;
            }
        }

        // Trial stages need only establish overlap. Allocate witness lists
        // when an accepted contact phase records its material pairs.
        const auto candidates = corners(feature.corner.chart.owner);
        if (std::none_of(candidates.begin(), candidates.end(), [&](Corner corner) {
            return lateralWitness(feature, corner).has_value();
        })) {
            return std::nullopt;
        }
        Coordinates onFace{along / length, feature.face.side * face.height, 0};
        const auto faceRow = mappedRow(faceChart, onFace, -normal);
        if (!agrees(faceRow, result.rows[faceChart.owner], distance)) {
            return std::nullopt;
        }
        const auto cornerOwner = feature.corner.chart.owner;
        for (const auto& corner : corners(cornerOwner)) {
            if (sameCorner(corner, feature.corner) &&
                !agrees(mappedRow(corner.chart, coordinate(corner), normal), result.rows[cornerOwner], 0)) {
                return std::nullopt;
            }
        }
        return result;
    }

    btScalar gapCurvature(Feature feature, const State& state, const Sample& sample) const {
        const auto f = feature.face.chart;
        const auto c = feature.corner.chart;
        const auto& face = card(f);
        const auto vertex = vertexDerivatives(feature.corner);
        const auto& direction = faceNormalDerivatives(f);
        const auto normalSlope = feature.face.side * direction.first;
        const auto normalCurvature = feature.face.side * direction.second;
        const auto relative = sample.edgePoint - face.frame.start;
        const auto u = state[c.owner].velocity[1];
        const auto v = state[f.owner].velocity[1];
        const auto fromFace = vertex.first * u + motion[c.owner].axes()[0] * state[c.owner].velocity[0] -
                startSlope(f) * v - motion[f.owner].axes()[0] * state[f.owner].velocity[0];
        return sample.normal.dot(vertex.second) * u * u +
                2 * normalSlope.dot(fromFace) * v + normalCurvature.dot(relative) * v * v;
    }

    bool provesOwnerHull(Face feature, btScalar minimum, std::optional<btScalar> flight = std::nullopt) const {
        const auto& face = card(feature.chart);
        const auto normal = outward(feature);
        const Corner first{feature.chart, true, feature.side};
        const Corner last{feature.chart, false, feature.side};
        const auto firstPoint = point(first);
        for (const auto& corner : corners(feature.chart.owner)) {
            if (sameCorner(corner, first) || sameCorner(corner, last)) {
                continue;
            }
            const auto offset = firstPoint - point(corner);
            auto requiredClearance = minimum;
            if (flight) {
                const auto relativeSpeed = face.axialPointSpeed() + card(corner.chart).axialPointSpeed();
                const auto rate = relativeSpeed + face.normalSpeed() * (offset.length() + relativeSpeed * duration);
                requiredClearance = rate * *flight + minimum;
            }
            if (!(normal.dot(offset) > requiredClearance)) {
                return false;
            }
        }
        return true;
    }

    std::optional<PressureBounds> pressureBounds(Feature feature) const {
        return pressureBounds(feature, duration, stepSpeeds);
    }

    std::optional<PressureBounds> pressureBounds(Feature feature, const State& start, btScalar seconds) const {
        return pressureBounds(feature, seconds, velocityBounds(start, seconds));
    }

    bool provesSupportGeometry(Feature feature, const State& state, const PressureBounds& pressure,
            btScalar panelDuration, FaceDomain domain) const {
        const auto faceChart = feature.face.chart;
        const auto& face = card(faceChart);
        const auto tangent = face.frame.normal.cross(face.frame.axis);
        const auto normal = outward(feature.face);
        const auto normalRate = faceNormalDerivatives(faceChart).first * state[faceChart.owner].velocity[1];
        const auto& faceAcceleration = pressure.acceleration[faceChart.owner];
        const auto faceAxialSpeed = pressure.speed[faceChart.owner].axial;
        const auto faceNormalSpeed = faceAxialSpeed * face.bounds.normalSlope;
        const auto axisAcceleration = face.bounds.normalCurvature * faceAxialSpeed * faceAxialSpeed +
                face.bounds.normalSlope * faceAcceleration[1];
        const auto minimum = domain == FaceDomain::Closed ? -contactPlaneRoundoff : contactPlaneRoundoff;
        const auto provesOffset = [&](Corner from, Corner to, const btVector3& axis, const btVector3& axisRate) {
            const auto& first = card(from.chart);
            const auto& second = card(to.chart);
            const auto offset = point(to) - point(from);
            const bool sameOwner = from.chart.owner == to.chart.owner;
            const auto& fromSpeed = pressure.speed[from.chart.owner];
            const auto& toSpeed = pressure.speed[to.chart.owner];
            const auto fromAxialSpeed = fromSpeed.axial * first.bounds.pointSlope;
            const auto toAxialSpeed = toSpeed.axial * second.bounds.pointSlope;
            const auto relativeSpeed = sameOwner ? fromAxialSpeed + toAxialSpeed :
                    (fromSpeed.guide + fromAxialSpeed) + (toSpeed.guide + toAxialSpeed);
            auto accelerationFrom = pressure.acceleration[from.chart.owner];
            auto accelerationTo = pressure.acceleration[to.chart.owner];
            if (sameOwner) {
                // Guide translation cancels within a tree.
                accelerationFrom[0] = 0;
                accelerationTo[0] = 0;
            }
            const auto relativeAcceleration = pointAcceleration(first, accelerationFrom, fromSpeed.axial) +
                    pointAcceleration(second, accelerationTo, toSpeed.axial);
            const auto rate = axis.dot(pointVelocity(to, state) - pointVelocity(from, state)) + axisRate.dot(offset);
            const auto radius = offset.length() + relativeSpeed * panelDuration;
            const auto curvature = relativeAcceleration + 2 * faceNormalSpeed * relativeSpeed +
                    axisAcceleration * radius;
            // The quadratic lower bound is concave. Its minimum on the
            // panel occurs at one of the ends, even for a margin opening
            // from zero as the contact face changes.
            const auto change = panelDuration * (rate - curvature * panelDuration / 2);
            return axis.dot(offset) + btMin(btScalar(0), change) > minimum;
        };
        const Corner start{faceChart, true, feature.face.side};
        const Corner end{faceChart, false, feature.face.side};
        const auto tangentRate = normalRate.cross(face.frame.axis);
        if (!provesOffset(start, feature.corner, tangent, tangentRate) ||
            !provesOffset(feature.corner, end, tangent, tangentRate)) {
            return false;
        }
        const auto outwardRate = feature.face.side * normalRate;
        for (const auto& corner : corners(faceChart.owner)) {
            if (!sameCorner(corner, start) && !sameCorner(corner, end) &&
                !provesOffset(corner, start, normal, outwardRate)) {
                return false;
            }
        }
        for (const auto& corner : corners(feature.corner.chart.owner)) {
            if (!sameCorner(corner, feature.corner) && !provesOffset(feature.corner, corner, normal, outwardRate)) {
                return false;
            }
        }
        return true;
    }

    std::vector<Witness> witnesses(Feature feature) const {
        std::vector<Witness> result;
        for (const auto& corner : corners(feature.corner.chart.owner)) {
            if (auto witness = lateralWitness(feature, corner)) {
                result.push_back(*witness);
            }
        }
        return result;
    }

    static std::array<Corner, 8> corners(size_t owner) {
        return {{{{owner, 0}, true, -1}, {{owner, 0}, false, -1}, {{owner, 0}, false, 1}, {{owner, 0}, true, 1},
                 {{owner, 1}, true, -1}, {{owner, 1}, false, -1}, {{owner, 1}, false, 1}, {{owner, 1}, true, 1}}};
    }

    bool sameCorner(Corner first, Corner second) const {
        if (first.side != second.side || first.chart.owner != second.chart.owner) {
            return false;
        }
        if (first.chart.span == second.chart.span) {
            return first.atStart == second.atStart;
        }
        return first.atStart == card(first.chart).initial.fold->atStart &&
                second.atStart == card(second.chart).initial.fold->atStart;
    }

private:
    std::optional<Witness> lateralWitness(Feature feature, Corner corner) const {
        if (!sameCorner(corner, feature.corner)) {
            return std::nullopt;
        }
        const auto& face = card(feature.face.chart);
        const auto& peer = card(corner.chart);
        const auto low = btMax(face.low, peer.low);
        const auto high = btMin(face.high, peer.high);
        if (!(high > low)) {
            return std::nullopt;
        }
        const auto firstSpan = feature.face.chart.owner == 0 ? feature.face.chart.span : corner.chart.span;
        const auto secondSpan = feature.face.chart.owner == 0 ? corner.chart.span : feature.face.chart.span;
        return Witness{firstSpan, secondSpan, low + (high - low) / 2, high - low};
    }

    // FlatFoldFootprint admits two serial prismatic joints on a fixed base.
    // Their rotations stay constant while the trial changes joint position.
    struct PrismaticRowProjection {
        btMatrix3x3 worldToBase;
        btMatrix3x3 baseToGuide;
        btMatrix3x3 guideToAxial;
        btVector3 guideAxis;
        btVector3 axialAxis;

        explicit PrismaticRowProjection(const btMultiBody& tree)
            : worldToBase(tree.getWorldToBaseRot()), baseToGuide(tree.getParentToLocalRot(0)),
              guideToAxial(tree.getParentToLocalRot(1)), guideAxis(tree.getLink(0).getAxisBottom(0)),
              axialAxis(tree.getLink(1).getAxisBottom(0)) {}

        std::array<btScalar, 2> pointRow(int link, const btVector3& worldLoad) const {
            if (link < 0) {
                return {};
            }
            const auto guideLoad = baseToGuide * (worldToBase * worldLoad);
            return {guideLoad.dot(guideAxis), link == 1 ? (guideToAxial * guideLoad).dot(axialAxis) : 0};
        }
    };

    struct Bounds {
        btScalar normalSlope;
        btScalar normalCurvature;
        btScalar pointSlope;
        btScalar pointCurvature;
        btScalar normalThird;
        btScalar pointThird;
    };

    struct Card {
        ContactMap map;
        SpanFrame initial;
        SpanFrame frame;
        btScalar height;
        btScalar low, high;
        Bounds bounds;
        btScalar guideSpeed;
        btScalar axialSpeed;
        mutable std::optional<Derivatives> normal;
        mutable std::optional<Derivatives> miter;
        std::array<btVector3, 4> posedCorners;

        Card(ContactMap map, const SpanFrame& initialFrame, btScalar height, btScalar low, btScalar high, Bounds bounds,
                btScalar guideSpeed, btScalar axialSpeed)
            : map(std::move(map)), initial(initialFrame), height(height), low(low), high(high), bounds(bounds),
              guideSpeed(guideSpeed), axialSpeed(axialSpeed) {
            setFrame(initialFrame);
        }

        void setFrame(SpanFrame posedFrame) {
            frame = std::move(posedFrame);
            normal.reset();
            miter.reset();
            // Separation and interval checks at this pose share the same four corners.
            for (size_t vertex = 0; vertex < posedCorners.size(); ++vertex) {
                posedCorners[vertex] = frame.point(coordinate(vertex, height));
            }
        }

        btScalar axialPointSpeed() const { return axialSpeed * bounds.pointSlope; }
        btScalar pointSpeed() const { return guideSpeed + axialPointSpeed(); }
        btScalar normalSpeed() const { return axialSpeed * bounds.normalSlope; }
    };

    std::array<PrismaticFoldMotion, 2>& motion;
    const btTransform local;
    const btScalar duration;
    std::array<std::array<std::optional<Card>, 2>, 2> cards;
    std::array<std::array<btScalar, 2>, 2> mobility{};
    std::array<std::array<btScalar, 2>, 2> frameAcceleration{};
    std::array<std::optional<PrismaticRowProjection>, 2> rowProjection;
    btScalar freeAccelerationNorm = 0;
    VelocityBounds stepSpeeds{};

    PairedFoldFaceGeometry(std::array<PrismaticFoldMotion, 2>& motion, const btVector3& origin, btScalar seconds)
        : motion(motion), local(btQuaternion::getIdentity(), -origin), duration(seconds) {}

    const Card& card(Chart chart) const { return *cards[chart.owner][chart.span]; }

    SpanFrame mappedFrame(Chart chart, const btMultiBody& tree) const {
        return card(chart).map.frame(tree, local);
    }

    std::array<btScalar, 2> guideRow(Face feature, const btVector3& normal) const {
        std::array<btScalar, 2> row;
        row[feature.chart.owner] = -normal.dot(motion[feature.chart.owner].axes()[0]);
        row[1 - feature.chart.owner] = normal.dot(motion[1 - feature.chart.owner].axes()[0]);
        return row;
    }

    static Coordinates coordinate(size_t vertex, btScalar height) {
        constexpr std::array<btScalar, 4> fractions{0, 1, 1, 0};
        return {fractions[vertex], vertex < 2 ? -height : height, 0};
    }

    static size_t vertexIndex(Corner corner) {
        // Match the cross-section winding used by coordinate(vertex, height).
        return corner.side < 0 ? size_t(!corner.atStart) : 2 + size_t(corner.atStart);
    }

    Coordinates coordinate(Corner corner) const {
        return coordinate(vertexIndex(corner), card(corner.chart).height);
    }

    btVector3 point(Corner corner) const { return card(corner.chart).posedCorners[vertexIndex(corner)]; }
    btScalar pointSpeed(Corner corner) const { return card(corner.chart).pointSpeed(); }

    btVector3 outward(Face face) const { return face.side * card(face.chart).frame.normal; }

    btVector3 axialSpanRate(Chart chart) const {
        return (card(chart).initial.fold->atStart ? -1 : 1) * motion[chart.owner].axes()[1];
    }

    btVector3 startSlope(Chart chart) const {
        return card(chart).initial.fold->atStart ? motion[chart.owner].axes()[1] : btVector3(0, 0, 0);
    }

    const Derivatives& faceNormalDerivatives(Chart chart) const {
        const auto& geometry = card(chart);
        if (!geometry.normal) {
            // Gap-only queries do not use the derivatives of the posed normal.
            const auto& frame = geometry.frame;
            geometry.normal.emplace(normalDerivatives(frame.normal, frame.transverseLength,
                    frame.axis, axialSpanRate(chart)));
        }
        return *geometry.normal;
    }

    Derivatives vertexDerivatives(Corner corner) const {
        const auto& geometry = card(corner.chart);
        const auto shared = corner.atStart == geometry.initial.fold->atStart;
        const auto& normal = faceNormalDerivatives(corner.chart);
        // The miter derivative is used only by vertices on the shared cut.
        if (shared && !geometry.miter) {
            geometry.miter.emplace(miterDerivatives(geometry.frame, normal, -axialSpanRate(corner.chart)));
        }
        const auto& direction = shared ? *geometry.miter : normal;
        const auto translation = shared ? motion[corner.chart.owner].axes()[1] : btVector3(0, 0, 0);
        const auto height = corner.side * geometry.height;
        return {translation + height * direction.first, height * direction.second};
    }

    btVector3 pointVelocity(Corner corner, const State& state) const {
        const auto owner = corner.chart.owner;
        const auto& velocity = state[owner].velocity;
        return motion[owner].axes()[0] * velocity[0] + vertexDerivatives(corner).first * velocity[1];
    }

    static btScalar pointAcceleration(const Card& card, const std::array<btScalar, 2>& acceleration,
            btScalar axialSpeed) {
        return acceleration[0] + card.bounds.pointSlope * acceleration[1] +
                card.bounds.pointCurvature * axialSpeed * axialSpeed;
    }

    VelocityBounds velocityBounds(const State& start, btScalar seconds) const {
        const auto guideAxis = motion[0].axes()[0];
        const auto guideVelocity = start[0].velocity[0];
        btScalar kinetic = 0;
        for (size_t owner = 0; owner < motion.size(); ++owner) {
            const auto direction = guideAxis.dot(motion[owner].axes()[0]);
            auto velocity = start[owner].velocity;
            velocity[0] -= direction * guideVelocity;
            kinetic += motion[owner].kineticEnergy(velocity);
        }
        // In the common translating frame, frictionless pressure does
        // no work. Cauchy-Schwarz bounds growth of the mass-weighted
        // speed by the norm of the remaining constant acceleration.
        const auto norm = std::sqrt(2 * kinetic) + seconds * freeAccelerationNorm;
        VelocityBounds limits;
        for (size_t owner = 0; owner < motion.size(); ++owner) {
            limits[owner] = {std::sqrt(mobility[owner][0]) * norm, std::sqrt(mobility[owner][1]) * norm};
        }
        return limits;
    }

    std::optional<PressureBounds> pressureBounds(Feature feature, btScalar seconds,
            const VelocityBounds& speeds) const {
        const auto f = feature.face.chart;
        const auto c = feature.corner.chart;
        const auto& face = card(f);
        const auto& vertex = card(c);
        const auto& n = face.bounds;
        const auto& p = vertex.bounds;
        const auto u = speeds[c.owner].axial;
        const auto v = speeds[f.owner].axial;
        const auto relativeSpeed = speeds[c.owner].guide + u * p.pointSlope + speeds[f.owner].guide + v;
        const auto distance = (point(feature.corner) - face.frame.start).length() + relativeSpeed * seconds;
        const auto faceAxialRow = 1 + n.normalSlope * distance;
        const auto hessianSpeed = p.pointCurvature * u * u + 2 * n.normalSlope * v * relativeSpeed +
                n.normalCurvature * distance * v * v;
        const auto& cf = frameAcceleration[c.owner];
        const auto& ff = frameAcceleration[f.owner];
        const auto freeBound = btFabs(cf[0]) + btFabs(cf[1]) * p.pointSlope +
                btFabs(ff[0]) + btFabs(ff[1]) * faceAxialRow;
        const auto guide = btFabs(guideRow(feature.face, outward(feature.face))[f.owner]) -
                n.normalSlope * v * seconds;
        if (!(guide > 0)) {
            return std::nullopt;
        }
        const auto forceBound = (freeBound + hessianSpeed) /
                (guide * guide * (mobility[0][0] + mobility[1][0]));
        // The derivative of J a_free + H[v,v] is H[v,a_free]
        // + 2 H[v,a] + the third directional derivative of the gap.
        const auto axialCorner = 3 * btFabs(cf[1]) + 2 * mobility[c.owner][1] * p.pointSlope * forceBound;
        const auto axialFace = 3 * btFabs(ff[1]) + 2 * mobility[f.owner][1] * faceAxialRow * forceBound;
        const auto relativeAccel = 3 * (btFabs(cf[0]) + btFabs(ff[0])) +
                2 * (mobility[0][0] + mobility[1][0]) * forceBound + p.pointSlope * axialCorner + axialFace;
        const auto hessianMixed = p.pointCurvature * u * axialCorner +
                n.normalSlope * (v * relativeAccel + axialFace * relativeSpeed) +
                n.normalCurvature * distance * v * axialFace;
        PressureBounds result;
        result.speed = speeds;
        result.driveRate = hessianMixed + p.pointThird * u * u * u + 3 * n.normalSlope * v * p.pointCurvature * u * u +
                3 * n.normalCurvature * v * v * relativeSpeed + n.normalThird * v * v * v * distance;
        result.acceleration[c.owner] = {btFabs(cf[0]) + mobility[c.owner][0] * forceBound,
                                       btFabs(cf[1]) + mobility[c.owner][1] * p.pointSlope * forceBound};
        result.acceleration[f.owner] = {btFabs(ff[0]) + mobility[f.owner][0] * forceBound,
                                       btFabs(ff[1]) + mobility[f.owner][1] * faceAxialRow * forceBound};
        return result;
    }

    Sample differential(Feature feature, btScalar distance, const btVector3& normal,
            const btVector3& tip, const btVector3& plate) const {
        const auto f = feature.face.chart;
        const auto c = feature.corner.chart;
        const auto& face = card(f);
        const auto vertex = vertexDerivatives(feature.corner);
        const auto normalSlope = feature.face.side * faceNormalDerivatives(f).first;
        const auto relative = tip - face.frame.start;
        Sample result{distance, normal, plate, tip, {}};
        result.rows[c.owner] = {normal.dot(motion[c.owner].axes()[0]), normal.dot(vertex.first)};
        result.rows[f.owner] = {-normal.dot(motion[f.owner].axes()[0]),
                normalSlope.dot(relative) - normal.dot(startSlope(f))};
        return result;
    }

    btScalar rate(Feature feature, const State& state) const {
        const auto tip = point(feature.corner);
        const auto normal = outward(feature.face);
        const auto sample = differential(feature, 0, normal, tip, tip);
        btScalar value = 0;
        for (size_t owner = 0; owner < motion.size(); ++owner) {
            value += std::inner_product(sample.rows[owner].begin(), sample.rows[owner].end(),
                    state[owner].velocity.begin(), btScalar(0));
        }
        return value;
    }

    btScalar flightGapAcceleration(Face feature, Corner corner, btScalar seconds) const {
        const auto f = feature.chart;
        const auto& face = card(f);
        const auto& vertex = card(corner.chart);
        const auto& faceAcceleration = frameAcceleration[f.owner];
        const auto& vertexAcceleration = frameAcceleration[corner.chart.owner];
        const auto relativeSpeed = face.guideSpeed + face.axialSpeed + vertex.pointSpeed();
        const auto separation = (point(corner) - face.frame.start).length() + seconds * relativeSpeed;
        const auto normalAcceleration = face.bounds.normalCurvature * face.axialSpeed * face.axialSpeed +
                face.bounds.normalSlope * btFabs(faceAcceleration[1]);
        return btFabs(faceAcceleration[0]) + btFabs(faceAcceleration[1]) +
                btFabs(vertexAcceleration[0]) + vertex.bounds.pointSlope * btFabs(vertexAcceleration[1]) +
                vertex.bounds.pointCurvature * vertex.axialSpeed * vertex.axialSpeed +
                2 * face.normalSpeed() * relativeSpeed + normalAcceleration * separation;
    }

    std::array<btScalar, 2> mappedRow(Chart chart, Coordinates coordinate, const btVector3& normal) const {
        const auto& surface = card(chart);
        const auto& projection = *rowProjection[chart.owner];
        const auto reaction = surface.frame.reaction(coordinate, normal);
        const auto [first, second] = surface.map.endpointLinks();

        // Project the same translating-frame reactions used by ContactMap.
        // A prismatic point row depends on its owner link and force, and a
        // pure director torque has zero projection onto both joints.
        auto row = projection.pointRow(first, normal);
        const auto addRelative = [&](int link, const btVector3& load) {
            if (link != first) {
                const auto part = projection.pointRow(link, load);
                const auto reference = projection.pointRow(first, load);
                for (size_t coordinate = 0; coordinate < row.size(); ++coordinate) {
                    row[coordinate] += part[coordinate] - reference[coordinate];
                }
            }
        };
        addRelative(second, reaction.second);
        addRelative(*surface.map.adjacentOuterLink(), reaction.neighbor);
        return row;
    }

    static bool agrees(const std::array<btScalar, 2>& mapped, const std::array<btScalar, 2>& geometric, btScalar gap) {
        // Off the plane, the gap's rotating normal contributes a term
        // proportional to separation. The projected witness has the same
        // row on contact to floating-point precision.
        return btFabs(mapped[0] - geometric[0]) <= contactAxisRoundoff &&
                btFabs(mapped[1] - geometric[1]) <= contactAxisRoundoff + 4 * btFabs(gap);
    }

    static Derivatives normalDerivatives(const btVector3& normal, btScalar length, const btVector3& axis,
            const btVector3& change) {
        const auto tangent = normal.cross(axis);
        const auto slope = normal.dot(change) / length;
        const auto curvature = -2 * slope * tangent.dot(change) / length;
        return {-slope * tangent, -curvature * tangent - slope * slope * normal};
    }

    static Derivatives miterDerivatives(const SpanFrame& frame, const Derivatives& d0, const btVector3& change) {
        const auto& miter = *frame.fold;
        const auto d1 = normalDerivatives(miter.neighborNormal, miter.neighborLength, frame.axis, change);
        const auto denominatorRate = d0.first.dot(miter.neighborNormal) + frame.normal.dot(d1.first);
        const auto denominatorCurvature = d0.second.dot(miter.neighborNormal) +
                2 * d0.first.dot(d1.first) + frame.normal.dot(d1.second);
        const auto slope = (d0.first + d1.first - denominatorRate * miter.section) / miter.denominator;
        const auto curvature = (d0.second + d1.second - 2 * denominatorRate * slope -
                denominatorCurvature * miter.section) / miter.denominator;
        return {slope, curvature};
    }

    static std::optional<Bounds> bound(const SpanFrame& frame, const btVector3& axial, btScalar height, btScalar travel) {
        const auto& miter = *frame.fold;
        const auto firstLength = frame.transverseLength - travel;
        const auto secondLength = miter.neighborLength - travel;
        if (!(firstLength > 0 && secondLength > 0)) {
            return std::nullopt;
        }
        const auto first = btFabs(frame.normal.dot(axial)) * frame.transverseLength / (firstLength * firstLength);
        const auto second = btFabs(miter.neighborNormal.dot(axial)) * miter.neighborLength / (secondLength * secondLength);
        const auto sum = first + second;
        const auto denominator = miter.denominator - sum * travel;
        if (!(denominator > 0)) {
            return std::nullopt;
        }
        const auto miterVariation = (1 + miter.section.length()) * sum * travel / denominator;
        if (firstLength <= height * (frame.normal.distance(miter.section) + first * travel + miterVariation)) {
            return std::nullopt;
        }
        const auto normalCurvature = first * (first + 2 / firstLength);
        const auto neighborCurvature = second * (second + 2 / secondLength);
        const auto sumCurvature = normalCurvature + neighborCurvature;
        const auto normalThird = first * (first * first + 6 * first / firstLength + 10 / (firstLength * firstLength));
        const auto neighborThird = second * (second * second + 6 * second / secondLength + 10 / (secondLength * secondLength));
        const auto denominatorCurvature = sumCurvature + 2 * first * second;
        const auto sumThird = normalThird + neighborThird;
        const auto denominatorThird = sumThird + 3 * (normalCurvature * second + first * neighborCurvature);
        const auto miterSlope = sum * (1 + 2 / denominator) / denominator;
        const auto miterCurvature = (sumCurvature + 2 * sum * miterSlope +
                2 * denominatorCurvature / denominator) / denominator;
        const auto miterThird = (sumThird + 3 * sum * miterCurvature +
                3 * denominatorCurvature * miterSlope + 2 * denominatorThird / denominator) / denominator;
        return Bounds{first, normalCurvature, 1 + height * btMax(first, miterSlope),
                      height * btMax(normalCurvature, miterCurvature), normalThird,
                      height * btMax(normalThird, miterThird)};
    }
};

} // namespace material_surface
