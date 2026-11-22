#pragma once

#include "moving_fold_crease.h"

namespace material_surface {

// Continuous frictionless contact between opposed guided creases whose
// tangential coordinates remain aligned by reflection symmetry.
class MovingFoldPairStep {
public:
    // FlatFoldFootprint admits exactly a guide joint and an axial joint per tree.
    using State = std::array<PrismaticFoldMotion::FixedState<2>, 2>;

    struct Load {
        State state;
        std::array<btVector3, 2> points;
        btScalar impulse;
        btScalar closingSpeed;
    };

    struct Result {
        State end;
        std::array<std::array<btScalar, 2>, 2> impulse{};
        std::vector<Load> loads;
        std::array<std::array<std::pair<btScalar, btScalar>, 2>, 2> widths;
    };

    static std::optional<Result> solve(std::array<PrismaticFoldMotion, 2>& motion, const State& initial,
            const std::array<const std::vector<btMultiBodyLinkCollider*>*, 2>& carriers,
            const std::array<const std::vector<SpanHull*>*, 2>& hulls, const btVector3& origin,
            const btVector3& normal, const btVector3& lateral, btScalar seconds) {
        const auto first = MovingFoldCrease::measure(motion[0], *carriers[0], *hulls[0], origin, -normal, lateral);
        const auto second = MovingFoldCrease::measure(motion[1], *carriers[1], *hulls[1], origin, normal, lateral);
        if (!first || !second || !parallelFoldAxis(motion[0].axes()[1], motion[1].axes()[1]) ||
            !first->reflects(*second)) {
            return std::nullopt;
        }
        MovingFoldPairStep step(motion, initial, {*first, *second}, origin, normal, lateral);
        return step.advance(seconds);
    }

private:
    using Edge = std::array<MovingFoldCrease::Sample, 2>;
    static constexpr btScalar speedRoundoff = 1e-11; // m/s

    struct Pressure {
        State state;
        Edge edge;
        btScalar force;
        btScalar axialAcceleration;
    };

    struct AxialState {
        btScalar position;
        btScalar speed;

        AxialState advanced(btScalar duration, btScalar rate, btScalar acceleration) const {
            return {position + duration * rate, speed + duration * acceleration};
        }
    };

    std::array<PrismaticFoldMotion, 2>& motion;
    const State& initial;
    const std::array<MovingFoldCrease, 2> creases;
    const btVector3 origin;
    const btVector3 normal;
    const btVector3 tangent;
    const btScalar orientation;
    const std::array<btScalar, 2> guideMobility;
    const std::array<btScalar, 2> axialMobility;

    MovingFoldPairStep(std::array<PrismaticFoldMotion, 2>& motion, const State& initial,
            std::array<MovingFoldCrease, 2> creases, const btVector3& origin,
            const btVector3& normal, const btVector3& lateral)
        : motion(motion), initial(initial), creases(std::move(creases)), origin(origin), normal(normal),
          tangent(lateral.cross(normal)),
          orientation(motion[0].axes()[1].dot(motion[1].axes()[1]) > 0 ? 1 : -1),
          guideMobility{motion[0].acceleration({1, 0})[0], motion[1].acceleration({1, 0})[0]},
          axialMobility{motion[0].acceleration({0, 1})[1], motion[1].acceleration({0, 1})[1]} {}

    std::optional<Edge> edges(const State& state) {
        std::array<std::optional<MovingFoldCrease::Sample>, 2> edge;
        for (size_t owner = 0; owner < motion.size(); ++owner) {
            motion[owner].pose(state[owner]);
            edge[owner] = creases[owner].sample();
            if (!edge[owner]) {
                return std::nullopt;
            }
        }
        const auto& a = *edge[0];
        const auto& b = *edge[1];
        if (btFabs(tangent.dot(a.point - b.point)) > contactPlaneRoundoff ||
            btFabs(a.row[1] - orientation * b.row[1]) > contactAxisRoundoff) {
            return std::nullopt;
        }
        return Edge{a, b};
    }

    btScalar gap(const Edge& edge) const {
        return normal.dot(edge[0].point - edge[1].point);
    }

    template<class Coordinates>
    static btScalar project(const Edge& edge, const Coordinates& first, const Coordinates& second) {
        const std::array vectors{&first, &second};
        btScalar value = 0;
        for (size_t owner = 0; owner < edge.size(); ++owner) {
            value += std::inner_product(edge[owner].row.begin(), edge[owner].row.end(),
                                        vectors[owner]->begin(), btScalar(0));
        }
        return value;
    }

    btScalar freeAcceleration(const Edge& edge) const {
        return project(edge, motion[0].gravityAndForceAcceleration(), motion[1].gravityAndForceAcceleration());
    }

    static btScalar speed(const Edge& edge, const State& state) {
        return project(edge, state[0].velocity, state[1].velocity);
    }

    btScalar mobility(const Edge& edge) const {
        return guideMobility[0] + guideMobility[1] +
                axialMobility[0] * edge[0].row[1] * edge[0].row[1] +
                axialMobility[1] * edge[1].row[1] * edge[1].row[1];
    }

    State freePath(const State& state, btScalar seconds) const {
        return {motion[0].freePath(state[0], seconds), motion[1].freePath(state[1], seconds)};
    }

    std::optional<btScalar> firstImpact(const Edge& before, btScalar slopeBound, btScalar seconds) {
        if (btFabs(gap(before)) <= contactPlaneRoundoff &&
            btFabs(speed(before, initial)) <= speedRoundoff) {
            return 0;
        }
        const auto end = freePath(initial, seconds);
        const auto guideSpeed = [&](const State& state) {
            return before[0].row[0] * state[0].velocity[0] + before[1].row[0] * state[1].velocity[0];
        };
        if (!(gap(before) > contactPlaneRoundoff) ||
            btMax(guideSpeed(initial), guideSpeed(end)) + slopeBound >= 0) {
            return std::nullopt;
        }
        const auto endEdges = edges(end);
        if (!endEdges || gap(*endEdges) > 0) {
            return std::nullopt;
        }
        btScalar low = 0;
        btScalar high = seconds;
        for (unsigned split = 0; split < std::numeric_limits<btScalar>::digits; ++split) {
            const auto middle = low + (high - low) / 2;
            const auto sample = edges(freePath(initial, middle));
            if (!sample) {
                return std::nullopt;
            }
            if (gap(*sample) > 0) {
                low = middle;
            } else {
                high = middle;
            }
        }
        return high;
    }

    std::optional<Pressure> supported(const State& impact, const AxialState& axial, btScalar elapsed) {
        auto state = freePath(impact, elapsed);
        state[0].position[1] = axial.position;
        state[1].position[1] = impact[1].position[1] + orientation * (axial.position - impact[0].position[1]);
        state[0].velocity[1] = axial.speed;
        state[1].velocity[1] = orientation * axial.speed;
        auto edge = edges(state);
        if (!edge) {
            return std::nullopt;
        }

        // Eliminate relative guide translation using the crease separation.
        // The unconstrained guide mode keeps its free momentum and position.
        const auto separation = gap(*edge);
        const auto separationRate = speed(*edge, state);
        const auto response = guideMobility[0] + guideMobility[1];
        for (size_t owner = 0; owner < motion.size(); ++owner) {
            const auto share = (*edge)[owner].row[0] * guideMobility[owner] / response;
            state[owner].position[0] -= share * separation;
            state[owner].velocity[0] -= share * separationRate;
            (*edge)[owner].point -= share * separation * motion[owner].axes()[0];
        }
        const auto curvature = normal.dot((*edge)[0].axialCurvature - (*edge)[1].axialCurvature) *
                axial.speed * axial.speed;
        const auto force = -(freeAcceleration(*edge) + curvature) / mobility(*edge);
        if (!(force > 0) || !std::isfinite(force)) {
            return std::nullopt;
        }
        const auto acceleration = motion[0].gravityAndForceAcceleration()[1] + force * axialMobility[0] *
                (*edge)[0].row[1];
        return Pressure{std::move(state), *edge, force, acceleration};
    }

    void accumulate(Result& result, const State& state, const Edge& edge, btScalar impulse,
                    btScalar closingSpeed) const {
        if (impulse == 0) {
            return;
        }
        for (size_t owner = 0; owner < edge.size(); ++owner) {
            for (size_t coordinate = 0; coordinate < edge[owner].row.size(); ++coordinate) {
                result.impulse[owner][coordinate] += impulse * edge[owner].row[coordinate];
            }
        }
        result.loads.push_back({state, {origin + edge[0].point, origin + edge[1].point}, impulse, closingSpeed});
    }

    std::optional<Result> integrate(const Result& impactResult, const State& impact, btScalar duration, int panels) {
        auto result = impactResult;
        AxialState axial{impact[0].position[1], impact[0].velocity[1]};
        const auto h = duration / panels;
        for (int panel = 0; panel < panels; ++panel) {
            const auto t = panel * h;
            const auto a = supported(impact, axial, t);
            if (!a) {
                return std::nullopt;
            }
            const auto b = supported(impact, axial.advanced(h / 2, axial.speed, a->axialAcceleration), t + h / 2);
            if (!b) {
                return std::nullopt;
            }
            const auto c = supported(impact,
                    axial.advanced(h / 2, b->state[0].velocity[1], b->axialAcceleration), t + h / 2);
            if (!c) {
                return std::nullopt;
            }
            const auto d = supported(impact,
                    axial.advanced(h, c->state[0].velocity[1], c->axialAcceleration), t + h);
            if (!d) {
                return std::nullopt;
            }
            const auto average = [](btScalar a, btScalar b, btScalar c, btScalar d) {
                return (a + 2 * (b + c) + d) / 6;
            };
            axial = axial.advanced(h,
                    average(a->state[0].velocity[1], b->state[0].velocity[1],
                            c->state[0].velocity[1], d->state[0].velocity[1]),
                    average(a->axialAcceleration, b->axialAcceleration, c->axialAcceleration, d->axialAcceleration));
            accumulate(result, a->state, a->edge, h * a->force / 6, 0);
            accumulate(result, b->state, b->edge, h * b->force / 3, 0);
            accumulate(result, c->state, c->edge, h * c->force / 3, 0);
            accumulate(result, d->state, d->edge, h * d->force / 6, 0);
        }
        const auto end = supported(impact, axial, duration);
        if (!end) {
            return std::nullopt;
        }
        result.end = end->state;
        return result;
    }

    bool audit(const Result& result, btScalar impactLoss, btScalar seconds) {
        const auto end = edges(result.end);
        if (!end || btFabs(gap(*end)) > contactPlaneRoundoff ||
            btFabs(speed(*end, result.end)) > speedRoundoff) {
            return false;
        }
        auto energyResidual = impactLoss;
        for (size_t owner = 0; owner < motion.size(); ++owner) {
            const auto& state = result.end[owner];
            const auto& start = initial[owner];
            const auto response = motion[owner].acceleration({result.impulse[owner][0], result.impulse[owner][1]});
            const auto free = motion[owner].freePath(start, seconds);
            for (size_t coordinate = 0; coordinate < response.size(); ++coordinate) {
                if (btFabs(state.velocity[coordinate] - free.velocity[coordinate] - response[coordinate]) >
                        speedRoundoff) {
                    return false;
                }
            }
            energyResidual += motion[owner].kineticEnergy(state.velocity) -
                    motion[owner].kineticEnergy(start.velocity) - motion[owner].externalWork(start, state);
        }
        return std::isfinite(energyResidual) && btFabs(energyResidual) <= 1e-9;
    }

    std::optional<Result> advance(btScalar seconds) {
        const auto before = edges(initial);
        if (!before || guideMobility[0] <= 0 || guideMobility[1] <= 0 || axialMobility[0] <= 0 ||
            btFabs(axialMobility[0] - axialMobility[1]) > contactAxisRoundoff ||
            !parallelFoldAxis(motion[0].axes()[0], motion[1].axes()[0]) ||
            btFabs(motion[0].acceleration({1, 0})[1]) > contactAxisRoundoff ||
            btFabs(motion[1].acceleration({1, 0})[1]) > contactAxisRoundoff) {
            return std::nullopt;
        }
        const auto& freeA = motion[0].gravityAndForceAcceleration();
        const auto& freeB = motion[1].gravityAndForceAcceleration();
        if (btFabs(initial[0].velocity[1] - orientation * initial[1].velocity[1]) > speedRoundoff ||
            btFabs(freeA[1] - orientation * freeB[1]) > contactAxisRoundoff) {
            return std::nullopt;
        }
        // An inelastic collision decreases energy. On the maintained
        // constraint the pressure does no work, so constant external
        // forces bound kinetic speed in the mass norm over the whole step.
        const auto kinetic = motion[0].kineticEnergy(initial[0].velocity) +
                motion[1].kineticEnergy(initial[1].velocity);
        const auto forceNorm2 = freeA[0] * freeA[0] / guideMobility[0] + freeA[1] * freeA[1] / axialMobility[0] +
                freeB[0] * freeB[0] / guideMobility[1] + freeB[1] * freeB[1] / axialMobility[1];
        const auto speedLimit = std::sqrt(axialMobility[0]) * (std::sqrt(2 * kinetic) + seconds * std::sqrt(forceNorm2));
        btScalar slopeBound = 0;
        btScalar accelerationBound = (*before)[0].row[0] * freeA[0] + (*before)[1].row[0] * freeB[0];
        for (size_t owner = 0; owner < creases.size(); ++owner) {
            const auto bound = creases[owner].sweep(seconds * speedLimit);
            if (!bound) {
                return std::nullopt;
            }
            slopeBound += bound->normalSlope * speedLimit;
            accelerationBound += bound->normalSlope * btFabs(motion[owner].gravityAndForceAcceleration()[1]) +
                    bound->normalCurvature * speedLimit * speedLimit;
        }
        if (!(accelerationBound < 0)) {
            return std::nullopt;
        }

        const auto time = firstImpact(*before, slopeBound, seconds);
        if (!time) {
            return std::nullopt;
        }
        auto impact = freePath(initial, *time);
        const auto edge = edges(impact);
        if (!edge || btFabs(gap(*edge)) > contactPlaneRoundoff) {
            return std::nullopt;
        }
        const auto closing = *time > 0 ? -speed(*edge, impact) : btScalar(0);
        if (*time > 0 && !(closing > 0)) {
            return std::nullopt;
        }
        const auto impulse = closing / mobility(*edge);
        Result impactResult;
        impactResult.end = impact;
        impactResult.widths = {creases[0].lateralIntervals(), creases[1].lateralIntervals()};
        accumulate(impactResult, impact, *edge, impulse, closing);
        for (size_t owner = 0; owner < motion.size(); ++owner) {
            const auto row = (*edge)[owner].row;
            impact[owner].velocity[0] += impulse * row[0] * guideMobility[owner];
            impact[owner].velocity[1] += impulse * row[1] * axialMobility[owner];
        }
        const auto remaining = seconds - *time;
        const auto loss = closing * impulse / 2;
        if (remaining == 0) {
            impactResult.end = std::move(impact);
            return audit(impactResult, loss, seconds) ? std::optional<Result>(std::move(impactResult)) : std::nullopt;
        }

        // These panels integrate forces within the one world step. Refine
        // the smooth pressure trajectory and check its integrated momentum.
        auto coarse = integrate(impactResult, impact, remaining, 1);
        for (int panels = 2; coarse && panels <= 32; panels *= 2) {
            auto fine = integrate(impactResult, impact, remaining, panels);
            if (!fine) {
                return std::nullopt;
            }
            bool converged = true;
            for (size_t owner = 0; owner < motion.size(); ++owner) {
                for (size_t coordinate = 0; coordinate < guideMobility.size(); ++coordinate) {
                    converged = converged && btFabs(fine->end[owner].position[coordinate] -
                            coarse->end[owner].position[coordinate]) <= contactPlaneRoundoff / 8 &&
                            btFabs(fine->end[owner].velocity[coordinate] -
                            coarse->end[owner].velocity[coordinate]) <= speedRoundoff / 8;
                }
            }
            if (converged && audit(*fine, loss, seconds)) {
                return fine;
            }
            coarse = std::move(fine);
        }
        return std::nullopt;
    }
};

} // namespace material_surface
