// Unchanged local gravity/contact inputs on the common canonical forest.
// Each mode keeps independent body-level energy/momentum/geometry assertions.
#include "reduced_planar_contact.h"
#include "root_cause_scenarios.h"
#include "support_release_fixture.h"

#include <cstdio>
#include <string>
#include <tuple>

namespace {

constexpr double dt = root_cause::timeStepSeconds;

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

auto committedObservations(const reduced_planar::ContactWorld& world) {
    return std::make_tuple(world.residual, world.workError, world.angularError,
                           world.dampingWork, world.contactWork, world.normalImpulse,
                           world.captureCoupleImpulse, world.captureImpulses, world.updates,
                           world.lastEventFraction, world.lastImpactWork, world.pathAuditCells);
}

void requireUnchanged(const reduced_planar::ContactWorld& world,
                      const std::vector<implicit_planar::Body>& before, double energy,
                      const decltype(committedObservations(world))& observations) {
    const auto after = world.bodies();
    bool unchanged = before.size() == after.size() && energy == world.energy();
    for (size_t body = 0; unchanged && body < before.size(); ++body) {
        unchanged = before[body].q == after[body].q && before[body].v == after[body].v;
    }
    require(unchanged, "Rejected common contact trial changed committed body state");
    require(observations == committedObservations(world),
            "Rejected common contact trial changed committed step observations");
}

void releaseRejection() {
    using namespace reduced_planar;
    ContactWorld world(support_release_fixture::definition(), {}, true, true, true,
                       SupportDiagnostic::None, SupportOnset::Exponential);
    const auto before = world.bodies();
    const auto energy = world.energy();
    const auto observations = committedObservations(world);
    try {
        world.step(dt);
    } catch (const SupportReactionRejection& rejection) {
        requireUnchanged(world, before, energy, observations);
        const auto root = support_release_fixture::analyticReleaseTime();
        const double left = rejection.certifiedThroughSeconds;
        const double right = rejection.witnessBySeconds;
        require(rejection.certificate.status == validated_flow::Sign::Tensile &&
                    rejection.certificate.witnessUpper < 0 && rejection.certificate.witnessRow < 2 &&
                    rejection.certificate.witnessRateUpper < 0 &&
                    0 < left && left <= root && root <= right && right < dt && right - left <= 1e-6,
                "Rejected fixed-face trial did not bracket the analytic loss of support");
        const auto& zero = rejection.witnessZeroSeconds;
        require(zero && left <= zero->lower && zero->lower <= root && root <= zero->upper &&
                    zero->upper <= right && zero->upper - zero->lower <= 1e-12 &&
                    rejection.certificate.otherRowLower <= 0,
                "Refined witness bracket lost the analytic zero or misstated the other corner");
        std::printf("common_contact_release_rejected installedUnchanged=1 certifiedThroughSeconds=%.17g "
                    "witnessBySeconds=%.17g analyticSeconds=%.17g reason=%s\n",
                    left, right, root, rejection.what());
        return;
    }
    throw std::runtime_error("Expected the fixed-face trial to reject release without commit");
}

void releaseTrace() {
    using namespace reduced_planar;
    ContactWorld world(support_release_fixture::definition(), {}, true, true, true,
                       SupportDiagnostic::ExponentialRelease, SupportOnset::Exponential);
    const auto before = world.bodies();
    const auto energy = world.energy();
    const auto observations = committedObservations(world);
    try {
        world.step(dt);
    } catch (const SupportReleaseTrace& trial) {
        requireUnchanged(world, before, energy, observations);
        require(trial.endpoint.size() == before.size(), "Release trace returned the wrong body count");
        const double lead = support_release_fixture::analyticReleaseTime() - trial.handoffTime;
        // Values from the independent closed-form support_release_oracle_probe.
        // This is comparison with exact release, not a tolerance for accepting
        // the early release. Check that its positive residual load is visible.
        constexpr std::array<implicit_planar::Vec, 2> expectedPosition{{
            {9.0102956919379563e-05, 0, 0}, {0.014803020667158117, 0, 0}}};
        constexpr std::array<implicit_planar::Vec, 2> expectedSpeed{{
            {0.031241101529159931, 0, 0}, {0.73421304081348893, 0, 0}}};
        constexpr double expectedImpulse = 0.032120809009315465;
        double positionError = 0;
        double speedError = 0;
        for (size_t body = 0; body < trial.endpoint.size(); ++body) {
            for (size_t axis = 0; axis < 3; ++axis) {
                const double position = std::abs(trial.endpoint[body].q[axis] - expectedPosition[body][axis]);
                const double speed = std::abs(trial.endpoint[body].v[axis] - expectedSpeed[body][axis]);
                require(std::isfinite(position) && std::isfinite(speed), "Nonfinite release endpoint");
                positionError = std::max(positionError, position);
                speedError = std::max(speedError, speed);
            }
        }
        const double impulseError = std::abs(trial.normalImpulse - expectedImpulse);
        const auto definition = support_release_fixture::definition();
        const double frequency = std::sqrt(definition.stiffness);
        const double phase = frequency * trial.handoffTime;
        // On the supported analytic path the spring length is the moving
        // body's height. With no contact reaction, g + K*s points inward here.
        const double expectedAcceleration = definition.gravity * (2 - std::cos(phase)) +
                                            frequency * definition.bodies[1].v[0] * std::sin(phase);
        for (double acceleration : trial.freeCornerAccelerations) {
            require(acceleration < 0 && std::abs(acceleration - expectedAcceleration) <= 1e-10,
                    "Premature release did not expose the inward free corner acceleration");
        }
        std::printf("common_contact_release_inward freeCornerAccelerationMps2=%.17g,%.17g analyticMps2=%.17g\n",
                    trial.freeCornerAccelerations[0], trial.freeCornerAccelerations[1], expectedAcceleration);
        std::printf("common_contact_release_trace installedUnchanged=1 leadSeconds=%.17g "
                    "maxPositionErrorM=%.17g maxSpeedErrorMps=%.17g impulseErrorNs=%.17g "
                    "workDefectJ=%.17g linearDefectNs=%.17g angularDefect=%.17g "
                    "residual=%.17g updates=%d freePathCells=%zu\n",
                    lead, positionError, speedError, impulseError, trial.workDefect, trial.linearDefect,
                    trial.angularDefect, trial.residual, trial.updates, trial.freePathCells);
        require(lead > 0 && lead <= 1e-6 && trial.handoffNormals[0] > 0 && trial.handoffNormals[1] > 0 &&
                    positionError <= 1e-10 && speedError <= 1e-8 && impulseError <= 1e-8 &&
                    std::abs(trial.workDefect) <= 1e-6 && trial.linearDefect <= 1e-8 &&
                    std::abs(trial.angularDefect) <= 1e-8 && trial.residual <= 1e-8 &&
                    trial.updates > 0 && trial.updates <= 20 && trial.freePathCells > 0,
                "Detached early release diagnostic failed its original physics or analytic checks");
        return;
    }
    throw std::runtime_error("Expected a detached release trace; the diagnostic must never commit");
}

double physicalEnergy(const implicit_planar::World& definition,
                      const std::vector<implicit_planar::Body>& bodies,
                      const std::vector<director_planar::Prismatic>& joints) {
    auto observed = definition;
    observed.bodies = bodies;
    double value = observed.energy();
    for (const auto& joint : joints) {
        const auto& parent = bodies[joint.parent];
        const auto& child = bodies[joint.child];
        const auto offset = reduced_planar::rotate(
            reduced_planar::Pair<double>{child.q[0] - parent.q[0], child.q[1] - parent.q[1]},
            -parent.q[2]);
        const double coordinate = joint.axis[0] * (offset[0] - joint.offset[0]) +
                                  joint.axis[1] * (offset[1] - joint.offset[1]);
        value += .5 * joint.stiffness * coordinate * coordinate;
    }
    return value;
}

void run(const std::string& mode, bool event, bool lineIntegral, bool supportChart,
         reduced_planar::SupportDiagnostic diagnostic) {
    auto definition = root_cause::makePulseWorld(root_cause::Scheme::Backward);
    std::vector<director_planar::Prismatic> joints;
    if (mode == "static") {
        definition = root_cause::makeStaticWorld(root_cause::Scheme::Backward);
    } else if (mode == "freefall" || mode == "inelastic-impact" || mode == "initial-impact") {
        definition.bodies = {{50, 1. / 3, {.1, 0, 0}, {-1, 0, 0}}};
        if (mode == "initial-impact") {
            definition.bodies[0].q[0] = 0;
        }
        definition.captures.clear();
        definition.supportBody = 0;
        definition.support = mode != "freefall";
        definition.gravity = -9.81;
    } else if (mode == "loaded" || mode == "supported" || mode == "loaded-impact") {
        definition.support = true;
        definition.gravity = -9.81;
        definition.bodies[4].v = {};
        if (mode == "loaded-impact") {
            // Preserve the original finite-capture topology, K/C and masses;
            // translate the full assembly into free flight with one common
            // downward velocity, rather than selecting favorable link poses.
            for (auto& body : definition.bodies) {
                body.q[0] += .1;
                body.v[0] = -1;
            }
        }
        if (mode == "supported") {
            definition.captures.push_back({0, 4, {0, 0}, {0, 0}});
        }
    } else if (mode == "suspension") {
        definition.support = false;
        definition.gravity = -9.81;
        definition.bodies = {{1000, 200, {}, {0, 0, .2}},
                             {100, 10, {0, -.7, 0}, {.02, 0, .2}},
                             {100, 10, {0, .7, 0}, {-.28, 0, .2}}};
        definition.captures.clear();
        joints = {{0, 1, {1, 0}, {0, -.7}, 400000, 25000},
                  {0, 2, {1, 0}, {0, .7}, 400000, 25000}};
    } else {
        require(mode == "world", "Unknown reduced contact probe mode");
    }
    reduced_planar::ContactWorld world(definition, joints, event, lineIntegral, supportChart, diagnostic);
    const double initialEnergy = world.energy();
    double maximumEnergyError = 0;
    double maximumGain = 0;
    double maximumWork = 0;
    double maximumAngular = 0;
    double maximumGap = 0;
    double maximumPenetration = 0;
    double maximumResidual = 0;
    double support = 0;
    size_t maximumPathCells = 0;
    int maximumUpdates = 0;
    const int steps = mode == "inelastic-impact" || mode == "loaded-impact" ? 5
                        : mode == "initial-impact" ? 1 : 60;
    for (int step = 0; step < steps; ++step) {
        const auto before = world.bodies();
        const double beforeEnergy = world.energy();
        const auto beforeObservations = committedObservations(world);
        try {
            world.step(dt);
        } catch (const std::exception& error) {
            requireUnchanged(world, before, beforeEnergy, beforeObservations);
            std::printf("common_contact_rejected mode=%s step=%d installedUnchanged=1 reason=%s\n",
                        mode.c_str(), step + 1, error.what());
            throw;
        }
        const auto bodies = world.bodies();
        maximumEnergyError = std::max(maximumEnergyError,
            std::abs(physicalEnergy(definition, bodies, joints) - world.energy()));
        maximumGain = std::max({maximumGain, world.energy() - initialEnergy,
                                world.energy() - beforeEnergy});
        maximumWork = std::max(maximumWork, world.workError);
        maximumAngular = std::max(maximumAngular, world.angularError);
        maximumResidual = std::max(maximumResidual, world.residual);
        maximumUpdates = std::max(maximumUpdates, world.updates);
        support += world.normalImpulse;
        maximumPathCells = std::max(maximumPathCells, world.pathAuditCells);
        if (world.lastEventFraction != 0 || world.lastImpactWork != 0) {
            std::printf("common_contact_event step=%d fraction=%.17g impactWorkJ=%.17g updates=%d\n",
                        step + 1, world.lastEventFraction, world.lastImpactWork, world.updates);
        }
        for (const auto& capture : definition.captures) {
            const auto a = implicit_planar::point(bodies[capture.a], capture.pa);
            const auto b = implicit_planar::point(bodies[capture.b], capture.pb);
            maximumGap = std::max(maximumGap, std::hypot(a.y - b.y, a.z - b.z));
        }
        if (definition.support) {
            for (int corner = 0; corner < 4; ++corner) {
                maximumPenetration = std::max(maximumPenetration, definition.floor -
                    implicit_planar::point(bodies[definition.supportBody], definition.corner(corner)).y);
            }
        }
    }
    const auto bodies = world.bodies();
    std::printf("common_contact mode=%s actualEnergyErrorJ=%.17g gainJ=%.17g workErrorJ=%.17g "
                "angularError=%.17g gapM=%.17g penetrationM=%.17g residual=%.17g updates=%d supportNs=%.17g\n",
                mode.c_str(), maximumEnergyError, maximumGain, maximumWork, maximumAngular,
                maximumGap, maximumPenetration, maximumResidual, maximumUpdates, support);
    if (event) {
        std::printf("common_contact_path maximumAuditCells=%zu\n", maximumPathCells);
    }
    require(maximumEnergyError <= 1e-6 && maximumGain <= 1 && maximumWork <= 1e-6 &&
                maximumAngular <= 1e-8 && maximumGap < .005 && maximumPenetration < .005 &&
                maximumResidual <= 1e-8 && maximumUpdates <= 20,
            "Common canonical contact original physical/work/geometry gate failed");
    if (mode == "static") {
        const double gap = std::abs(bodies[1].q[0] - bodies[0].q[0] -
                                    1000 * 9.81 / definition.stiffness);
        const double load = std::abs(world.normalImpulse - 1050 * 9.81 * dt);
        std::printf("common_contact_static gapErrorM=%.17g supportErrorNs=%.17g\n", gap, load);
        require(gap <= 1e-12 && load <= 1e-7, "Original common contact static startup gate failed");
    } else if (mode == "freefall") {
        const double time = steps * dt;
        const double position = std::abs(bodies[0].q[0] - (.1 - time - .5 * 9.81 * time * time));
        const double velocity = std::abs(bodies[0].v[0] - (-1 - 9.81 * time));
        std::printf("common_contact_freefall positionErrorM=%.17g velocityErrorMps=%.17g\n",
                    position, velocity);
        require(position <= 1e-12 && velocity <= 1e-12, "Exact gravity freeflight failed");
    } else if (mode == "inelastic-impact" || mode == "initial-impact") {
        std::printf("common_contact_inelastic positionErrorM=%.17g velocityErrorMps=%.17g\n",
                    std::abs(bodies[0].q[0]), std::abs(bodies[0].v[0]));
        require(std::abs(bodies[0].q[0]) < .005 && std::abs(bodies[0].v[0]) <= 1e-8,
                "Original rigid zero-restitution impact boundary/velocity failed");
    } else if (mode == "loaded" || mode == "supported") {
        require(support > 1000, "Original common loaded support gate failed");
    }
}

} // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string(argv[1]) == "release-rejection") {
            releaseRejection();
            return 0;
        }
        if (argc == 2 && std::string(argv[1]) == "release-trace") {
            releaseTrace();
            return 0;
        }
        const std::string method = argc > 2 ? argv[2] : "predictive";
        using reduced_planar::SupportDiagnostic;
        auto diagnostic = SupportDiagnostic::None;
        if (method == "support-prefix") {
            diagnostic = SupportDiagnostic::Prefix;
        } else if (method == "support-exponential") {
            diagnostic = SupportDiagnostic::ExponentialContinuation;
        }
        const bool support = method == "support-chart" || diagnostic != SupportDiagnostic::None;
        run(argc > 1 ? argv[1] : "static", method != "predictive",
            method == "line-integral" || support, support, diagnostic);
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
