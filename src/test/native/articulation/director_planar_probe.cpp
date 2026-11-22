// Original planar scenes observed independently through raw directors.
// Does not install Bullet state or establish constrained/3D applicability.
#include "director_planar.h"
#include "root_cause_scenarios.h"

#include <cstdio>
#include <string>

namespace {

constexpr double dt = root_cause::timeStepSeconds;

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void staticStartup(director_planar::ContactRule rule) {
    director_planar::World world(root_cause::makeStaticWorld(root_cause::Scheme::Backward), rule);
    double maximumWork = 0;
    double maximumContactWork = 0;
    double maximumDirector = 0;
    double maximumPlateSpeed = 0;
    for (int step = 0; step < 60; ++step) {
        world.step(dt);
        maximumWork = std::max(maximumWork, world.workError);
        maximumContactWork = std::max(maximumContactWork, std::abs(world.contactWork));
        maximumDirector = std::max(maximumDirector, world.directorError);
        maximumPlateSpeed = std::max(maximumPlateSpeed, std::abs(world.states()[1][4]));
    }
    const auto& states = world.states();
    const double gapError = std::abs(states[1][0] - states[0][0] -
                                     1000 * 9.81 / world.model.stiffness);
    const double supportError = std::abs(world.normalImpulse - 1050 * 9.81 * dt);
    std::printf("director_static stages=%d gapErrorM=%.17g supportErrorNs=%.17g "
                "workErrorJ=%.17g contactWorkJ=%.17g directorError=%.17g plateSpeedMps=%.17g\n",
                director_planar::Tableau::stages, gapError, supportError,
                maximumWork, maximumContactWork, maximumDirector, maximumPlateSpeed);
    require(gapError <= 1e-12 && supportError <= 1e-7 && maximumWork <= 1e-6,
            "Director original uncompressed static gate failed");
}

std::array<double, 3> momentum(const director_planar::World& world) {
    std::array<double, 3> result{};
    for (size_t body = 0; body < world.states().size(); ++body) {
        const auto& value = world.states()[body];
        const auto& material = world.model.bodies[body];
        result[0] += material.mass * value[4];
        result[1] += material.mass * value[5];
        result[2] += material.inertia * value[6] +
                     material.mass * (value[0] * value[5] - value[1] * value[4]);
    }
    return result;
}

void originalWorld(bool loaded, bool baseCapture, director_planar::ContactRule rule) {
    auto definition = root_cause::makePulseWorld(root_cause::Scheme::Backward);
    definition.support = loaded;
    definition.gravity = loaded ? -9.81 : 0;
    if (loaded) {
        definition.bodies[4].v = {};
    }
    if (baseCapture) {
        definition.captures.push_back({0, 4, {0, 0}, {0, 0}});
    }
    director_planar::World world(definition, rule);
    const double initialEnergy = world.energy();
    const auto initialMomentum = momentum(world);
    double maximumGap = 0;
    double maximumPenetration = 0;
    double maximumGain = 0;
    double maximumStepGain = 0;
    double maximumWork = 0;
    double maximumContactWork = 0;
    double maximumDampingWork = 0;
    double maximumDirector = 0;
    double maximumLinear = 0;
    double totalAngularDefect = 0;
    double maximumResidual = 0;
    double totalSupport = 0;
    int maximumUpdates = 0;
    for (int step = 0; step < 60; ++step) {
        const double before = world.energy();
        try {
            world.step(dt);
        } catch (const std::exception& error) {
            std::printf("director_rejected step=%d residual=%.17g updates=%d reason=%s\n",
                        step + 1, world.residual, world.updates, error.what());
            throw;
        }
        maximumGain = std::max(maximumGain, world.energy() - initialEnergy);
        maximumStepGain = std::max(maximumStepGain, world.energy() - before);
        maximumWork = std::max(maximumWork, world.workError);
        maximumContactWork = std::max(maximumContactWork, world.contactWork);
        maximumDampingWork = std::max(maximumDampingWork, world.dampingWork);
        maximumDirector = std::max(maximumDirector, world.directorError);
        maximumResidual = std::max(maximumResidual, world.residual);
        maximumUpdates = std::max(maximumUpdates, world.updates);
        totalAngularDefect += world.angularError;
        totalSupport += world.normalImpulse;
        for (const auto& capture : definition.captures) {
            const auto a = director_planar::attachment(world.states()[capture.a], capture.pa);
            const auto b = director_planar::attachment(world.states()[capture.b], capture.pb);
            maximumGap = std::max(maximumGap, std::hypot(a.y - b.y, a.z - b.z));
        }
        if (loaded) {
            for (int corner = 0; corner < 4; ++corner) {
                const auto point = director_planar::attachment(world.states()[4], definition.corner(corner));
                maximumPenetration = std::max(maximumPenetration, definition.floor - point.y);
            }
        } else {
            const auto now = momentum(world);
            maximumLinear = std::max(maximumLinear,
                                     std::hypot(now[0] - initialMomentum[0], now[1] - initialMomentum[1]));
        }
    }
    std::printf("director_world loaded=%d baseCapture=%d stages=%d gapM=%.17g "
                "penetrationM=%.17g gainJ=%.17g stepGainJ=%.17g workErrorJ=%.17g "
                "contactWorkJ=%.17g dampingWorkJ=%.17g directorError=%.17g "
                "angularDefect=%.17g linearErrorNs=%.17g residual=%.17g updates=%d supportNs=%.17g\n",
                int(loaded), int(baseCapture), director_planar::Tableau::stages,
                maximumGap, maximumPenetration, maximumGain, maximumStepGain, maximumWork,
                maximumContactWork, maximumDampingWork, maximumDirector, totalAngularDefect,
                maximumLinear, maximumResidual, maximumUpdates, totalSupport);
    require(maximumGap < .005 && maximumGain <= 1 && maximumStepGain <= 1 &&
                maximumResidual <= 1e-8 && (!loaded || (totalSupport > 1000 && maximumPenetration < .005)),
            "Director original physical gate failed");
    require(maximumWork <= 1e-6 && totalAngularDefect <= 1e-8 && maximumLinear <= 1e-8,
            "Director independent work or momentum gate failed");
}

void coefficientIdentities() {
    director_planar::GaussTableau table;
    double maximumMoment = 0;
    double maximumQuadratic = 0;
    for (int degree = 0; degree < 16; ++degree) {
        double moment = 0;
        for (int node = 0; node < table.stages; ++node) {
            moment += table.weights[node] * std::pow(table.nodes[node], degree);
        }
        maximumMoment = std::max(maximumMoment, std::abs(moment - 1. / (degree + 1)));
    }
    for (int row = 0; row < table.stages; ++row) {
        for (int column = 0; column < table.stages; ++column) {
            maximumQuadratic = std::max(maximumQuadratic,
                std::abs(table.weights[row] * table.coefficients[row][column] +
                         table.weights[column] * table.coefficients[column][row] -
                         table.weights[row] * table.weights[column]));
        }
    }
    std::printf("gauss_tableau momentError=%.17g quadraticIdentityError=%.17g\n",
                maximumMoment, maximumQuadratic);
    require(maximumMoment <= 1e-14 && maximumQuadratic <= 1e-14,
            "Gauss independent coefficient identities failed");
}

void dumpTableau() {
    const director_planar::Tableau table;
    std::printf("{\"nodes\":[");
    for (int index = 0; index < table.stages; ++index) {
        std::printf(index ? ",%.17g" : "%.17g", table.nodes[index]);
    }
    std::printf("],\"weights\":[");
    for (int index = 0; index < table.stages; ++index) {
        std::printf(index ? ",%.17g" : "%.17g", table.weights[index]);
    }
    std::printf("],\"coefficients\":[");
    for (int row = 0; row < table.stages; ++row) {
        std::printf(row ? ",[" : "[");
        for (int column = 0; column < table.stages; ++column) {
            std::printf(column ? ",%.17g" : "%.17g", table.coefficients[row][column]);
        }
        std::printf("]");
    }
    std::printf("]}\n");
}

void conservation() {
    implicit_planar::World definition;
    definition.support = false;
    definition.gravity = 0;
    definition.damping = 0;
    definition.bodies = {{100, 10, {0, -.7, 0}, {2.8, 0, 4}},
                         {150, 12, {0, .7, 0}, {-2.8, 0, 4}}};
    definition.captures = {{0, 1, {0, .7}, {0, -.7}}};
    director_planar::World world(definition);
    const double initialEnergy = world.energy();
    const auto initialMomentum = momentum(world);
    double maximumEnergy = 0;
    double maximumAngular = 0;
    double maximumLinear = 0;
    double maximumDirector = 0;
    for (int step = 0; step < 60; ++step) {
        world.step(dt);
        const auto now = momentum(world);
        maximumEnergy = std::max(maximumEnergy, std::abs(world.energy() - initialEnergy));
        maximumAngular = std::max(maximumAngular, std::abs(now[2] - initialMomentum[2]));
        maximumLinear = std::max(maximumLinear,
                                 std::hypot(now[0] - initialMomentum[0], now[1] - initialMomentum[1]));
        maximumDirector = std::max(maximumDirector, world.directorError);
    }
    implicit_planar::World dampingDefinition;
    dampingDefinition.support = false;
    dampingDefinition.gravity = 0;
    dampingDefinition.bodies = {{100, 10, {0, 0, 0}, {0, .01, 0}},
                                {150, 12, {.0001, 0, 0}, {0, -.02, 0}}};
    dampingDefinition.captures = {{0, 1, {0, 0}, {0, 0}}};
    director_planar::World damped(dampingDefinition);
    const double beforeAngular = momentum(damped)[2];
    damped.step(dt);
    const double angularChange = momentum(damped)[2] - beforeAngular;
    std::printf("director_conservation energyErrorJ=%.17g angularError=%.17g "
                "linearErrorNs=%.17g directorError=%.17g dampingAngularChange=%.17g "
                "dampingAngularDefect=%.17g dampingWorkJ=%.17g\n",
                maximumEnergy, maximumAngular, maximumLinear, maximumDirector,
                angularChange, damped.angularError, damped.dampingWork);
    require(maximumEnergy <= 1e-6 && maximumAngular <= 1e-8 && maximumLinear <= 1e-8 &&
                std::abs(angularChange) >= 1e-6 && damped.angularError <= 1e-8,
            "Director original conservation or damping-couple gate failed");
}

void fallingContact(director_planar::ContactRule rule, bool trace) {
    implicit_planar::World definition;
    definition.supportBody = 0;
    definition.bodies = {{50, 1. / 3, {.1, 0, 0}, {-1, 0, 0}}};
    director_planar::World world(definition, rule);
    const double initialEnergy = world.energy();
    double maximumGain = 0;
    double maximumPenetration = 0;
    double maximumContactWork = 0;
    for (int step = 0; step < 20; ++step) {
        const double before = world.energy();
        try {
            world.step(dt);
        } catch (const std::exception& error) {
            std::printf("director_fall_rejected step=%d residual=%.17g updates=%d\n",
                        step + 1, world.residual, world.updates);
            throw;
        }
        double penetration = 0;
        for (int corner = 0; corner < 4; ++corner) {
            const auto point = director_planar::attachment(world.states()[0], definition.corner(corner));
            penetration = std::max(penetration, definition.floor - point.y);
        }
        maximumGain = std::max(maximumGain, world.energy() - initialEnergy);
        maximumPenetration = std::max(maximumPenetration, penetration);
        maximumContactWork = std::max(maximumContactWork, world.contactWork);
        if (trace) {
            const auto& data = world.lastStep;
            std::printf("{\"step\":%d,\"before\":[", step + 1);
            for (int component = 0; component < 7; ++component) {
                std::printf(component ? ",%.17g" : "%.17g", data.before[0][component]);
            }
            std::printf("],\"rates\":[");
            for (int stage = 0; stage < director_planar::Tableau::stages; ++stage) {
                std::printf(stage ? ",[" : "[");
                for (int component = 0; component < 7; ++component) {
                    std::printf(component ? ",%.17g" : "%.17g", data.rates[stage][component]);
                }
                std::printf("]");
            }
            std::printf("]}\n");
        }
        std::printf("director_fall step=%d y=%.17g vY=%.17g normalImpulseNs=%.17g "
                    "penetrationM=%.17g stepGainJ=%.17g contactWorkJ=%.17g residual=%.17g\n",
                    step + 1, world.states()[0][0], world.states()[0][4], world.normalImpulse,
                    penetration, world.energy() - before, world.contactWork, world.residual);
    }
    require(maximumGain <= 1 && maximumPenetration < .005 && maximumContactWork <= 1e-6,
            "Director basic falling-contact energy or boundary failed");
}

void constrainedSuspension() {
    implicit_planar::World definition;
    definition.support = false;
    definition.gravity = 0;
    definition.bodies = {{1000, 200, {}, {0, 0, .2}},
                         {100, 10, {0, -.7, 0}, {.02, 0, .2}},
                         {100, 10, {0, .7, 0}, {-.28, 0, .2}}};
    // Rotating-frame sliding rates differ between the two wheels. This new
    // constrained fixture is independent of the original free-planar pulse.
    const std::vector<director_planar::Prismatic> joints = {
        {0, 1, {1, 0}, {0, -.7}, 400000, 25000},
        {0, 2, {1, 0}, {0, .7}, 400000, 25000}
    };
    director_planar::World world(definition, director_planar::ContactRule::StageVelocity, joints);
    const double initialEnergy = world.energy();
    const auto initialMomentum = momentum(world);
    double maximumWork = 0;
    double maximumAngular = 0;
    double maximumCoordinate = 0;
    double maximumTransverse = 0;
    double maximumRelativeAngle = 0;
    double independent = 0;
    double maximumGain = 0;
    for (int step = 0; step < 60; ++step) {
        world.step(dt);
        maximumWork = std::max(maximumWork, world.workError);
        maximumAngular = std::max(maximumAngular, std::abs(momentum(world)[2] - initialMomentum[2]));
        maximumCoordinate = std::max(maximumCoordinate, world.suspensionCoordinateError);
        maximumTransverse = std::max(maximumTransverse, world.transverseConstraintError);
        maximumGain = std::max(maximumGain, world.energy() - initialEnergy);
        for (const auto& joint : joints) {
            const auto& parent = world.states()[joint.parent];
            const auto& child = world.states()[joint.child];
            maximumRelativeAngle = std::max(maximumRelativeAngle,
                std::abs(parent[2] * child[3] - parent[3] * child[2]));
        }
        const auto a = director_planar::prismaticKinematics(world.states()[0], world.states()[1], joints[0]);
        const auto b = director_planar::prismaticKinematics(world.states()[0], world.states()[2], joints[1]);
        independent = std::max(independent, std::abs(a.coordinate - b.coordinate));
    }
    std::printf("director_suspension workErrorJ=%.17g angularError=%.17g coordinateErrorM=%.17g "
                "transverseErrorM=%.17g relativeAngleError=%.17g independentM=%.17g gainJ=%.17g\n",
                maximumWork, maximumAngular, maximumCoordinate, maximumTransverse,
                maximumRelativeAngle, independent, maximumGain);
    require(maximumWork <= 1e-6 && maximumAngular <= 1e-8 && maximumCoordinate <= 1e-12 &&
                maximumTransverse <= 1e-12 && maximumRelativeAngle <= 1e-12 && independent > 1e-5 &&
                maximumGain <= 1,
            "Director constrained suspension energy/geometry/momentum gate failed");
}

void inelasticImpact(director_planar::ContactRule rule) {
    implicit_planar::World definition;
    definition.supportBody = 0;
    definition.bodies = {{50, 1. / 3, {.1, 0, 0}, {-1, 0, 0}}};
    director_planar::World world(definition, rule);
    // Independent exact free-flight root with a rigid, zero-restitution plane.
    // After the first impact, this unsupported block rests at y=0, vY=0.
    const double impactTime = (-1 + std::sqrt(1 + 2 * 9.81 * .1)) / 9.81;
    for (int step = 0; step < 5; ++step) {
        world.step(dt);
    }
    const double positionError = std::abs(world.states()[0][0]);
    const double velocityError = std::abs(world.states()[0][4]);
    std::printf("director_inelastic_impact exactImpactTimeS=%.17g positionErrorM=%.17g "
                "velocityErrorMps=%.17g normalImpulseNs=%.17g\n",
                impactTime, positionError, velocityError, world.normalImpulse);
    require(positionError < .005 && velocityError <= 1e-8,
            "Director rigid zero-restitution impact boundary/velocity failed");
}

} // namespace

int main(int argc, char** argv) {
    try {
        const std::string mode = argc > 1 ? argv[1] : "tableau";
        const std::string contact = argc > 2 ? argv[2] : "stage-position";
        const auto rule = contact == "step-displacement"
                              ? director_planar::ContactRule::StepDisplacement
                              : contact == "stage-velocity" ? director_planar::ContactRule::StageVelocity
                                                            : director_planar::ContactRule::StagePosition;
        if (mode == "tableau") {
            coefficientIdentities();
        } else if (mode == "dump-tableau") {
            dumpTableau();
        } else if (mode == "static") {
            staticStartup(rule);
        } else if (mode == "conservation") {
            conservation();
        } else if (mode == "suspension") {
            constrainedSuspension();
        } else if (mode == "inelastic-impact") {
            inelasticImpact(rule);
        } else if (mode == "fall" || mode == "fall-trace") {
            fallingContact(rule, mode == "fall-trace");
        } else if (mode == "world" || mode == "loaded" || mode == "supported") {
            originalWorld(mode != "world", mode == "supported", rule);
        } else {
            throw std::invalid_argument("Unknown director diagnostic mode");
        }
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
