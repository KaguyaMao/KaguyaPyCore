// Frozen reproductions for the finite-step root-cause investigation.
// These unconstrained planar scenes do not model suspension or a variable belt.
#pragma once

#include "implicit_planar.h"

#include <array>
#include <stdexcept>

namespace root_cause {

using implicit_planar::World;

constexpr double timeStepSeconds = 1. / 60;
constexpr int traceStepCount = 60;
constexpr int newtonUpdateLimit = 20;
constexpr double finiteDifferenceVelocityIncrement = 1e-6;

enum class Scheme {
    Backward,
    Midpoint,
    Radial,
    EndpointDamping,
};

constexpr std::array<Scheme, 4> schemes = {
    Scheme::Backward,
    Scheme::Midpoint,
    Scheme::Radial,
    Scheme::EndpointDamping,
};

inline const char* schemeName(Scheme scheme) {
    switch (scheme) {
    case Scheme::Backward:
        return "backward";
    case Scheme::Midpoint:
        return "midpoint";
    case Scheme::Radial:
        return "radial";
    case Scheme::EndpointDamping:
        return "endpoint-damping";
    }

    throw std::invalid_argument("unknown root-cause diagnostic scheme");
}

inline World makeWorld(Scheme scheme) {
    World world;
    world.momentum = scheme != Scheme::Backward;
    world.radialDissipation = scheme == Scheme::Radial;
    world.endpointDamping = scheme == Scheme::EndpointDamping;
    return world;
}

inline World makePulseWorld(Scheme scheme) {
    auto world = makeWorld(scheme);
    world.support = false;
    world.gravity = 0;

    // Preserve the original body's order, masses (kg), planar inertias (kg m^2),
    // positions (m, m, rad) and capture topology. Body 0 is disconnected.
    world.bodies = {
        {1000, 200, {}},
        {100, 10, {0, -.7, 0}},
        {100, 10, {0, .7, 0}},
        {200, 20, {}},
        {50, 1. / 3, {}},
    };
    world.captures = {
        {1, 2, {0, .7}, {0, -.7}},
        {1, 3, {0, .7}, {0, 0}},
        {2, 4, {0, -.7}, {0, 0}},
    };

    // The original 1.5/-0.7 Ns pulse is applied only to the 50 kg body.
    world.bodies[4].v = {1.5 / 50, -.7 / 50, 0};
    return world;
}

inline World makeStaticWorld(Scheme scheme) {
    auto world = makeWorld(scheme);
    world.supportBody = 1;
    world.bodies = {
        {1000, 200, {}},
        {50, 1. / 3, {}},
    };
    world.captures = {{0, 1, {0, 0}, {0, 0}}};
    return world;
}

inline World makeRadialLimitWorld() {
    auto world = makeWorld(Scheme::Radial);
    world.support = false;
    world.gravity = 0;
    world.bodies = {
        {1000, 200, {}, {1, 0, 0}},
        {50, 1. / 3, {}, {0, 0, 0}},
    };
    return world;
}

inline World makeContactWorld() {
    auto world = makeWorld(Scheme::Midpoint);
    world.supportBody = 0;
    world.bodies = {{50, 1. / 3, {}, {.01, 0, 0}}};
    return world;
}

} // namespace root_cause
