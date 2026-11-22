#pragma once

#include "implicit_planar.h"

namespace support_release_fixture {

// Independent small-scale control for the sign-change event. It does not
// replace the authored Kelvin-Voigt vehicle or the original loaded impact.
inline implicit_planar::World definition() {
    implicit_planar::World world;
    world.support = true;
    world.supportBody = 0;
    world.halfExtent = .125;
    world.floor = -.125;
    world.gravity = -8;
    world.stiffness = 1024;
    world.damping = 0;
    world.bodies = {{1, 1, {}, {}}, {1, 1, {}, {1, 0, 0}}};
    world.captures = {{0, 1, {0, 0}, {0, 0}}};
    return world;
}

inline double analyticReleaseTime() {
    // The free endpoint has q'' = -8 - 1024*q and starts at q=0, q'=1.
    // A supported plate needs tension once q rises above 8/1024.
    return (std::asin(2 / std::sqrt(17.)) - std::atan(.25)) / 32;
}

} // namespace support_release_fixture
