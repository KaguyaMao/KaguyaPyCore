#include "floating_slider_phase.h"
#include <array>

using namespace material_surface;

namespace {
void near(double actual, double expected, double tolerance) {
    if (!(std::abs(actual - expected) <= tolerance)) {
        std::fprintf(stderr, "actual %.17g expected %.17g tolerance %.3g\n", actual, expected, tolerance);
        throw std::domain_error("Floating slider phase disagrees with independent planar reference");
    }
}

// Whole-scene rigid motion must preserve impulses, event times and local rates.
void replay(int sign, const btTransform& frame) {
    const btVector3 inertia(1, 1, 1);
    const btVector3 zero(0, 0, 0);
    const btVector3 up(0, 1, 0);
    const double dt = 1. / 60;
    btMultiBody tree(2, 1, inertia, false, false);
    std::vector<SliderCapture> captures;
    std::vector<SliderSpring> springs;
    for (int i = 0; i < 2; ++i) {
        const double offset = i == 0 ? -1 : 1;
        tree.setupPrismatic(i, 2 + i, inertia, -1, btQuaternion::getIdentity(), up,
                            btVector3(offset, 0, 0), zero, true);
        captures.push_back({i, zero, frame * btVector3(offset, .125, 0), 600, 30, 5});
        springs.push_back({i, i == 0 ? -.03125 : -.0625, 300, 2, 50});
    }
    tree.finalizeMultiDof();
    tree.setBaseWorldTransform(frame * btTransform(btQuaternion::getIdentity(), btVector3(0, .125, 0)));
    tree.setLinearDamping(0);
    tree.setAngularDamping(0);
    btAlignedObjectArray<btQuaternion> rotations;
    btAlignedObjectArray<btVector3> origins;
    const auto normal = frame.getBasis() * up;
    double remaining = dt;
    int budget = 20;
    double rate = sign * 3.75;
    // Exact mean material Jacobian on each of the two mid-phase footprints.
    // Before entrance only the outer span is supported. After entrance,
    // half the footprint belongs to each span, of widths 1+q and 1-q.
    const double middle = 1 - 1. / 128;
    const double receiving = (1 + (middle + 1 - 1. / 64) / 2) / (1 + middle);
    const std::array<double, 2> rows{1. / 3, .5 * (receiving + .5)};
    for (int phase = 0; phase < 4; ++phase) {
        tree.forwardKinematics(rotations, origins);
        FloatingSliderPhase solver(tree, captures, springs, -10 * normal, normal, 60);
        std::optional<SlidingArrival> event;
        if (phase < 2) {
            event = SlidingArrival{sign / 64., rate, 2, -sign * .5 * double(.4f) * rows[phase]};
        }
        const auto step = solver.solve(remaining, budget, event);
        budget -= step.updates;
        remaining -= step.duration;
        step.state.apply(tree);
        rate = step.foldRate;
        if (phase == 1) {
            const auto stopImpulse = -2 * rate;
            near(dt - remaining, .008360101863718217, 1e-13);
            near(stopImpulse, -sign * 7.43962158509, 1e-11);
            --budget; // The inelastic stop consumes one instantaneous update.
            rate = 0;
        } else if (phase == 2) {
            near(step.normalImpulse, .627913154377, 1e-12);
            near(remaining, 0, 1e-16);
            std::printf("floating sign=%d first-step updates=%d\n", sign, 20 - budget);
            remaining = dt;
            budget = 20;
        } else if (phase == 3) {
            near(step.normalImpulse, 1.4857419131, 1e-11);
        }
    }
}
}

int main() {
    const btVector3 axis = btVector3(1, -2, 3).normalized();
    const btTransform rotated(btQuaternion(axis, .7), btVector3(12, -3, 7));
    for (int sign : {-1, 1}) {
        replay(sign, btTransform::getIdentity());
        replay(sign, rotated);
    }
}
