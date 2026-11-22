// One canonical forest trial for native sliders, ordinary material bodies and
// finite captures. The adapter installs the same jointly solved state once.
#pragma once

#include "director_planar.h"
#include "reduced_planar.h"

class CommonSuspensionTrial {
    reduced_planar::World integrator;
    std::vector<director_planar::Prismatic> joints;

public:
    implicit_planar::World model;
    double suspensionCoordinateError = 0;
    double transverseConstraintError = 0;
    double directorError = 0;
    double workError = 0;
    double angularError = 0;
    std::vector<std::array<double, 2>> captureImpulses;

    CommonSuspensionTrial(implicit_planar::World definition,
                          director_planar::ContactRule contact,
                          std::vector<director_planar::Prismatic> authoredJoints)
        : integrator(definition, authoredJoints), joints(std::move(authoredJoints)),
          model(std::move(definition)) {
        if (contact != director_planar::ContactRule::StageVelocity) {
            throw std::invalid_argument("Common suspension trial has no contact adapter");
        }
    }

    std::vector<director_planar::State> states() const {
        std::vector<director_planar::State> values;
        for (const auto& body : model.bodies) {
            values.push_back({body.q[0], body.q[1], std::cos(body.q[2]), std::sin(body.q[2]),
                              body.v[0], body.v[1], body.v[2]});
        }
        return values;
    }

    void step(double dt) {
        integrator.step(dt);
        model.bodies = integrator.bodies();
        workError = integrator.workError;
        angularError = integrator.angularError;
        captureImpulses = integrator.captureImpulses;
        const auto actual = states();
        transverseConstraintError = 0;
        for (const auto& joint : joints) {
            const auto value = director_planar::prismaticKinematics(actual[joint.parent], actual[joint.child], joint);
            transverseConstraintError = std::max(transverseConstraintError, std::abs(value.transverseError));
        }
    }

    double energy() const {
        return integrator.energy();
    }
};
