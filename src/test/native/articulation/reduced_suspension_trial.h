// Adapts the reduced-coordinate trial to the existing native suspension
// installation/audit boundary. No solved velocity or position is projected.
#pragma once

#include "director_planar.h"
#include "reduced_prismatic.h"

class ReducedSuspensionTrial {
    reduced_prismatic::World integrator;
    std::vector<director_planar::Prismatic> joints;
    double previousAngularMomentum;

public:
    implicit_planar::World model;
    double suspensionCoordinateError = 0;
    double transverseConstraintError = 0;
    double directorError = 0;
    double workError = 0;
    double angularError = 0;

    ReducedSuspensionTrial(implicit_planar::World definition,
                           director_planar::ContactRule contactRule,
                           std::vector<director_planar::Prismatic> authoredJoints)
        : integrator(definition, authoredJoints), joints(std::move(authoredJoints)),
          previousAngularMomentum(angularMomentum(definition.bodies)),
          model(std::move(definition)) {
        if (contactRule != director_planar::ContactRule::StageVelocity) {
            throw std::invalid_argument("Reduced suspension trial has no contact implementation");
        }
    }

    void step(double dt) {
        integrator.step(dt);
        model.bodies = integrator.bodies();
        workError = integrator.workError;
        const double nextAngularMomentum = angularMomentum(model.bodies);
        angularError = std::abs(nextAngularMomentum - previousAngularMomentum);
        previousAngularMomentum = nextAngularMomentum;
        transverseConstraintError = 0;
        for (const auto& joint : joints) {
            const auto& a = model.bodies[joint.parent];
            const auto& b = model.bodies[joint.child];
            const auto parent = rotateToParent({b.q[0] - a.q[0], b.q[1] - a.q[1]}, a.q[2]);
            const double transverse = -joint.axis[1] * (parent[0] - joint.offset[0]) +
                                       joint.axis[0] * (parent[1] - joint.offset[1]);
            transverseConstraintError = std::max(transverseConstraintError, std::abs(transverse));
        }
    }

    std::vector<director_planar::State> states() const {
        std::vector<director_planar::State> result;
        for (const auto& body : model.bodies) {
            result.push_back({body.q[0], body.q[1], std::cos(body.q[2]), std::sin(body.q[2]),
                              body.v[0], body.v[1], body.v[2]});
        }
        return result;
    }

    double energy() const {
        return integrator.energy();
    }

private:
    static double angularMomentum(const std::vector<implicit_planar::Body>& bodies) {
        double result = 0;
        for (const auto& body : bodies) {
            result += body.inertia * body.v[2] +
                      body.mass * (body.q[0] * body.v[1] - body.q[1] * body.v[0]);
        }
        return result;
    }

    static reduced_prismatic::Pair rotateToParent(const reduced_prismatic::Pair& value, double angle) {
        return reduced_prismatic::rotate(value, -angle);
    }
};
