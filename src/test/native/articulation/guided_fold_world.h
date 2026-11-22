#pragma once

#include "../../../main/native/articulation/material_world_step.h"

namespace material_surface {
// Test adapter retains the accepted state for independent geometry audits.
class GuidedFoldWorld final : public btMultiBodyDynamicsWorld {
public:
    using btMultiBodyDynamicsWorld::btMultiBodyDynamicsWorld;
    using Binding = GuidedFoldTransaction::Binding;
    std::optional<Binding> binding;
    std::optional<GuidedFoldStep> accepted;
    size_t installations = 0;

    int stepSimulation(btScalar dt, int substeps, btScalar fixed) override {
        if (!binding) {
            auto ordinary = [&] { return btMultiBodyDynamicsWorld::stepSimulation(dt, substeps, fixed); };
            return substeps == 0 ? stepMaterialWorld(*this, dt, ordinary) : ordinary();
        }
        if (substeps != 0) {
            throw std::domain_error("Prepared fold requires one variable-duration update");
        }
        GuidedFoldTransaction transaction(*this, *binding);
        accepted = transaction.tryAdvance(dt);
        if (!accepted) {
            throw std::domain_error("Explicit guided world has additional interacting participants");
        }
        ++installations;
        return 1;
    }
};
} // namespace material_surface
