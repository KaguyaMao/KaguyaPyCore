#pragma once

#include <unordered_set>

#include "guided_fold_step.h"
#include "guided_fold_clearance.h"
#include "guided_fold_geometry.h"
#include "guided_fold_suspension.h"
#include "BulletDynamics/Dynamics/btActionInterface.h"

namespace material_surface {
// Prepare the interval before kinematic transforms or contacts are changed.
// Bullet actions run after position integration and before the post-tick.
class GuidedFoldTransaction final : public btActionInterface {
public:
    struct Binding {
        btMultiBody& tree;
        btMultiBodyLinkCollider& left;
        btMultiBodyLinkCollider& right;
        SpanHull& first;
        SpanHull& second;
        btRigidBody& support;
        SweptPrismaticLimit& limit;
        std::optional<GuidedFoldGeometry> geometry;
    };

    GuidedFoldTransaction(btMultiBodyDynamicsWorld& source, Binding participants)
        : world(source), binding(participants), suspension(source, participants.tree), supports{&participants.support} {}

    std::optional<GuidedFoldStep> tryAdvance(btScalar dt) {
        if (!(dt > 0) || world.getNumConstraints() != 0) {
            throw std::domain_error("Guided fold requires the admitted contact and constraint participants");
        }
        if (!binding.geometry) {
            binding.geometry = guidedFoldGeometry(binding.left, binding.right, binding.limit, binding.support, dt);
        }
        if (!binding.geometry) {
            return std::nullopt;
        }
        if (!materialSupportAllowed(binding.left, binding.support) ||
            !materialSupportAllowed(binding.right, binding.support)) {
            return std::nullopt;
        }
        const bool attached = world.getNumMultiBodyConstraints() > 1;
        if ((!attached && world.getNumMultibodies() != 1) || !hasIndependentSurroundings(dt)) {
            return std::nullopt;
        }
        if (attached && !suspension.bind(binding.limit, binding.left, binding.right, supports,
                                         binding.geometry->normal, isolatedTerrain, binding.geometry->supportSpeed == 0)) {
            return std::nullopt;
        }
        loads.emplace_back(binding.tree);
        constraints.push_back(&binding.limit);
        suspension.addConstraints(constraints);
        suspension.addWheelLoads(loads);
        accepted = prepare(dt, attached);
        MaterialIslandStep island(binding.tree, supports, loads, constraints);
        world.addAction(this);
        try {
            const int steps = world.btMultiBodyDynamicsWorld::stepSimulation(dt, 0, dt);
            if (steps != 1 || !island.applied() || !installed) {
                throw std::logic_error("Prepared material island did not install exactly once");
            }
        } catch (...) {
            world.removeAction(this);
            throw;
        }
        world.removeAction(this);
        MaterialImpulseHistory::publish(binding.tree, stepHistory);
        return std::move(accepted);
    }

private:
    btMultiBodyDynamicsWorld& world;
    Binding binding;
    GuidedFoldSuspension suspension;
    GuidedFoldStep accepted{};
    std::vector<MaterialImpulse> stepHistory;
    std::vector<MaterialTreeLoad> loads;
    std::vector<btMultiBodyConstraint*> constraints;
    std::unordered_set<const btCollisionObject*> isolatedTerrain;
    std::vector<const btCollisionObject*> supports;
    std::vector<GuidedSupportRegion> supportRegions;
    std::vector<FoldArrival> intermediateArrivals;
    InstalledPhaseContacts installedContacts;
    bool installed = false;

    void debugDraw(btIDebugDraw*) override {}

    void updateAction(btCollisionWorld*, btScalar) override {
        auto& b = binding;
        const auto& tail = accepted.remainder;
        b.first.commitTransferredPair(world, b.second, supports);
        world.performDiscreteCollisionDetection();
        const auto lower = (accepted.impact ? accepted.impact->lowerImpulse : 0) + std::max(0., tail.stopImpulse);
        const auto upper = (accepted.impact ? accepted.impact->upperImpulse : 0) + std::max(0., -tail.stopImpulse);
        b.limit.internalSetAppliedImpulse(0, lower);
        b.limit.internalSetAppliedImpulse(1, upper);
        b.limit.recordMaterialArrival(accepted.stop ? accepted.stop->state.time : 0);
        suspension.publish();
        installedContacts.cover(b.left, supports);
        installedContacts.cover(b.right, supports);
        installedContacts.publish(world, b.tree, stepHistory);
        installed = true;
    }

    bool materialSupportAllowed(btMultiBodyLinkCollider& plate, btRigidBody& support) const {
        auto* dispatcher = world.getDispatcher();
        auto* plateProxy = plate.getBroadphaseHandle();
        auto* supportProxy = support.getBroadphaseHandle();
        return plateProxy && supportProxy &&
               dispatcher->needsCollision(&plate, &support) &&
               dispatcher->needsResponse(&plate, &support) &&
               world.getPairCache()->needsBroadphaseCollision(plateProxy, supportProxy);
    }

    void appendLoad(const btMultiBodyLinkCollider& plate, btMultiBody& candidate, const MaterialImpulse& load) {
        btAlignedObjectArray<btScalar> scalars;
        btAlignedObjectArray<btVector3> vectors;
        btAlignedObjectArray<btMatrix3x3> matrices;
        auto& impulse = loads.front().impulse;
        std::vector<btScalar> contribution(impulse.size());
        const auto mapping = ContactCollider::installedMap(plate).forTrial(candidate);
        mapping.fill(load.materialPoint, load.normalImpulse + load.frictionImpulse,
                     contribution.data(), scalars, vectors, matrices);
        for (size_t i = 0; i < contribution.size(); ++i) {
            impulse[i] += contribution[i];
        }
        stepHistory.push_back(load);
    }

    void appendPhaseLoads(const Binding& b, btMultiBody& candidate, btScalar coordinate, const ContactPhaseResult& phase) {
        candidate.setJointPos(b.limit.getLinkA(), coordinate);
        btAlignedObjectArray<btQuaternion> rotations;
        btAlignedObjectArray<btVector3> origins;
        candidate.forwardKinematics(rotations, origins);
        std::vector<MaterialImpulse> loads;
        for (const auto& witness : phase.witnesses) {
            witness.appendHistory(loads, &b.support);
        }
        for (const auto& load : loads) {
            appendLoad(load.carrier == b.left.m_link ? b.left : b.right, candidate, load);
        }
    }

    bool hasIndependentSurroundings(btScalar dt) {
        const auto& b = binding;
        const auto section = std::max(b.first.sectionRadius(), b.second.sectionRadius());
        const auto& geometry = *b.geometry;
        const auto displacement = (dt * geometry.supportSpeed) * geometry.axis;
        const auto swept = guidedSweep(geometry.start, geometry.end, section, b.support,
                                       geometry.supportPose, displacement);
        if (b.support.isStaticObject() && !b.support.isKinematicObject() &&
            world.getNumMultibodies() == 2) {
            for (int i = 0; i < world.getNumMultibodies(); ++i) {
                if (!world.getMultiBody(i)->hasFixedBase()) {
                    collectSupportRegions(swept, dt);
                    break;
                }
            }
        }
        return independentFreeBodies(world, b.left, b.right, supports, swept, dt, isolatedTerrain);
    }

    void collectSupportRegions(const btDbvtAabbMm& swept, btScalar dt) {
        const auto& b = binding;
        supportRegions.push_back(GuidedSupportRegion::measure(b.support, *b.geometry));
        for (int i = 0; i < world.getNumCollisionObjects(); ++i) {
            auto* terrain = btRigidBody::upcast(world.getCollisionObjectArray()[i]);
            if (!terrain || terrain == &b.support || !terrain->isStaticObject() || terrain->isKinematicObject()) {
                continue;
            }
            btVector3 low, high;
            terrain->getCollisionShape()->getAabb(terrain->getWorldTransform(), low, high);
            if (!Intersect(swept, btDbvtAabbMm::FromMM(low, high))) {
                continue;
            }
            const auto geometry = guidedFoldGeometry(b.left, b.right, b.limit, *terrain, dt, true);
            if (!geometry || !materialSupportAllowed(b.left, *terrain) || !materialSupportAllowed(b.right, *terrain)) {
                continue;
            }
            const auto region = GuidedSupportRegion::measure(*terrain, *geometry);
            constexpr double gapTolerance = 1e-12; // metres, common support plane roundoff
            if (std::abs(region.height - supportRegions.front().height) > gapTolerance ||
                std::any_of(supportRegions.begin(), supportRegions.end(), [&](const auto& other) {
                    return region.overlaps(other);
                })) {
                continue;
            }
            supports.push_back(terrain);
            supportRegions.push_back(region);
        }
    }

    GuidedFoldStep prepare(double dt, bool attached) {
        auto& b = binding;
        auto& tree = b.tree;
        const int joint = b.limit.getLinkA();
        const auto& geometry = *b.geometry;
        const auto& axis = geometry.axis;
        const auto velocity = geometry.supportSpeed * axis;
        const auto& up = geometry.normal;
        const auto gravity = world.getGravity();
        const auto supportForce = -(gravity.dot(up) + tree.getJointVel(0) / dt) *
                                  (tree.getLinkMass(0) + tree.getLinkMass(joint));
        const double lo = b.limit.getLowerBound();
        const double hi = b.limit.getUpperBound();
        if (!tree.hasFixedBase() || tree.getNumLinks() != 2 || joint != 1 ||
            !geometry.startsSupported(tree, gravity, dt) || !geometry.acceptsGravity(gravity, suspension.floatingTree() != nullptr) || supportForce <= 0 ||
            b.left.getFriction() != b.right.getFriction()) {
            throw std::domain_error("Unsupported guided strip geometry or motion");
        }
        const auto sample = [&](double time, double x, double v, double duration, int updates, bool approach) {
            const auto pose = geometry.supportAt(time);
            auto settings = world.getSolverInfo();
            settings.m_numIterations = updates;
            return evaluateFoldPhase(nullptr, tree, b.left, b.right, b.first, b.second, b.support, pose, velocity,
                    approach ? gravity : btVector3(0, 0, 0), settings, joint, lo, hi, x, v, duration,
                    false, approach, nullptr, !approach, std::nullopt, up);
        };
        const FoldMotion start{0, tree.getJointPos(joint), tree.getJointVel(joint)};
        const int budget = world.getSolverInfo().m_numIterations;
        const auto mass = tree.getLinkMass(joint);
        const auto axialGravityRate = suspension.floatingTree() ? dt * geometry.axialAcceleration(gravity) : 0.;
        stepHistory.clear();
        auto step = suspension.floatingTree() ? prepareFloating(start, lo, hi, dt, budget, supportForce) :
                    attached ? prepareSuspended(start, lo, hi, dt, budget)
                             : solveGuidedFold(start, lo, hi, geometry.lowEdge, geometry.highEdge,
                                     geometry.supportSpeed, mass, supportForce,
                                     b.left.getFriction() * b.support.getFriction(), dt, budget, sample);
        const double impact = step.impact ? step.impact->lowerImpulse - step.impact->upperImpulse : 0;
        if (std::abs(impact + step.remainder.stopImpulse) > b.limit.getMaxAppliedImpulse()) {
            throw std::domain_error("Guided fold exceeds stop impulse bound");
        }
        auto candidate = articulation::inertiaSnapshot(tree);
        auto& generalizedImpulse = loads.front().impulse;
        {
            for (const auto* arrival : {&step.entrance, &step.stop}) {
                if (*arrival) {
                    appendPhaseLoads(b, *candidate, (*arrival)->sampleCoordinate, (*arrival)->impulses);
                }
            }
            if (step.impact) {
                appendPhaseLoads(b, *candidate, step.stop->state.coordinate, *step.impact);
            }
            if (suspendedRemainder) {
                appendPhaseLoads(b, *candidate, suspendedRemainder->sampleCoordinate, suspendedRemainder->phase);
            }
            for (const auto& sample : step.remainder.samples) {
                const double midTime = (step.stop ? step.stop->state.time : 0) + sample.time;
                btCollisionObject ground;
                ground.setWorldTransform(geometry.supportAt(midTime));
                ground.setCollisionShape(b.support.getCollisionShape());
                candidate->setJointPos(joint, sample.coordinate);
                btAlignedObjectArray<btQuaternion> trialRotations;
                btAlignedObjectArray<btVector3> trialOrigins;
                candidate->forwardKinematics(trialRotations, trialOrigins);
                for (bool first : {true, false}) {
                    const auto& plate = first ? b.left : b.right;
                    const auto& hull = first ? b.first : b.second;
                    const auto& load = sample.loads[first ? 0 : 1];
                    if (load.normal == 0) {
                        continue;
                    }
                    const auto face = hull.faceAt(*candidate, ground, up);
                    if (!face || btFabs(geometry.coordinate(face->center) - load.witness) > 1e-12) {
                        throw std::domain_error("Remainder footprint does not match the applied load");
                    }
                    const auto frame = ContactCollider::installedMap(plate).frame(*candidate, btTransform::getIdentity());
                    appendLoad(plate, *candidate, {plate.m_link, frame.locate(face->center), face->center, face->center,
                            up, up * load.normal, axis * load.friction, 0, b.support.getFriction() * plate.getFriction(),
                            &b.support});
                }
            }
            // All pressure subregions act on the same vertical translation.
            // Its integrated normal row balances gravity over the full step.
            // Verify the independently summed point loads before factoring
            // their common response out of the pressure partition.
            const int vertical = 6 + tree.getLink(0).m_dofOffset;
            const double normalTotal = dt * supportForce;
            const double sumBound = attached ? 1e-12 :
                    (stepHistory.size() + 16) * std::numeric_limits<double>::epsilon() * normalTotal;
            if (btFabs(generalizedImpulse[vertical] - normalTotal) > sumBound) {
                if (std::getenv("FOLD_TRACE")) {
                    double sampleTotal = 0;
                    for (const auto& load : stepHistory) {
                        sampleTotal += load.normalImpulse.dot(up);
                    }
                    std::fprintf(stderr, "material normal points=%.17g applied=%.17g expected=%.17g bound=%.17g\n",
                                 sampleTotal, generalizedImpulse[vertical], normalTotal, sumBound);
                }
                throw std::domain_error("Distributed points disagree with the integrated normal row");
            }
            generalizedImpulse[vertical] = normalTotal;
            const int axial = 6 + tree.getLink(joint).m_dofOffset;
            auto& tail = step.remainder;
            double reaction = impact + tail.stopImpulse;
            const double initialRate = tree.getJointVel(joint);
            if (tail.stopImpulse != 0) {
                // The active limit enforces zero final momentum, using the
                // actual distributed impulse in the same generalized row.
                reaction = -mass * (initialRate + axialGravityRate) - generalizedImpulse[axial];
                const double holding = reaction - impact;
                if (holding * tail.stopImpulse < 0) {
                    throw std::domain_error("Integrated stop reaction has the wrong sign");
                }
                tail.stopImpulse = holding;
            } else if (step.impact && tail.rate == 0 && geometry.supportSpeed == 0) {
                // For a resting tail with no stop load, friction balances
                // any inward force. The remaining reaction is the impact.
                reaction = -mass * (initialRate + axialGravityRate) - generalizedImpulse[axial];
                if (reaction * impact <= 0 || std::abs(reaction - impact) > 1e-12) {
                    throw std::domain_error("Stationary support impact disagrees with stage momentum");
                }
                step.impact->lowerImpulse = std::max(0., reaction);
                step.impact->upperImpulse = std::max(0., -reaction);
            }
            if (std::abs(reaction) > b.limit.getMaxAppliedImpulse()) {
                throw std::domain_error("Guided fold exceeds stop impulse bound");
            }
            generalizedImpulse[axial] += reaction;
            double traveled = 0;
            FoldMotion prior{0, tree.getJointPos(joint), initialRate};
            const auto transportTo = [&](const FoldArrival& event) {
                const auto& end = event.state;
                traveled += (end.time - prior.time) * (prior.velocity + end.velocity) / 2;
                prior = end;
            };
            if (step.entrance) {
                transportTo(*step.entrance);
            }
            for (const auto& event : intermediateArrivals) {
                transportTo(event);
            }
            if (step.stop) {
                transportTo(*step.stop);
            }
            const double tailStart = step.impact ? step.impact->jointVelocity : prior.velocity;
            traveled += (dt - prior.time) * (tailStart + tail.rate) / 2;
            const auto meanRate = traveled / dt;
            loads.front().transportRate[axial] = meanRate;
            const double finalMomentumRate = initialRate + axialGravityRate + generalizedImpulse[axial] / mass;
            const double split = meanRate - finalMomentumRate;
            const double transportRate = finalMomentumRate + split;
            const double endRate = transportRate - split;
            const double end = tree.getJointPos(joint) + dt * transportRate;
            // Recheck the local event equations against the independently
            // assembled whole-step result before selecting its hull geometry.
            if (end < lo || end > hi || (tail.stopImpulse != 0 && (end != tail.coordinate || endRate != 0)) ||
                btFabs(end - tail.coordinate) > 1e-12 || btFabs(mass * (endRate - tail.rate)) > 1e-12) {
                throw std::domain_error("Whole-step transport failed the stage momentum or travel equations");
            }
            tail.coordinate = end;
            tail.rate = endRate;
            MaterialImpulseHistory::reserve(tree, stepHistory.size());
        }
        candidate->setJointPos(joint, step.remainder.coordinate);
        btAlignedObjectArray<btQuaternion> rotations;
        btAlignedObjectArray<btVector3> origins;
        candidate->forwardKinematics(rotations, origins);
        b.first.preflight(world, *candidate, supports);
        b.second.preflight(world, *candidate, supports);
        return step;
    }

    std::optional<SuspendedRemainder> suspendedRemainder;

    GuidedFoldStep prepareFloating(FoldMotion state, double lo, double hi, double dt, int budget, double weight) {
        const auto& b = binding;
        const auto& geometry = *b.geometry;
        auto* wheels = suspension.floatingTree();
        auto guide = articulation::inertiaSnapshot(b.tree);
        const auto mass = guide->getLinkMass(b.limit.getLinkA());
        const double axialForce = mass * geometry.axialAcceleration(world.getGravity());
        GuidedFoldStep result{};
        int remaining = budget;
        struct Footprint {
            const btMultiBodyLinkCollider* plate;
            const btRigidBody* support;
            Coordinates coordinate;
            btVector3 center;
            double measure;
            double friction;
        };
        struct PressureDistribution {
            std::vector<Footprint> patches;
            double measure = 0;
            double tractionIntegral = 0;

            void add(const Footprint& patch, double axialWeight) {
                patches.push_back(patch);
                measure += patch.measure;
                tractionIntegral += patch.measure * patch.friction * axialWeight;
            }

            double capacity(double normalImpulse) const {
                return normalImpulse * tractionIntegral / measure;
            }
        };
        struct ContactFootprints {
            PressureDistribution faces;
            PressureDistribution edges;

            // The guide has one normal translation. All clipped features
            // constrain that same coordinate. Integrate uniform pressure over
            // the faces when their area is positive, or over the lengths of
            // the support edges when only lines touch. Metres and square
            // metres enter separate integrals.
            const PressureDistribution& bearing() const {
                return faces.measure > 0 ? faces : edges;
            }
        };
        // Stationary support and monotone sliding give uniform slip sign
        // within each clipped feature. Its centroid integrates the affine
        // material Jacobian exactly.
        const auto footprintsAt = [&](double coordinate) {
            guide->setJointPos(b.limit.getLinkA(), coordinate);
            btAlignedObjectArray<btQuaternion> rotations;
            btAlignedObjectArray<btVector3> origins;
            guide->forwardKinematics(rotations, origins);
            ContactFootprints footprints;
            for (const auto& region : supportRegions) {
                for (bool first : {true, false}) {
                    const auto& plate = first ? b.left : b.right;
                    const auto& hull = first ? b.first : b.second;
                    btVector3 center;
                    double measure;
                    if (region.edge) {
                        const auto patch = hull.edgeAt(*guide, *region.edge, geometry.normal);
                        if (!patch) {
                            continue;
                        }
                        center = patch->center;
                        measure = patch->length;
                    } else {
                        const auto patch = hull.faceAt(*guide, region.body, geometry.normal);
                        if (!patch) {
                            continue;
                        }
                        center = patch->center;
                        measure = patch->area;
                    }
                    const auto mapping = ContactCollider::installedMap(plate).forTrial(*guide);
                    const auto frame = mapping.frame(*guide, btTransform::getIdentity());
                    const auto sample = frame.locate(center);
                    const auto friction = region.body.getFriction() * plate.getFriction();
                    auto& distribution = region.edge ? footprints.edges : footprints.faces;
                    distribution.add({&plate, &region.body, sample, center, measure, friction},
                                     first ? sample.fraction : 1 - sample.fraction);
                }
            }
            if (!(footprints.bearing().measure > 0)) {
                throw std::domain_error("Floating suspension requires a closed material footprint");
            }
            return footprints;
        };
        auto advance = [&](double target, bool sliding) {
            auto middle = (state.coordinate + target) / 2;
            auto footprints = footprintsAt(middle);
            const double direction = state.velocity < 0 ? -1 : 1;
            std::optional<SlidingArrival> arrival;
            if (sliding) {
                arrival = SlidingArrival{target - state.coordinate, state.velocity, mass,
                                         -direction * footprints.bearing().capacity(1), axialForce,
                                         [&](double distance) {
                                             return -direction * footprintsAt(state.coordinate + distance / 2).bearing().capacity(1);
                                         }};
            }
            AttachmentResult feedback;
            auto phase = wheels->advance(world.getGravity(), geometry.normal, weight, dt - state.time,
                                         remaining, arrival, feedback);
            remaining -= phase.updates;
            if (sliding && !phase.reachedArrival) {
                target = state.coordinate + phase.duration * (state.velocity + phase.foldRate) / 2;
                middle = (state.coordinate + target) / 2;
            }
            // The solver's detached footprint probes may have left the guide
            // at a different coordinate. Rebuild the installed witnesses at
            // the converged phase midpoint.
            if (sliding) {
                footprints = footprintsAt(middle);
            }
            suspension.recordFloating(feedback, geometry.normal, loads.front());
            double foldRate = phase.foldRate;
            double frictionFraction = sliding ? -direction : 0.;
            if (!sliding && axialForce != 0) {
                const double impulseToRest = -phase.duration * axialForce;
                const bool stopActive = (target == lo && impulseToRest > 0) ||
                                        (target == hi && impulseToRest < 0);
                const double capacity = footprints.bearing().capacity(phase.normalImpulse);
                if (stopActive) {
                    result.remainder.stopImpulse = impulseToRest;
                } else if (std::abs(impulseToRest) <= capacity) {
                    // A common utilization fraction keeps each actual
                    // footprint in its own static Coulomb disk.
                    frictionFraction = impulseToRest / capacity;
                } else {
                    frictionFraction = std::copysign(1., impulseToRest);
                    // The stop supplies no force into the free interval.
                    // Solve the signed slip impulse at the transported
                    // midpoint rather than retaining the collapsed hull.
                    const double drive = std::abs(impulseToRest);
                    double lowerRate = 0;
                    double upperRate = drive / mass;
                    double lowerResidual = capacity - drive;
                    double upperResidual = 0;
                    // At the no-friction rate the residual equals the
                    // capacity of the transported footprint. Evaluate it
                    // there before interpolating within the physical bracket.
                    double rate = upperRate;
                    bool converged = false;
                    while (remaining > 0) {
                        --remaining;
                        foldRate = -frictionFraction * rate;
                        target = state.coordinate + .5 * phase.duration * foldRate;
                        if (!(target > lo && target < hi)) {
                            throw std::domain_error("Sliding remainder reaches another travel bound");
                        }
                        middle = (state.coordinate + target) / 2;
                        footprints = footprintsAt(middle);
                        const double residual = mass * rate + footprints.bearing().capacity(phase.normalImpulse) - drive;
                        if (std::abs(residual) <= 1e-13) {
                            converged = true;
                            break;
                        }
                        if (residual > 0) {
                            upperRate = rate;
                            upperResidual = residual;
                        } else {
                            lowerRate = rate;
                            lowerResidual = residual;
                        }
                        rate = lowerRate - lowerResidual * (upperRate - lowerRate) /
                                           (upperResidual - lowerResidual);
                    }
                    if (!converged) {
                        throw std::domain_error("Sliding remainder did not close inside the shared update budget");
                    }
                }
            }
            const auto& bearing = footprints.bearing();
            for (const auto* distribution : {&footprints.faces, &footprints.edges}) {
                for (const auto& patch : distribution->patches) {
                    const auto normalLoad = distribution == &bearing ? phase.normalImpulse * patch.measure / bearing.measure : 0.;
                    const auto frictionLoad = frictionFraction * patch.friction * normalLoad;
                    appendLoad(*patch.plate, *guide, {patch.plate->m_link, patch.coordinate, patch.center, patch.center,
                                                    geometry.normal, geometry.normal * normalLoad,
                                                    geometry.axis * frictionLoad, 0, patch.friction, patch.support});
                }
            }
            const auto sampleTime = state.time + phase.duration / 2;
            const auto time = phase.duration == dt - state.time ? dt : state.time + phase.duration;
            if (sliding && std::abs(state.coordinate + phase.duration * (state.velocity + phase.foldRate) / 2 - target) > 1e-12) {
                throw std::domain_error("Floating material arrival failed travel balance");
            }
            state = {time, target, foldRate};
            return FoldArrival{state, {}, middle, sampleTime};
        };
        if (state.velocity != 0) {
            const auto boundary = state.velocity > 0 ? hi : lo;
            const bool increasing = state.velocity > 0;
            std::vector<double> edges;
            if (supportRegions.empty()) {
                edges.push_back(increasing ? geometry.lowEdge : geometry.highEdge);
            } else {
                for (const auto& region : supportRegions) {
                    edges.push_back(region.minAxial);
                    edges.push_back(region.maxAxial);
                }
                std::sort(edges.begin(), edges.end());
                if (!increasing) {
                    std::reverse(edges.begin(), edges.end());
                }
            }
            for (const double edge : edges) {
                if ((edge - state.coordinate) * state.velocity > 0 && (boundary - edge) * state.velocity > 0) {
                    auto event = advance(edge, true);
                    if (state.coordinate != edge) {
                        intermediateArrivals.push_back(std::move(event));
                        break;
                    }
                    if (!result.entrance) {
                        result.entrance = std::move(event);
                    } else {
                        intermediateArrivals.push_back(std::move(event));
                    }
                }
            }
            if (state.time < dt && boundary != state.coordinate) {
                auto arrival = advance(boundary, true);
                if (state.coordinate == boundary) {
                    result.stop = std::move(arrival);
                } else {
                    intermediateArrivals.push_back(std::move(arrival));
                }
            } else if (boundary == state.coordinate) {
                result.stop = FoldArrival{state, {}, state.coordinate, state.time};
            }
            if (result.stop && state.time < dt) {
                const double reaction = -mass * state.velocity;
                if (std::abs(reaction) > b.limit.getMaxAppliedImpulse()) {
                    throw std::domain_error("Guided fold exceeds stop impulse bound");
                }
                result.impact.emplace();
                result.impact->lowerImpulse = std::max(0., reaction);
                result.impact->upperImpulse = std::max(0., -reaction);
                state.velocity = 0;
                --remaining;
            }
        }
        if (state.time < dt) {
            advance(state.coordinate, false);
        }
        wheels->finish(loads.at(1), dt);
        result.remainder.coordinate = state.coordinate;
        result.remainder.rate = state.velocity;
        result.updates = budget - remaining;
        return result;
    }

    GuidedFoldStep prepareSuspended(const FoldMotion& start, double lower, double upper, double dt, int budget) {
        auto& b = binding;
        const auto& geometry = *b.geometry;
        const auto velocity = geometry.supportSpeed * geometry.axis;
        const int joint = b.limit.getLinkA();
        const auto mass = b.tree.getLinkMass(joint);
        const auto sample = [&](double time, double q, double rate, double seconds, int updates,
                                const AttachmentResult* initial, bool impact, std::optional<double> slidingRate) {
            const auto pose = geometry.supportAt(time);
            auto settings = world.getSolverInfo();
            settings.m_numIterations = updates;
            // Finite samples supply the free normal and capture response.
            // The remainder applies the stop by momentum complementarity.
            const auto travelLimit = impact ? PhaseTravelLimit::Solve : PhaseTravelLimit::Defer;
            return evaluateFoldPhase(&world, b.tree, b.left, b.right, b.first, b.second, b.support, pose, velocity,
                    world.getGravity(), settings, joint, lower, upper, q, rate, seconds,
                    false, !impact, initial, impact, slidingRate, geometry.normal, travelLimit, &isolatedTerrain);
        };
        GuidedFoldStep step{};
        double prior = 0;
        if (btFabs(start.velocity) > btFabs(geometry.supportSpeed)) {
            const double edge = start.velocity > 0 ? geometry.lowEdge : geometry.highEdge;
            auto phase = suspendedFoldToStop(start, lower, upper, edge, geometry.supportSpeed, mass, dt, budget, sample);
            step.entrance = std::move(phase.entrance);
            step.stop = std::move(phase.stop);
            step.updates = phase.updates;
            if (step.entrance) {
                prior = step.entrance->state.time;
                suspension.accumulate(step.entrance->impulses.attachments, prior, geometry.normal, loads);
            }
            suspension.accumulate(step.stop->impulses.attachments, step.stop->state.time - prior, geometry.normal, loads);
            if (!phase.afterArrival) {
                suspension.verifyMomentum(step.stop->impulses.attachments, dt, world.getGravity().dot(geometry.normal), loads);
                step.remainder.coordinate = step.stop->state.coordinate;
                step.remainder.rate = step.stop->state.velocity;
                return step;
            }
            step.impact = std::move(phase.afterArrival->impact);
            suspendedRemainder.emplace(std::move(phase.afterArrival->remainder));
            suspension.accumulate(step.impact->attachments, 0, geometry.normal, loads);
            prior = step.stop->state.time;
        } else {
            int remaining = budget;
            auto continued = [&](double time, double q, double rate, double seconds, int updates) {
                return sample(time, q, rate, seconds, updates, nullptr, false, std::nullopt);
            };
            suspendedRemainder.emplace(suspendedFoldRemainder(start, lower, upper, mass, dt, remaining, continued));
            step.updates = budget - remaining;
        }
        const auto& tail = *suspendedRemainder;
        suspension.accumulate(tail.phase.attachments, dt - prior, geometry.normal, loads);
        suspension.verifyMomentum(tail.phase.attachments, dt, world.getGravity().dot(geometry.normal), loads);
        step.remainder.coordinate = tail.state.coordinate;
        step.remainder.rate = tail.state.velocity;
        step.remainder.stopImpulse = tail.stopImpulse;
        return step;
    }
};
} // namespace material_surface
