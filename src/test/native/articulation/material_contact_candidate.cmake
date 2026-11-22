# Test executable overlay of the two manifold-row setup calls and the matching
# contact force-feedback branches. The pinned library supplies all other logic.
set(featherstone "${BULLET_ROOT}/BulletDynamics/Featherstone")
require_pinned_header("BulletDynamics/Featherstone/btMultiBodyConstraintSolver.cpp"
    "56061d248600826b529ff7beb3b2e765c3615141b4b21b81ed596d9d3ac83915")
file(READ "${featherstone}/btMultiBodyConstraintSolver.cpp" contact_solver)
foreach(side A B)
    set(mapped_feedback "")
    if(side STREQUAL "B")
        set(mapped_feedback "if (auto* capture = dynamic_cast<FiniteCapture*>(c.m_orgConstraint);
            capture && capture->recordTangentForce(force)) {
            // This capture has distributed its world force across the anchor owners.
        } else ")
    endif()
    string(REPLACE "multiBody${side}->fillContactJacobianMultiDof("
        "material_surface::fillContactRow(*multiBody${side}, " contact_solver "${contact_solver}")
    # m_orgConstraint identifies the non-contact rows. Only point-contact
    # rows reach these writeback branches in the zero rolling-friction fixture.
    string(REPLACE "if (c.m_link${side} < 0)"
        "const auto* material = c.m_orgConstraint ? nullptr : material_surface::ContactCollider::lookup(*c.m_multiBody${side}, c.m_link${side});
        ${mapped_feedback}if (material && c.m_originalContactPoint) {
            const auto* point = static_cast<const btManifoldPoint*>(c.m_originalContactPoint);
            material->recordForce(point->getPositionWorldOn${side}(), force);
        } else if (c.m_link${side} < 0)" contact_solver "${contact_solver}")
endforeach()
string(REPLACE "#endif  //ENABLE_FRICTION"
    "if ((infoGlobal.m_solverMode & SOLVER_USE_2_FRICTION_DIRECTIONS) &&
             !(infoGlobal.m_solverMode & SOLVER_DISABLE_IMPLICIT_CONE_FRICTION) &&
             material_surface::materialContact(solverConstraint)) {
            const int first = solverConstraint.m_frictionIndex;
            material_surface::scaleDiskRows(m_multiBodyFrictionContactConstraints[first],
                                            m_multiBodyFrictionContactConstraints[first + 1]);
        }
#endif  //ENABLE_FRICTION" contact_solver "${contact_solver}")
# Opposite tangent updates can cancel in the upstream signed sum. Preserve
# the two-dimensional residual and the zero-mobility guide case.
string(REPLACE "btScalar deltaVel = deltaImpulseA / cA.m_jacDiagABInv + deltaImpulseB / cB.m_jacDiagABInv;"
    "if (material_surface::materialContact(cA)) {
        const auto u = cA.m_jacDiagABInv > 0 ? deltaImpulseA / cA.m_jacDiagABInv : 0;
        const auto v = cB.m_jacDiagABInv > 0 ? deltaImpulseB / cB.m_jacDiagABInv : 0;
        return std::hypot(u, v);
    }
    btScalar deltaVel = deltaImpulseA / cA.m_jacDiagABInv + deltaImpulseB / cB.m_jacDiagABInv;"
    contact_solver "${contact_solver}")
add_executable(articulation_material_span material_span_probe.cpp "${CMAKE_CURRENT_BINARY_DIR}/material_contact_solver.cpp")
target_include_directories(articulation_material_span PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${featherstone}")
target_link_libraries(articulation_material_span PRIVATE articulation_bullet)
add_test(NAME articulation_material_moving_span_60 COMMAND articulation_material_span)
add_executable(articulation_material_fold material_fold_probe.cpp)
target_link_libraries(articulation_material_fold PRIVATE articulation_bullet)
add_test(NAME articulation_material_shared_fold_60 COMMAND articulation_material_fold)
set(candidate "${CMAKE_CURRENT_BINARY_DIR}/material_contact_solver.cpp")
string(REPLACE "//only a single rollingFriction per manifold"
    "for (int index = manifold->getNumContacts() - 1; index >= 0; --index) {
        const auto& point = manifold->getContactPoint(index);
        if (material_surface::insideSharedFace(fcA, point.getPositionWorldOnA(), -point.m_normalWorldOnB) ||
            material_surface::insideSharedFace(fcB, point.getPositionWorldOnB(), point.m_normalWorldOnB)) {
            manifold->removeContactPoint(index);
        }
    }
    //only a single rollingFriction per manifold" contact_solver "${contact_solver}")
string(REPLACE "m_data.m_fixedBodyId = m_fixedBodyId;"
    "if (auto* capture = dynamic_cast<FiniteCapture*>(c)) {
            if (auto* rigid = capture->rigidB()) {
                capture->setRigidSolverIndex(getOrInitSolverBody(*rigid, infoGlobal.m_timeStep));
            }
        }
        m_data.m_fixedBodyId = m_fixedBodyId;" contact_solver "${contact_solver}")
# Bullet grows these arrays to the exact requested size on each resize.
# Use the declared constraint dimensions to reserve room before emitting rows.
set(multibody_constraint_rows "\t//also convert the multibody constraints, if any")
string(FIND "${contact_solver}" "${multibody_constraint_rows}" multibody_constraint_rows_index)
if(multibody_constraint_rows_index EQUAL -1)
    message(FATAL_ERROR "Pinned multi-body row setup site changed")
endif()
string(REPLACE "${multibody_constraint_rows}"
    "    const auto velocitySize = [](const btMultiBody* body) -> std::uint64_t {
        return body ? std::uint64_t(body->getNumDofs()) + 6 : 0;
    };
    const auto maxCapacity = std::uint64_t(std::numeric_limits<int>::max());
    auto required = std::uint64_t(m_data.m_jacobians.size());
    for (int index = 0; index < m_tmpNumMultiBodyConstraints && required <= maxCapacity; ++index) {
        auto& constraint = *m_tmpMultiBodyConstraints[index];
        const auto rowWidth = velocitySize(constraint.getMultiBodyA()) +
                              velocitySize(constraint.getMultiBodyB());
        required += rowWidth * constraint.getNumRows();
    }
    if (m_tmpNumMultiBodyConstraints > 0 && required <= maxCapacity) {
        m_data.m_jacobians.reserve(static_cast<int>(required));
        m_data.m_deltaVelocitiesUnitImpulse.reserve(static_cast<int>(required));
    }

${multibody_constraint_rows}" contact_solver "${contact_solver}")
string(REPLACE "c.m_orgConstraint->internalSetAppliedImpulse(c.m_orgDofIndex, c.m_appliedImpulse);"
    "c.m_orgConstraint->internalSetAppliedImpulse(c.m_orgDofIndex, c.m_appliedImpulse);
        if (auto* limit = dynamic_cast<SweptPrismaticLimit*>(c.m_orgConstraint)) {
            limit->transportImpact(c, m_data, deltaTime);
        }" contact_solver "${contact_solver}")
set(writeback_entry "void btMultiBodyConstraintSolver::writeBackSolverBodyToMultiBody(btMultiBodySolverConstraint& c, btScalar deltaTime)\n{")
string(REPLACE "${writeback_entry}"
    "${writeback_entry}\n    material_surface::TrialRowImpulses::record(c, m_data);" contact_solver "${contact_solver}")
# The stored row impulse is the impulse reported to callers. Apply the
# representable difference to velocities and use that same delta in the
# sweep residual, including when adding the requested delta rounds away.
string(REPLACE "c.m_appliedImpulse = sum;"
    "deltaImpulse = sum - btScalar(c.m_appliedImpulse);
        c.m_appliedImpulse = sum;" contact_solver "${contact_solver}")
# Copy solved point loads before transport can retire the manifold. Both
# lateral components have been assigned (including zero in one-axis mode).
string(REPLACE "pt->m_appliedImpulseLateral2 = 0;
			}"
    "pt->m_appliedImpulseLateral2 = 0;
			}
            material_surface::MaterialImpulseHistory::record(solverConstraint, *pt);"
    contact_solver "${contact_solver}")
string(REPLACE "m_tmpNumMultiBodyConstraints = numMultiBodyConstraints;"
    "material_surface::MaterialPressureGroups pressureGroups;
    m_tmpNumMultiBodyConstraints = numMultiBodyConstraints;"
    contact_solver "${contact_solver}")
string(REPLACE "//solve featherstone normal contact"
    "if (iteration == 0) {
        material_surface::MaterialPressureGroups::prepare(manifoldPtr, numManifolds, m_multiBodyNormalContactConstraints, m_data);
    }
    //solve featherstone normal contact"
    contact_solver "${contact_solver}")
string(REPLACE "//solve featherstone frictional contact"
    "material_surface::MaterialPressureGroups::distribute(m_multiBodyNormalContactConstraints);
    //solve featherstone frictional contact"
    contact_solver "${contact_solver}")
string(REPLACE "m_tmpMultiBodyConstraints = multiBodyConstraints;"
    "if (material_surface::MaterialIslandStep::consume(bodies, numBodies, multiBodyConstraints, numMultiBodyConstraints,
                manifold, numManifolds, numConstraints)) {
            // The guide consumed these rows. Other bodies in the same solver
            // batch still need Bullet's external-force integration/writeback.
            numMultiBodyConstraints = 0;
            numManifolds = 0;
        }
        m_tmpMultiBodyConstraints = multiBodyConstraints;" contact_solver "${contact_solver}")
string(REPLACE "return btSequentialImpulseConstraintSolver::solveGroupCacheFriendlyFinish(bodies, numBodies, infoGlobal);"
    "material_surface::TrialRowImpulses::recordRigidBodies(m_tmpSolverBodyPool);
    material_surface::MaterialTrialInstall::writeBack(m_tmpSolverBodyPool);
    return btSequentialImpulseConstraintSolver::solveGroupCacheFriendlyFinish(bodies, numBodies, infoGlobal);"
    contact_solver "${contact_solver}")
file(WRITE "${candidate}" "// Altered solver for opt-in articulated material contacts.\n#include <cstdint>\n#include <limits>\n#include \"${CMAKE_CURRENT_SOURCE_DIR}/../../../main/native/articulation/material_island_step.h\"\n#include \"finite_capture.h\"\n#include \"${CMAKE_CURRENT_SOURCE_DIR}/../../../main/native/articulation/swept_prismatic_limit.h\"\n#include \"${CMAKE_CURRENT_SOURCE_DIR}/../../../main/native/articulation/material_impulse_history.h\"\n#include \"${CMAKE_CURRENT_SOURCE_DIR}/../../../main/native/articulation/material_pressure.h\"\n#include \"${CMAKE_CURRENT_SOURCE_DIR}/../../../main/native/articulation/material_friction.h\"\n${contact_solver}")
add_executable(articulation_material_ground material_ground_probe.cpp "${candidate}")
target_include_directories(articulation_material_ground PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${featherstone}")
target_link_libraries(articulation_material_ground PRIVATE articulation_bullet)
add_executable(articulation_fold_refresh fold_refresh_probe.cpp "${candidate}")
target_include_directories(articulation_fold_refresh PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${featherstone}")
target_link_libraries(articulation_fold_refresh PRIVATE articulation_bullet)
add_test(NAME articulation_material_fold_rejection_60 COMMAND articulation_fold_refresh)
add_executable(articulation_floating_sliders floating_slider_probe.cpp)
target_include_directories(articulation_floating_sliders PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${featherstone}")
target_link_libraries(articulation_floating_sliders PRIVATE articulation_bullet)
add_test(NAME articulation_material_floating_sliders_60 COMMAND articulation_floating_sliders)
add_executable(articulation_fold_support_transfer fold_support_transfer.cpp phase_block_factor.cpp "${candidate}")
# The interval factorization uses directed rounding on its own translation unit.
if(MSVC)
    set_source_files_properties(phase_block_factor.cpp PROPERTIES COMPILE_OPTIONS /fp:strict)
else()
    set_source_files_properties(phase_block_factor.cpp PROPERTIES COMPILE_OPTIONS -frounding-math)
endif()
target_include_directories(articulation_fold_support_transfer PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${featherstone}")
target_link_libraries(articulation_fold_support_transfer PRIVATE articulation_bullet)
add_test(NAME articulation_material_fold_support_transfer_60 COMMAND articulation_fold_support_transfer)
add_test(NAME articulation_material_fold_midstep_limit_60 COMMAND articulation_fold_support_transfer --midstep)
add_test(NAME articulation_material_fold_loaded_limit_60 COMMAND articulation_fold_support_transfer --loaded)
add_test(NAME articulation_material_fold_installed_limit_60 COMMAND articulation_fold_support_transfer --installed)
add_test(NAME articulation_material_fold_loaded_endpoint_60 COMMAND articulation_fold_support_transfer --loaded-endpoint)
add_test(NAME articulation_material_fold_phase_impulses_60 COMMAND articulation_fold_support_transfer --phases)
add_test(NAME articulation_material_fold_events_60 COMMAND articulation_fold_support_transfer --events)
add_test(NAME articulation_material_fold_contact_order_60 COMMAND articulation_fold_support_transfer --order)
add_test(NAME articulation_material_fold_patch_slip_60 COMMAND articulation_fold_support_transfer --patch-slip)
add_test(NAME articulation_material_fold_distributed_60 COMMAND articulation_fold_support_transfer --distributed)
add_test(NAME articulation_material_fold_wrapped_faces_60 COMMAND articulation_fold_support_transfer --faces)
add_test(NAME articulation_material_fold_island_pressure_60 COMMAND articulation_fold_support_transfer --island-pressure)
add_test(NAME articulation_material_fold_island_transfer_60 COMMAND articulation_fold_support_transfer --island-transfer)
add_test(NAME articulation_material_fold_island_install_60 COMMAND articulation_fold_support_transfer --island-install)
foreach(mode stick slide)
    add_test(NAME articulation_material_ground_${mode}_60 COMMAND articulation_material_ground ${mode})
endforeach()

if(TARGET articulation_bulletjme)
    require_pinned_header("BulletDynamics/Dynamics/btDiscreteDynamicsWorld.cpp"
        "85873156d1c460b31969d04391339ad96001283f7d2664529c7e8572d4abccb5")
    file(READ "${BULLET_ROOT}/BulletDynamics/Dynamics/btDiscreteDynamicsWorld.cpp" rigid_world)
    # Only the final rigid transform integration consumes the accepted travel.
    # Leave prediction for collision detection and interpolation on the upstream path.
    set(rigid_transport_site "\n\t\t\tbody->proceedToTransform(predictedTrans);")
    string(FIND "${rigid_world}" "${rigid_transport_site}" rigid_transport_index)
    if(rigid_transport_index EQUAL -1)
        message(FATAL_ERROR "Pinned rigid integration site changed")
    endif()
    string(REPLACE "${rigid_transport_site}"
        "\n\t\t\tmaterial_surface::MaterialTrialInstall::transportRigidBody(*body, predictedTrans);${rigid_transport_site}"
        rigid_world "${rigid_world}")
    set(rigid_candidate "${CMAKE_CURRENT_BINARY_DIR}/material_rigid_world.cpp")
    file(WRITE "${rigid_candidate}"
        "#include \"btDiscreteDynamicsWorld.h\"\n#include \"${CMAKE_CURRENT_SOURCE_DIR}/../../../main/native/articulation/material_island_step.h\"\n${rigid_world}")
    target_sources(articulation_bulletjme PRIVATE phase_block_factor.cpp "${candidate}" ../../../main/native/articulation/material_shape.cpp
        ../../../main/native/articulation/constraint_binding.cpp "${rigid_candidate}")
    target_include_directories(articulation_bulletjme PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}"
        "${BULLET_ROOT}/BulletDynamics/Dynamics")
endif()
