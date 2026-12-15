# Wire the externally patched Featherstone constraint solver (patch 0003) and,
# only when ARTICULATION_LEGACY_D7=ON, the retired D7 solver/rigid-transport hooks (0004-0005).
set(featherstone "${BULLET_ROOT}/BulletDynamics/Featherstone")
set(candidate
    "${LIBBULLETJME_PATCHED_ROOT}/src/main/native/bullet3/BulletDynamics/Featherstone/btMultiBodyConstraintSolver.cpp")

if(ARTICULATION_LEGACY_D7)
    set(rigid_candidate
        "${LIBBULLETJME_PATCHED_ROOT}/src/main/native/bullet3/BulletDynamics/Dynamics/btDiscreteDynamicsWorld.cpp")

    add_executable(articulation_material_span material_span_probe.cpp "${candidate}")
    target_include_directories(articulation_material_span PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}" "${ARTICULATION_MAIN_DIR}" "${featherstone}")
    target_link_libraries(articulation_material_span PRIVATE articulation_bullet)
    add_test(NAME articulation_material_moving_span_60 COMMAND articulation_material_span)

    add_executable(articulation_material_fold material_fold_probe.cpp)
    target_link_libraries(articulation_material_fold PRIVATE articulation_bullet)
    add_test(NAME articulation_material_shared_fold_60 COMMAND articulation_material_fold)

    add_executable(articulation_material_ground material_ground_probe.cpp "${candidate}")
    target_include_directories(articulation_material_ground PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}" "${ARTICULATION_MAIN_DIR}" "${featherstone}")
    target_link_libraries(articulation_material_ground PRIVATE articulation_bullet)

    add_executable(articulation_fold_refresh fold_refresh_probe.cpp "${candidate}")
    target_include_directories(articulation_fold_refresh PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}" "${ARTICULATION_MAIN_DIR}" "${featherstone}")
    target_link_libraries(articulation_fold_refresh PRIVATE articulation_bullet)
    add_test(NAME articulation_material_fold_rejection_60 COMMAND articulation_fold_refresh)

    add_executable(articulation_floating_sliders floating_slider_probe.cpp)
    target_include_directories(articulation_floating_sliders PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${featherstone}")
    target_link_libraries(articulation_floating_sliders PRIVATE articulation_bullet)
    add_test(NAME articulation_material_floating_sliders_60 COMMAND articulation_floating_sliders)

    add_executable(articulation_fold_support_transfer fold_support_transfer.cpp phase_block_factor.cpp "${candidate}")
    if(MSVC)
        set_source_files_properties(phase_block_factor.cpp PROPERTIES COMPILE_OPTIONS /fp:strict)
    else()
        set_source_files_properties(phase_block_factor.cpp PROPERTIES COMPILE_OPTIONS -frounding-math)
    endif()
    target_include_directories(articulation_fold_support_transfer PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}" "${ARTICULATION_MAIN_DIR}" "${featherstone}")
    target_link_libraries(articulation_fold_support_transfer PRIVATE articulation_bullet)

    add_executable(articulation_interpolated_crease interpolated_crease.cpp phase_block_factor.cpp "${candidate}"
        ../../../main/native/articulation/contact_step.cpp)
    target_include_directories(articulation_interpolated_crease PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}" "${ARTICULATION_MAIN_DIR}" "${featherstone}")
    target_link_libraries(articulation_interpolated_crease PRIVATE articulation_bullet)
    add_test(NAME articulation_interpolated_crease_contracts COMMAND articulation_interpolated_crease)
    set_tests_properties(articulation_interpolated_crease_contracts PROPERTIES TIMEOUT 60)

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
endif()

if(TARGET articulation_bulletjme)
    # Replace upstream btMultiBodyConstraintSolver.cpp in articulation_bullet with the
    # patch-0003 copy (contactMotion1/2 + row capacity, zero D7 thread_local hooks when N6).
    target_sources(articulation_bulletjme PRIVATE
        "${candidate}"
        ../../../main/native/articulation/constraint_binding.cpp)
    target_include_directories(articulation_bulletjme PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}"
        "${ARTICULATION_MAIN_DIR}"
        "${BULLET_ROOT}/BulletDynamics/Dynamics")
    if(ARTICULATION_LEGACY_D7)
        target_compile_definitions(articulation_bulletjme PRIVATE ARTICULATION_LEGACY_D7=1)
        target_sources(articulation_bulletjme PRIVATE
            phase_block_factor.cpp
            ../../../main/native/articulation/material_shape.cpp
            "${rigid_candidate}")
    endif()
endif()
