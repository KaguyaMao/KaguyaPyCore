# Applies external unified diff patches from patches/libbulletjme/ onto a build-local
# copy of the pinned upstream files. The upstream checkout is never modified.

include("${CMAKE_CURRENT_LIST_DIR}/upstream.cmake")
set(_LIBBULLETJME_PATCH_DIR "${CMAKE_CURRENT_LIST_DIR}")

function(libbulletjme_prepare_patched_sources upstream_root output_root)
    find_program(LIBBULLETJME_GIT_EXECUTABLE git REQUIRED)

    set(patch_dir "${_LIBBULLETJME_PATCH_DIR}")
    set(stage_dir "${output_root}/.patch-stage")
    file(REMOVE_RECURSE "${stage_dir}")
    file(MAKE_DIRECTORY "${stage_dir}")

    # Verify each patched upstream file against its pinned SHA-256 and copy into stage_dir.
    foreach(rel_path IN LISTS LIBBULLETJME_PATCHED_FILES)
        set(src_file "${upstream_root}/${rel_path}")
        if(NOT EXISTS "${src_file}")
            message(FATAL_ERROR "Missing pinned upstream file: ${src_file}")
        endif()
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${src_file}")

        get_filename_component(file_name "${rel_path}" NAME)
        set(expected_var "LIBBULLETJME_PINNED_SHA256_${file_name}")
        if(NOT DEFINED "${expected_var}")
            message(FATAL_ERROR "Missing pinned SHA-256 entry for ${rel_path}")
        endif()
        file(SHA256 "${src_file}" actual_sha)
        if(NOT actual_sha STREQUAL "${${expected_var}}")
            message(FATAL_ERROR
                "Upstream file SHA-256 mismatch for ${rel_path}:\n"
                "  expected: ${${expected_var}}\n"
                "  actual:   ${actual_sha}")
        endif()

        set(dst_file "${stage_dir}/${rel_path}")
        get_filename_component(dst_parent "${dst_file}" DIRECTORY)
        file(MAKE_DIRECTORY "${dst_parent}")
        configure_file("${src_file}" "${dst_file}" COPYONLY)
    endforeach()

    # Create an isolated temporary git repository inside stage_dir so git apply never walks
    # upward into KaguyaPyCore's own .git directory when build/ sits inside the repo.
    execute_process(
        COMMAND "${LIBBULLETJME_GIT_EXECUTABLE}" init -q
        WORKING_DIRECTORY "${stage_dir}"
        RESULT_VARIABLE init_rc
        ERROR_VARIABLE init_err
    )
    if(NOT init_rc EQUAL 0)
        message(FATAL_ERROR "Failed to initialize patch staging directory: ${init_err}")
    endif()

    foreach(patch_name IN LISTS LIBBULLETJME_PATCH_FILES)
        set(patch_file "${patch_dir}/${patch_name}")
        if(NOT EXISTS "${patch_file}")
            message(FATAL_ERROR "Missing external patch file: ${patch_file}")
        endif()
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${patch_file}")

        execute_process(
            COMMAND "${LIBBULLETJME_GIT_EXECUTABLE}" apply --whitespace=nowarn "${patch_file}"
            WORKING_DIRECTORY "${stage_dir}"
            RESULT_VARIABLE apply_rc
            OUTPUT_VARIABLE apply_out
            ERROR_VARIABLE apply_err
        )
        if(NOT apply_rc EQUAL 0)
            message(FATAL_ERROR
                "Failed to apply external Libbulletjme patch ${patch_name}:\n${apply_out}\n${apply_err}")
        endif()
    endforeach()

    # Copy patched outputs with copy_if_different so incremental builds do not recompile
    # unchanged translation units on reconfigure.
    foreach(rel_path IN LISTS LIBBULLETJME_PATCHED_FILES)
        set(staged_file "${stage_dir}/${rel_path}")
        set(final_file "${output_root}/${rel_path}")
        get_filename_component(final_parent "${final_file}" DIRECTORY)
        file(MAKE_DIRECTORY "${final_parent}")
        execute_process(
            COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${staged_file}" "${final_file}"
            RESULT_VARIABLE copy_rc
        )
        if(NOT copy_rc EQUAL 0)
            message(FATAL_ERROR "Failed to publish patched source ${rel_path}")
        endif()
    endforeach()

    file(REMOVE_RECURSE "${stage_dir}")
endfunction()
