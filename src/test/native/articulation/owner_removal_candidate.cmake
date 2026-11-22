function(articulation_owner_removal_glue file member native_remove digest)
    require_pinned_header("../glue/${file}.cpp" "${digest}")
    set(original "${NATIVE_ROOT}/glue/${file}.cpp")
    file(READ "${original}" source)
    set(anchor "pUser->m_jmeSpace = NULL;\n\n    ${native_remove}")
    string(REPLACE "${anchor}" "articulation::OwnerRemoval retirement(pEnv, spaceId, ${member});\n    ${anchor}"
        patched "${source}")
    if(source STREQUAL patched)
        message(FATAL_ERROR "Owner removal hook did not match ${file}")
    endif()
    if(file STREQUAL "com_jme3_bullet_MultiBodySpace")
        set(admission "pWorld->addMultiBody(pMultiBody);")
        string(REPLACE "${admission}"
            "/* Install the authored poses before Bullet creates broadphase proxies. */
    btAlignedObjectArray<btQuaternion> worldToLocal;
    btAlignedObjectArray<btVector3> worldOrigins;
    pMultiBody->forwardKinematics(worldToLocal, worldOrigins);
    pMultiBody->updateCollisionObjectWorldTransforms(worldToLocal, worldOrigins);
    ${admission}"
            with_admission "${patched}")
        if(patched STREQUAL with_admission)
            message(FATAL_ERROR "Collider pose initialization did not match ${file}")
        endif()
        set(patched "${with_admission}")
    endif()
    set(candidate "${CMAKE_CURRENT_BINARY_DIR}/${file}_articulation_lifecycle.cpp")
    set(hook "${CMAKE_CURRENT_SOURCE_DIR}/../../../main/native/articulation/owner_removal.h")
    file(WRITE "${candidate}" "#include \"${hook}\"\n${patched}")
    set_source_files_properties("${original}" PROPERTIES HEADER_FILE_ONLY TRUE)
    target_sources(articulation_bulletjme PRIVATE "${candidate}")
endfunction()

articulation_owner_removal_glue(com_jme3_bullet_MultiBodySpace multiBodyId "pWorld->removeMultiBody(pMultiBody);"
    "677547ba68c33c5965b541955bf3e8820377c08e478b7e26116fa1b54f057965")
articulation_owner_removal_glue(com_jme3_bullet_PhysicsSpace rigidBodyId "pWorld->removeRigidBody(pBody);"
    "fa627eb9498e7e9c4798df5d8207ce63503e5635d2131f332035f01fb26f4c11")
target_sources(articulation_bulletjme PRIVATE ../../../main/native/articulation/owner_removal.cpp)
