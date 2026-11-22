cmake_minimum_required(VERSION 3.16)
project(moving_endpoint_proof LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT DEFINED BULLET_SOURCE)
    message(FATAL_ERROR "Set BULLET_SOURCE to the pinned Libbulletjme native/bullet3 directory")
endif()
file(SHA256 "${BULLET_SOURCE}/BulletDynamics/ConstraintSolver/btTypedConstraint.h" CONSTRAINT_HEADER_SHA)
file(SHA256 "${BULLET_SOURCE}/BulletDynamics/Dynamics/btRigidBody.h" BODY_HEADER_SHA)
if(NOT CONSTRAINT_HEADER_SHA STREQUAL "0acbcd791083edb3853d91a89c5d3335b481b5331052454622a261603374de56"
    OR NOT BODY_HEADER_SHA STREQUAL "aba1862cfcd8b8c7a6d9877bf565ebeab8dcef6f7cc9e2a3d7fed53ecfbf9dc2")
    message(FATAL_ERROR "Bullet ABI headers differ from the pinned Libbulletjme commit")
endif()
file(GLOB_RECURSE BULLET_CPP CONFIGURE_DEPENDS
    "${BULLET_SOURCE}/LinearMath/*.cpp"
    "${BULLET_SOURCE}/BulletCollision/*.cpp"
    "${BULLET_SOURCE}/BulletDynamics/*.cpp")
add_library(pinned_bullet STATIC ${BULLET_CPP})
target_include_directories(pinned_bullet PUBLIC "${BULLET_SOURCE}")
target_compile_definitions(pinned_bullet PUBLIC BT_THREADSAFE=1)
add_executable(endpoint_proof main.cpp)
target_link_libraries(endpoint_proof PRIVATE pinned_bullet)
find_package(Threads REQUIRED)
target_link_libraries(endpoint_proof PRIVATE Threads::Threads)

# Opt-in JNI proof runs the candidate in the unmodified library's actual world.
# It is intentionally outside the distributable mod's main sources/resources.
option(BUILD_JNI_PROOF "Build the experimental JNI constraint adapter" OFF)
if(BUILD_JNI_PROOF)
    find_package(JNI REQUIRED)
    file(SHA256 "${BULLET_SOURCE}/../glue/jmePhysicsSpace.h" SPACE_HEADER_SHA)
    file(SHA256 "${BULLET_SOURCE}/../glue/jmeCollisionSpace.h" COLLISION_HEADER_SHA)
    file(SHA256 "${BULLET_SOURCE}/BulletDynamics/ConstraintSolver/btSolverBody.h" SOLVER_BODY_SHA)
    file(SHA256 "${BULLET_SOURCE}/BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.h" SOLVER_HEADER_SHA)
    if(NOT SPACE_HEADER_SHA STREQUAL "9324bb43409e21402ec9fa127ab5f36e765196e372134c989d8fabdb397504fc"
        OR NOT COLLISION_HEADER_SHA STREQUAL "346419f2ef2c1c62267e2853528b17239ff11f4763bb3d9efa0671115a71086e"
        OR NOT SOLVER_BODY_SHA STREQUAL "589b5b9decb23ec019643349bea994d790ce2212bd1ba4d82b0de007f52ab945"
        OR NOT SOLVER_HEADER_SHA STREQUAL "3b0ffd801b3aeb630de963ea7e22893e585314bf3eb5fee49cb28c2c3e618f56")
        message(FATAL_ERROR "World/solver ABI headers differ from the pinned Libbulletjme commit")
    endif()
    add_library(spark_endpoint_proof SHARED jni.cpp multi_body.cpp)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        # Keep separate multiply/add rounding in every SIMD dispatch variant.
        target_compile_options(spark_endpoint_proof PRIVATE -ffp-contract=off)
    endif()
    target_include_directories(spark_endpoint_proof PRIVATE ${JNI_INCLUDE_DIRS} "${BULLET_SOURCE}/../glue")
    target_link_libraries(spark_endpoint_proof PRIVATE pinned_bullet Threads::Threads)
    set_target_properties(spark_endpoint_proof PROPERTIES CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN YES)
    add_library(spark_constraint_rows SHARED runtime_body.cpp multi_body.cpp)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(spark_constraint_rows PRIVATE -ffp-contract=off)
    endif()
    target_compile_definitions(spark_constraint_rows PRIVATE SPARK_RUNTIME_ROWS=1)
    target_include_directories(spark_constraint_rows PRIVATE ${JNI_INCLUDE_DIRS} "${BULLET_SOURCE}/../glue")
    target_link_libraries(spark_constraint_rows PRIVATE pinned_bullet Threads::Threads)
    set_target_properties(spark_constraint_rows PROPERTIES CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN YES)
endif()
