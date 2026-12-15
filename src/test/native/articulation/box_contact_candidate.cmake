# Keep the original detector in the pinned library for historical probes.
# Consume the externally patched double-precision box-box detector generated
# by patches/libbulletjme/0001-box-box-double-precision-roundoff.patch.
set(box_contact_candidate
    "${LIBBULLETJME_PATCHED_ROOT}/src/main/native/bullet3/BulletCollision/CollisionDispatch/btBoxBoxDetector.cpp")

add_executable(articulation_box_contact main.cpp "${box_contact_candidate}")
target_include_directories(articulation_box_contact PRIVATE "${BULLET_ROOT}/BulletCollision/CollisionDispatch")
target_link_libraries(articulation_box_contact PRIVATE articulation_bullet)
add_test(NAME articulation_bounded_spring_60 COMMAND articulation_box_contact bounded-spring)
