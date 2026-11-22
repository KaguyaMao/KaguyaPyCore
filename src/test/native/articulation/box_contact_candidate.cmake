# Keep the original detector in the pinned library for historical probes.
# Evaluate face SAT and clipping roundoff in metres, retaining each signed
# witness distance for the normal velocity row.
set(box_detector_path "BulletCollision/CollisionDispatch/btBoxBoxDetector.cpp")
require_pinned_header("${box_detector_path}"
    "2aba34f67f6195fdb43d5b3092da0761d8f60482b05e25da16077771deb29536")
file(READ "${BULLET_ROOT}/${box_detector_path}" box_detector)
string(REPLACE "#include <float.h>"
    "#include <float.h>\n#include <limits>" box_detector "${box_detector}")
string(REPLACE "p = p2 - p1;"
    "p = p2 - p1;
    // Include the centres, extents and the dot products in the face test.
    const btVector3 scale = p1.absolute() + p2.absolute() + side1.absolute() + side2.absolute();
    const btScalar faceRoundoff = 16 * std::numeric_limits<btScalar>::epsilon() * scale[scale.maxAxis()];"
    box_detector "${box_detector}")
string(REPLACE "if (s2 > 0) return 0;"
    "if (s2 > faceRoundoff) return 0;" box_detector "${box_detector}")
string(REPLACE "if (dep[cnum] >= 0)"
    "if (dep[cnum] >= -faceRoundoff)" box_detector "${box_detector}")
set(box_contact_candidate "${CMAKE_CURRENT_BINARY_DIR}/box_contact_candidate.cpp")
file(WRITE "${box_contact_candidate}" "${box_detector}")

add_executable(articulation_box_contact main.cpp "${box_contact_candidate}")
target_include_directories(articulation_box_contact PRIVATE "${BULLET_ROOT}/BulletCollision/CollisionDispatch")
target_link_libraries(articulation_box_contact PRIVATE articulation_bullet)
add_test(NAME articulation_bounded_spring_60 COMMAND articulation_box_contact bounded-spring)
