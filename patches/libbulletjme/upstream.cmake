# Pinned upstream Libbulletjme source metadata for external patch application.
# Keep upstream sources strictly read-only; all modifications live in patches/libbulletjme/*.patch.

set(LIBBULLETJME_UPSTREAM_VERSION "23.2.0")
set(LIBBULLETJME_UPSTREAM_COMMIT "f06cb29c87745558de04482e716a4aff7238807d")
set(LIBBULLETJME_UPSTREAM_URL
    "https://github.com/stephengold/Libbulletjme/archive/${LIBBULLETJME_UPSTREAM_COMMIT}.tar.gz")
set(LIBBULLETJME_UPSTREAM_ARCHIVE_SHA256
    "1aa912f2759725e66114055f8daf7d9d9dedbc7e147aa8230705b5aea820530e")

# Upstream files touched by patches/libbulletjme/*.patch and their pinned SHA-256 digests.
set(LIBBULLETJME_PATCHED_FILES
    "src/main/native/bullet3/BulletCollision/CollisionDispatch/btBoxBoxDetector.cpp"
    "src/main/native/glue/com_jme3_bullet_MultiBodySpace.cpp"
    "src/main/native/glue/com_jme3_bullet_PhysicsSpace.cpp"
    "src/main/native/glue/jmeClasses.cpp"
    "src/main/native/glue/jmeMultiBodySpace.cpp"
    "src/main/native/bullet3/BulletDynamics/Featherstone/btMultiBodyConstraintSolver.cpp"
)

if(ARTICULATION_LEGACY_D7)
    list(APPEND LIBBULLETJME_PATCHED_FILES
        "src/main/native/bullet3/BulletDynamics/Dynamics/btDiscreteDynamicsWorld.cpp"
    )
endif()

set(LIBBULLETJME_PINNED_SHA256_btBoxBoxDetector.cpp
    "2aba34f67f6195fdb43d5b3092da0761d8f60482b05e25da16077771deb29536")
set(LIBBULLETJME_PINNED_SHA256_com_jme3_bullet_MultiBodySpace.cpp
    "677547ba68c33c5965b541955bf3e8820377c08e478b7e26116fa1b54f057965")
set(LIBBULLETJME_PINNED_SHA256_com_jme3_bullet_PhysicsSpace.cpp
    "fa627eb9498e7e9c4798df5d8207ce63503e5635d2131f332035f01fb26f4c11")
set(LIBBULLETJME_PINNED_SHA256_jmeClasses.cpp
    "18341ec34168b5257507e816d8da090bf7d9fca0547d81a76cb3e4e2c74b6e16")
set(LIBBULLETJME_PINNED_SHA256_jmeMultiBodySpace.cpp
    "d8d76935937801b2d7e04515983b6b0fe6d809e2fe07a7fd7aea213910b01e0f")
set(LIBBULLETJME_PINNED_SHA256_btMultiBodyConstraintSolver.cpp
    "56061d248600826b529ff7beb3b2e765c3615141b4b21b81ed596d9d3ac83915")
set(LIBBULLETJME_PINNED_SHA256_btDiscreteDynamicsWorld.cpp
    "85873156d1c460b31969d04391339ad96001283f7d2664529c7e8572d4abccb5")

# Ordered external patch series applied onto a build-directory copy of the files above.
# Stage N6: D7 legacy patches 0004/0005 are retired from the default production build so
# btMultiBodyConstraintSolver and btDiscreteDynamicsWorld carry zero thread_local D7 hooks.
# Stage W5: 0006 enables SparkCollisionDispatcherMt + SparkMultiBodyDynamicsWorldMt.
set(LIBBULLETJME_PATCH_FILES
    "0001-box-box-double-precision-roundoff.patch"
    "0002-jni-multibody-pose-sync-and-owner-removal.patch"
    "0003-featherstone-contact-motion-and-row-capacity.patch"
    "0006-mt-scheduler-and-multibody-world-mt.patch"
)

if(ARTICULATION_LEGACY_D7)
    list(APPEND LIBBULLETJME_PATCH_FILES
        "0004-d7-material-surface-solver-hooks.patch"
        "0005-d7-material-rigid-transport.patch"
    )
endif()
