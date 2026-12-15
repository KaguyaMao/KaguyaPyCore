#pragma once

namespace articulation {

// Legacy material solver callbacks consume pending rows from a thread-local transaction.
// Only its installation step must keep all islands on the owning thread.
class MaterialInstallScope {
    inline static thread_local unsigned depth = 0;

public:
    MaterialInstallScope() { ++depth; }
    ~MaterialInstallScope() { --depth; }

    MaterialInstallScope(const MaterialInstallScope&) = delete;
    MaterialInstallScope& operator=(const MaterialInstallScope&) = delete;

    static bool active() { return depth != 0; }
};

}  // namespace articulation
