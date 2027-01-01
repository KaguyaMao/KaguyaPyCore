package cn.solarmoon.spark_core.physics.backend.rapier;

import java.nio.ByteBuffer;

/**
 * SparkCore Rapier 原生库的零拷贝 JNI 入口。
 *
 * 所有导出函数在 Rust 侧统一受 std::panic::catch_unwind 保护，
 * 任何内部异常均转化为返回码或 Java 异常，绝不跨越 FFI 边界导致 JVM 崩溃。
 */
public final class RapierJniBridge {
    private RapierJniBridge() {}

    /** 位姿输出缓冲每条记录步长（double 数量）：pos(3)+quat(4)+linvel(3)+angvel(3)+jointCoord(1)+flagsBits(1) = 15 doubles。 */
    public static final int POSE_RECORD_STRIDE_DOUBLES = 15;
    public static final int POSE_RECORD_STRIDE_BYTES = POSE_RECORD_STRIDE_DOUBLES * Double.BYTES;

    /** 事件输出缓冲每条记录步长（double 数量）：kind, bodyA, bodyB, linkA, wx, wy, wz, nx, ny, nz, impulse = 11 doubles。 */
    public static final int EVENT_RECORD_STRIDE_DOUBLES = 11;
    public static final int EVENT_RECORD_STRIDE_BYTES = EVENT_RECORD_STRIDE_DOUBLES * Double.BYTES;

    /** 轮地真实接触冲量输出缓冲每条记录步长（double 数量）：linkIdx, px, py, pz, nx, ny, nz, normalImp, longImp, latImp, supported = 11 doubles。 */
    public static final int WHEEL_CONTACT_STRIDE_DOUBLES = 11;
    public static final int WHEEL_CONTACT_STRIDE_BYTES = WHEEL_CONTACT_STRIDE_DOUBLES * Double.BYTES;

    // 批处理命令操作码（写入 DirectByteBuffer，小端原生字节序）
    public static final int CMD_SET_GRAVITY = 1;
    public static final int CMD_CONFIGURE_SUSPENSION = 2;
    public static final int CMD_SET_REVOLUTE_SERVO = 3;
    public static final int CMD_UPSERT_WEIGHTED_ROW = 4;
    public static final int CMD_CONFIGURE_FRICTION_GROUP = 5;
    public static final int CMD_ADD_EXTERNAL_FORCE_TORQUE = 6;
    public static final int CMD_APPLY_POINT_IMPULSE = 7;
    public static final int CMD_APPLY_JOINT_IMPULSE = 8;
    public static final int CMD_TELEPORT_MULTIBODY = 9;

    public static final int CMD_CONFIGURE_TRACKED_DRIVE = 10;
    public static final int CMD_CONFIGURE_TRACKED_DRIVE_V2 = 11;
    public static final int CMD_UPSERT_POINT_WEIGHTED_ROW = 12;
    public static final int CMD_SET_LINK_SHAPE = 13;

    public static native int nativeAbiVersion();
    public static native boolean nativeSupportsTrackedDrive();

    public static native long nativeCreateWorld(
            double gx, double gy, double gz,
            int workerThreads,
            int solverIterations,
            double impactEventThresholdNs
    );

    public static native void nativeDestroyWorld(long worldHandle);

    public static native long nativeCreateStaticBox(
            long worldHandle,
            double cx, double cy, double cz,
            double hx, double hy, double hz,
            double friction
    );

    public static native long nativeCreateStaticTriMesh(
            long worldHandle,
            float[] vertices,
            int[] indices,
            boolean fixInternalEdges,
            double px, double py, double pz,
            double qx, double qy, double qz, double qw,
            double friction
    );

    public static native boolean nativeUpdateStaticTriMesh(
            long worldHandle,
            long colliderHandle,
            float[] vertices,
            int[] indices,
            boolean fixInternalEdges,
            double px, double py, double pz,
            double qx, double qy, double qz, double qw,
            double friction
    );

    public static native void nativeRemoveStaticCollider(long worldHandle, long colliderHandle);
    public static native boolean nativeSetTerrainRidges(long worldHandle, long treeHandle, double[] coordinates);
    public static native boolean nativeSetStaticOwners(long worldHandle, long colliderHandle, long[] owners);

    /**
     * 通过紧凑 DirectByteBuffer 定义一次性创建整颗多体树（减少逐链接 JNI 开销），返回树句柄。
     */
    public static native long nativeCreateMultiBody(long worldHandle, ByteBuffer specBuf, int specBytes);

    public static native void nativeRemoveMultiBody(long worldHandle, long treeHandle);

    /**
     * 核心热路径：单次 JNI 跨界执行整批命令 + 连续推进 substeps 个固定 60 Hz 子步 + 平铺回写所有位姿与高价值事件。
     *
     * @param outStats6 输出统计 [substepsExecuted, nativeNanos, activeTrees, totalPoseRecords, totalEventRecords, quarantinedCount]
     * @return 0 表示成功，负值表示错误码
     */
    public static native int nativeStepBatch(
            long worldHandle,
            double fixedDtSeconds,
            int substeps,
            ByteBuffer cmdBuf,
            int cmdBytes,
            ByteBuffer outPoseBuf,
            int maxPoseRecords,
            ByteBuffer outEventBuf,
            int maxEventRecords,
            long[] outStats6
    );

    /**
     * 射线检测，命中时将结果写入 outHit8：[hitHandleAsLongBits, distance, px, py, pz, nx, ny, nz] 并返回 true。
     */
    public static native boolean nativeRaycast(
            long worldHandle,
            double ox, double oy, double oz,
            double dx, double dy, double dz,
            double maxDistance,
            int collisionMask,
            double[] outHit8
    );

    /**
     * 零拷贝回读本子步某辆多体载具全部驱动轮与静态地形的真实解出接触冲量（供 Post-Solve BeltPathTraction 与 SupportMotion 使用）。
     * 每条记录占 WHEEL_CONTACT_STRIDE_DOUBLES = 11 个 double；返回写入条数，负值表示错误。
     */
    public static native int nativeReadWheelContacts(
            long worldHandle,
            long treeHandle,
            ByteBuffer outContactBuf,
            int maxRecords
    );
}
