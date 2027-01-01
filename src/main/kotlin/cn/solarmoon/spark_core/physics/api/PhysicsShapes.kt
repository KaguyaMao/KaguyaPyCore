package cn.solarmoon.spark_core.physics.api

/**
 * 引擎无关碰撞体几何描述，彻底与 com.jme3.bullet.collision.shapes 解耦。
 */
sealed interface SparkShape {
    data class Box(val halfExtents: Vec3d) : SparkShape
    data class Sphere(val radius: Double) : SparkShape
    /** 沿 Y 轴对称胶囊体，halfHeight 为圆柱段半高。 */
    data class CapsuleY(val radius: Double, val halfHeight: Double) : SparkShape
    /** 沿 X 轴对称圆柱体（轮子/负重轮标准几何）。 */
    data class CylinderX(val radius: Double, val halfWidth: Double) : SparkShape
    /** 任意凸包顶点集（展平 [x0, y0, z0, ...]）。 */
    data class ConvexHull(val vertices: DoubleArray) : SparkShape
    /** 静态三角网格（支持自动开启 FIX_INTERNAL_EDGES 消除接缝鬼影碰撞）。 */
    data class TriMesh(
        val vertices: FloatArray,
        val indices: IntArray,
        val fixInternalEdges: Boolean = true
    ) : SparkShape
    /** 组合刚体形状。 */
    data class Compound(val children: List<Child>) : SparkShape {
        data class Child(val localTransform: Transformd, val shape: SparkShape)
    }
}
