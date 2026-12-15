package cn.solarmoon.spark_core.physics.visualizer

import cn.solarmoon.spark_core.physics.body.isColliding
import cn.solarmoon.spark_core.physics.level.PhysicsLevel
import com.jme3.bullet.collision.PhysicsCollisionObject
import com.jme3.bullet.collision.shapes.CapsuleCollisionShape
import com.jme3.bullet.collision.shapes.CollisionShape
import com.mojang.blaze3d.vertex.PoseStack
import com.mojang.blaze3d.vertex.VertexConsumer
import net.minecraft.client.Minecraft
import net.minecraft.client.renderer.MultiBufferSource
import net.minecraft.client.renderer.RenderType
import net.minecraft.world.phys.Vec3
import org.joml.Matrix4f
import org.joml.Vector3f
import java.awt.Color
import kotlin.math.sin

class CapsuleVisualizer : ShapeVisualizer {
    override fun render(
        level: PhysicsLevel,
        body: PhysicsCollisionObject,
        transform: Matrix4f,
        shape: CollisionShape,
        mc: Minecraft,
        camPos: Vec3,
        poseStack: PoseStack,
        bufferSource: MultiBufferSource,
        partialTicks: Float,
    ) {
        if (shape is CapsuleCollisionShape) {
            val color = if (body.isColliding) Color.RED.rgb else Color.WHITE.rgb
            renderCapsuleWireframe(transform, shape.radius, shape.height, shape.axis, color, poseStack, bufferSource)
        }
    }

    companion object {
        fun renderCapsuleWireframe(
            transform: Matrix4f,
            radius: Float,
            height: Float,
            axis: Int,
            color: Int,
            poseStack: PoseStack,
            bufferSource: MultiBufferSource,
            segments: Int = 16,
        ) {
            val buffer = bufferSource.getBuffer(RenderType.lines())
            if (height > 0f) {
                CylinderVisualizer.renderCylinderWireframe(transform, radius, height, axis, color, poseStack, bufferSource, segments)
            }
            val offset = when (axis) {
                0 -> Vector3f(height / 2f, 0f, 0f)
                1 -> Vector3f(0f, height / 2f, 0f)
                else -> Vector3f(0f, 0f, height / 2f)
            }
            renderHemisphere(transform, radius, axis, offset, segments, color, poseStack, buffer, true)
            offset.negate()
            renderHemisphere(transform, radius, axis, offset, segments, color, poseStack, buffer, false)
        }

        private fun renderHemisphere(
            transform: Matrix4f,
            radius: Float,
            axis: Int,
            offset: Vector3f,
            segments: Int,
            color: Int,
            poseStack: PoseStack,
            buffer: VertexConsumer,
            isTop: Boolean,
        ) {
            val direction = if (isTop) 1f else -1f
            val x = if (axis == 0) 1f else 0f
            val y = if (axis == 1) 1f else 0f
            val z = if (axis == 2) 1f else 0f
            for (i in setOf(5, 9)) {
                val currentRadius = radius * (i / 10f)
                val yOffset = direction * radius * sin(Math.acos((i / 10f).toDouble())).toFloat()
                val offset1 = Vector3f(x, y, z).mul(yOffset).add(offset)
                SphereVisualizer.renderCircle(transform, currentRadius, axis, offset1, segments, color, poseStack, buffer)
            }
            for (sideAxis in getSideAxes(axis)) {
                SphereVisualizer.renderCircle(transform, radius, sideAxis, offset, segments, color, poseStack, buffer)
            }
        }

        private fun getSideAxes(normalAxis: Int): List<Int> = when (normalAxis) {
            0 -> listOf(1, 2)
            1 -> listOf(0, 2)
            2 -> listOf(0, 1)
            else -> listOf(0, 2)
        }
    }
}
