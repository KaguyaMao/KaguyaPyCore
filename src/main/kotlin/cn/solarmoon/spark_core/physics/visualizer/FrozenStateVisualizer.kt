package cn.solarmoon.spark_core.physics.visualizer

import com.mojang.blaze3d.vertex.PoseStack
import com.mojang.blaze3d.vertex.VertexConsumer
import net.minecraft.client.Minecraft
import net.minecraft.client.renderer.LevelRenderer
import net.minecraft.client.renderer.MultiBufferSource
import net.minecraft.client.renderer.RenderType
import net.minecraft.world.entity.Entity
import net.minecraftforge.api.distmarker.Dist
import net.minecraftforge.api.distmarker.OnlyIn
import net.minecraftforge.client.event.RenderLevelStageEvent
import net.minecraftforge.common.MinecraftForge
import net.minecraftforge.eventbus.api.SubscribeEvent
import org.joml.Vector3f
import java.awt.Color
import java.util.concurrent.ConcurrentHashMap
import kotlin.math.cos
import kotlin.math.sin

/**
 * 冻结状态可视化器（对齐 SparkCore 1.0.1051，兼容 MC 1.20.1 Forge）。
 */
@OnlyIn(Dist.CLIENT)
object FrozenStateVisualizer {

    private var enabled = false
    private val frozenEntities = ConcurrentHashMap<Int, Entity>()

    fun enable() {
        if (!enabled) {
            enabled = true
            MinecraftForge.EVENT_BUS.register(this)
        }
    }

    fun disable() {
        if (enabled) {
            enabled = false
            MinecraftForge.EVENT_BUS.unregister(this)
            frozenEntities.clear()
        }
    }

    fun toggle(): Boolean {
        if (enabled) disable() else enable()
        return enabled
    }

    fun setFrozen(entity: Entity, frozen: Boolean) {
        if (frozen) frozenEntities[entity.id] = entity else frozenEntities.remove(entity.id)
    }

    @SubscribeEvent
    fun onRenderLevel(event: RenderLevelStageEvent) {
        if (!enabled || event.stage != RenderLevelStageEvent.Stage.AFTER_TRANSLUCENT_BLOCKS) return
        val minecraft = Minecraft.getInstance()
        val cameraPos = minecraft.gameRenderer.mainCamera.position
        val poseStack = event.poseStack
        val bufferSource = minecraft.renderBuffers().bufferSource()
        frozenEntities.values.forEach { entity ->
            if (!entity.isRemoved) {
                renderFrozenEntityBox(entity, poseStack, bufferSource, cameraPos.x, cameraPos.y, cameraPos.z)
            }
        }
        bufferSource.endBatch()
    }

    private fun renderFrozenEntityBox(
        entity: Entity,
        poseStack: PoseStack,
        bufferSource: MultiBufferSource,
        camX: Double,
        camY: Double,
        camZ: Double,
    ) {
        poseStack.pushPose()
        val box = entity.boundingBox.inflate(0.05)
        val color = Color(0, 191, 255, 128)
        LevelRenderer.renderLineBox(
            poseStack,
            bufferSource.getBuffer(RenderType.lines()),
            box.move(-camX, -camY, -camZ),
            color.red / 255f,
            color.green / 255f,
            color.blue / 255f,
            color.alpha / 255f,
        )
        renderFrozenIcon(entity, poseStack, bufferSource, camX, camY, camZ)
        poseStack.popPose()
    }

    private fun renderFrozenIcon(
        entity: Entity,
        poseStack: PoseStack,
        bufferSource: MultiBufferSource,
        camX: Double,
        camY: Double,
        camZ: Double,
    ) {
        poseStack.pushPose()
        poseStack.translate(entity.x - camX, entity.y + entity.boundingBox.ysize + 0.5 - camY, entity.z - camZ)
        poseStack.mulPose(Minecraft.getInstance().gameRenderer.mainCamera.rotation())
        poseStack.scale(0.5f, 0.5f, 0.5f)
        val buffer = bufferSource.getBuffer(RenderType.lines())
        renderSnowflake(poseStack.last(), buffer, (0xCC shl 24) or (0x00 shl 16) or (0xBF shl 8) or 0xFF)
        poseStack.popPose()
    }

    private fun renderSnowflake(pose: PoseStack.Pose, buffer: VertexConsumer, argb: Int) {
        val size = 0.5f
        val origin = Vector3f(0f, 0f, 0f)
        for (i in 0 until 6) {
            val angle = Math.toRadians((i * 60).toDouble())
            val x = size * cos(angle).toFloat()
            val y = size * sin(angle).toFloat()
            buffer.emitLineSegment(pose, origin, Vector3f(x, y, 0f), argb)

            val branchSize = size * 0.4f
            val mid = Vector3f(x * 0.6f, y * 0.6f, 0f)
            val b1 = Vector3f(mid.x + branchSize * cos(angle + Math.toRadians(30.0)).toFloat(), mid.y + branchSize * sin(angle + Math.toRadians(30.0)).toFloat(), 0f)
            val b2 = Vector3f(mid.x + branchSize * cos(angle - Math.toRadians(30.0)).toFloat(), mid.y + branchSize * sin(angle - Math.toRadians(30.0)).toFloat(), 0f)
            buffer.emitLineSegment(pose, mid, b1, argb)
            buffer.emitLineSegment(pose, mid, b2, argb)
        }
    }
}
