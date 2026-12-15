package cn.solarmoon.spark_core.util;

import cn.solarmoon.spark_core.physics.terrain.BlockPhysicsData;
import net.minecraft.core.BlockPos;
import net.minecraft.world.level.EmptyBlockGetter;
import net.minecraft.world.level.Level;
import net.minecraft.world.level.block.Block;
import net.minecraft.world.level.block.state.BlockState;
import net.minecraft.world.level.chunk.ChunkAccess;
import net.minecraft.world.level.chunk.LevelChunk;

import java.util.concurrent.ConcurrentHashMap;

/**
 * 方块碰撞与物理属性查询工具（对齐 SparkCore 1.0.1051，兼容 MC 1.20.1 Forge）。
 */
public class BlockCollisionUtil {

    private static final BlockPhysicsData DEFAULT_DATA = BlockPhysicsData.Companion.getDEFAULT();
    private static final ConcurrentHashMap<Block, BlockPhysicsData> OVERRIDES = new ConcurrentHashMap<>();
    private static final ConcurrentHashMap<Block, BlockPhysicsData> PHYSICS_CACHE = new ConcurrentHashMap<>();
    private static final ConcurrentHashMap<Block, Boolean> COLLISION_CACHE = new ConcurrentHashMap<>();

    public static void registerOverride(Block block, BlockPhysicsData data) {
        OVERRIDES.put(block, data);
        PHYSICS_CACHE.put(block, data);
    }

    public static void invalidatePhysicsCache() {
        PHYSICS_CACHE.clear();
        COLLISION_CACHE.clear();
    }

    public static boolean hasCollision(BlockState state) {
        if (state.isAir()) return false;
        Block block = state.getBlock();
        return COLLISION_CACHE.computeIfAbsent(block, b -> {
            if (state.blocksMotion()) return true;
            try {
                return !state.getCollisionShape(EmptyBlockGetter.INSTANCE, BlockPos.ZERO).isEmpty();
            } catch (Throwable ignored) {
                return false;
            }
        });
    }

    public static BlockPhysicsData getPhysicsData(BlockState state) {
        Block block = state.getBlock();
        return PHYSICS_CACHE.computeIfAbsent(block, b -> {
            BlockPhysicsData data = OVERRIDES.get(b);
            return data != null ? data : DEFAULT_DATA;
        });
    }

    public static float getBlockFriction(BlockState state) {
        return getPhysicsData(state).getFriction();
    }

    public static float getBlockRollingFriction(BlockState state) {
        return getPhysicsData(state).getRollingFriction();
    }

    public static float getRestitution(BlockState state) {
        return getPhysicsData(state).getRestitution();
    }

    public static float calcSlip(BlockPhysicsData data, ChunkAccess chunk, BlockPos pos) {
        float humidity = 0.0f;
        if (!chunk.getFluidState(pos.above()).isEmpty()) {
            humidity = 1.0f;
        } else if (chunk instanceof LevelChunk levelChunk) {
            Level level = levelChunk.getLevel();
            if (level != null && level.isRainingAt(pos.above())) {
                humidity = level.getRainLevel(1.0f);
            }
        }
        return Math.min(1.0f, data.getBaseSlip() + humidity * data.getSlipFactor());
    }

    public static float getSlip(ChunkAccess chunk, BlockState state, BlockPos pos) {
        return calcSlip(getPhysicsData(state), chunk, pos);
    }
}
