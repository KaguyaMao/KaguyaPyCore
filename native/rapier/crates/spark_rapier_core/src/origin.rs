use rapier3d::glamx::{DVec3, Quat, Vec3};
use rapier3d::math::Pose;

/// 方案 2A：世界 f64 参考原点管理器（Origin Shifting）。
/// 保证物理引擎内部 f32 坐标恒定在亚毫米高精度区间，同时对外严格暴露 f64 世界坐标。
#[derive(Clone, Debug)]
pub struct WorldOrigin {
    /// 区块对齐的整数世界参考原点（单位：米）。
    pub origin: DVec3,
    pub initialized: bool,
    /// 活跃重心偏离当前原点超过该阈值时触发步间原点重定位。
    pub shift_threshold: f64,
}

impl Default for WorldOrigin {
    fn default() -> Self {
        Self {
            origin: DVec3::ZERO,
            initialized: false,
            shift_threshold: 512.0,
        }
    }
}

impl WorldOrigin {
    #[inline]
    pub fn snap_to_chunk(world_pos: DVec3) -> DVec3 {
        DVec3::new(
            (world_pos.x / 16.0).floor() * 16.0,
            (world_pos.y / 16.0).floor() * 16.0,
            (world_pos.z / 16.0).floor() * 16.0,
        )
    }

    pub fn ensure_initialized(&mut self, world_pos: DVec3) {
        if !self.initialized {
            self.origin = Self::snap_to_chunk(world_pos);
            self.initialized = true;
        }
    }

    #[inline]
    pub fn world_to_local(&self, world_pos: DVec3) -> Vec3 {
        let rel = world_pos - self.origin;
        Vec3::new(rel.x as f32, rel.y as f32, rel.z as f32)
    }

    #[inline]
    pub fn local_to_world(&self, local_pos: Vec3) -> DVec3 {
        DVec3::new(
            self.origin.x + local_pos.x as f64,
            self.origin.y + local_pos.y as f64,
            self.origin.z + local_pos.z as f64,
        )
    }

    #[inline]
    pub fn world_pose_to_local(&self, world_pos: DVec3, quat_xyzw: [f64; 4]) -> Pose {
        let t = self.world_to_local(world_pos);
        let q = Quat::from_xyzw(
            quat_xyzw[0] as f32,
            quat_xyzw[1] as f32,
            quat_xyzw[2] as f32,
            quat_xyzw[3] as f32,
        )
        .normalize();
        Pose::from_parts(t, q)
    }

    /// 若活跃平均位置偏离原点过远，返回需要施加到全部局部刚体的平移增量 `delta_local`。
    pub fn maybe_compute_shift(&mut self, mean_world_pos: DVec3) -> Option<Vec3> {
        if !self.initialized {
            self.origin = Self::snap_to_chunk(mean_world_pos);
            self.initialized = true;
            return None;
        }
        let dist_sq = (mean_world_pos - self.origin).length_squared();
        if dist_sq <= self.shift_threshold * self.shift_threshold {
            return None;
        }
        let new_origin = Self::snap_to_chunk(mean_world_pos);
        let shift = self.origin - new_origin;
        self.origin = new_origin;
        Some(Vec3::new(shift.x as f32, shift.y as f32, shift.z as f32))
    }
}
