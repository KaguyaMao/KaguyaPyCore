use jni::objects::{JByteBuffer, JClass, JDoubleArray, JFloatArray, JIntArray, JLongArray};
use jni::sys::{jboolean, jdouble, jint, jlong, JNI_FALSE, JNI_TRUE};
use jni::JNIEnv;
use parking_lot::Mutex;
use slotmap::{Key, KeyData, SlotMap, new_key_type};
use spark_rapier_core::rapier3d;
use spark_rapier_core::world::{
    FrictionGroupCmd, LinkPoseRecord, LinkSpec, MultiBodySpec, PointWeightedRowCmd, ShapeSpec,
    SparkRapierWorld, StepEventRecord, WeightedRowCmd, WheelContactRecord, WorldConfig,
};
use std::cell::RefCell;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::{Arc, OnceLock};

thread_local! {
    static POSES_SCRATCH: RefCell<Vec<LinkPoseRecord>> = const { RefCell::new(Vec::new()) };
    static EVENTS_SCRATCH: RefCell<Vec<StepEventRecord>> = const { RefCell::new(Vec::new()) };
    static CONTACTS_SCRATCH: RefCell<Vec<WheelContactRecord>> = const { RefCell::new(Vec::new()) };
}

const ABI_VERSION: jint = 1;
const POSE_STRIDE_DOUBLES: usize = 15;
const EVENT_STRIDE_DOUBLES: usize = 11;
const WHEEL_CONTACT_STRIDE_DOUBLES: usize = 11;

const CMD_SET_GRAVITY: i32 = 1;
const CMD_CONFIGURE_SUSPENSION: i32 = 2;
const CMD_SET_REVOLUTE_SERVO: i32 = 3;
const CMD_UPSERT_WEIGHTED_ROW: i32 = 4;
const CMD_CONFIGURE_FRICTION_GROUP: i32 = 5;
const CMD_ADD_EXTERNAL_FORCE_TORQUE: i32 = 6;
const CMD_APPLY_POINT_IMPULSE: i32 = 7;
const CMD_APPLY_JOINT_IMPULSE: i32 = 8;
const CMD_TELEPORT_MULTIBODY: i32 = 9;
const CMD_CONFIGURE_TRACKED_DRIVE: i32 = 10;
const CMD_CONFIGURE_TRACKED_DRIVE_V2: i32 = 11;
const CMD_UPSERT_POINT_WEIGHTED_ROW: i32 = 12;
const CMD_SET_LINK_SHAPE: i32 = 13;

new_key_type! {
    struct WorldKey;
}

static WORLDS: OnceLock<Mutex<SlotMap<WorldKey, Arc<Mutex<SparkRapierWorld>>>>> = OnceLock::new();

fn worlds() -> &'static Mutex<SlotMap<WorldKey, Arc<Mutex<SparkRapierWorld>>>> {
    WORLDS.get_or_init(|| Mutex::new(SlotMap::with_key()))
}

fn get_world(handle: jlong) -> Option<Arc<Mutex<SparkRapierWorld>>> {
    if handle == 0 {
        return None;
    }
    let key = WorldKey::from(KeyData::from_ffi(handle as u64));
    worlds().lock().get(key).cloned()
}

struct BufReader<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> BufReader<'a> {
    fn new(bytes: &'a [u8]) -> Self {
        Self { bytes, pos: 0 }
    }
    fn remaining(&self) -> usize {
        self.bytes.len().saturating_sub(self.pos)
    }
    fn read_i32(&mut self) -> Option<i32> {
        let s = self.bytes.get(self.pos..self.pos + 4)?;
        self.pos += 4;
        Some(i32::from_ne_bytes(s.try_into().ok()?))
    }
    fn read_i64(&mut self) -> Option<i64> {
        let s = self.bytes.get(self.pos..self.pos + 8)?;
        self.pos += 8;
        Some(i64::from_ne_bytes(s.try_into().ok()?))
    }
    fn read_f64(&mut self) -> Option<f64> {
        let s = self.bytes.get(self.pos..self.pos + 8)?;
        self.pos += 8;
        Some(f64::from_ne_bytes(s.try_into().ok()?))
    }
    fn read_vec3(&mut self) -> Option<[f64; 3]> {
        Some([self.read_f64()?, self.read_f64()?, self.read_f64()?])
    }
    fn read_quat(&mut self) -> Option<[f64; 4]> {
        Some([
            self.read_f64()?,
            self.read_f64()?,
            self.read_f64()?,
            self.read_f64()?,
        ])
    }
}

fn decode_shape(r: &mut BufReader<'_>) -> Option<ShapeSpec> {
    let kind = r.read_i32()?;
    match kind {
        1 => Some(ShapeSpec::Box {
            hx: r.read_f64()?,
            hy: r.read_f64()?,
            hz: r.read_f64()?,
        }),
        2 => Some(ShapeSpec::Sphere {
            radius: r.read_f64()?,
        }),
        3 => Some(ShapeSpec::CapsuleY {
            radius: r.read_f64()?,
            half_height: r.read_f64()?,
        }),
        4 => Some(ShapeSpec::CylinderX {
            radius: r.read_f64()?,
            half_width: r.read_f64()?,
        }),
        5 => {
            let count = r.read_i32()?.max(0) as usize;
            let mut list = Vec::with_capacity(count);
            for _ in 0..count {
                let p = r.read_vec3()?;
                let q = r.read_quat()?;
                let s = decode_shape(r)?;
                list.push((p, q, s));
            }
            Some(ShapeSpec::Compound(list))
        }
        6 => {
            let count = r.read_i32()?.max(0) as usize;
            let mut pts = Vec::with_capacity(count);
            for _ in 0..count {
                pts.push(r.read_vec3()?);
            }
            Some(ShapeSpec::ConvexHull(pts))
        }
        _ => None,
    }
}

fn decode_multibody_spec(r: &mut BufReader<'_>) -> Option<MultiBodySpec> {
    let pos = r.read_vec3()?;
    let quat_xyzw = r.read_quat()?;
    let base_mass_kg = r.read_f64()?;
    let has_base_inertia = r.read_i32()? != 0;
    let base_inertia_diag = if has_base_inertia {
        Some(r.read_vec3()?)
    } else {
        None
    };
    let base_friction = r.read_f64()?;
    let base_restitution = r.read_f64()?;
    let linear_damping = r.read_f64()?;
    let angular_damping = r.read_f64()?;
    let self_contacts_enabled = r.read_i32()? != 0;
    let base_shape = decode_shape(r)?;
    let link_count = r.read_i32()?.max(0) as usize;
    let mut links = Vec::with_capacity(link_count);
    for _ in 0..link_count {
        let parent_index = r.read_i32()?;
        let joint_kind = r.read_i32()?;
        let anchor_parent = r.read_vec3()?;
        let anchor_child = r.read_vec3()?;
        let axis = r.read_vec3()?;
        let mass_kg = r.read_f64()?;
        let has_inertia = r.read_i32()? != 0;
        let inertia_diag = if has_inertia { Some(r.read_vec3()?) } else { None };
        let friction = r.read_f64()?;
        let restitution = r.read_f64()?;
        let lower_limit = r.read_f64()?;
        let upper_limit = r.read_f64()?;
        let spring_stiffness = r.read_f64()?;
        let spring_damping = r.read_f64()?;
        let rest_position = r.read_f64()?;
        let max_motor_force = r.read_f64()?;
        let armature = r.read_f64()?;
        let collision_group = r.read_i32()? as u32;
        let collision_mask = r.read_i32()? as u32;
        let friction_group_id = r.read_i32()?;
        let drive_enabled = r.read_i32()? != 0;
        let shape = decode_shape(r)?;
        links.push(LinkSpec {
            parent_index,
            joint_kind,
            anchor_parent,
            anchor_child,
            axis,
            mass_kg,
            inertia_diag,
            friction,
            restitution,
            lower_limit,
            upper_limit,
            spring_stiffness,
            spring_damping,
            rest_position,
            max_motor_force,
            armature,
            collision_group,
            collision_mask,
            friction_group_id,
            drive_enabled,
            shape,
        });
    }
    Some(MultiBodySpec {
        pos,
        quat_xyzw,
        base_mass_kg,
        base_inertia_diag,
        base_friction,
        base_restitution,
        linear_damping,
        angular_damping,
        self_contacts_enabled,
        base_shape,
        links,
    })
}

fn apply_command_buffer(world: &mut SparkRapierWorld, bytes: &[u8]) -> Result<(), i32> {
    let mut r = BufReader::new(bytes);
    while r.remaining() >= 4 {
        let op = r.read_i32().ok_or(-10)?;
        match op {
            CMD_SET_GRAVITY => {
                let g = r.read_vec3().ok_or(-11)?;
                world.set_gravity(g[0], g[1], g[2]);
            }
            CMD_CONFIGURE_SUSPENSION => {
                let th = r.read_i64().ok_or(-12)? as u64;
                let li = r.read_i32().ok_or(-12)?;
                let k = r.read_f64().ok_or(-12)?;
                let d = r.read_f64().ok_or(-12)?;
                let rest = r.read_f64().ok_or(-12)?;
                let lo = r.read_f64().ok_or(-12)?;
                let hi = r.read_f64().ok_or(-12)?;
                let mf = r.read_f64().ok_or(-12)?;
                world.configure_link_suspension(th, li, k, d, rest, lo, hi, mf);
            }
            CMD_SET_REVOLUTE_SERVO => {
                let th = r.read_i64().ok_or(-13)? as u64;
                let li = r.read_i32().ok_or(-13)?;
                let target_pos = r.read_f64().ok_or(-13)?;
                let target_vel = r.read_f64().ok_or(-13)?;
                let k = r.read_f64().ok_or(-13)?;
                let d = r.read_f64().ok_or(-13)?;
                let max_t = r.read_f64().ok_or(-13)?;
                world.set_revolute_servo(th, li, target_pos, target_vel, k, d, max_t);
            }
            CMD_UPSERT_WEIGHTED_ROW => {
                let th = r.read_i64().ok_or(-14)? as u64;
                let row_key = r.read_i32().ok_or(-14)?;
                let count = r.read_i32().ok_or(-14)?.max(0) as usize;
                let mut terms = Vec::with_capacity(count);
                for _ in 0..count {
                    let li = r.read_i32().ok_or(-14)?;
                    let w = r.read_f64().ok_or(-14)?;
                    terms.push((li, w));
                }
                let target_offset = r.read_f64().ok_or(-14)?;
                let min_impulse = r.read_f64().ok_or(-14)?;
                let max_impulse = r.read_f64().ok_or(-14)?;
                let erp = r.read_f64().ok_or(-14)?;
                let cfm = r.read_f64().ok_or(-14)?;
                world.upsert_weighted_row(
                    th,
                    &WeightedRowCmd {
                        row_key,
                        terms,
                        target_offset,
                        min_impulse,
                        max_impulse,
                        erp,
                        cfm,
                    },
                );
            }
            CMD_CONFIGURE_FRICTION_GROUP | CMD_CONFIGURE_TRACKED_DRIVE => {
                let th = r.read_i64().ok_or(-15)? as u64;
                let gid = r.read_i32().ok_or(-15)?;
                let speed = r.read_f64().ok_or(-15)?;
                let max_f = r.read_f64().ok_or(-15)?;
                let mu_long = r.read_f64().ok_or(-15)?;
                let mu_lat = r.read_f64().ok_or(-15)?;
                let one_way = r.read_i32().ok_or(-15)? != 0;
                let steady = if op == CMD_CONFIGURE_TRACKED_DRIVE {
                    r.read_f64().ok_or(-15)?
                } else {
                    0.0
                };
                world.configure_friction_group(
                    th,
                    &FrictionGroupCmd {
                        group_id: gid,
                        target_surface_speed: speed,
                        steady_surface_speed: steady,
                        max_total_drive_force_n: max_f,
                        longitudinal_friction: mu_long,
                        lateral_friction: mu_lat,
                        one_way_drive: one_way,
                        drive_sign: 0,
                        rolling_ratio: 0.03,
                        passive: one_way,
                    },
                );
            }
            CMD_CONFIGURE_TRACKED_DRIVE_V2 => {
                let th = r.read_i64().ok_or(-20)? as u64;
                let gid = r.read_i32().ok_or(-20)?;
                let speed = r.read_f64().ok_or(-20)?;
                let steady = r.read_f64().ok_or(-20)?;
                let max_f = r.read_f64().ok_or(-20)?;
                let mu_long = r.read_f64().ok_or(-20)?;
                let mu_lat = r.read_f64().ok_or(-20)?;
                let drive_sign = r.read_i32().ok_or(-20)?;
                let rolling_ratio = r.read_f64().ok_or(-20)?;
                let passive = r.read_i32().ok_or(-20)? != 0;
                world.configure_friction_group(
                    th,
                    &FrictionGroupCmd {
                        group_id: gid,
                        target_surface_speed: speed,
                        steady_surface_speed: steady,
                        max_total_drive_force_n: max_f,
                        longitudinal_friction: mu_long,
                        lateral_friction: mu_lat,
                        one_way_drive: passive,
                        drive_sign,
                        rolling_ratio,
                        passive,
                    },
                );
            }
            CMD_UPSERT_POINT_WEIGHTED_ROW => {
                let th = r.read_i64().ok_or(-21)? as u64;
                let row_key = r.read_i32().ok_or(-21)?;
                let world_point = r.read_vec3().ok_or(-21)?;
                let lin_dir = r.read_vec3().ok_or(-21)?;
                let count = r.read_i32().ok_or(-21)?.max(0) as usize;
                let mut terms = Vec::with_capacity(count);
                for _ in 0..count {
                    let li = r.read_i32().ok_or(-21)?;
                    let w = r.read_f64().ok_or(-21)?;
                    terms.push((li, w));
                }
                let pos_error = r.read_f64().ok_or(-21)?;
                let target_vel = r.read_f64().ok_or(-21)?;
                let spring_stiffness = r.read_f64().ok_or(-21)?;
                let spring_damping = r.read_f64().ok_or(-21)?;
                let min_force_n = r.read_f64().ok_or(-21)?;
                let max_force_n = r.read_f64().ok_or(-21)?;
                let erp = r.read_f64().ok_or(-21)?;
                let cfm = r.read_f64().ok_or(-21)?;
                world.upsert_point_weighted_row(
                    th,
                    &PointWeightedRowCmd {
                        row_key,
                        world_point,
                        lin_dir,
                        terms,
                        pos_error,
                        target_vel,
                        spring_stiffness,
                        spring_damping,
                        min_force_n,
                        max_force_n,
                        erp,
                        cfm,
                    },
                );
            }
            CMD_ADD_EXTERNAL_FORCE_TORQUE => {
                let th = r.read_i64().ok_or(-16)? as u64;
                let li = r.read_i32().ok_or(-16)?;
                let f = r.read_vec3().ok_or(-16)?;
                let t = r.read_vec3().ok_or(-16)?;
                world.add_external_force_torque(
                    th,
                    li,
                    rapier3d::glamx::DVec3::new(f[0], f[1], f[2]),
                    rapier3d::glamx::DVec3::new(t[0], t[1], t[2]),
                );
            }
            CMD_APPLY_POINT_IMPULSE => {
                let th = r.read_i64().ok_or(-17)? as u64;
                let li = r.read_i32().ok_or(-17)?;
                let imp = r.read_vec3().ok_or(-17)?;
                let pt = r.read_vec3().ok_or(-17)?;
                world.apply_point_impulse(
                    th,
                    li,
                    rapier3d::glamx::DVec3::new(imp[0], imp[1], imp[2]),
                    rapier3d::glamx::DVec3::new(pt[0], pt[1], pt[2]),
                );
            }
            CMD_APPLY_JOINT_IMPULSE => {
                let th = r.read_i64().ok_or(-18)? as u64;
                let li = r.read_i32().ok_or(-18)?;
                let imp = r.read_f64().ok_or(-18)?;
                world.apply_joint_impulse(th, li, imp);
            }
            CMD_TELEPORT_MULTIBODY => {
                let th = r.read_i64().ok_or(-19)? as u64;
                let p = r.read_vec3().ok_or(-19)?;
                let q = r.read_quat().ok_or(-19)?;
                let clr = r.read_i32().ok_or(-19)? != 0;
                world.teleport_multibody(th, rapier3d::glamx::DVec3::new(p[0], p[1], p[2]), q, clr);
            }
            CMD_SET_LINK_SHAPE => {
                let th = r.read_i64().ok_or(-20)? as u64;
                let li = r.read_i32().ok_or(-20)?;
                let shape = decode_shape(&mut r).ok_or(-20)?;
                world.set_link_shape(th, li, &shape);
            }
            _ => return Err(-99),
        }
    }
    Ok(())
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_cn_solarmoon_spark_1core_physics_backend_rapier_RapierJniBridge_nativeAbiVersion(
    _env: JNIEnv<'_>,
    _cls: JClass<'_>,
) -> jint {
    ABI_VERSION
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_cn_solarmoon_spark_1core_physics_backend_rapier_RapierJniBridge_nativeCreateWorld(
    _env: JNIEnv<'_>,
    _cls: JClass<'_>,
    gx: jdouble,
    gy: jdouble,
    gz: jdouble,
    worker_threads: jint,
    solver_iterations: jint,
    impact_threshold: jdouble,
) -> jlong {
    catch_unwind(AssertUnwindSafe(|| {
        let cfg = WorldConfig {
            gravity: rapier3d::glamx::DVec3::new(gx, gy, gz),
            worker_threads: worker_threads.max(0) as usize,
            solver_iterations: solver_iterations.max(4) as usize,
            impact_event_threshold_ns: impact_threshold,
        };
        let world = Arc::new(Mutex::new(SparkRapierWorld::new(cfg)));
        let key = worlds().lock().insert(world);
        key.data().as_ffi() as jlong
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_cn_solarmoon_spark_1core_physics_backend_rapier_RapierJniBridge_nativeDestroyWorld(
    _env: JNIEnv<'_>,
    _cls: JClass<'_>,
    world_handle: jlong,
) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if world_handle != 0 {
            let key = WorldKey::from(KeyData::from_ffi(world_handle as u64));
            worlds().lock().remove(key);
        }
    }));
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_cn_solarmoon_spark_1core_physics_backend_rapier_RapierJniBridge_nativeCreateStaticBox(
    _env: JNIEnv<'_>,
    _cls: JClass<'_>,
    world_handle: jlong,
    cx: jdouble,
    cy: jdouble,
    cz: jdouble,
    hx: jdouble,
    hy: jdouble,
    hz: jdouble,
    friction: jdouble,
) -> jlong {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(w) = get_world(world_handle) else {
            return 0;
        };
        let mut world = w.lock();
        world.create_static_box(
            rapier3d::glamx::DVec3::new(cx, cy, cz),
            rapier3d::glamx::DVec3::new(hx, hy, hz),
            friction,
        ) as jlong
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_cn_solarmoon_spark_1core_physics_backend_rapier_RapierJniBridge_nativeCreateStaticTriMesh<
    'local,
>(
    env: JNIEnv<'local>,
    _cls: JClass<'local>,
    world_handle: jlong,
    vertices: JFloatArray<'local>,
    indices: JIntArray<'local>,
    fix_internal_edges: jboolean,
    px: jdouble,
    py: jdouble,
    pz: jdouble,
    qx: jdouble,
    qy: jdouble,
    qz: jdouble,
    qw: jdouble,
    friction: jdouble,
) -> jlong {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(w) = get_world(world_handle) else {
            return 0;
        };
        let v_len = env.get_array_length(&vertices).unwrap_or(0) as usize;
        let i_len = env.get_array_length(&indices).unwrap_or(0) as usize;
        let mut v_buf = vec![0.0f32; v_len];
        let mut i_buf = vec![0i32; i_len];
        if env.get_float_array_region(&vertices, 0, &mut v_buf).is_err()
            || env.get_int_array_region(&indices, 0, &mut i_buf).is_err()
        {
            return 0;
        }
        let u_buf: Vec<u32> = i_buf.into_iter().map(|x| x.max(0) as u32).collect();
        let mut world = w.lock();
        world.create_static_trimesh(
            &v_buf,
            &u_buf,
            fix_internal_edges != JNI_FALSE,
            rapier3d::glamx::DVec3::new(px, py, pz),
            [qx, qy, qz, qw],
            friction,
        ) as jlong
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_cn_solarmoon_spark_1core_physics_backend_rapier_RapierJniBridge_nativeUpdateStaticTriMesh<
    'local,
>(
    env: JNIEnv<'local>,
    _cls: JClass<'local>,
    world_handle: jlong,
    collider_handle: jlong,
    vertices: JFloatArray<'local>,
    indices: JIntArray<'local>,
    fix_internal_edges: jboolean,
    px: jdouble,
    py: jdouble,
    pz: jdouble,
    qx: jdouble,
    qy: jdouble,
    qz: jdouble,
    qw: jdouble,
    friction: jdouble,
) -> jboolean {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(w) = get_world(world_handle) else {
            return JNI_FALSE;
        };
        let v_len = env.get_array_length(&vertices).unwrap_or(0) as usize;
        let i_len = env.get_array_length(&indices).unwrap_or(0) as usize;
        let mut v_buf = vec![0.0f32; v_len];
        let mut i_buf = vec![0i32; i_len];
        if env.get_float_array_region(&vertices, 0, &mut v_buf).is_err()
            || env.get_int_array_region(&indices, 0, &mut i_buf).is_err()
        {
            return JNI_FALSE;
        }
        let u_buf: Vec<u32> = i_buf.into_iter().map(|x| x.max(0) as u32).collect();
        let mut world = w.lock();
        let ok = world.update_static_trimesh(
            collider_handle as u64,
            &v_buf,
            &u_buf,
            fix_internal_edges != JNI_FALSE,
            rapier3d::glamx::DVec3::new(px, py, pz),
            [qx, qy, qz, qw],
            friction,
        );
        if ok { JNI_TRUE } else { JNI_FALSE }
    }))
    .unwrap_or(JNI_FALSE)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_cn_solarmoon_spark_1core_physics_backend_rapier_RapierJniBridge_nativeRemoveStaticCollider(
    _env: JNIEnv<'_>,
    _cls: JClass<'_>,
    world_handle: jlong,
    collider_handle: jlong,
) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if let Some(w) = get_world(world_handle) {
            w.lock().remove_static_collider(collider_handle as u64);
        }
    }));
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_cn_solarmoon_spark_1core_physics_backend_rapier_RapierJniBridge_nativeCreateMultiBody<
    'local,
>(
    env: JNIEnv<'local>,
    _cls: JClass<'local>,
    world_handle: jlong,
    spec_buf: JByteBuffer<'local>,
    spec_bytes: jint,
) -> jlong {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(w) = get_world(world_handle) else {
            return 0;
        };
        let Ok(ptr) = env.get_direct_buffer_address(&spec_buf) else {
            return 0;
        };
        let Ok(cap) = env.get_direct_buffer_capacity(&spec_buf) else {
            return 0;
        };
        let len = (spec_bytes.max(0) as usize).min(cap);
        let slice = unsafe { std::slice::from_raw_parts(ptr, len) };
        let mut reader = BufReader::new(slice);
        let Some(spec) = decode_multibody_spec(&mut reader) else {
            return 0;
        };
        w.lock().create_multibody(&spec) as jlong
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_cn_solarmoon_spark_1core_physics_backend_rapier_RapierJniBridge_nativeRemoveMultiBody(
    _env: JNIEnv<'_>,
    _cls: JClass<'_>,
    world_handle: jlong,
    tree_handle: jlong,
) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if let Some(w) = get_world(world_handle) {
            w.lock().remove_multibody(tree_handle as u64);
        }
    }));
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_cn_solarmoon_spark_1core_physics_backend_rapier_RapierJniBridge_nativeStepBatch<
    'local,
>(
    env: JNIEnv<'local>,
    _cls: JClass<'local>,
    world_handle: jlong,
    fixed_dt_seconds: jdouble,
    substeps: jint,
    cmd_buf: JByteBuffer<'local>,
    cmd_bytes: jint,
    out_pose_buf: JByteBuffer<'local>,
    max_pose_records: jint,
    out_event_buf: JByteBuffer<'local>,
    max_event_records: jint,
    out_stats6: JLongArray<'local>,
) -> jint {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(w) = get_world(world_handle) else {
            return -1;
        };
        let mut world = w.lock();

        if cmd_bytes > 0 {
            let Ok(ptr) = env.get_direct_buffer_address(&cmd_buf) else {
                return -2;
            };
            let Ok(cap) = env.get_direct_buffer_capacity(&cmd_buf) else {
                return -2;
            };
            let len = (cmd_bytes as usize).min(cap);
            let slice = unsafe { std::slice::from_raw_parts(ptr, len) };
            if let Err(code) = apply_command_buffer(&mut world, slice) {
                return code;
            }
        }

        let max_poses = max_pose_records.max(0) as usize;
        let max_events = max_event_records.max(0) as usize;
        POSES_SCRATCH.with(|poses_cell| {
            EVENTS_SCRATCH.with(|events_cell| {
                let mut poses = poses_cell.borrow_mut();
                if poses.len() < max_poses {
                    poses.resize(max_poses, LinkPoseRecord::default());
                }
                let mut events = events_cell.borrow_mut();
                if events.len() < max_events {
                    events.resize(max_events, StepEventRecord::default());
                }

                let stats = world.step_batch(
                    fixed_dt_seconds,
                    substeps,
                    &mut poses[..max_poses],
                    &mut events[..max_events],
                );

                if stats.pose_records_written > 0 {
                    let Ok(ptr) = env.get_direct_buffer_address(&out_pose_buf) else {
                        return -3;
                    };
                    let Ok(cap) = env.get_direct_buffer_capacity(&out_pose_buf) else {
                        return -3;
                    };
                    let needed_bytes = stats.pose_records_written * POSE_STRIDE_DOUBLES * 8;
                    if needed_bytes <= cap {
                        let out_f64 = unsafe {
                            std::slice::from_raw_parts_mut(
                                ptr as *mut f64,
                                stats.pose_records_written * POSE_STRIDE_DOUBLES,
                            )
                        };
                        for (i, rec) in poses[..stats.pose_records_written].iter().enumerate() {
                            let b = i * POSE_STRIDE_DOUBLES;
                            out_f64[b] = rec.pos[0];
                            out_f64[b + 1] = rec.pos[1];
                            out_f64[b + 2] = rec.pos[2];
                            out_f64[b + 3] = rec.quat_xyzw[0];
                            out_f64[b + 4] = rec.quat_xyzw[1];
                            out_f64[b + 5] = rec.quat_xyzw[2];
                            out_f64[b + 6] = rec.quat_xyzw[3];
                            out_f64[b + 7] = rec.lin_vel[0];
                            out_f64[b + 8] = rec.lin_vel[1];
                            out_f64[b + 9] = rec.lin_vel[2];
                            out_f64[b + 10] = rec.ang_vel[0];
                            out_f64[b + 11] = rec.ang_vel[1];
                            out_f64[b + 12] = rec.ang_vel[2];
                            out_f64[b + 13] = rec.joint_coord;
                            out_f64[b + 14] = f64::from_bits(rec.flags as u64);
                        }
                    }
                }

                if stats.event_records_written > 0 {
                    if let (Ok(ptr), Ok(cap)) = (
                        env.get_direct_buffer_address(&out_event_buf),
                        env.get_direct_buffer_capacity(&out_event_buf),
                    ) {
                        let needed_bytes = stats.event_records_written * EVENT_STRIDE_DOUBLES * 8;
                        if needed_bytes <= cap {
                            let out_f64 = unsafe {
                                std::slice::from_raw_parts_mut(
                                    ptr as *mut f64,
                                    stats.event_records_written * EVENT_STRIDE_DOUBLES,
                                )
                            };
                            for (i, ev) in events[..stats.event_records_written].iter().enumerate() {
                                let b = i * EVENT_STRIDE_DOUBLES;
                                out_f64[b] = ev.kind as f64;
                                out_f64[b + 1] = f64::from_bits(ev.body_a);
                                out_f64[b + 2] = f64::from_bits(ev.body_b);
                                out_f64[b + 3] = ev.link_a as f64;
                                out_f64[b + 4] = ev.world_pos[0];
                                out_f64[b + 5] = ev.world_pos[1];
                                out_f64[b + 6] = ev.world_pos[2];
                                out_f64[b + 7] = ev.normal[0];
                                out_f64[b + 8] = ev.normal[1];
                                out_f64[b + 9] = ev.normal[2];
                                out_f64[b + 10] = ev.impulse;
                            }
                        }
                    }
                }

                let stats_arr: [jlong; 6] = [
                    stats.substeps_executed as jlong,
                    stats.native_nanos as jlong,
                    stats.active_trees as jlong,
                    stats.pose_records_written as jlong,
                    stats.event_records_written as jlong,
                    stats.quarantined_count as jlong,
                ];
                let _ = env.set_long_array_region(&out_stats6, 0, &stats_arr);
                0
            })
        })
    }))
    .unwrap_or(-500)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_cn_solarmoon_spark_1core_physics_backend_rapier_RapierJniBridge_nativeRaycast<
    'local,
>(
    env: JNIEnv<'local>,
    _cls: JClass<'local>,
    world_handle: jlong,
    ox: jdouble,
    oy: jdouble,
    oz: jdouble,
    dx: jdouble,
    dy: jdouble,
    dz: jdouble,
    max_distance: jdouble,
    collision_mask: jint,
    out_hit8: JDoubleArray<'local>,
) -> jboolean {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(w) = get_world(world_handle) else {
            return JNI_FALSE;
        };
        let world = w.lock();
        let Some(hit) = world.raycast(
            rapier3d::glamx::DVec3::new(ox, oy, oz),
            rapier3d::glamx::DVec3::new(dx, dy, dz),
            max_distance,
            collision_mask as u32,
        ) else {
            return JNI_FALSE;
        };
        let vals: [jdouble; 8] = [
            f64::from_bits(hit.handle),
            hit.distance,
            hit.point[0],
            hit.point[1],
            hit.point[2],
            hit.normal[0],
            hit.normal[1],
            hit.normal[2],
        ];
        let _ = env.set_double_array_region(&out_hit8, 0, &vals);
        JNI_TRUE
    }))
    .unwrap_or(JNI_FALSE)
}

/// Optional extension of ABI 1. Only worlds using owner-aware terrain invoke it.
#[unsafe(no_mangle)]
pub extern "system" fn Java_cn_solarmoon_spark_1core_physics_backend_rapier_RapierJniBridge_nativeSetStaticOwners(
    env: JNIEnv<'_>,
    _cls: JClass<'_>,
    world_handle: jlong,
    collider: jlong,
    owners: JLongArray<'_>,
) -> jboolean {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(world) = get_world(world_handle) else {
            return JNI_FALSE;
        };
        let Ok(count) = env.get_array_length(&owners) else {
            return JNI_FALSE;
        };
        let mut ids = vec![0i64; count as usize];
        if env.get_long_array_region(&owners, 0, &mut ids).is_err() {
            return JNI_FALSE;
        }
        if world.lock().set_static_owners(collider as u64, &ids) {
            JNI_TRUE
        } else {
            JNI_FALSE
        }
    }))
    .unwrap_or(JNI_FALSE)
}

/// Optional extension of ABI 1. Only worlds using owner-aware terrain invoke it.
#[unsafe(no_mangle)]
pub extern "system" fn Java_cn_solarmoon_spark_1core_physics_backend_rapier_RapierJniBridge_nativeSetTerrainRidges(
    env: JNIEnv<'_>,
    _cls: JClass<'_>,
    world_handle: jlong,
    owner: jlong,
    coords: JDoubleArray<'_>,
) -> jboolean {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(world) = get_world(world_handle) else {
            return JNI_FALSE;
        };
        let Ok(count) = env.get_array_length(&coords) else {
            return JNI_FALSE;
        };
        let mut points = vec![0f64; count as usize];
        if env.get_double_array_region(&coords, 0, &mut points).is_err() {
            return JNI_FALSE;
        }
        if world.lock().set_terrain_ridges(owner as u64, &points) {
            JNI_TRUE
        } else {
            JNI_FALSE
        }
    }))
    .unwrap_or(JNI_FALSE)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_cn_solarmoon_spark_1core_physics_backend_rapier_RapierJniBridge_nativeSupportsTrackedDrive(
    _env: JNIEnv<'_>,
    _cls: JClass<'_>,
) -> jboolean {
    JNI_TRUE
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_cn_solarmoon_spark_1core_physics_backend_rapier_RapierJniBridge_nativeReadWheelContacts<
    'local,
>(
    env: JNIEnv<'local>,
    _cls: JClass<'local>,
    world_handle: jlong,
    tree_handle: jlong,
    out_buf: JByteBuffer<'local>,
    max_records: jint,
) -> jint {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(w) = get_world(world_handle) else {
            return -1;
        };
        let cap = max_records.clamp(0, 512) as usize;
        if cap == 0 {
            return 0;
        }
        CONTACTS_SCRATCH.with(|cell| {
            let mut scratch = cell.borrow_mut();
            if scratch.len() < cap {
                scratch.resize(cap, WheelContactRecord::default());
            }
            let count = {
                let world = w.lock();
                world.read_multibody_wheel_contacts(tree_handle as u64, &mut scratch[..cap])
            };
            if count == 0 {
                return 0;
            }
            if let (Ok(ptr), Ok(byte_cap)) = (
                env.get_direct_buffer_address(&out_buf),
                env.get_direct_buffer_capacity(&out_buf),
            ) {
                let need_bytes = count * WHEEL_CONTACT_STRIDE_DOUBLES * 8;
                if byte_cap >= need_bytes {
                    let out_f64 = unsafe {
                        std::slice::from_raw_parts_mut(
                            ptr as *mut f64,
                            count * WHEEL_CONTACT_STRIDE_DOUBLES,
                        )
                    };
                    for i in 0..count {
                        let c = &scratch[i];
                        let b = i * WHEEL_CONTACT_STRIDE_DOUBLES;
                        out_f64[b] = c.link_index as f64;
                        out_f64[b + 1] = c.world_point[0];
                        out_f64[b + 2] = c.world_point[1];
                        out_f64[b + 3] = c.world_point[2];
                        out_f64[b + 4] = c.ground_normal[0];
                        out_f64[b + 5] = c.ground_normal[1];
                        out_f64[b + 6] = c.ground_normal[2];
                        out_f64[b + 7] = c.normal_impulse_ns;
                        out_f64[b + 8] = c.long_impulse_ns;
                        out_f64[b + 9] = c.lat_impulse_ns;
                        out_f64[b + 10] = if c.supported { 1.0 } else { 0.0 };
                    }
                    return count as jint;
                }
            }
            -2
        })
    }))
    .unwrap_or(-500)
}
