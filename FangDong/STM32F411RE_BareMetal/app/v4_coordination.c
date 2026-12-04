#include "v4_coordination.h"
#include <math.h>
#include <string.h>

#ifndef MOTIONSCRIBE_PHASE2_MODE
#define MOTIONSCRIBE_PHASE2_MODE 0
#endif

#include "v4_calibration_config.h"

#if (MOTIONSCRIBE_PHASE2_MODE == 1 || (MOTIONSCRIBE_PHASE2_MODE >= 2 && !V4_MECHANICAL_PWM_CONFIRMED)) && !defined(MOTIONSCRIBE_DISABLE_SERVO_PWM)
#error "Transition and unconfirmed mechanical profiles require PWM outputs disabled"
#endif

#if defined(MOTIONSCRIBE_COMPAT_ROLL) && !defined(MOTIONSCRIBE_DISABLE_SERVO_PWM) && !V4_COMPAT_ROLL_PWM_CONFIRMED
#error "Compatibility Roll requires a confirmed S4 calibration before enabling PWM"
#endif

#if MOTIONSCRIBE_PHASE2_MODE >= 2 || defined(MOTIONSCRIBE_COMPAT_ROLL)
static const V4Geometry *const path_geometry =
#ifdef MOTIONSCRIBE_COMPAT_ROLL
    &v4_legacy_geometry;
#else
    &v4_mechanical_calibration.geometry;
#endif

static const float contact_tilt_cap = V4_RAD(MOTIONSCRIBE_CONTACT_TILT_DEG);
static const float lift_tilt_cap = V4_RAD(V4_LIFT_TILT_DEG);
static const float transit_tilt_cap = V4_RAD(V4_TRANSIT_TILT_DEG);
#endif

#ifdef MOTIONSCRIBE_COMPAT_ROLL
static const float compat_roll_slope = V4_COMPAT_ROLL_SLOPE_US_PER_RAD;
#endif

enum { YAW, SHOULDER, ELBOW, ROLL };

static const V4Surface default_surface = {
#if MOTIONSCRIBE_PHASE2_MODE >= 2
    .paper_z_mm = V4_PAPER_Z_MM, .preload_mm = V4_PEN_PRELOAD_MM,
    .lift_mm = V4_PEN_LIFT_MM, .transit_clearance_mm = V4_TRANSIT_CLEARANCE_MM,
#else
    .paper_z_mm = V4_LEGACY_DRAW_Z_MM, .preload_mm = 0.0f,
    .lift_mm = V4_LEGACY_CLEARANCE_MM, .transit_clearance_mm = V4_LEGACY_CLEARANCE_MM,
#endif
    .writing_x_mm = V4_WRITING_CENTER_X_MM,
};

#if MOTIONSCRIBE_PHASE2_MODE >= 2
static const struct {
    float upper_radius_mm, forearm_radius_mm, holder_radius_mm;
    float rigid_extension_mm, spring_stroke_mm;
} clearances = {
    V4_UPPER_RADIUS_MM, V4_FOREARM_RADIUS_MM, V4_HOLDER_RADIUS_MM,
    V4_RIGID_EXTENSION_MM, V4_SPRING_STROKE_MM
};

#endif

const float v4_mechanical_home[SERVO_AXES] = V4_MECHANICAL_HOME_RAD;
const V4MechanicalCalibration v4_mechanical_calibration = {
    .geometry = {
        .shoulder_height_mm = V4_SHOULDER_HEIGHT_MM,
        .shoulder_forward_mm = V4_SHOULDER_FORWARD_MM,
        .shoulder_side_mm = V4_SHOULDER_SIDE_MM,
        .upper_arm_mm = V4_UPPER_ARM_MM,
        .forearm_mm = V4_FOREARM_MM,
        .clamp_offset_mm = V4_WRIST_TO_CLAMP_MM,
        .pen_length_mm = V4_PEN_LENGTH_MM,
    },
    .home_us = V4_MEASURED_HOME_US,
    .reference_us = V4_MEASURED_REF_US,
    .reference_angle_rad = V4_MEASURED_REF_ANGLE_RAD,
    .signed_us_per_rad = V4_MEASURED_SLOPE_US_PER_RAD,
    .safe_low_us = V4_MEASURED_SAFE_LOW_US,
    .safe_high_us = V4_MEASURED_SAFE_HIGH_US,
    .work_low_us = V4_MEASURED_WORK_LOW_US,
    .work_high_us = V4_MEASURED_WORK_HIGH_US,
    .transit_low_us = V4_MEASURED_TRANSIT_LOW_US,
    .transit_high_us = V4_MEASURED_TRANSIT_HIGH_US,
};

#if MOTIONSCRIBE_PHASE2_MODE >= 2 || defined(MOTIONSCRIBE_COMPAT_ROLL)
#if MOTIONSCRIBE_PHASE2_MODE == 3 || defined(MOTIONSCRIBE_COMPAT_ROLL)
static const float roll_cap = V4_RAD(V4_WRIST_ROLL_CAP_DEG);
#endif
static MotionStatus encode_pose(const V4PathModel *model, const float q[SERVO_AXES],
                                bool transition, ServoFrame pulse)
{
    ServoFrame candidate;
    for (unsigned axis = 0U; axis < SERVO_AXES; ++axis) {
        const float us = model->reference_us[axis] + model->signed_us_per_rad[axis] *
                         (q[axis] - model->reference_angle[axis]);
        if (!isfinite(us) || us < 0.5f || us >= SERVO_PERIOD_US - 0.5f) {
            return PULSE_LIMIT;
        }
        candidate[axis] = (uint16_t)lroundf(us);
    }
    if (!v4_path_pulse_valid(candidate, transition)) {
        return PULSE_LIMIT;
    }
    memcpy(pulse, candidate, sizeof candidate);
    return MOTION_OK;
}

#if !defined(MOTIONSCRIBE_DISABLE_SERVO_PWM) && MOTIONSCRIBE_PHASE2_MODE >= 2
static float rigid_clearance(const V4PathModel *model, const float q[SERVO_AXES]);

static bool valid_calibration(const V4PathModel *model)
{
    const V4MechanicalCalibration *c = &v4_mechanical_calibration;
    if (!(clearances.spring_stroke_mm > 0.0f) ||
        clearances.spring_stroke_mm < model->surface.preload_mm ||
        !(isfinite(clearances.upper_radius_mm) && clearances.upper_radius_mm > 0.0f &&
          isfinite(clearances.forearm_radius_mm) && clearances.forearm_radius_mm > 0.0f &&
          isfinite(clearances.holder_radius_mm) && clearances.holder_radius_mm > 0.0f &&
          isfinite(clearances.rigid_extension_mm) && clearances.rigid_extension_mm >= 0.0f)) {
        return false;
    }
    for (unsigned axis = 0; axis < SERVO_AXES; ++axis) {
        if (c->safe_low_us[axis] == 0U || c->safe_high_us[axis] >= SERVO_PERIOD_US ||
            c->work_low_us[axis] < c->safe_low_us[axis] ||
            c->work_high_us[axis] > c->safe_high_us[axis] ||
            c->work_low_us[axis] > c->work_high_us[axis] ||
            c->transit_low_us[axis] < c->safe_low_us[axis] ||
            c->transit_high_us[axis] > c->safe_high_us[axis] ||
            c->transit_low_us[axis] > c->work_low_us[axis] ||
            c->transit_high_us[axis] < c->work_high_us[axis] ||
            c->home_us[axis] < c->transit_low_us[axis] ||
            c->home_us[axis] > c->transit_high_us[axis] ||
            c->reference_us[axis] < c->safe_low_us[axis] ||
            c->reference_us[axis] > c->safe_high_us[axis] ||
            !isfinite(c->reference_angle_rad[axis]) ||
            !isfinite(c->signed_us_per_rad[axis]) || c->signed_us_per_rad[axis] == 0.0f ||
            fabsf((float)model->home_pulse[axis] - c->home_us[axis]) > V4_HOME_FIT_TOLERANCE_US) {
            return false;
        }
    }
    float home_q[SERVO_AXES];
    v4_path_angles(model, model->home_pulse, home_q);
    return rigid_clearance(model, home_q) > 0.0f &&
           v4_path_spring_compression(model, model->home_pulse) == 0.0f;
}
#endif
#endif

MotionStatus v4_path_model_init(V4PathModel *model)
{
#if MOTIONSCRIBE_PHASE2_MODE >= 2
    const V4Geometry *g = &v4_mechanical_calibration.geometry;
    if (!isfinite(g->shoulder_height_mm) || !isfinite(g->shoulder_forward_mm) ||
        !isfinite(g->shoulder_side_mm) ||
        !(g->upper_arm_mm > 0.0f && g->forearm_mm > 0.0f &&
          g->clamp_offset_mm >= 0.0f && g->pen_length_mm > 0.0f) ||
        !isfinite(clearances.spring_stroke_mm) || clearances.spring_stroke_mm < 0.0f ||
        !(contact_tilt_cap > 0.0f && contact_tilt_cap <= lift_tilt_cap &&
          lift_tilt_cap <= transit_tilt_cap && transit_tilt_cap < V4_HALF_PI)) {
        return BAD_CONFIG;
    }
#endif
    model->surface = default_surface;
    V4Surface *surface = &model->surface;
    if (!isfinite(surface->paper_z_mm) || surface->preload_mm < 0.0f ||
        !isfinite(surface->preload_mm) || !isfinite(surface->lift_mm) || surface->lift_mm <= 0.0f ||
        !isfinite(surface->transit_clearance_mm) || surface->transit_clearance_mm < surface->lift_mm) {
        return BAD_CONFIG;
    }
    surface->draw_z_mm = surface->paper_z_mm - surface->preload_mm;
    surface->hover_z_mm = surface->paper_z_mm + surface->lift_mm;
    surface->transit_z_mm = surface->paper_z_mm + surface->transit_clearance_mm;
    MotionStatus status = v4_calibration_init(&model->legacy);
    if (status != MOTION_OK) {
        return status;
    }

    v4_legacy_reference(&model->legacy, model->reference_angle, model->reference_us,
                        model->signed_us_per_rad);
#if MOTIONSCRIBE_PHASE2_MODE >= 2
    // PWM-off 构建沿用旧参考，便于观察待校准数值。
    model->signed_us_per_rad[ROLL] = V4_NOMINAL_ROLL_SLOPE;
    const V4MechanicalCalibration *c = &v4_mechanical_calibration;
    for (unsigned axis = 0U; axis < SERVO_AXES; ++axis) {
        if (c->reference_us[axis] != 0U && c->signed_us_per_rad[axis] != 0.0f) {
            model->reference_angle[axis] = c->reference_angle_rad[axis];
            model->reference_us[axis] = c->reference_us[axis];
            model->signed_us_per_rad[axis] = c->signed_us_per_rad[axis];
        }
    }
    model->home = v4_joint_fk(&c->geometry, v4_mechanical_home);
    status = encode_pose(model, v4_mechanical_home, true, model->home_pulse);
#ifndef MOTIONSCRIBE_DISABLE_SERVO_PWM
    if (status == MOTION_OK && !valid_calibration(model)) {
        return BAD_CONFIG;
    }
#endif
    return status;
#else
#ifdef MOTIONSCRIBE_COMPAT_ROLL
    if (!isfinite(compat_roll_slope) || compat_roll_slope == 0.0f) {
        return BAD_CONFIG;
    }
    if (V4_COMPAT_ROLL_LOW_US == 0U || V4_COMPAT_ROLL_LOW_US >= V4_WRIST_ZERO_US ||
        V4_COMPAT_ROLL_HIGH_US <= V4_WRIST_ZERO_US || V4_COMPAT_ROLL_HIGH_US >= SERVO_PERIOD_US) {
        return BAD_CONFIG;
    }
    model->signed_us_per_rad[ROLL] = compat_roll_slope;
#endif
    model->home = (Tip)V4_LEGACY_START_TIP;
    model->home_pulse[ROLL] = model->reference_us[ROLL];
    return v4_tip_to_pwm(model->home, &model->legacy, &v4_hover_limits, model->home_pulse);
#endif
}

void v4_path_angles(const V4PathModel *model, const ServoFrame pulse, float q[SERVO_AXES])
{
    for (unsigned axis = 0U; axis < SERVO_AXES; ++axis) {
        const float slope = model->signed_us_per_rad[axis];
        q[axis] = model->reference_angle[axis];
        if (slope != 0.0f) {
            q[axis] += ((int)pulse[axis] - model->reference_us[axis]) / slope;
        }
    }
}

#if MOTIONSCRIBE_PHASE2_MODE >= 2
static Tip pen_axis(const float q[SERVO_AXES])
{
    const float phi = V4_HALF_PI - q[SHOULDER] - q[ELBOW];
    const float r = sinf(phi) * cosf(q[ROLL]), s = sinf(q[ROLL]);
    const float cy = cosf(q[YAW]), sy = sinf(q[YAW]);
    return (Tip){r * cy - s * sy, r * sy + s * cy, -cosf(phi) * cosf(q[ROLL])};
}

static float spring_compression(const V4Surface *surface, Tip free_tip, Tip axis)
{
    const float penetration = surface->paper_z_mm - free_tip.z;
    if (penetration <= 0.0f) {
        return 0.0f;
    }
    return axis.z < -0.05f ? penetration / -axis.z : INFINITY;
}

static bool spring_load_valid(float compression)
{
    return isfinite(compression) &&
           (clearances.spring_stroke_mm == 0.0f || compression <= clearances.spring_stroke_mm);
}

// 路径坐标保留未压缩 TCP 的 Z；接触时 XY 用笔尖在纸面上的位置。
static Tip contact_tip(const V4Surface *surface, Tip free_tip, Tip axis)
{
    const float compression = spring_compression(surface, free_tip, axis);
    if (compression == 0.0f) {
        return free_tip;
    }
    return (Tip){free_tip.x - compression * axis.x, free_tip.y - compression * axis.y, free_tip.z};
}

static float rigid_clearance(const V4PathModel *model, const float q[SERVO_AXES])
{
    const V4Geometry *g = &v4_mechanical_calibration.geometry;
    const float shoulder = g->shoulder_height_mm;
    const float phi = V4_HALF_PI - q[SHOULDER] - q[ELBOW];
    const float elbow = shoulder + g->upper_arm_mm * cosf(q[SHOULDER]);
    const float wrist = elbow + g->forearm_mm * sinf(phi);
    const float clamp = wrist + g->clamp_offset_mm * sinf(phi);
    const float rigid_end = clamp + clearances.rigid_extension_mm * pen_axis(q).z;
    const float upper_z = fminf(shoulder, elbow) - clearances.upper_radius_mm;
    const float forearm_z = fminf(elbow, wrist) - clearances.forearm_radius_mm;
    const float holder_z = fminf(wrist, fminf(clamp, rigid_end)) - clearances.holder_radius_mm;
    const float floor_z = fmaxf(V4_BASE_TOP_MM, model->surface.paper_z_mm);
    return fminf(upper_z, fminf(forearm_z, holder_z)) - floor_z;
}
#endif

Tip v4_path_tip(const V4PathModel *model, const ServoFrame pulse)
{
#if MOTIONSCRIBE_PHASE2_MODE >= 2
    float q[SERVO_AXES];
    v4_path_angles(model, pulse, q);
    return contact_tip(&model->surface, v4_joint_fk(&v4_mechanical_calibration.geometry, q),
                       pen_axis(q));
#else
#ifdef MOTIONSCRIBE_COMPAT_ROLL
    float q[SERVO_AXES];
    v4_path_angles(model, pulse, q);
    return v4_joint_fk(path_geometry, q);
#else
    return v4_pwm_to_tip(pulse, &model->legacy);
#endif
#endif
}

float v4_path_rigid_clearance(const V4PathModel *model, const ServoFrame pulse)
{
#if MOTIONSCRIBE_PHASE2_MODE >= 2
    float q[SERVO_AXES];
    v4_path_angles(model, pulse, q);
    return rigid_clearance(model, q);
#else
    (void)model;
    (void)pulse;
    return INFINITY;
#endif
}

float v4_path_spring_compression(const V4PathModel *model, const ServoFrame pulse)
{
#if MOTIONSCRIBE_PHASE2_MODE >= 2
    float q[SERVO_AXES];
    v4_path_angles(model, pulse, q);
    return spring_compression(&model->surface, v4_joint_fk(&v4_mechanical_calibration.geometry, q),
                              pen_axis(q));
#else
    (void)model;
    (void)pulse;
    return 0.0f;
#endif
}

bool v4_path_segment_clear(const V4PathModel *model, const ServoFrame from, const ServoFrame to)
{
#if MOTIONSCRIBE_PHASE2_MODE >= 2
    float a[SERVO_AXES], b[SERVO_AXES];
    v4_path_angles(model, from, a);
    v4_path_angles(model, to, b);
    // 每段线性关节插值的保守 Z 位移上界，覆盖量化插帧之间的刚体净空。
    const V4Geometry *g = &v4_mechanical_calibration.geometry;
    const float forward_mm = g->forearm_mm + g->clamp_offset_mm;
    const float ext = clearances.rigid_extension_mm;
    const float dz = (g->upper_arm_mm + forward_mm + ext) * fabsf(b[SHOULDER] - a[SHOULDER])
                   + (forward_mm + ext) * fabsf(b[ELBOW] - a[ELBOW])
                   + ext * fabsf(b[ROLL] - a[ROLL]);
    return fminf(rigid_clearance(model, a), rigid_clearance(model, b)) > dz;
#else
    (void)model;
    (void)from;
    (void)to;
    return true;
#endif
}

bool v4_path_spring_limit_configured(void)
{
#if MOTIONSCRIBE_PHASE2_MODE >= 2
    return clearances.spring_stroke_mm > 0.0f;
#else
    return false;
#endif
}

bool v4_path_frame_load_valid(const V4PathModel *model, const ServoFrame pulse)
{
#if MOTIONSCRIBE_PHASE2_MODE >= 2
    return spring_load_valid(v4_path_spring_compression(model, pulse));
#else
    (void)model;
    (void)pulse;
    return true;
#endif
}

bool v4_path_pulse_valid(const ServoFrame pulse, bool transition)
{
#if MOTIONSCRIBE_PHASE2_MODE >= 2
    const V4MechanicalCalibration *c = &v4_mechanical_calibration;
    const uint16_t *low = transition ? c->transit_low_us : c->work_low_us;
    const uint16_t *high = transition ? c->transit_high_us : c->work_high_us;
    for (unsigned axis = 0U; axis < SERVO_AXES; ++axis) {
        unsigned lo = low[axis] > c->safe_low_us[axis] ? low[axis] : c->safe_low_us[axis];
        if (lo == 0U) {
            lo = 1U;
        }
        unsigned hi = SERVO_PERIOD_US - 1U;
        if (c->safe_high_us[axis] != 0U && c->safe_high_us[axis] < hi) {
            hi = c->safe_high_us[axis];
        }
        if (high[axis] != 0U && high[axis] < hi) {
            hi = high[axis];
        }
        if (!v4_check_pulse(axis, pulse[axis], lo, hi)) {
            return false;
        }
    }
    return true;
#else
    (void)transition;
#ifdef MOTIONSCRIBE_COMPAT_ROLL
    const unsigned span = (unsigned)fminf(fabsf(compat_roll_slope) * roll_cap, V4_WRIST_ZERO_US - 1U);
    const unsigned lo = V4_WRIST_ZERO_US - span;
    const unsigned hi = V4_WRIST_ZERO_US + span;
    if (!v4_check_pulse(ROLL, pulse[ROLL], V4_COMPAT_ROLL_LOW_US, V4_COMPAT_ROLL_HIGH_US)) {
        return false;
    }
    return v4_check_pulse(ROLL, pulse[ROLL], lo, hi) &&
           v4_pulse_within_limits(pulse, &v4_hover_limits);
#else
    return v4_check_pulse(ROLL, pulse[ROLL], V4_WRIST_ZERO_US, V4_WRIST_ZERO_US) &&
           v4_pulse_within_limits(pulse, &v4_hover_limits);
#endif
#endif
}

#if MOTIONSCRIBE_PHASE2_MODE >= 2 || defined(MOTIONSCRIBE_COMPAT_ROLL)
static MotionStatus solve_roll(const V4PathModel *model, Tip tip, float roll, V4Move move,
                               ServoFrame pulse, float q[SERVO_AXES])
{
    const V4Geometry *geometry = path_geometry;
    const V4Surface *surface = &model->surface;
#ifdef MOTIONSCRIBE_COMPAT_ROLL
    if (fabsf(roll) > roll_cap) {
        return JOINT_LIMIT;
    }
    const MotionStatus ik = v4_joint_ik(geometry, tip, roll, q);
    if (ik != MOTION_OK) {
        return ik;
    }
    if (tip_distance(v4_joint_fk(geometry, q), tip) > 0.05f) {
        return TIP_ERROR;
    }
#else
    Tip free_target = tip;
    const unsigned iterations = tip.z < surface->paper_z_mm ? 4U : 1U;
    for (unsigned i = 0U; i < iterations; ++i) {
        const MotionStatus status = v4_joint_ik(geometry, free_target, roll, q);
        if (status != MOTION_OK) {
            return status;
        }
        if (i + 1U < iterations) {
            const Tip axis = pen_axis(q);
            const float compression = spring_compression(surface, tip, axis);
            if (!isfinite(compression)) {
                return JOINT_LIMIT;
            }
            free_target.x = tip.x + compression * axis.x;
            free_target.y = tip.y + compression * axis.y;
        }
    }
    if (tip_distance(contact_tip(surface, v4_joint_fk(geometry, q), pen_axis(q)), tip) > 0.05f) {
        return TIP_ERROR;
    }
#endif
    const bool transition = move == V4_MOVE_TRANSIT || move == V4_MOVE_RETURN_LIFT;
    const MotionStatus status = encode_pose(model, q, transition, pulse);
    if (status != MOTION_OK) {
        return status;
    }
    v4_path_angles(model, pulse, q);
    float tilt_cap = move == V4_MOVE_TRANSIT ? transit_tilt_cap : lift_tilt_cap;
    if (move == V4_MOVE_DRAW || move == V4_MOVE_LOWER || tip.z <= surface->paper_z_mm) {
        tilt_cap = contact_tilt_cap;
    }
#ifdef MOTIONSCRIBE_COMPAT_ROLL
    if (v4_pen_tilt(q) > tilt_cap) {
        return JOINT_LIMIT;
    }
    return tip_distance(v4_joint_fk(geometry, q), tip) <= 0.35f ? MOTION_OK : TIP_ERROR;
#else
    if (v4_pen_tilt(q) > tilt_cap || rigid_clearance(model, q) <= 0.0f) {
        return JOINT_LIMIT;
    }
    const Tip free_tip = v4_joint_fk(geometry, q);
    const Tip axis = pen_axis(q);
    if (!spring_load_valid(spring_compression(surface, free_tip, axis))) {
        return JOINT_LIMIT;
    }
    return tip_distance(contact_tip(surface, free_tip, axis), tip) <= 0.35f ? MOTION_OK : TIP_ERROR;
#endif
}
#endif

MotionStatus v4_path_solve_roll(const V4PathModel *model, Tip tip, float roll, ServoFrame pulse)
{
#if MOTIONSCRIBE_PHASE2_MODE >= 2 || defined(MOTIONSCRIBE_COMPAT_ROLL)
    float q[SERVO_AXES];
    return solve_roll(model, tip, roll, V4_MOVE_TRANSIT, pulse, q);
#else
    (void)roll;
    pulse[ROLL] = model->reference_us[ROLL];
    return v4_tip_to_pwm(tip, &model->legacy, &v4_hover_limits, pulse);
#endif
}

MotionStatus v4_path_solve(const V4PathModel *model, Tip tip, const ServoFrame previous,
                           V4Move move, ServoFrame pulse)
{
#if MOTIONSCRIBE_PHASE2_MODE < 2 && !defined(MOTIONSCRIBE_COMPAT_ROLL)
    (void)previous;
    pulse[ROLL] = model->reference_us[ROLL];
    (void)move;
    return v4_tip_to_pwm(tip, &model->legacy, &v4_hover_limits, pulse);
#elif MOTIONSCRIBE_PHASE2_MODE == 2
    (void)previous;
    float q[SERVO_AXES];
    return solve_roll(model, tip, 0.0f, move, pulse, q);
#else
    float old[SERVO_AXES], q[SERVO_AXES];
    v4_path_angles(model, previous, old);
    if (move != V4_MOVE_DRAW) {
        const MotionStatus status = solve_roll(model, tip, old[ROLL], move, pulse, q);
#ifdef MOTIONSCRIBE_COMPAT_ROLL
        if (status == PULSE_LIMIT && move == V4_MOVE_TRANSIT && tip.z >= model->surface.transit_z_mm) {
            // Give yaw back some travel at clearance height without changing the TCP.
            const float angle = copysignf(fmaxf(0.0f, fabsf(old[ROLL]) - V4_RAD(1.0f)), old[ROLL]);
            if (angle != old[ROLL]) {
                return solve_roll(model, tip, angle, move, pulse, q);
            }
        }
#endif
        return status;
    }

    // 先尝试保持当前 yaw 所需的 roll，再评估邻近角度与回中。
    const float local_side = tip.y * cosf(old[YAW]) - tip.x * sinf(old[YAW]);
    const V4Geometry *g = path_geometry;
    const float side = (local_side - g->shoulder_side_mm) / g->pen_length_mm;
    // 半个 PWM 刻度留给四舍五入，最终下发的角度亦不跨 Roll 上限。
    const float max_roll = fmaxf(0.0f, roll_cap - 0.5f / fabsf(model->signed_us_per_rad[ROLL]));
    const float bound = sinf(max_roll);
    const float assist = asinf(fmaxf(-bound, fminf(bound, side)));
    const float low = fmaxf(-max_roll, old[ROLL] - V4_RAD(V4_ROLL_SEARCH_STEP_DEG));
    const float high = fminf(max_roll, old[ROLL] + V4_RAD(V4_ROLL_SEARCH_STEP_DEG));
    const float rolls[] = {old[ROLL], assist, 0.0f, old[ROLL] - V4_RAD(1.0f), old[ROLL] + V4_RAD(1.0f), low, high};

    float best = INFINITY;
    for (unsigned i = 0U; i < sizeof rolls / sizeof rolls[0]; ++i) {
        ServoFrame candidate;
        const float roll = fmaxf(low, fminf(high, rolls[i]));
        if (solve_roll(model, tip, roll, move, candidate, q) != MOTION_OK) {
            continue;
        }
        const float dyaw = fabsf(q[YAW] - old[YAW]);
        const float dpitch = fabsf(q[SHOULDER] - old[SHOULDER]) + fabsf(q[ELBOW] - old[ELBOW]);
        const float droll = fabsf(q[ROLL] - old[ROLL]);
        const float centered = fabsf(q[ROLL]);
        const float cost = 7.0f * dyaw + 0.25f * dpitch + 0.85f * droll
                         + 0.08f * centered + 0.24f * v4_pen_tilt(q);
        if (cost < best) {
            best = cost;
            memcpy(pulse, candidate, sizeof candidate);
        }
    }
    if (!isfinite(best)) {
        return JOINT_LIMIT;
    }
    return MOTION_OK;
#endif
}
