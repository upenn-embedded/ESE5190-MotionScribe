#ifndef MOTIONSCRIBE_V4_COORDINATION_H
#define MOTIONSCRIBE_V4_COORDINATION_H

#include "replay.h"
#include "v4_kinematics.h"

typedef struct {
    V4Geometry geometry;
    uint16_t home_us[SERVO_AXES], reference_us[SERVO_AXES];
    float reference_angle_rad[SERVO_AXES], signed_us_per_rad[SERVO_AXES];
    uint16_t safe_low_us[SERVO_AXES], safe_high_us[SERVO_AXES];
    uint16_t work_low_us[SERVO_AXES], work_high_us[SERVO_AXES];
    uint16_t transit_low_us[SERVO_AXES], transit_high_us[SERVO_AXES];
} V4MechanicalCalibration;

typedef struct {
    float paper_z_mm, preload_mm, lift_mm, transit_clearance_mm, writing_x_mm;
    float draw_z_mm, hover_z_mm, transit_z_mm;
} V4Surface;

typedef enum {
    V4_MOVE_DRAW, V4_MOVE_LOWER, V4_MOVE_LIFT, V4_MOVE_HOVER, V4_MOVE_TRANSIT, V4_MOVE_RETURN_LIFT
} V4Move;

typedef struct {
    V4Calibration legacy;
    V4Surface surface;
    float reference_angle[SERVO_AXES];
    uint16_t reference_us[SERVO_AXES];
    float signed_us_per_rad[SERVO_AXES];
    Tip home;
    ServoFrame home_pulse;
} V4PathModel;

extern const float v4_mechanical_home[SERVO_AXES];
extern const V4MechanicalCalibration v4_mechanical_calibration;

MotionStatus v4_path_model_init(V4PathModel *model);
Tip v4_path_tip(const V4PathModel *model, const ServoFrame pulse);
void v4_path_angles(const V4PathModel *model, const ServoFrame pulse, float q[SERVO_AXES]);
bool v4_path_pulse_valid(const ServoFrame pulse, bool transition);
float v4_path_rigid_clearance(const V4PathModel *model, const ServoFrame pulse);
float v4_path_spring_compression(const V4PathModel *model, const ServoFrame pulse);
bool v4_path_segment_clear(const V4PathModel *model, const ServoFrame from, const ServoFrame to);
bool v4_path_frame_load_valid(const V4PathModel *model, const ServoFrame pulse);
bool v4_path_segment_above_paper(const V4PathModel *model, const ServoFrame from,
                                const ServoFrame to);
bool v4_path_spring_limit_configured(void);
MotionStatus v4_path_solve(const V4PathModel *model, Tip tip, const ServoFrame previous,
                           V4Move move, ServoFrame pulse);
MotionStatus v4_path_solve_draw(const V4PathModel *model, Tip tip, const ServoFrame previous,
                                const ServoFrame max_step, float roll_weight, ServoFrame pulse);
MotionStatus v4_path_solve_roll(const V4PathModel *model, Tip tip, float roll, ServoFrame pulse);

#endif
