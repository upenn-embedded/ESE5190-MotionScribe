#ifndef MOTIONSCRIBE_MOTION_H
#define MOTIONSCRIBE_MOTION_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define AXES 5
#define RAW_LIMIT 2048
#define STROKE_LIMIT 64
#define KNOT_LIMIT 256
#define NODE_LIMIT 512

typedef struct { int32_t x,y,stroke_id; } StrokeRecord;
typedef struct { float x,y,z; } Tip;
typedef struct { size_t count, offset[STROKE_LIMIT+1]; } Segments;
typedef enum { MOTION_OK, BAD_INPUT, BAD_STROKE_ID, FULL, BAD_CONFIG,
               OUTSIDE, UNREACHABLE, JOINT_LIMIT, TIP_ERROR, PULSE_LIMIT,
               NOT_CALIBRATED, BAD_TIMING, MOTION_BUSY, BAD_PRESET_ID, BAD_TASK_STATE } MotionStatus;
typedef enum { TRAVEL_UP, LOWER, DRAW, LIFT } Phase;
typedef struct {
    float low, high, speed, accel; /* rad, rad/s, rad/s^2 */
    float zero_rad, zero_us, us_per_rad; /* signed slope */
    uint16_t min_us,max_us;
} Axis;
typedef struct {
    float origin_x,origin_y,xx,xy,yx,yy; /* sample XY to base-frame mm */
    float paper_z,lift_mm;
    Tip lower,upper; /* calibrated rectangular workspace */
    float base_height,upper_link,fore_link,tool_along,tool_normal;
    float shoulder_offset,base_zero,elbow_offset,fixed[2]; /* servo coordinates in rad */
    float spacing,curve_error,chord_error,fk_error,corner_cos;
    uint32_t period_us;
    Axis axis[AXES];
} Model;
typedef struct { Tip p[4]; } Cubic;
typedef struct {
    Tip tip;
    float q[AXES],v[AXES],t;
    Phase phase; /* motion arriving at this node */
    bool stop;
} Node;
typedef struct { Node node[NODE_LIMIT]; size_t count; bool ready; } Trajectory;
typedef struct { size_t segment; } Cursor;
typedef uint32_t (*ClockRead)(void);
typedef struct { ClockRead clock; uint32_t spline,sampling,ik; bool (*observe)(Tip,uint8_t,uint8_t); uint8_t stroke; } StageTimes;
extern const Model reference_model; /* simulation fixture only */
extern const StrokeRecord flash_stroke[];
extern const size_t flash_count;
MotionStatus segment_records(const StrokeRecord *r,size_t n,Segments *s);
MotionStatus validate_model(const Model *m);
Tip map_point(const Model *m,StrokeRecord p);
float tip_distance(Tip a,Tip b);
float chord_distance(Tip p,Tip a,Tip b);
Tip cubic_point(const Cubic *b,float t);
Cubic curve_segment(const Tip *p,size_t n,size_t i,const Model *m,bool *corner_end);
Tip fk_tip(const Model *m,const float q[AXES]);
MotionStatus ik_tip(const Model *m,Tip p,const float previous[AXES],float q[AXES]);
MotionStatus pulses(const Model *m,const float q[AXES],uint16_t us[AXES]);
/* Single foreground planner, preallocated scratch. Start must be a known pen-up
 * tip and joint pose. The caller must hand off only a complete, ready stroke. */
MotionStatus plan_stroke(const Model *m,const StrokeRecord *r,size_t n,Tip start,
                         const float seed[AXES],Trajectory *path,StageTimes *times);
MotionStatus time_trajectory(const Model *m,Trajectory *path);
MotionStatus sample_trajectory(const Trajectory *path,Cursor *cursor,float seconds,
                               float q[AXES],float *velocity,float *acceleration);
#endif
