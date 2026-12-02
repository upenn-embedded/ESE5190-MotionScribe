#ifndef MOTIONSCRIBE_BOARD_H
#define MOTIONSCRIBE_BOARD_H
#include "motion.h"
typedef struct {
    bool geometry, paper_and_tool, axis_calibrations, wiring_and_rate, known_pen_up;
} Commissioning;
typedef struct {
    uint32_t done,status,strokes,records,planned,completed,node_peak,frames;
    uint32_t spline_cycles,sampling_cycles,ik_cycles,plan_peak_cycles,irq_peak_cycles;
    uint32_t frame_budget_cycles,clock_hz,plans_cycles,hold_frames,outputs_enabled;
    uint32_t ik_solves;
} MotionReport;
extern volatile MotionReport g_motion;
/* Config and records remain immutable until completion. Only a verified,
 * already parked arm may be handed to the physical executor. No homing implied. */
MotionStatus motion_start(const Model *m,const StrokeRecord *r,size_t n,
                         Tip known_tip,const float known_q[AXES],const Commissioning *permit);
typedef enum { TASK_IDLE, TASK_RECEIVING, TASK_PLANNING, TASK_EXECUTING,
               TASK_COMPLETED, TASK_ERROR,
#ifdef MOTIONSCRIBE_PREIK_CAPTURE
               TASK_CAPTURED = 6,
#endif
             } MotionTaskState;
typedef enum { HANDWRITE_BEGIN, HANDWRITE_COMMIT, SELECT_PRESET, TASK_ACK, HANDWRITE_CANCEL } MotionCommand;
/* Single foreground dispatcher. BEGIN declares the exact number of records;
 * COMMIT borrows the completed buffer until COMPLETED/ERROR. SPI callbacks
 * must enqueue commands for the foreground instead of invoking this from ISR. */
MotionTaskState motion_task_state(void);
MotionStatus motion_command(MotionCommand command,uint8_t id,const StrokeRecord *r,size_t n);
/* Optional CubeIDE demo override. Zero-initialized boot waits for a command. */
typedef enum { DEMO_IDLE, DEMO_HANDWRITE, DEMO_PRESET } MotionDemo;
extern volatile MotionDemo g_demo_task;
extern volatile uint8_t g_demo_preset_id;
void motion_demo(void);
void motion_service(void);
void motion_finished(void);
#endif
