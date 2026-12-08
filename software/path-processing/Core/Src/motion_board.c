#include "motion_board.h"
#include "i2c_protocol.h"
#include "main.h"
#include "preset_library.h"
#include "preik_capture.h"
#include <float.h>
#include <math.h>
#include <string.h>

volatile MotionReport g_motion;
#ifdef MOTIONSCRIBE_PREIK_CAPTURE
volatile PreikCapture g_preik_capture;
_Static_assert(sizeof(float)==4 && FLT_RADIX==2 && FLT_MANT_DIG==24 && FLT_MAX_EXP==128 &&
               sizeof(PreikRawPoint)==12 && sizeof(PreikPoint)==16,
               "Pre-IK capture requires the v1 binary layout");
_Static_assert(offsetof(PreikCapture,raw)==84 &&
               offsetof(PreikCapture,points)==84+12*RX_POINTS,
               "Pre-IK capture header layout changed");
#else
static Trajectory trajectory;
#endif
static Segments segments;
static const Model *model;
static const StrokeRecord *records;
static size_t next_stroke,expected_records;
static const PresetData *preset;
static bool reference_park_valid;
volatile MotionDemo g_demo_task;
volatile uint8_t g_demo_preset_id;
static Tip start_tip;
#ifndef MOTIONSCRIBE_PREIK_CAPTURE
static float start_q[AXES];
static Cursor cursor;
static uint32_t frame,last_irq;
static bool physical,timer_running;
#endif
enum State {IDLE, RECEIVING, NEED_PLAN, PLAYING, LATCH_LAST, COMPLETE, FAILED};
static volatile enum State state;
static uint32_t cycles(void) {return DWT->CYCCNT;}
#ifndef MOTIONSCRIBE_PREIK_CAPTURE
static void peak(volatile uint32_t *v,uint32_t value) {if (value>*v) *v=value;}
#endif

__attribute__((noinline)) void motion_finished(void) {__NOP();}

static void fail(MotionStatus e)
{
    /* Do not command a center move or cut load-bearing torque. With hardware
     * running, the last valid compare preloads continue to repeat. */
#ifdef MOTIONSCRIBE_PREIK_CAPTURE
    if (g_preik_capture.state==PREIK_ACTIVE) {
        g_preik_capture.error=e;
        __DMB();
        g_preik_capture.state=PREIK_FAILED;
    }
#else
    if (timer_running) TIM3->DIER=0;
#endif
    g_motion.status=e;
    state=FAILED;
    g_motion.done=1;
}

#ifndef MOTIONSCRIBE_PREIK_CAPTURE
static void write_ccr(const uint16_t us[AXES])
{
    TIM3->CCR1=us[0]; TIM3->CCR2=us[1]; TIM3->CCR3=us[2]; TIM3->CCR4=us[3];
    TIM4->CCR1=us[4];
}

static MotionStatus timer_start(const uint16_t initial[AXES])
{
    uint32_t bus=HAL_RCC_GetPCLK1Freq();
    if ((RCC->CFGR&RCC_CFGR_PPRE1)!=0) bus*=2;
    if (!bus || bus%1000000 || (RCC->DCKCFGR&RCC_DCKCFGR_TIMPRE)) return BAD_CONFIG;
    __HAL_RCC_TIM3_CLK_ENABLE(); __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_TIM3_FORCE_RESET(); __HAL_RCC_TIM4_FORCE_RESET();
    __HAL_RCC_TIM3_RELEASE_RESET(); __HAL_RCC_TIM4_RELEASE_RESET();
    TIM3->PSC=TIM4->PSC=bus/1000000-1;
    TIM3->ARR=model->period_us-1;
    TIM4->ARR=65535; /* reset by TIM3 update before natural overflow */
    TIM3->CR1=TIM4->CR1=TIM_CR1_ARPE;
    uint32_t pwm=(6u<<TIM_CCMR1_OC1M_Pos)|TIM_CCMR1_OC1PE;
    TIM4->CCMR1=pwm;
    TIM3->CCMR1=TIM3->CCMR2=pwm|(pwm<<8);
    write_ccr(initial);
    TIM4->EGR=TIM_EGR_UG;
    TIM3->CR2=2u<<TIM_CR2_MMS_Pos; /* update TRGO */
    TIM4->SMCR=(2u<<TIM_SMCR_TS_Pos)|(4u<<TIM_SMCR_SMS_Pos); /* ITR2, reset mode */
    TIM3->EGR=TIM_EGR_UG;
    TIM3->SR=TIM4->SR=0;
    if (physical) {
        __HAL_RCC_GPIOC_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
        GPIO_InitTypeDef io={0};
        io.Mode=GPIO_MODE_AF_PP; io.Alternate=GPIO_AF2_TIM3;
        io.Pin=GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_9;
        HAL_GPIO_Init(GPIOC,&io);
        io.Pin=GPIO_PIN_6;io.Alternate=GPIO_AF2_TIM4;HAL_GPIO_Init(GPIOB,&io);
        TIM4->CCER=TIM_CCER_CC1E;
        TIM3->CCER=TIM_CCER_CC1E|TIM_CCER_CC2E|TIM_CCER_CC3E|TIM_CCER_CC4E;
        g_motion.outputs_enabled=1;
    }
    TIM4->CR1|=TIM_CR1_CEN;
    TIM3->EGR=TIM_EGR_UG;
    TIM3->SR=0;
    NVIC_ClearPendingIRQ(TIM3_IRQn);
    NVIC_SetPriority(TIM3_IRQn,1);
    last_irq=cycles(); TIM3->DIER=TIM_DIER_UIE;
    NVIC_EnableIRQ(TIM3_IRQn);
    TIM3->CR1|=TIM_CR1_CEN;
    timer_running=true;
    return MOTION_OK;
}

void TIM3_IRQHandler(void)
{
    uint32_t began=cycles();
    if (!(TIM3->SR&TIM_SR_UIF)) return;
    TIM3->SR=~TIM_SR_UIF;
    uint32_t elapsed=began-last_irq;
    last_irq=began;
    if (elapsed>g_motion.frame_budget_cycles+g_motion.frame_budget_cycles/2) {
        fail(BAD_TIMING);
    } else if (state==PLAYING) {
        float sec=(float)(++frame)*(model->period_us*1e-6f);
        float q[AXES]; uint16_t us[AXES];
        float end=trajectory.node[trajectory.count-1].t;
        bool final=(sec+1e-5f>=end);
        MotionStatus e=sample_trajectory(&trajectory,&cursor,final ? end : sec,q,NULL,NULL);
        if (!e) e=pulses(model,q,us);
        /* Reserve the final 100 us for the five preload writes. */
        if (!e && TIM3->CNT+100u>=model->period_us) e=BAD_TIMING;
        if (e) fail(e);
        else {
            write_ccr(us);
            g_motion.frames++;
            if (final) state=LATCH_LAST;
        }
    } else if (state==LATCH_LAST) {
        g_motion.completed++;
        __DMB(); state=NEED_PLAN;
    } else if (state==NEED_PLAN) {
        g_motion.hold_frames++; /* previous stroke finished raised and stationary */
    }
    peak(&g_motion.irq_peak_cycles,cycles()-began);
}

#endif

static MotionStatus start_input(const Model *m,const StrokeRecord *r,size_t n,const PresetData *selected,
                         Tip known_tip,const float known_q[AXES],const Commissioning *permit)
{
#ifdef MOTIONSCRIBE_PREIK_CAPTURE
    (void)known_q;
    if (permit || n>RX_POINTS) return BAD_INPUT;
#else
    if (!known_q) return BAD_INPUT;
#endif
    MotionStatus e=validate_model(m);
    if (e) return e;
    if (permit && (m==&reference_model||!permit->geometry||!permit->paper_and_tool||
        !permit->axis_calibrations||!permit->wiring_and_rate||!permit->known_pen_up)) return NOT_CALIBRATED;
    if (m->period_us<=200 || m->period_us>65535) return BAD_CONFIG;
    if (selected) {
        if (!n || n>RAW_LIMIT || !selected->count || selected->count>STROKE_LIMIT ||
            selected->offset[0] || selected->offset[selected->count]!=n) return BAD_INPUT;
        for (size_t i=0;i<selected->count;i++) {
            size_t a=selected->offset[i],b=selected->offset[i+1];
            if (b<=a || b>n || b-a>KNOT_LIMIT) return BAD_INPUT;
        }
        segments.count=selected->count;
    } else if ((e=segment_records(r,n,&segments))) return e;
    preset=selected;
    next_stroke=0;
    g_motion=(MotionReport){0};
#ifndef MOTIONSCRIBE_PREIK_CAPTURE
    physical=permit!=NULL;
    memmove(start_q,known_q,sizeof start_q);
#endif
    model=m; records=r; start_tip=known_tip;
    /* Keep the debug port accessible while main sleeps between timer ticks. */
    if (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk)
        DBGMCU->CR |= DBGMCU_CR_DBG_SLEEP;
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
    g_motion.clock_hz=SystemCoreClock;
    g_motion.frame_budget_cycles=(SystemCoreClock/1000000u)*m->period_us;
    g_motion.records=n;g_motion.strokes=segments.count;
    state=NEED_PLAN;
    return MOTION_OK;
}

MotionStatus motion_start(const Model *m,const StrokeRecord *r,size_t n,
                          Tip known_tip,const float known_q[AXES],const Commissioning *permit)
{
#ifdef MOTIONSCRIBE_PREIK_CAPTURE
    (void)m; (void)r; (void)n; (void)known_tip; (void)known_q; (void)permit;
    return NOT_CALIBRATED;
#else
    if (state!=IDLE) return MOTION_BUSY;
    return start_input(m,r,n,NULL,known_tip,known_q,permit);
#endif
}

MotionTaskState motion_task_state(void)
{
    switch (state) {
    case IDLE: return TASK_IDLE;
    case RECEIVING: return TASK_RECEIVING;
    case NEED_PLAN: return TASK_PLANNING;
    case PLAYING: case LATCH_LAST: return TASK_EXECUTING;
#ifdef MOTIONSCRIBE_PREIK_CAPTURE
    case COMPLETE: return TASK_CAPTURED;
#else
    case COMPLETE: return TASK_COMPLETED;
#endif
    default: return TASK_ERROR;
    }
}

static MotionStatus reference_task(uint8_t id,const PresetData *selected,const StrokeRecord *r,size_t n)
{
#ifdef MOTIONSCRIBE_PREIK_CAPTURE
    Tip above=start_tip;
    if (!reference_park_valid) {
        above=map_point(&reference_model,flash_stroke[0]);
        above.z+=reference_model.lift_mm;
    }
    MotionStatus e=start_input(&reference_model,r,n,selected,above,NULL,NULL);
    if (e) return e;

    volatile PreikCapture *capture=&g_preik_capture;
    capture->state=PREIK_ACTIVE;
    __DMB();
    capture->magic=PREIK_MAGIC;
    capture->version=1;
    capture->generation++;
    capture->error=0;
    capture->source=selected ? PREIK_PRESET : PREIK_HANDWRITING;
    capture->preset_id=id;
    capture->strokes=segments.count;
    capture->raw_count=n;
    capture->point_count=0;
    capture->start=above;
    capture->paper_z=model->paper_z;
    capture->lift_mm=model->lift_mm;
    capture->origin_x=selected ? preset_plane.origin_x : model->origin_x;
    capture->origin_y=selected ? preset_plane.origin_y : model->origin_y;
    capture->xx=selected ? preset_plane.mm_per_pixel/64.0f : model->xx;
    capture->yy=selected ? -preset_plane.mm_per_pixel/64.0f : model->yy;
    capture->xy=selected ? 0 : model->xy;
    capture->yx=selected ? 0 : model->yx;
    const size_t *offset=segments.offset;
    for (size_t stroke=0;stroke<segments.count;stroke++) {
        size_t first=selected ? selected->offset[stroke] : offset[stroke];
        size_t end=selected ? selected->offset[stroke+1] : offset[stroke+1];
        for (size_t i=first;i<end;i++) {
            int32_t x=selected ? selected->points[i].x : r[i].x;
            int32_t y=selected ? selected->points[i].y : r[i].y;
            capture->raw[i]=(PreikRawPoint){.x=x,.y=y,.stroke=stroke};
        }
    }
    return MOTION_OK;
#else
    (void)id;
    Tip above=start_tip;
    float q[AXES];
    if (reference_park_valid) memcpy(q,start_q,sizeof q);
    else {
        above=map_point(&reference_model,flash_stroke[0]);
        above.z+=reference_model.lift_mm;
        const float seed[AXES]={1.5f,1.5f,1.5f,1.42f,1.55f};
        MotionStatus e=ik_tip(&reference_model,above,seed,q);
        if (e) return e;
    }
    return start_input(&reference_model,r,n,selected,above,q,NULL);
#endif
}

MotionStatus motion_command(MotionCommand command,uint8_t id,const StrokeRecord *r,size_t n)
{
    MotionTaskState task=motion_task_state();
    if (command==TASK_ACK) {
#ifdef MOTIONSCRIBE_PREIK_CAPTURE
        if (task!=TASK_CAPTURED && task!=TASK_ERROR) return BAD_TASK_STATE;
        reference_park_valid=task==TASK_CAPTURED;
#else
        if (task!=TASK_COMPLETED && task!=TASK_ERROR) return BAD_TASK_STATE;
        if (physical) return NOT_CALIBRATED; /* commissioned recovery needs a known pose */
        if (timer_running) {
            TIM3->DIER=0;
            TIM3->CR1 &= ~TIM_CR1_CEN;
            TIM4->CR1 &= ~TIM_CR1_CEN;
            NVIC_DisableIRQ(TIM3_IRQn);
            NVIC_ClearPendingIRQ(TIM3_IRQn);
            timer_running=false;
        }
        reference_park_valid=(task==TASK_COMPLETED && model==&reference_model);
#endif
        preset=NULL; records=NULL; state=IDLE;
        return MOTION_OK;
    }
    if (command==HANDWRITE_CANCEL) {
        if (task!=TASK_RECEIVING) return BAD_TASK_STATE;
        state=IDLE; return MOTION_OK;
    }
    if (command==HANDWRITE_COMMIT) {
        if (task!=TASK_RECEIVING) return task==TASK_IDLE ? BAD_TASK_STATE : MOTION_BUSY;
        MotionStatus e=!id && n==expected_records && r ? reference_task(0,NULL,r,n) : BAD_INPUT;
        if (e) fail(e);
        return e;
    }
    if (task!=TASK_IDLE) return MOTION_BUSY;
    if (command==HANDWRITE_BEGIN) {
        if (!n || n>RAW_LIMIT || r || id) return BAD_INPUT;
        expected_records=n; g_motion=(MotionReport){0}; state=RECEIVING;
        return MOTION_OK;
    }
    if (command!=SELECT_PRESET || r || n) return BAD_INPUT;
    const PresetData *selected;
    if (!preset_get(id,&selected)) return BAD_PRESET_ID;
    return reference_task(id,selected,NULL,selected->total);
}

#ifdef MOTIONSCRIBE_PREIK_CAPTURE
MotionStatus preik_capture_point(Tip tip,uint8_t stroke,Phase phase,bool stop)
{
    volatile PreikCapture *capture=&g_preik_capture;
    if (capture->state!=PREIK_ACTIVE) return BAD_TASK_STATE;
    size_t i=capture->point_count;
    if (i>=PREIK_CAPACITY) return FULL;
    capture->points[i]=(PreikPoint){.tip=tip,.stroke=stroke,.phase=phase,.stop=stop};
    capture->point_count=i+1;
    start_tip=tip;
    return MOTION_OK;
}
#endif

void motion_service(void)
{
    if (state!=NEED_PLAN) return;
    if (next_stroke==segments.count) {
#ifdef MOTIONSCRIBE_PREIK_CAPTURE
        __DMB();
        g_preik_capture.state=PREIK_READY;
        state=COMPLETE;
#else
        TIM3->DIER=0; state=COMPLETE; g_motion.done=1;
#endif
        motion_finished(); return;
    }
    size_t first=preset ? preset->offset[next_stroke] : segments.offset[next_stroke];
    size_t end=preset ? preset->offset[next_stroke+1] : segments.offset[next_stroke+1];
#ifdef MOTIONSCRIBE_PREIK_CAPTURE
    StageTimes times={.clock=cycles,.stroke=(uint8_t)next_stroke};
    MotionStatus e=preset ?
        plan_preset_stroke(model,&preset_plane,preset->points+first,end-first,start_tip,NULL,NULL,&times) :
        plan_stroke(model,records+first,end-first,start_tip,NULL,NULL,&times);
    if (e) {fail(e);return;}
    next_stroke++;
#else
    StageTimes times={.clock=cycles,.observe=wire_observe,.stroke=(uint8_t)next_stroke};
    uint32_t began=cycles();
    MotionStatus e=preset ?
        plan_preset_stroke(model,&preset_plane,preset->points+first,end-first,start_tip,start_q,&trajectory,&times) :
        plan_stroke(model,records+first,end-first,start_tip,start_q,&trajectory,&times);
    uint32_t used=cycles()-began;
    if (e) {fail(e);motion_finished();return;}
    g_motion.plans_cycles+=used; peak(&g_motion.plan_peak_cycles,used);
    g_motion.ik_solves+=trajectory.count-1;
    g_motion.ik_cycles+=times.ik; g_motion.sampling_cycles+=times.sampling;
    g_motion.spline_cycles+=times.spline; peak(&g_motion.node_peak,trajectory.count);
    uint16_t initial[AXES];
    if ((e=pulses(model,trajectory.node[0].q,initial))) {fail(e);return;}
    Node *last=&trajectory.node[trajectory.count-1];
    memcpy(start_q,last->q,sizeof start_q); start_tip=last->tip;
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    if (state==NEED_PLAN) {
        cursor.segment=0;frame=0;next_stroke++;g_motion.planned++;
        __DMB(); state=PLAYING;
        if (!timer_running && (e=timer_start(initial))) fail(e);
    }
    __set_PRIMASK(mask);
#endif
}

void motion_demo(void)
{
#ifndef MOTIONSCRIBE_PREIK_CAPTURE
    MotionStatus e;
    if (g_demo_task==DEMO_IDLE) return;
    if (g_demo_task==DEMO_PRESET) e=motion_command(SELECT_PRESET,g_demo_preset_id,NULL,0);
    else if (g_demo_task==DEMO_HANDWRITE) {
        e=motion_command(HANDWRITE_BEGIN,0,NULL,flash_count);
        if (!e) e=motion_command(HANDWRITE_COMMIT,0,flash_stroke,flash_count);
    } else e=BAD_INPUT;
    if (e) fail(e);
#endif
}
