/*
 * MotionScribe single-servo coordinate-to-PWM BENCH TEST (not final coursework).
 * Board: NUCLEO-F411RE; signal: D9 / PC7 / TIM3_CH2 (AF2)
 *
 * Chain: (x,y,z) mm -> Adeept V5 geometric IK -> FK model check
 *        -> BASE servo target in degrees -> limited PWM pulse on SG92R.
 * The other two joint targets are computed but NOT actuated: one SG92R
 * cannot reproduce 3D end-effector movement. No physical calibration is claimed.
 *
 * Dependencies: existing STM32 CMSIS startup/linker/header setup, libm (-lm).
 * No HAL. HSI=16 MHz, AHB=APB1=/1, TIM3 counter=1 MHz, 50 Hz PWM.
 * SysTick busy polling is for bench testing ONLY (not FreeRTOS-compatible).
 *
 * HOST_TEST: gcc -std=c11 -O2 -Wall -Wextra -DHOST_TEST \
 *                 STM32F411RE_Coordinate_IK_Servo_Bench.c -lm -o check_ik
 *
 * 核心流程：
 * 1. inverse_kinematics()：把笛卡尔坐标 (x,y,z) 转为三个关节角。
 * 2. forward_kinematics()：根据关节角反算坐标，用于检查逆解是否正确。
 * 3. base_angle_to_pulse()：把底座偏转角转换为单舵机的安全 PWM 脉宽。
 * 4. preflight()：运行前遍历所有插值轨迹，拒绝不可达或越界状态。
 * 5. main()：重复执行线性插值轨迹；HOST_TEST 模式只做数值验证。
 */

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#ifndef HOST_TEST
#include "stm32f411xe.h"
#else
#include <stdio.h>
#endif

#define PI_F                  3.14159265358979323846f
#define TO_DEGREES            (180.0f / PI_F)
#define TO_RADIANS            (PI_F / 180.0f)

/* Adeept V5 drawing example's geometric model, UNCALIBRATED (mm). */
#define ARM_L1_MM             110.0f
#define ARM_L2_MM              70.0f
#define ARM_L3_MM             140.0f
/* 以上三项分别表示底座高度和两段连杆长度，单位均为毫米。 */

/* Conservative relative-movement settings for the detached SG92R ONLY.
 * 8 us/deg is an assumed demo scale, NOT a measured servo calibration.
 * Stay in the already tested 1450..1550 us window. */
#define SERVO_CENTER_US       1500U
#define SERVO_MIN_US          1450U
#define SERVO_MAX_US          1550U
#define BASE_REFERENCE_DEG      90.0f
#define DEMO_US_PER_DEG          8.0f

#define CLOCK_HZ          16000000UL
#define SEGMENT_STEPS           15U
#define STEP_INTERVAL_MS        40U
#define WAYPOINT_PAUSE_MS      250U

/* A short safe coordinate sequence, in mm, selected for base-yaw changes
 * of about +5.7 / -5.7 degrees. This is NOT the Python square trajectory. */
typedef struct { float x, y, z; } Cartesian;
typedef struct { float base_deg, shoulder_deg, elbow_deg; } Joints;

/* 测试轨迹中的四个笛卡尔路径点，单位均为毫米。 */
static const Cartesian test_points[] = {
    {150.0f,   0.0f, 100.0f},
    {150.0f,  15.0f, 100.0f},
    {150.0f, -15.0f, 100.0f},
    {150.0f,   0.0f, 100.0f},
};
#define POINT_COUNT (sizeof(test_points) / sizeof(test_points[0]))

static bool unit_acos(float input, float *output_rad)
{
    /* acos() 的有效输入范围为 [-1,1]；先检查非有限值和明显越界值。 */
    if (!isfinite(input)) return false;
    if (input < -1.00001f || input > 1.00001f) return false;
    if (input < -1.0f) input = -1.0f;
    if (input >  1.0f) input =  1.0f;
    *output_rad = acosf(input);
    return true;
}

/* Adeept V5 convention: base / shoulder / elbow servo-command angles.
 * This follows the geometric model reviewed in the project's technical
 * report; it does not include actual linkage mounting/tool calibration. */
static bool inverse_kinematics(Cartesian target, Joints *joint)
{
    if (joint == 0 || !isfinite(target.x) || !isfinite(target.y)
                   || !isfinite(target.z)) return false;

    /* r：目标点在 XY 平面的水平距离；h：相对肩关节的垂直高度。 */
    const float r = sqrtf(target.x * target.x + target.y * target.y);
    const float h = target.z - ARM_L1_MM;
    const float d = sqrtf(r * r + h * h);
    const float min_reach = fabsf(ARM_L2_MM - ARM_L3_MM);
    const float max_reach = ARM_L2_MM + ARM_L3_MM;

    if (d < min_reach || d > max_reach || d < 0.001f) return false;

    /* beta 为目标方向角，gamma 和 phi 来自余弦定理中的几何解。 */
    const float beta = atan2f(h, r);
    float gamma = 0.0f;
    float phi = 0.0f;

    if (!unit_acos((ARM_L2_MM*ARM_L2_MM + d*d - ARM_L3_MM*ARM_L3_MM)
                   / (2.0f * ARM_L2_MM * d), &gamma)) return false;
    if (!unit_acos((d*d + ARM_L3_MM*ARM_L3_MM - ARM_L2_MM*ARM_L2_MM)
                   / (2.0f * d * ARM_L3_MM), &phi)) return false;

    const float yaw = atan2f(target.y, target.x);
    /* a、b 是肩部和肘部的几何角度，再转换为舵机标定角度。 */
    const float a = PI_F - gamma - beta;
    const float b = a - beta + phi;

    joint->base_deg     = 90.0f - yaw * TO_DEGREES;
    joint->shoulder_deg = a * TO_DEGREES + 15.0f;
    joint->elbow_deg    = b * TO_DEGREES - 90.0f;

    /* The original software nominal range is not the real arm's safe range.
       This check only rejects obviously unsuitable model outputs. */
    if (!isfinite(joint->base_deg) || !isfinite(joint->shoulder_deg) ||
        !isfinite(joint->elbow_deg)) return false;
    if (joint->base_deg < 0.0f || joint->base_deg > 180.0f ||
        joint->shoulder_deg < 0.0f || joint->shoulder_deg > 180.0f ||
        joint->elbow_deg < 0.0f || joint->elbow_deg > 180.0f) return false;
    return true;
}

/* FK consistent with the above idealized Adeept V5 model. */
static Cartesian forward_kinematics(Joints joint)
{
    /* 将舵机角度转换为弧度，并按与逆解相同的连杆模型反算末端坐标。 */
    const float yaw = (90.0f - joint.base_deg) * TO_RADIANS;
    const float a = (joint.shoulder_deg - 15.0f) * TO_RADIANS;
    const float b = (joint.elbow_deg + 90.0f) * TO_RADIANS;
    const float r = ARM_L2_MM * cosf(PI_F - a)
                  + ARM_L3_MM * cosf(a - b);
    Cartesian p;
    p.x = r * cosf(yaw);
    p.y = r * sinf(yaw);
    p.z = ARM_L1_MM + ARM_L2_MM * sinf(PI_F - a)
                      + ARM_L3_MM * sinf(a - b);
    return p;
}

/* Deliberately NOT a calibrated absolute angle->pulse conversion.
 * We use relative motion about one nominal reference and reject commands
 * outside a narrow window instead of silently clamping an unreachable path. */
static bool base_angle_to_pulse(Joints joint, uint16_t *pulse_us)
{
    if (pulse_us == 0) return false;
    /* 以 1500 us 为 90 度参考点，按经验比例 8 us/度换算底座脉宽。 */
    const float pulse = (float)SERVO_CENTER_US
                      + DEMO_US_PER_DEG * (joint.base_deg - BASE_REFERENCE_DEG);
    if (!isfinite(pulse) || pulse < SERVO_MIN_US || pulse > SERVO_MAX_US)
        return false;
    *pulse_us = (uint16_t)(pulse + 0.5f); /* positive range, round to nearest */
    return true;
}

static Cartesian mix(Cartesian from, Cartesian to, float alpha)
{
    /* 在相邻路径点之间按比例 alpha 做线性插值，alpha 从 0 到 1。 */
    Cartesian p = {
        from.x + (to.x - from.x) * alpha,
        from.y + (to.y - from.y) * alpha,
        from.z + (to.z - from.z) * alpha
    };
    return p;
}

/* IK + FK numerical consistency + safe pulse conversion, in one interface. */
static bool point_to_pulse(Cartesian p, uint16_t *pulse_us, Joints *angles)
{
    /* 一次完整转换：逆运动学 -> 正运动学校验 -> 底座脉宽换算。 */
    Joints j;
    if (!inverse_kinematics(p, &j)) return false;
    const Cartesian recovered = forward_kinematics(j);
    if (fabsf(recovered.x - p.x) > 0.25f ||
        fabsf(recovered.y - p.y) > 0.25f ||
        fabsf(recovered.z - p.z) > 0.25f) return false;
    if (!base_angle_to_pulse(j, pulse_us)) return false;
    if (angles != 0) *angles = j;
    return true;
}

/* Verify every interpolated sample BEFORE allowing the sequence to run. */
static bool preflight(void)
{
    /* 在真正启动舵机前，检查每条线段上的全部离散采样点。 */
    for (uint32_t segment = 1; segment < POINT_COUNT; ++segment) {
        for (uint32_t i = 0; i <= SEGMENT_STEPS; ++i) {
            const float a = (float)i / (float)SEGMENT_STEPS;
            const Cartesian p = mix(test_points[segment - 1],
                                     test_points[segment], a);
            uint16_t pulse_us = 0;
            if (!point_to_pulse(p, &pulse_us, 0)) return false;
        }
    }
    return true;
}

#ifndef HOST_TEST
/* Bench-only hardware setup. Uses CMSIS register declarations, not HAL. */
static void clock_setup(void)
{
    /* 启用并确认 HSI 16 MHz，再由寄存器配置裸机系统时钟。 */
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) { }
    RCC->CFGR &= ~(RCC_CFGR_SW | RCC_CFGR_HPRE |
                   RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) { }

    /* 使能 Cortex-M4 FPU，配合 GCC 硬件浮点设置运行三角函数等运算。 */
    SCB->CPACR |= (0xFUL << 20U);
    __DSB();
    __ISB();
}

static void led_setup(void)
{
    /* PA5 配置为板载 LD2 推挽输出；初始状态为熄灭。 */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    (void)RCC->AHB1ENR;
    GPIOA->MODER = (GPIOA->MODER & ~(3U << 10U)) | (1U << 10U);
    GPIOA->OTYPER &= ~(1U << 5U);
    GPIOA->PUPDR &= ~(3U << 10U);
    GPIOA->BSRR = (1U << 21U); /* LD2 initially off. */
}

static void pwm_setup(void)
{
    /* 使能 GPIOC 和 TIM3；PC7 将通过 AF2 连接到 TIM3_CH2。 */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    (void)RCC->APB1ENR;

    GPIOC->MODER = (GPIOC->MODER & ~(3U << 14U)) | (2U << 14U);
    GPIOC->OTYPER &= ~(1U << 7U);
    GPIOC->PUPDR &= ~(3U << 14U);
    GPIOC->AFR[0] = (GPIOC->AFR[0] & ~(0xFU << 28U)) | (2U << 28U);

    /* 预分频为 1 MHz，计数周期 20 ms，对应舵机要求的 50 Hz PWM。 */
    TIM3->CR1 = 0U;
    TIM3->CCER &= ~TIM_CCER_CC2E;
    TIM3->PSC = 15U;
    TIM3->ARR = 19999U;
    TIM3->CCR2 = SERVO_CENTER_US;
    /* PWM 模式 1：计数值小于 CCR2 时输出高电平，大于时输出低电平。 */
    TIM3->CCMR1 = (TIM3->CCMR1 & ~(TIM_CCMR1_CC2S | TIM_CCMR1_OC2M)) |
                  TIM_CCMR1_OC2PE | (6U << TIM_CCMR1_OC2M_Pos);
    TIM3->CCER &= ~TIM_CCER_CC2P;
    TIM3->CCER |= TIM_CCER_CC2E;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->CR1 |= TIM_CR1_ARPE | TIM_CR1_CEN;
}

static void servo_set_pulse_us(uint16_t us)
{
    /* preflight 已保证脉宽安全；这里直接写入 TIM3 通道比较寄存器。 */
    TIM3->CCR2 = us;
}

static void delay_setup(void)
{
    /* SysTick 配置为约 1 ms 重载一次，仅用于该独立硬件测试。 */
    SysTick->CTRL = 0U;
    SysTick->LOAD = (CLOCK_HZ / 1000UL) - 1UL;
    SysTick->VAL = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

static void delay_ms(uint32_t ms)
{
    while (ms-- > 0U) {
        /* 等待 COUNTFLAG 表示一次 1 ms 周期已经结束。 */
        (void)SysTick->CTRL;
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U) { }
    }
}

static void error_signal_forever(void)
{
    servo_set_pulse_us(SERVO_CENTER_US);
    for (;;) {
        GPIOA->BSRR = 1U << 5U;
        delay_ms(100U);
        GPIOA->BSRR = 1U << 21U;
        delay_ms(100U);
    }
}

int main(void)
{
    /* 初始化硬件，并先将舵机停在中位等待 1 秒。 */
    clock_setup();
    led_setup();
    pwm_setup();
    delay_setup();
    servo_set_pulse_us(SERVO_CENTER_US);
    delay_ms(1000U);

    /* 任何坐标或脉宽预检失败时，舵机回中并快速闪烁 LED 报错。 */
    if (!preflight()) error_signal_forever();

    /* 正常模式：循环执行所有路径点和中间插值采样。 */
    for (;;) {
        for (uint32_t segment = 1; segment < POINT_COUNT; ++segment) {
            GPIOA->BSRR = (1U << 5U); /* one blink per Cartesian segment */
            for (uint32_t i = 0; i <= SEGMENT_STEPS; ++i) {
                const float a = (float)i / (float)SEGMENT_STEPS;
                const Cartesian p = mix(test_points[segment - 1],
                                         test_points[segment], a);
                uint16_t pulse_us = SERVO_CENTER_US;
                if (!point_to_pulse(p, &pulse_us, 0)) error_signal_forever();
                servo_set_pulse_us(pulse_us);
                delay_ms(STEP_INTERVAL_MS);
            }
            GPIOA->BSRR = (1U << 21U);
            delay_ms(WAYPOINT_PAUSE_MS);
        }
    }
}

#else /* HOST_TEST: numerical checks, no STM32 dependencies */
int main(void)
{
    /* HOST_TEST 模式下先运行轨迹预检，不访问任何 STM32 寄存器。 */
    if (!preflight()) {
        puts("PRE-FLIGHT FAILED");
        return 1;
    }
    for (uint32_t i = 0; i < POINT_COUNT; ++i) {
        Joints j;
        uint16_t pulse_us = 0;
        if (!point_to_pulse(test_points[i], &pulse_us, &j)) return 2;
        const Cartesian back = forward_kinematics(j);
        printf("XYZ=(%6.1f,%6.1f,%6.1f) -> "
               "joints=(%7.3f,%7.3f,%7.3f) deg -> "
               "PWM=%4u us -> FK=(%7.3f,%7.3f,%7.3f)\n",
               test_points[i].x, test_points[i].y, test_points[i].z,
               j.base_deg, j.shoulder_deg, j.elbow_deg,
               (unsigned)pulse_us, back.x, back.y, back.z);
    }
    /* Reachability check: far point must be rejected. */
    Joints ignored;
    if (inverse_kinematics((Cartesian){300.0f, 0.0f, 100.0f}, &ignored))
        return 3;
    puts("PASS: IK/FK, trajectory preflight, pulse bounds, unreachable test");
    return 0;
}
#endif
