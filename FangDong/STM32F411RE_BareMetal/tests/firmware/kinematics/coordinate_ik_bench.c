/*
 * Purpose: Validate geometric inverse/forward kinematics and base-servo pulse conversion.
 * Core Logic: Preflight interpolated points, reject unreachable or out-of-range poses, then
 * drive only the base-servo test output; HOST_TEST performs numerical checks on the host.
 * Hardware Interface: NUCLEO-F411RE D9 / PC7 / TIM3_CH2 (AF2), PA5 status LED.
 * Run/Verify: Build nucleo-f411re-coordinate-ik-bench; host check uses -DHOST_TEST and -lm.
 * This ideal-geometry bench is not calibrated production motion firmware.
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

/* 沿用 Adeept V5 绘图示例的理想几何参数；未经实机标定，单位为毫米。 */
#define ARM_L1_MM             110.0f
#define ARM_L2_MM              70.0f
#define ARM_L3_MM             140.0f
/* 以上三项分别表示底座高度和两段连杆长度，单位均为毫米。 */

/* 仅在舵机与连杆脱开时进行小范围相对点动。
 * 8 us/度是演示假设，不是实测标定值；脉宽限制在已测试的 1450–1550 us。 */
#define SERVO_CENTER_US       1500U
#define SERVO_MIN_US          1450U
#define SERVO_MAX_US          1550U
#define BASE_REFERENCE_DEG      90.0f
#define DEMO_US_PER_DEG          8.0f

#define CLOCK_HZ          16000000UL
#define SEGMENT_STEPS           15U
#define STEP_INTERVAL_MS        40U
#define WAYPOINT_PAUSE_MS      250U

/* 短距离安全测试路径，单位为毫米；底座偏转约 +5.7/-5.7 度。
 * 这是独立的坐标点动测试，不是 Python 方形轨迹。 */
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

/* 关节角沿用 Adeept V5 的底座/肩部/肘部舵机指令定义。
 * 角度来自项目技术报告中的几何模型，不包含实际连杆安装和工具标定。 */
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

    /* 软件中的名义角度范围不等于实机安全范围；这里只剔除明显无效的模型结果。 */
    if (!isfinite(joint->base_deg) || !isfinite(joint->shoulder_deg) ||
        !isfinite(joint->elbow_deg)) return false;
    if (joint->base_deg < 0.0f || joint->base_deg > 180.0f ||
        joint->shoulder_deg < 0.0f || joint->shoulder_deg > 180.0f ||
        joint->elbow_deg < 0.0f || joint->elbow_deg > 180.0f) return false;
    return true;
}

/* 使用与逆运动学相同的理想 Adeept V5 几何模型进行正运动学计算。 */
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

/* 这里不是经过标定的绝对角度到脉宽换算。
 * 仅围绕名义参考点做相对移动；超出窄幅范围时拒绝命令，不静默钳位。 */
static bool base_angle_to_pulse(Joints joint, uint16_t *pulse_us)
{
    if (pulse_us == 0) return false;
    /* 以 1500 us 为 90 度参考点，按经验比例 8 us/度换算底座脉宽。 */
    const float pulse = (float)SERVO_CENTER_US
                      + DEMO_US_PER_DEG * (joint.base_deg - BASE_REFERENCE_DEG);
    if (!isfinite(pulse) || pulse < SERVO_MIN_US || pulse > SERVO_MAX_US)
        return false;
    *pulse_us = (uint16_t)(pulse + 0.5f); /* 脉宽为正数，按最近整数取整。 */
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

/* 统一执行逆解、正解一致性检查和安全脉宽换算。 */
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

/* 启动序列前，先逐点检查所有线性插值采样值。 */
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
/* 仅用于台架的硬件初始化：直接使用 CMSIS 寄存器定义，不使用 HAL。 */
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
    GPIOA->BSRR = (1U << 21U); /* 初始关闭 LD2。 */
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
    /* 预检已确认脉宽范围；直接更新 TIM3 通道比较寄存器。 */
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
            GPIOA->BSRR = (1U << 5U); /* 每段笛卡尔路径点亮一次 LED。 */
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

#else /* 主机测试：仅做数值验证，不依赖 STM32 外设。 */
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
    /* 不可达性验证：远端目标必须被拒绝。 */
    Joints ignored;
    if (inverse_kinematics((Cartesian){300.0f, 0.0f, 100.0f}, &ignored))
        return 3;
    puts("PASS: IK/FK, trajectory preflight, pulse bounds, unreachable test");
    return 0;
}
#endif
