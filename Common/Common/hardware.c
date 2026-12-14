#include "hardware.h"

#define TIM9_RELOAD_HZ      1000000u
#define SWEEP_DUTY_MAX      100u

/* Output-duty scan (the fastest scan) = 10 s = 0.1 Hz.
   Phase scan is about 3x slower = 30.001 s.
   10000 ms and 30001 ms are coprime, so the two scans still drift through
   all relative positions instead of repeating on a short common period. */
#define PHASE_SWEEP_STEPS   200u
#define PHASE_SWEEP_FULL_MS 30001u
#define GTPM_DUTY_MIN       1u
#define GTPM_SWEEP_FULL_MS  10000u

/* Max-rate non-atomic update stress test.
   No artificial 1 ms delay: D alternates between two values every loop.
   Each TI2 edge makes both timers latch their preload registers; the only
   non-atomic window is the pair of compare writes.  A small NOP dither
   sweeps the write instant across the TI2 edge so split events are easy
   to find on the scope. */
#define GTPM_STRESS_TEST    0
#define GTPM_STRESS_DUTY_A  20u
#define GTPM_STRESS_DUTY_B  70u
#define GTPM_STRESS_DITHER  100u

/* Minimal TIM1 pair test. 500 ns cannot leave a pair at 1 MHz with 50% duty:
   both on-times would be shorter than the dead time. 50 ns is a fine test
   value on a 1 MHz carrier. */
#define TIM1_DEADTIME_NS    50u
#define TIM1_DUTY_PERCENT   50u

/* TIM2/TIM3 pair test: dead time is made by the CCR/ARR relationship.
   Full-bridge typical dead time is 500 ns (DT=72 @ 144 MHz);
   1/10 of it is 50 ns. */
#define GTPM_DEADTIME_NS    50u

static uint32_t GTPM_DeadTimeCounts(void)
{
    return SystemCoreClock / (1000000000u / GTPM_DEADTIME_NS);
}

/*********************************************************************
 * @fn      GPIO_MCOInit
 *
 * @brief   Initializes the MCO pin (PB0, AF0).
 *
 * @return  none
 */
static void GPIO_MCOInit(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};

    RCC_HB2PeriphClockCmd(RCC_HB2Periph_GPIOB | RCC_HB2Periph_AFIO, ENABLE);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource0, GPIO_AF0);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_Very_High;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

/*********************************************************************
 * @fn      GPIO_TIM9Init
 *
 * @brief   Initializes TIM9 CH1~CH4 phase pins:
 *          CH1 = PA0 (AF6), CH2 = PA1 (AF6),
 *          CH3 = PA2 (AF4), CH4 = PA3 (AF4).
 *
 * @return  none
 */
static void GPIO_TIM9Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};

    RCC_HB2PeriphClockCmd(RCC_HB2Periph_GPIOA | RCC_HB2Periph_AFIO, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF6);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource1, GPIO_AF6);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource2, GPIO_AF4);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF4);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_Very_High;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
}

/*********************************************************************
 * @fn      GPIO_TIM1Init
 *
 * @brief   Initializes the single TIM1 pair and its TI2 input:
 *          CH1  = PA8  (AF1, output)
 *          CH1N = PA7  (AF1, output)
 *          TI2  = PA9  (AF1, input; wire PA0 here)
 *
 * @return  none
 */
static void GPIO_TIM1Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};

    RCC_HB2PeriphClockCmd(RCC_HB2Periph_GPIOA | RCC_HB2Periph_AFIO, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource7, GPIO_AF1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource8, GPIO_AF1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF1);

    /* TIM1_CH1 and TIM1_CH1N */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_7 | GPIO_Pin_8;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_Very_High;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* TIM1_CH2 = TI2 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
}

/*********************************************************************
 * @fn      GPIO_TIM2_TIM3Init
 *
 * @brief   Initializes the TIM2/TIM3 pair and both TI2 inputs:
 *          TIM2_CH1 = PA5 (AF1, output, upper)
 *          TIM2_CH2 = PB3 (AF1, input, TI2; wire PA2 here)
 *          TIM3_CH1 = PA6 (AF2, output, lower)
 *          TIM3_CH2 = PB5 (AF2, input, TI2; wire PA2 here)
 *
 * @return  none
 */
static void GPIO_TIM2_TIM3Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};

    RCC_HB2PeriphClockCmd(RCC_HB2Periph_GPIOA | RCC_HB2Periph_GPIOB |
                          RCC_HB2Periph_AFIO, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource5, GPIO_AF1);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource3, GPIO_AF1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource6, GPIO_AF2);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource5, GPIO_AF2);

    /* TIM2_CH1 and TIM3_CH1 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_Very_High;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* TIM2_CH2 = TI2 and TIM3_CH2 = TI2 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

/*********************************************************************
 * @fn      TIM9_Init
 *
 * @brief   Starts TIM9 as 1 MHz PWM generator on CH1~CH4.
 *          PWM mode 2 is used (same mode as the phase outputs):
 *          high time = (period + 1) - CHxCVR.
 *
 * @return  none
 */
static void TIM9_Init(void)
{
    TIM9_12_TimeBaseInitTypeDef TIM_TimeBaseInitStructure = {0};
    TIM9_12_OCInitTypeDef TIM_OCInitStructure = {0};
    uint32_t period = SystemCoreClock / TIM9_RELOAD_HZ - 1u;

    RCC_HB2PeriphClockCmd(RCC_HB2Periph_TIM9, ENABLE);

    TIM_TimeBaseInitStructure.TIM_Prescaler = 0;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period = period;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM9_12_TimeBaseInit(TIM9, &TIM_TimeBaseInitStructure);
    TIM_ARRPreloadConfig(TIM9, ENABLE);

    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM2;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = period + 1u;    /* 0% high time */
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;

    TIM9_12_OC1Init(TIM9, &TIM_OCInitStructure);
    TIM9_12_OC2Init(TIM9, &TIM_OCInitStructure);
    TIM9_12_OC3Init(TIM9, &TIM_OCInitStructure);
    TIM9_12_OC4Init(TIM9, &TIM_OCInitStructure);

    TIM_OC1PreloadConfig(TIM9, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM9, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM9, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(TIM9, TIM_OCPreload_Enable);
}

/*********************************************************************
 * @fn      TIM1_Init
 *
 * @brief   Minimal one-pair output: TIM1 CH1/CH1N, triggered by TI2.
 *          TI2 rising edge (PA0 -> PA9) resets CNT and generates UEV.
 *
 * @return  none
 */
static void TIM1_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure = {0};
    TIM_OCInitTypeDef TIM_OCInitStructure = {0};
    TIM_ICInitTypeDef TIM_ICInitStructure = {0};
    TIM_BDTRInitTypeDef TIM_BDTRInitStructure = {0};
    uint32_t period = SystemCoreClock / TIM9_RELOAD_HZ - 1u;
    uint32_t deadtime = SystemCoreClock / (1000000000u / TIM1_DEADTIME_NS);
    uint32_t pulse = ((period + 1u) * TIM1_DUTY_PERCENT) / 100u;

    RCC_HB2PeriphClockCmd(RCC_HB2Periph_TIM1, ENABLE);

    TIM_TimeBaseInitStructure.TIM_Period = period;
    TIM_TimeBaseInitStructure.TIM_Prescaler = 0;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStructure);
    TIM_ARRPreloadConfig(TIM1, ENABLE);
    TIM_SelectOnePulseMode(TIM1, TIM_OPMode_Repetitive);

    /* CH2 is only TI2 input. */
    TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;
    TIM_ICInitStructure.TIM_ICPolarity = TIM_ICPolarity_Rising;
    TIM_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI;
    TIM_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    TIM_ICInitStructure.TIM_ICFilter = 0;
    TIM_ICInit(TIM1, &TIM_ICInitStructure);

    /* TS must be written while SMS is still 0. */
    TIM_SelectInputTrigger(TIM1, TIM_TS_TI2FP2);
    TIM_SelectSlaveMode(TIM1, TIM_SlaveMode_Reset);

    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Enable;
    TIM_OCInitStructure.TIM_Pulse = pulse;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OCInitStructure.TIM_OCNPolarity = TIM_OCNPolarity_High;
    TIM_OCInitStructure.TIM_OCIdleState = TIM_OCIdleState_Reset;
    TIM_OCInitStructure.TIM_OCNIdleState = TIM_OCNIdleState_Reset;
    TIM_OC1Init(TIM1, &TIM_OCInitStructure);
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);

    TIM_BDTRInitStructure.TIM_OSSIState = TIM_OSSIState_Disable;
    TIM_BDTRInitStructure.TIM_OSSRState = TIM_OSSRState_Disable;
    TIM_BDTRInitStructure.TIM_LOCKLevel = TIM_LOCKLevel_OFF;
    TIM_BDTRInitStructure.TIM_DeadTime = (uint16_t)deadtime;
    TIM_BDTRInitStructure.TIM_Break = TIM_Break_Disable;
    TIM_BDTRInitStructure.TIM_BreakPolarity = TIM_BreakPolarity_Low;
    TIM_BDTRInitStructure.TIM_AutomaticOutput = TIM_AutomaticOutput_Disable;
    TIM_BDTRConfig(TIM1, &TIM_BDTRInitStructure);

    TIM_CtrlPWMOutputs(TIM1, ENABLE);
    TIM_Cmd(TIM1, ENABLE);
}

/*********************************************************************
 * @fn      TIM2_TIM3_Init
 *
 * @brief   Two general-purpose timers triggered by the same TI2 edge.
 *          TIM2: PWM1, ARR = T-1,     CCR = D     -> upper output
 *          TIM3: PWM2, ARR = T-DT-1,  CCR = D+DT  -> lower output
 *          Lower output interval is [D+DT, T-DT), giving DT on both sides.
 *
 * @return  none
 */
static void TIM2_TIM3_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure = {0};
    TIM_OCInitTypeDef TIM_OCInitStructure = {0};
    TIM_ICInitTypeDef TIM_ICInitStructure = {0};
    uint32_t period = SystemCoreClock / TIM9_RELOAD_HZ;
    uint32_t deadtime = GTPM_DeadTimeCounts();
    uint32_t duty = (period - 2u * deadtime) / 2u;   /* symmetric pair */

    RCC_HB1PeriphClockCmd(RCC_HB1Periph_TIM2 | RCC_HB1Periph_TIM3, ENABLE);

    /* TIM2: upper, ARR = T - 1 */
    TIM_TimeBaseInitStructure.TIM_Prescaler = 0;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period = period - 1u;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);
    TIM_ARRPreloadConfig(TIM2, ENABLE);

    /* TIM3: lower, ARR = T - DT - 1 */
    TIM_TimeBaseInitStructure.TIM_Period = period - deadtime - 1u;
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseInitStructure);
    TIM_ARRPreloadConfig(TIM3, ENABLE);

    /* Both timers use CH2 only as TI2 input. */
    TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;
    TIM_ICInitStructure.TIM_ICPolarity = TIM_ICPolarity_Rising;
    TIM_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI;
    TIM_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    TIM_ICInitStructure.TIM_ICFilter = 0;
    TIM_ICInit(TIM2, &TIM_ICInitStructure);
    TIM_ICInit(TIM3, &TIM_ICInitStructure);

    /* Write TS while SMS is still 0, then select reset mode. */
    TIM_SelectInputTrigger(TIM2, TIM_TS_TI2FP2);
    TIM_SelectSlaveMode(TIM2, TIM_SlaveMode_Reset);
    TIM_SelectInputTrigger(TIM3, TIM_TS_TI2FP2);
    TIM_SelectSlaveMode(TIM3, TIM_SlaveMode_Reset);

    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = duty;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OC1Init(TIM2, &TIM_OCInitStructure);
    TIM_OC1PreloadConfig(TIM2, TIM_OCPreload_Enable);

    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM2;
    TIM_OCInitStructure.TIM_Pulse = duty + deadtime;
    TIM_OC1Init(TIM3, &TIM_OCInitStructure);
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);

    TIM_Cmd(TIM2, ENABLE);
    TIM_Cmd(TIM3, ENABLE);
}

/*********************************************************************
 * @fn      TIM2_TIM3_SetDuty
 *
 * @brief   Updates D for the TIM2/TIM3 pair.  The two compare registers
 *          are not updated atomically if a TI2 edge falls between the two
 *          writes, so the write order is chosen to make any one-cycle
 *          mismatch increase dead time instead of decreasing it:
 *            D increasing: update lower TIM3 (D+DT) first, then upper TIM2.
 *            D decreasing: update upper TIM2 first, then lower TIM3.
 *          Result after a split update:
 *            dead time = DT + |Dnew - Dold| >= DT.
 *
 * @param   new_duty - new upper on-time count D.
 *          old_duty - previous D, used only to choose the safe order.
 *
 * @return  none
 */
static void TIM2_TIM3_SetDuty(uint32_t new_duty, uint32_t old_duty)
{
    uint32_t deadtime = GTPM_DeadTimeCounts();

    if (new_duty > old_duty)
    {
        /* Lower first: if a trigger falls between the writes, the lower
           timer has already moved to Dnew+DT while upper is still Dold. */
        TIM_SetCompare1(TIM3, new_duty + deadtime);
        TIM_SetCompare1(TIM2, new_duty);
    }
    else if (new_duty < old_duty)
    {
        /* Upper first: upper is still Dnew while lower is still Dold+DT. */
        TIM_SetCompare1(TIM2, new_duty);
        TIM_SetCompare1(TIM3, new_duty + deadtime);
    }
}

#if (GTPM_STRESS_TEST)
/*********************************************************************
 * @fn      GTPM_StressTest
 *
 * @brief   Max-rate update stress.  D alternates A/B continuously with no
 *          artificial delay; a short NOP dither varies the phase of the two
 *          compare writes relative to the 1 MHz TI2 edge.
 *
 * @param   initial_duty - D currently loaded in TIM2/TIM3.
 *
 * @return  none
 */
static void GTPM_StressTest(uint32_t initial_duty)
{
    uint32_t current = initial_duty;
    uint32_t target = GTPM_STRESS_DUTY_A;
    uint32_t dither = 0;

    while (1)
    {
        TIM2_TIM3_SetDuty(target, current);
        current = target;
        target = (target == GTPM_STRESS_DUTY_A) ? GTPM_STRESS_DUTY_B
                                                : GTPM_STRESS_DUTY_A;

        for (uint32_t i = 0; i < dither; i++)
            __NOP();

        dither++;
        if (dither >= GTPM_STRESS_DITHER)
            dither = 0;
    }
}
#endif

/*********************************************************************
 * @fn      TIM9_SetDuty
 *
 * @brief   Sets the high-level duty of TIM9 CH1~CH4 in percent.
 *
 * @param   duty - 0 to 100.
 *
 * @return  none
 */
static void TIM9_SetDuty(uint32_t duty)
{
    uint32_t period = TIM9->ATRLR_32 + 1u;
    uint32_t compare = (period * (SWEEP_DUTY_MAX - duty)) / SWEEP_DUTY_MAX;

    /* A full-low or full-high phase output has no rising edge and would
       stop the TI2 reset trigger.  Keep CCRx in [1, T-2] as required by
       the implementation sheet. */
    if (compare < 1u)
        compare = 1u;
    if (compare > period - 2u)
        compare = period - 2u;

    TIM9_12_SetCompare1(TIM9, compare);
    TIM9_12_SetCompare2(TIM9, compare);
    TIM9_12_SetCompare3(TIM9, compare);
    TIM9_12_SetCompare4(TIM9, compare);
}

void Hardware(void)
{
    uint32_t gtpm_period = SystemCoreClock / TIM9_RELOAD_HZ;
    uint32_t gtpm_deadtime = GTPM_DeadTimeCounts();
    uint32_t gtpm_duty = (gtpm_period - 2u * gtpm_deadtime) / 2u;
#if !(GTPM_STRESS_TEST)
    uint32_t duty = 0;
    int32_t direction = 1;
    uint32_t gtpm_duty_max = gtpm_period - 2u - 2u * gtpm_deadtime;
    uint32_t gtpm_steps = 2u * (gtpm_duty_max - GTPM_DUTY_MIN);
    uint32_t gtpm_step_acc = 0;
    uint32_t phase_step_acc = 0;
    int32_t gtpm_direction = 1;
#endif

    GPIO_MCOInit();
    RCC_MCOConfig(RCC_MCO_HSE);

    GPIO_TIM9Init();
    TIM9_Init();

    /* Minimal single pair: TIM1 CH1/CH1N with dead time, TI2 from PA0. */
    GPIO_TIM1Init();
    TIM1_Init();

    /* TIM2/TIM3 pair: both TI2 inputs are wired to PA2. */
    GPIO_TIM2_TIM3Init();
    TIM2_TIM3_Init();

#if (GTPM_STRESS_TEST)
    /* Max-rate stress test: fixed 50% phase source, then run the tight
       A/B update loop without the old 1 ms artificial delay. */
    TIM9_SetDuty(50u);
    TIM_Cmd(TIM9, ENABLE);

    /* Let both output timers synchronize to TI2 before changing D. */
    Delay_Ms(1);
    GTPM_StressTest(gtpm_duty);
#else
    /* Output timers are already enabled; start the phase source last. */
    TIM_Cmd(TIM9, ENABLE);

    /* Phase duty sweep nominal 0 -> 100% -> 0 in 30001 ms (about 0.0333 Hz).
       TIM9_SetDuty() clamps CCRx to [1, T-2], so the full-low/full-high
       endpoint steps are skipped and every channel keeps its rising edge.

       TIM2/TIM3 output duty D is swept over its valid range in 10000 ms
       (0.1 Hz).  This is the fastest scan; the 10000 ms and 30001 ms
       periods are coprime, so the two scans still drift through all
       relative positions instead of repeating on a short common period. */
    while (1)
    {
        Delay_Ms(1);

        phase_step_acc += PHASE_SWEEP_STEPS;
        if (phase_step_acc >= PHASE_SWEEP_FULL_MS)
        {
            phase_step_acc -= PHASE_SWEEP_FULL_MS;

            if (direction > 0)
            {
                duty++;
                if (duty >= SWEEP_DUTY_MAX)
                {
                    duty = SWEEP_DUTY_MAX;
                    direction = -1;
                }
            }
            else
            {
                duty--;
                if (duty == 0)
                {
                    direction = 1;
                }
            }

            TIM9_SetDuty(duty);
        }

        /* Fractional accumulation gives 174 D steps in 10000 ms without
           requiring an integer millisecond per step. */
        gtpm_step_acc += gtpm_steps;
        if (gtpm_step_acc >= GTPM_SWEEP_FULL_MS)
        {
            uint32_t old_gtpm_duty = gtpm_duty;

            gtpm_step_acc -= GTPM_SWEEP_FULL_MS;

            if (gtpm_direction > 0)
            {
                gtpm_duty++;
                if (gtpm_duty >= gtpm_duty_max)
                {
                    gtpm_duty = gtpm_duty_max;
                    gtpm_direction = -1;
                }
            }
            else
            {
                gtpm_duty--;
                if (gtpm_duty <= GTPM_DUTY_MIN)
                {
                    gtpm_duty = GTPM_DUTY_MIN;
                    gtpm_direction = 1;
                }
            }

            TIM2_TIM3_SetDuty(gtpm_duty, old_gtpm_duty);
        }
    }
#endif
}
