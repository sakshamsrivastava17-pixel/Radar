#include "stm32f4xx.h"
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <math.h>

/* ============================================================================
 * PROJECT: Dual-Turret Stereo Ultrasonic Radar & Active Target Tracker
 * TARGET : STM32 NUCLEO-F446RE (ARM Cortex-M4 @ 16 MHz HSI, Bare-Metal CMSIS)
 *
 * PHYSICAL HARDWARE GEOMETRY & PIN MAPPING:
 *   - Baseline: 16.0 cm center-to-center spacing along the X-axis.
 *   - LEFT  TURRET (X = -8.0 cm, Extra Sensor):
 *       * Servo PWM : PB10 (TIM2_CH3, AF1, Arduino D6)
 *       * Trig / Echo: PB4 (Output, D5) / PB5 (Input, D4)
 *   - RIGHT TURRET (X = +8.0 cm, Original Sensor):
 *       * Servo PWM : PA1  (TIM2_CH2, AF1, Arduino A1)
 *       * Trig / Echo: PA8 (Output, D7) / PA9 (Input, D8)
 *   - TELEMETRY (USART2 TX via DMA1_Stream6):
 *       * PA2 (AF7) @ 115200 baud, 8N1 -> ST-LINK Virtual COM Port
 *       * Packet Format: "angL,distL,angR,distR,tx,ty,locked\r\n"
 *   - STATUS LED: PA5 (Onboard LD2 -> HIGH when target is locked)
 * ============================================================================ */

#define SYSCLK_HZ           16000000UL   /* Default internal 16 MHz HSI clock         */
#define UART_MSG_MAX        80           /* Max DMA transmit buffer size (bytes)      */

/* World-space X coordinates (in cm) relative to midpoint origin (0, 0) */
#define TURRET_L_X          (-8.0f)      /* Left turret mounted 8 cm left of center   */
#define TURRET_R_X          ( 8.0f)      /* Right turret mounted 8 cm right of center */

/* Ultrasonic sensing and target-lock thresholds */
#define RANGE_MIN_CM        4.5f         /* Reject <4.5 cm close-range crosstalk      */
#define LOCK_MAX_CM         20.0f        /* Engage target lock within 20.0 cm         */
#define DETECT_MAX_CM       45.0f        /* Report echoes up to 45.0 cm to radar HUD  */
#define ECHO_CAP_US         2800U        /* ~48 cm echo timeout (2800 us / 58)        */

/* Center-cross initial pose (25 deg inward) & outward sweep bounds */
#define START_LEFT_DEG      65.0f        /* Left starts 25 deg inward right of 90 deg */
#define START_RIGHT_DEG     115.0f       /* Right starts 25 deg inward left of 90 deg */
#define SWEEP_SPAN_DEG      85.0f        /* Sweep span: 65->150 deg (L), 115->30 (R)  */
#define SCAN_STEP_DEG       2.0f         /* Angular step per 65 ms cycle in SCANNING  */

/* Mechanical servo safety limits during active tracking */
#define AIM_MIN_DEG         25.0f
#define AIM_MAX_DEG         155.0f

/* Closed-loop control & anti-jitter tuning parameters */
#define KP_TRACK            0.28f        /* Proportional gain for smooth convergence  */
#define MAX_SERVO_STEP      3.0f         /* Slew-rate limit (deg/cycle) kills jitter  */
#define CONFIRM_HITS        2U           /* Consecutive valid hits required to lock   */
#define LOST_LIMIT          14U          /* Cycles (~0.9 s) before releasing lock     */

/* Deterministic loop timing constants (milliseconds) */
#define SETTLE_MS           28U          /* Mechanical settling time after servo move */
#define PING_GAP_MS         22U          /* Acoustic decay delay between L & R pings  */
#define CYCLE_MS            65U          /* Fixed total control loop period (~15.4 Hz)*/

/* Servo mechanical calibration (set REVERSE to 1 if horn rotates opposite) */
#define SERVO_LEFT_REVERSE  0
#define SERVO_RIGHT_REVERSE 0
#define SERVO_LEFT_TRIM     0.0f
#define SERVO_RIGHT_TRIM    0.0f

/* Volatile state shared with SysTick and DMA1_Stream6 ISRs */
static volatile uint32_t g_msTicks  = 0;
static volatile uint8_t  g_uartBusy = 0;
static char              g_uartTxBuf[UART_MSG_MAX];

/* ----------------------------------------------------------------------------
 * SysTick Interrupt Handler & 1 ms Timebase Initialization
 * Provides a non-blocking millisecond clock without an RTOS scheduler.
 * ---------------------------------------------------------------------------- */
void SysTick_Handler(void) { g_msTicks++; }

static void SysTick_1ms_Init(void) {
    SysTick->LOAD = (SYSCLK_HZ / 1000UL) - 1UL; /* 16,000 ticks = 1.0 ms @ 16 MHz */
    SysTick->VAL  = 0UL;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |  /* Processor clock (AHB)          */
                    SysTick_CTRL_TICKINT_Msk   |  /* Enable SysTick interrupt       */
                    SysTick_CTRL_ENABLE_Msk;      /* Start counter                  */
}

static void Delay_ms(uint32_t ms) {
    uint32_t start = g_msTicks;
    while ((g_msTicks - start) < ms) { }
}

/* Configure PA5 (User LED LD2) as push-pull output for visual lock indication */
static void LED_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    GPIOA->MODER &= ~(3UL << (5U * 2U));
    GPIOA->MODER |=  (1UL << (5U * 2U));
}

/* ----------------------------------------------------------------------------
 * Dual Servo PWM Initialization (TIM2_CH2 on PA1, TIM2_CH3 on PB10)
 * Generates standard 50 Hz (20 ms period) PWM with 1 us timer resolution.
 * ---------------------------------------------------------------------------- */
static void Servos_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

    /* PA1 -> Alternate Function AF1 (TIM2_CH2: Right Servo) */
    GPIOA->MODER  &= ~(3UL << (1U * 2U));
    GPIOA->MODER  |=  (2UL << (1U * 2U));
    GPIOA->AFR[0] &= ~(0xFUL << (1U * 4U));
    GPIOA->AFR[0] |=  (1UL << (1U * 4U));

    /* PB10 -> Alternate Function AF1 (TIM2_CH3: Left Servo) */
    GPIOB->MODER  &= ~(3UL << (10U * 2U));
    GPIOB->MODER  |=  (2UL << (10U * 2U));
    GPIOB->AFR[1] &= ~(0xFUL << ((10U - 8U) * 4U));
    GPIOB->AFR[1] |=  (1UL << ((10U - 8U) * 4U));

    TIM2->PSC   = (SYSCLK_HZ / 1000000UL) - 1UL; /* Prescaler = 15 -> 1 MHz (1 us) */
    TIM2->ARR   = 20000UL - 1UL;                 /* Auto-reload = 20,000 us (50 Hz)*/
    TIM2->CCR2  = 1500UL;                        /* Default neutral pulse (90 deg) */
    TIM2->CCR3  = 1500UL;

    /* PWM Mode 1 with preload enabled on Channels 2 and 3 */
    TIM2->CCMR1 &= ~(TIM_CCMR1_OC2M | TIM_CCMR1_CC2S);
    TIM2->CCMR1 |=  (6UL << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM2->CCMR2 &= ~(TIM_CCMR2_OC3M | TIM_CCMR2_CC3S);
    TIM2->CCMR2 |=  (6UL << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE;

    TIM2->CCER  |=  TIM_CCER_CC2E | TIM_CCER_CC3E; /* Enable CH2 & CH3 outputs     */
    TIM2->EGR    =  TIM_EGR_UG;                    /* Force shadow register update */
    TIM2->CR1   |=  TIM_CR1_ARPE | TIM_CR1_CEN;    /* Enable auto-reload & timer   */
}

/* Convert angle (0..180 deg) to pulse width (500..2500 us) for turret k
 * k = 0 -> Left Turret (PB10 / TIM2_CH3)
 * k = 1 -> Right Turret (PA1 / TIM2_CH2) */
static void Servo_SetAngle(int k, float deg) {
    deg += (k == 0) ? SERVO_LEFT_TRIM : SERVO_RIGHT_TRIM;
    if ((k == 0 && SERVO_LEFT_REVERSE) || (k == 1 && SERVO_RIGHT_REVERSE)) {
        deg = 180.0f - deg;
    }
    if (deg < 0.0f)   deg = 0.0f;
    if (deg > 180.0f) deg = 180.0f;
    uint32_t pulse = (uint32_t)(500.0f + deg * (2000.0f / 180.0f) + 0.5f);
    if (k == 0) TIM2->CCR3 = pulse;
    else        TIM2->CCR2 = pulse;
}

/* ----------------------------------------------------------------------------
 * Dual HC-SR04 Ultrasonic Driver & Free-Running 32-Bit Microsecond Timer (TIM5)
 * ---------------------------------------------------------------------------- */
typedef struct {
    GPIO_TypeDef *trigPort; uint32_t trigPin;
    GPIO_TypeDef *echoPort; uint32_t echoPin;
} Sonar;

static const Sonar g_sonar[2] = {
    { GPIOB, 4U, GPIOB, 5U },   /* Index 0: LEFT  Turret (PB4 Trig, PB5 Echo) */
    { GPIOA, 8U, GPIOA, 9U }    /* Index 1: RIGHT Turret (PA8 Trig, PA9 Echo) */
};

static void Sonars_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM5EN;

    for (int k = 0; k < 2; k++) {
        const Sonar *s = &g_sonar[k];
        /* Trig pin -> Push-Pull Output, pull-up cleared (overrides PB4 JTRST default) */
        s->trigPort->MODER &= ~(3UL << (s->trigPin * 2U));
        s->trigPort->MODER |=  (1UL << (s->trigPin * 2U));
        s->trigPort->PUPDR &= ~(3UL << (s->trigPin * 2U));
        s->trigPort->BSRR   =  (1UL << (s->trigPin + 16U));

        /* Echo pin -> Floating Input */
        s->echoPort->MODER &= ~(3UL << (s->echoPin * 2U));
        s->echoPort->PUPDR &= ~(3UL << (s->echoPin * 2U));
    }

    TIM5->PSC = (SYSCLK_HZ / 1000000UL) - 1UL; /* 1 MHz tick (1 us resolution)    */
    TIM5->ARR = 0xFFFFFFFFUL;                  /* Full 32-bit free-running range  */
    TIM5->EGR = TIM_EGR_UG;
    TIM5->CR1 |= TIM_CR1_CEN;
}

static void Delay_us(uint32_t us) {
    uint32_t start = TIM5->CNT;
    while ((TIM5->CNT - start) < us) { }
}

/* Hardware Fault Recovery: Some HC-SR04 modules latch their Echo pin HIGH
 * indefinitely if no acoustic return arrives. Temporarily driving Echo as
 * Output LOW for 500 us resets the comparator without power-cycling. */
static int Sonar_RecoverEcho(const Sonar *s) {
    uint32_t pos = s->echoPin * 2U;
    s->echoPort->BSRR  = (1UL << (s->echoPin + 16U));
    s->echoPort->MODER = (s->echoPort->MODER & ~(3UL << pos)) | (1UL << pos);
    Delay_us(500U);
    s->echoPort->MODER &= ~(3UL << pos);       /* Restore pin to high-Z input     */
    Delay_us(20U);
    return (s->echoPort->IDR & (1UL << s->echoPin)) == 0U;
}

/* Trigger sensor k and measure round-trip echo pulse duration in cm */
static float Sonar_MeasureCm(int k) {
    const Sonar *s = &g_sonar[k];
    const uint32_t em = (1UL << s->echoPin);

    /* Unlatch Echo line if stuck HIGH from a previous timeout */
    if ((s->echoPort->IDR & em) != 0U) {
        if (!Sonar_RecoverEcho(s)) return 0.0f;
    }

    /* Emit 12 us ultrasonic trigger pulse */
    s->trigPort->BSRR = (1UL << s->trigPin);
    Delay_us(12U);
    s->trigPort->BSRR = (1UL << (s->trigPin + 16U));

    /* Wait for rising edge of Echo (bounded to 3 ms) */
    uint32_t t = TIM5->CNT;
    while ((s->echoPort->IDR & em) == 0U) {
        if ((TIM5->CNT - t) > 3000UL) return 0.0f;
    }

    /* Measure HIGH pulse width until falling edge or max range cutoff */
    uint32_t start = TIM5->CNT;
    while (s->echoPort->IDR & em) {
        if ((TIM5->CNT - start) > ECHO_CAP_US) return 0.0f;
    }

    /* Speed of sound (~343 m/s) -> round-trip time / 58.0 = distance in cm */
    float d = (float)(TIM5->CNT - start) / 58.0f;
    return (d < RANGE_MIN_CM || d > DETECT_MAX_CM) ? 0.0f : d;
}

/* ----------------------------------------------------------------------------
 * Non-Blocking DMA UART Telemetry (USART2 TX -> DMA1 Stream 6, Channel 4)
 * Offloads serial byte transmission from the CPU so real-time sonar timing
 * is never delayed by UART baud-rate waits.
 * ---------------------------------------------------------------------------- */
static void UART2_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_DMA1EN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;

    /* PA2 -> Alternate Function AF7 (USART2_TX) */
    GPIOA->MODER  &= ~(3UL << (2U * 2U));
    GPIOA->MODER  |=  (2UL << (2U * 2U));
    GPIOA->AFR[0] &= ~(0xFUL << (2U * 4U));
    GPIOA->AFR[0] |=  (7UL << (2U * 4U));

    USART2->BRR = (SYSCLK_HZ + 57600UL) / 115200UL; /* 115200 baud @ 16 MHz     */
    USART2->CR3 = USART_CR3_DMAT;                    /* Enable DMA TX requests   */
    USART2->CR1 = USART_CR1_TE | USART_CR1_UE;       /* Enable Transmitter & UART*/

    /* Configure DMA1 Stream 6 (Channel 4 = USART2_TX, Memory-to-Peripheral) */
    DMA1_Stream6->CR = 0;
    while (DMA1_Stream6->CR & DMA_SxCR_EN) { }
    DMA1_Stream6->PAR  = (uint32_t)&USART2->DR;
    DMA1_Stream6->M0AR = (uint32_t)g_uartTxBuf;
    DMA1_Stream6->CR   = (4UL << DMA_SxCR_CHSEL_Pos) | /* Channel 4              */
                         DMA_SxCR_DIR_0               | /* Memory -> Peripheral   */
                         DMA_SxCR_MINC                | /* Increment memory ptr   */
                         DMA_SxCR_TCIE                | /* Transfer Complete IRQ  */
                         DMA_SxCR_TEIE;                 /* Transfer Error IRQ     */
    NVIC_SetPriority(DMA1_Stream6_IRQn, 3);
    NVIC_EnableIRQ(DMA1_Stream6_IRQn);
}

static void UART2_Send(const char *s) {
    while (g_uartBusy) { } /* Wait only if previous DMA burst is still active */
    size_t len = strlen(s);
    if (len == 0) return;
    if (len >= UART_MSG_MAX) len = UART_MSG_MAX - 1U;
    memcpy(g_uartTxBuf, s, len);
    g_uartBusy = 1;

    DMA1_Stream6->CR &= ~DMA_SxCR_EN;
    while (DMA1_Stream6->CR & DMA_SxCR_EN) { }
    DMA1->HIFCR = DMA_HIFCR_CTCIF6 | DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTEIF6 |
                  DMA_HIFCR_CDMEIF6 | DMA_HIFCR_CFEIF6;
    DMA1_Stream6->NDTR = (uint32_t)len;
    DMA1_Stream6->CR  |= DMA_SxCR_EN; /* Launch background DMA transfer */
}

/* Clear busy flag once DMA finishes transferring all bytes to USART2->DR */
void DMA1_Stream6_IRQHandler(void) {
    if (DMA1->HISR & (DMA_HISR_TCIF6 | DMA_HISR_TEIF6)) {
        DMA1->HIFCR = DMA_HIFCR_CTCIF6 | DMA_HIFCR_CTEIF6;
        g_uartBusy = 0;
    }
}

/* ----------------------------------------------------------------------------
 * Stereo Triangulation & Master-Slave Cooperative Tracking State Machine
 * ---------------------------------------------------------------------------- */
typedef struct {
    uint8_t locked;          /* 0 = SCANNING, 1 = LOCKED onto target          */
    uint8_t hit_streak;      /* Consecutive cycles with <20 cm target hit     */
    float   angL, angR;      /* Commanded turret angles for next cycle (deg)  */
    float   out_offset;      /* Outward sweep offset from initial cross pose  */
    float   out_dir;         /* +1.0 = sweeping outward, -1.0 = inward        */
    float   tx, ty;          /* Exponentially smoothed target position (cm)   */
    uint8_t misses;          /* Consecutive missed cycles while locked        */
    float   slave_scan;      /* Local search dither for blind slave turret    */
    float   slave_dir;
} Track;

static float clampf(float v, float lo, float hi) { return (v < lo) ? lo : ((v > hi) ? hi : v); }

/* Proportional error controller + slew-rate limiter:
 * Prevents sudden step commands so SG90 servos move smoothly without jitter. */
static float StepSmooth(float cur, float target) {
    float err  = target - cur;
    float step = clampf(KP_TRACK * err, -MAX_SERVO_STEP, MAX_SERVO_STEP);
    return clampf(cur + step, AIM_MIN_DEG, AIM_MAX_DEG);
}

#define D2R 0.017453293f
#define R2D 57.295779f

static void Track_Init(Track *t) {
    memset(t, 0, sizeof(*t));
    t->out_offset = 0.0f;
    t->out_dir    = 1.0f;
    t->angL       = START_LEFT_DEG;
    t->angR       = START_RIGHT_DEG;
    t->slave_dir  = 1.0f;
}

static void Track_Update(Track *t, float aL, float dL, float aR, float dR) {
    /* Primary lock condition: object detected within 4.5 .. 20.0 cm */
    int lockL = (dL >= RANGE_MIN_CM && dL <= LOCK_MAX_CM);
    int lockR = (dR >= RANGE_MIN_CM && dR <= LOCK_MAX_CM);

    /* Geometric assist window: once one turret is locked (<20 cm), allow the
     * partner turret (up to 16 cm farther due to baseline offset) to fuse up to 26 cm */
    if (t->locked) {
        if (lockL && !lockR && dR >= RANGE_MIN_CM && dR <= 26.0f) lockR = 1;
        if (lockR && !lockL && dL >= RANGE_MIN_CM && dL <= 26.0f) lockL = 1;
    }

    /* Polar-to-Cartesian transformation in world coordinates (origin at baseline center) */
    float xL = 0.0f, yL = 0.0f, xR = 0.0f, yR = 0.0f;
    if (lockL) { xL = TURRET_L_X + dL * cosf(aL * D2R); yL = dL * sinf(aL * D2R); }
    if (lockR) { xR = TURRET_R_X + dR * cosf(aR * D2R); yR = dR * sinf(aR * D2R); }

    if (lockL || lockR) {
        t->misses = 0U;

        /* Require CONFIRM_HITS consecutive detections before engaging lock */
        if (!t->locked) {
            if (++t->hit_streak < CONFIRM_HITS) return;
            t->locked = 1U;
        }

        if (lockL && lockR) {
            /* CASE 1: DUAL-SENSOR STEREO LOCK
             * Fuse both Cartesian estimates and smoothly aim both turrets at (tx, ty) */
            float nx = 0.5f * (xL + xR);
            float ny = 0.5f * (yL + yR);
            if (t->tx == 0.0f && t->ty == 0.0f) { t->tx = nx; t->ty = ny; }
            else {
                t->tx = 0.65f * t->tx + 0.35f * nx;
                t->ty = 0.65f * t->ty + 0.35f * ny;
            }
            t->slave_scan = 0.0f;

            float desL = atan2f(t->ty, t->tx - TURRET_L_X) * R2D;
            float desR = atan2f(t->ty, t->tx - TURRET_R_X) * R2D;

            t->angL = StepSmooth(t->angL, desL);
            t->angR = StepSmooth(t->angR, desR);

        } else if (lockL && !lockR) {
            /* CASE 2: LEFT TURRET = MASTER, RIGHT TURRET = SLAVE
             * Left holds target; Right computes inverse kinematics to (tx, ty)
             * and sweeps +/-12 deg around the cue bearing until it acquires echo */
            if (t->tx == 0.0f && t->ty == 0.0f) { t->tx = xL; t->ty = yL; }
            else {
                t->tx = 0.70f * t->tx + 0.30f * xL;
                t->ty = 0.70f * t->ty + 0.30f * yL;
            }

            float desL = atan2f(t->ty, t->tx - TURRET_L_X) * R2D;
            float desR = atan2f(t->ty, t->tx - TURRET_R_X) * R2D;

            t->angL = StepSmooth(t->angL, desL);
            t->angR = StepSmooth(t->angR, desR + t->slave_scan);

            if (fabsf(desR - t->angR) < 6.0f) {
                t->slave_scan += t->slave_dir * 2.0f;
                if (t->slave_scan >  12.0f) { t->slave_scan =  12.0f; t->slave_dir = -1.0f; }
                if (t->slave_scan < -12.0f) { t->slave_scan = -12.0f; t->slave_dir =  1.0f; }
            }

        } else {
            /* CASE 3: RIGHT TURRET = MASTER, LEFT TURRET = SLAVE
             * Right holds target; Left slews inward to intersect target beam */
            if (t->tx == 0.0f && t->ty == 0.0f) { t->tx = xR; t->ty = yR; }
            else {
                t->tx = 0.70f * t->tx + 0.30f * xR;
                t->ty = 0.70f * t->ty + 0.30f * yR;
            }

            float desR = atan2f(t->ty, t->tx - TURRET_R_X) * R2D;
            float desL = atan2f(t->ty, t->tx - TURRET_L_X) * R2D;

            t->angR = StepSmooth(t->angR, desR);
            t->angL = StepSmooth(t->angL, desL + t->slave_scan);

            if (fabsf(desL - t->angL) < 6.0f) {
                t->slave_scan += t->slave_dir * 2.0f;
                if (t->slave_scan >  12.0f) { t->slave_scan =  12.0f; t->slave_dir = -1.0f; }
                if (t->slave_scan < -12.0f) { t->slave_scan = -12.0f; t->slave_dir =  1.0f; }
            }
        }
        return;
    }

    t->hit_streak = 0U;

    /* Target temporarily lost while locked: micro-dither before unlocking */
    if (t->locked) {
        if (++t->misses > LOST_LIMIT) {
            /* Release lock and reset to center-cross diverging scan */
            t->locked     = 0U;
            t->tx         = 0.0f;
            t->ty         = 0.0f;
            t->slave_scan = 0.0f;
            t->out_offset = 0.0f;
            t->out_dir    = 1.0f;
            t->angL       = START_LEFT_DEG;
            t->angR       = START_RIGHT_DEG;
        } else {
            float dither = (t->misses & 1U) ? 2.0f : -2.0f;
            t->angL = clampf(t->angL + dither, AIM_MIN_DEG, AIM_MAX_DEG);
            t->angR = clampf(t->angR - dither, AIM_MIN_DEG, AIM_MAX_DEG);
        }
        return;
    }

    /* SCANNING STATE: Outward diverging sweep from 65/115 deg center-cross */
    t->out_offset += t->out_dir * SCAN_STEP_DEG;
    if (t->out_offset >= SWEEP_SPAN_DEG) { t->out_offset = SWEEP_SPAN_DEG; t->out_dir = -1.0f; }
    if (t->out_offset <= 0.0f)           { t->out_offset = 0.0f;           t->out_dir =  1.0f; }

    t->angL = START_LEFT_DEG  + t->out_offset;   /* 65 -> 150 deg */
    t->angR = START_RIGHT_DEG - t->out_offset;   /* 115 -> 30 deg */
}

/* ----------------------------------------------------------------------------
 * Main Deterministic Super-Loop (65 ms Fixed Cycle)
 * ---------------------------------------------------------------------------- */
int main(void) {
    char  msg[UART_MSG_MAX];
    Track trk;

    SysTick_1ms_Init();
    LED_Init();
    Servos_Init();
    Sonars_Init();
    UART2_Init();
    Track_Init(&trk);

    /* Hold initial 25-deg inward cross alignment for 1 second at startup */
    Servo_SetAngle(0, START_LEFT_DEG);
    Servo_SetAngle(1, START_RIGHT_DEG);
    Delay_ms(1000U);

    for (;;) {
        uint32_t t0 = g_msTicks;
        float aL = trk.angL, aR = trk.angR;

        /* 1. Command both servos and wait 28 ms for mechanical settling */
        Servo_SetAngle(0, aL);
        Servo_SetAngle(1, aR);
        while ((g_msTicks - t0) < SETTLE_MS) { }

        /* 2. Staggered ultrasonic pings (22 ms gap prevents acoustic crosstalk) */
        float dL = Sonar_MeasureCm(0);   /* Left sensor  (PB4/PB5) */
        while ((g_msTicks - t0) < (SETTLE_MS + PING_GAP_MS)) { }
        float dR = Sonar_MeasureCm(1);   /* Right sensor (PA8/PA9) */

        /* 3. Run stereo triangulation & closed-loop angle update */
        Track_Update(&trk, aL, dL, aR, dR);

        /* 4. Update onboard PA5 LED (ON = Target Locked) */
        if (trk.locked) GPIOA->BSRR = (1UL << 5U);
        else            GPIOA->BSRR = (1UL << (5U + 16U));

        /* 5. Transmit CSV telemetry frame via non-blocking DMA */
        snprintf(msg, sizeof(msg), "%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%u\r\n",
                 aL, dL, aR, dR,
                 trk.locked ? trk.tx : 0.0f,
                 trk.locked ? trk.ty : 0.0f,
                 (unsigned)trk.locked);
        UART2_Send(msg);

        /* 6. Pad remainder of 65 ms cycle for deterministic sample rate */
        while ((g_msTicks - t0) < CYCLE_MS) { }
    }
}