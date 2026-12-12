/* ============================================================================
 * Dual-Turret Stereo Ultrasonic Radar (Bare-Metal CMSIS C — STM32 NUCLEO-F446RE)
 * Clock: 16 MHz HSI | Control Loop: 80 ms Deterministic (12.5 Hz)
 *
 * Clean Stable Build:
 *   - Single 50 Hz-aligned servo update at t=0 + 38 ms quiet settle before ping
 *   - 32 ms acoustic stagger gap (eliminates Left -> Right crosstalk)
 *   - Strict CONFIRM_HITS = 3 within 6 cm (no 1-cycle glitch bypass)
 *   - 1.5 deg tracking deadband + 1.5 deg scan step for smooth, quiet motion
 *   - Internal pull-down on Echo pins + two-phase SlaveSearch()
 *
 * Pinout:
 *   PB10 -> Left Servo PWM        (TIM2_CH3, AF1, 50 Hz)
 *   PA1  -> Right Servo PWM       (TIM2_CH2, AF1, 50 Hz)
 *   PB4  -> Left HC-SR04 TRIG     (GPIO Output, NJTRST pull-up cleared)
 *   PB5  -> Left HC-SR04 ECHO     (GPIO Input, Pull-Down + Stuck-HIGH recovery)
 *   PA8  -> Right HC-SR04 TRIG    (GPIO Output, Arduino D7)
 *   PA9  -> Right HC-SR04 ECHO    (GPIO Input, Pull-Down, Arduino D8)
 *   PA2  -> ST-LINK Telemetry TX  (USART2_TX, AF7, 115200 baud via DMA1_Stream6)
 *   PA5  -> Onboard Green LED     (LD2: ON = Target Locked)
 *   PB8  -> Modulino Buzzer SCL   (I2C1_SCL, AF4, 100 kHz, 3.3V ONLY, D15)
 *   PB9  -> Modulino Buzzer SDA   (I2C1_SDA, AF4, 100 kHz, 3.3V ONLY, D14)
 * ============================================================================ */

#include "stm32f4xx.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* ----------------------------------------------------------------------------
 * System & Timing Configuration
 * ---------------------------------------------------------------------------- */
#define SYSCLK_HZ               16000000UL
#define CYCLE_MS                80UL     /* Fixed 12.5 Hz deterministic loop   */
#define SETTLE_MS               38UL     /* Full 50 Hz settle before 1st ping  */
#define PING_GAP_MS             32UL     /* Acoustic decay gap between pings   */
#define UART_MSG_MAX            64U

/* Servo calibration & direction flags */
#define SERVO_LEFT_TRIM         0.0f
#define SERVO_RIGHT_TRIM        0.0f
#define SERVO_LEFT_REVERSE      0
#define SERVO_RIGHT_REVERSE     0        /* Set to 1 if Right points outward at boot */

/* Ultrasonic driver & range gates */
#define ECHO_CAP_US             2800UL   /* ~48 cm hard cap on echo wait       */
#define RANGE_MIN_CM            5.5f     /* Reject near-field ringing          */
#define DETECT_MAX_CM           45.0f    /* Max valid sensor reading           */
#define LOCK_MAX_CM             20.0f    /* Primary target lock zone           */
#define ASSIST_MAX_CM           26.0f    /* Secondary sensor assist window     */
#define CONFIRM_HITS            3U       /* Strict 3-cycle spatial lock gate   */

/* Stereo geometry (16.0 cm baseline along X-axis) */
#define TURRET_L_X             -8.0f
#define TURRET_R_X              8.0f
#define ALPHA_POS               0.40f    /* Exponential LPF smoothing factor   */

/* Center-cross initial pose (25 deg inward) & outward sweep bounds */
#define START_LEFT_DEG          65.0f    /* Left starts 25 deg inward of 90    */
#define START_RIGHT_DEG         115.0f   /* Right starts 25 deg inward of 90   */
#define SWEEP_SPAN_DEG          85.0f    /* 65->150 deg (L), 115->30 deg (R)   */
#define SCAN_STEP_DEG           1.5f     /* Smooth scan step per 80 ms cycle   */

/* Slave local search (single-sensor lock) */
#define SLAVE_SCAN_MAX_DEG      10.0f    /* Local search amplitude (+/-)       */
#define SLAVE_SCAN_STEP_DEG     1.5f     /* Search step per cycle              */

/* Same-object spatial arbitration */
#define AGREE_MAX_CM            6.0f     /* Max L/R separation = same object   */
#define TRACK_GATE_CM           10.0f    /* Max jump from active track         */
#define CAND_GATE_CM            6.0f     /* Max jump between confirmation hits */

/* Mechanical servo safety limits & closed-loop tracking gains */
#define AIM_MIN_DEG             30.0f    /* Prevents turret-to-turret sighting */
#define AIM_MAX_DEG             150.0f
#define KP_TRACK                0.32f    /* Proportional gain                  */
#define DEADBAND_DEG            1.5f     /* Hold steady inside +/-1.5 deg      */
#define MAX_SERVO_STEP          2.5f     /* Smooth tracking slew limit         */
#define MAX_CUE_STEP            4.0f     /* Direct Slave transit to cue angle  */
#define LOST_LIMIT              12U      /* Cycles (~0.96 s) before unlock     */

/* Modulino Buzzer I2C1 parameters (7-bit 0x1E -> 8-bit write 0x3C) */
#define MODULINO_BUZZER_ADDR_W  (0x1EU << 1U)
#define I2C_TIMEOUT_US          2500UL

#define D2R                     0.0174532925f
#define R2D                     57.2957795f

/* ----------------------------------------------------------------------------
 * Global State & Data Structures
 * ---------------------------------------------------------------------------- */
static volatile uint32_t g_msTicks  = 0;
static volatile uint8_t  g_uartBusy = 0;
static char              g_uartTxBuf[UART_MSG_MAX];

typedef struct {
    GPIO_TypeDef *trigPort;
    uint32_t      trigPin;
    GPIO_TypeDef *echoPort;
    uint32_t      echoPin;
} Sonar;

static const Sonar g_sonar[2] = {
    { GPIOB, 4U, GPIOB, 5U },   /* Index 0: LEFT  Turret (PB4 Trig, PB5 Echo) */
    { GPIOA, 8U, GPIOA, 9U }    /* Index 1: RIGHT Turret (PA8 Trig, PA9 Echo) */
};

typedef struct {
    uint8_t locked;          /* 0 = SCANNING, 1 = LOCKED onto target          */
    uint8_t hit_streak;      /* Consecutive spatially-consistent <20 cm hits  */
    float   angL, angR;      /* Commanded turret angles for next cycle (deg)  */
    float   out_offset;      /* Outward sweep offset (0..85 deg)              */
    float   out_dir;         /* +1.0 = sweeping outward, -1.0 = inward        */
    float   tx, ty;          /* Smoothed fused target position (cm)           */
    uint8_t misses;          /* Consecutive missed cycles while locked        */
    float   slave_scan;      /* Local search offset (-10..+10 deg) for slave  */
    float   slave_dir;       /* Direction of slave local sweep (+1 or -1)     */
    float   cand_x, cand_y;  /* Candidate position while confirming a lock    */
} Track;

/* ============================================================================
 * MEMBER 1: Timebase, LED, Dual PWM Servos, Ultrasonic Driver, DMA UART & I2C1
 * ============================================================================ */

void SysTick_Handler(void) {
    g_msTicks++;
}

static void SysTick_1ms_Init(void) {
    SysTick->LOAD = (SYSCLK_HZ / 1000UL) - 1UL; /* 16,000 ticks = 1.0 ms */
    SysTick->VAL  = 0UL;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk   |
                    SysTick_CTRL_ENABLE_Msk;
}

static void Delay_ms(uint32_t ms) {
    uint32_t start = g_msTicks;
    while ((g_msTicks - start) < ms) { }
}

static void LED_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    GPIOA->MODER &= ~(3UL << (5U * 2U));
    GPIOA->MODER |=  (1UL << (5U * 2U));
}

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

    TIM2->PSC   = (SYSCLK_HZ / 1000000UL) - 1UL; /* 1 MHz (1 us/tick)        */
    TIM2->ARR   = 20000UL - 1UL;                 /* 20,000 us = 50 Hz        */
    TIM2->CCR2  = 1500UL;                        /* Neutral 90 deg           */
    TIM2->CCR3  = 1500UL;

    /* PWM Mode 1 with preload on Channels 2 and 3 */
    TIM2->CCMR1 &= ~(TIM_CCMR1_OC2M | TIM_CCMR1_CC2S);
    TIM2->CCMR1 |=  (6UL << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM2->CCMR2 &= ~(TIM_CCMR2_OC3M | TIM_CCMR2_CC3S);
    TIM2->CCMR2 |=  (6UL << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE;

    TIM2->CCER  |=  TIM_CCER_CC2E | TIM_CCER_CC3E;
    TIM2->EGR    =  TIM_EGR_UG;
    TIM2->CR1   |=  TIM_CR1_ARPE | TIM_CR1_CEN;
}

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

static void Sonars_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM5EN;

    for (int k = 0; k < 2; k++) {
        const Sonar *s = &g_sonar[k];
        /* Trig -> Push-Pull Output, pull-up cleared (overrides PB4 NJTRST) */
        s->trigPort->MODER &= ~(3UL << (s->trigPin * 2U));
        s->trigPort->MODER |=  (1UL << (s->trigPin * 2U));
        s->trigPort->PUPDR &= ~(3UL << (s->trigPin * 2U));
        s->trigPort->BSRR   =  (1UL << (s->trigPin + 16U));

        /* Echo -> Input with internal pull-down (suppresses floating EMI noise) */
        s->echoPort->MODER &= ~(3UL << (s->echoPin * 2U));
        s->echoPort->PUPDR &= ~(3UL << (s->echoPin * 2U));
        s->echoPort->PUPDR |=  (2UL << (s->echoPin * 2U));
    }

    TIM5->PSC = (SYSCLK_HZ / 1000000UL) - 1UL; /* 1 MHz (1 us resolution)  */
    TIM5->ARR = 0xFFFFFFFFUL;                  /* 32-bit free-running      */
    TIM5->EGR = TIM_EGR_UG;
    TIM5->CR1 |= TIM_CR1_CEN;
}

static void Delay_us(uint32_t us) {
    uint32_t start = TIM5->CNT;
    while ((TIM5->CNT - start) < us) { }
}

static int Sonar_RecoverEcho(const Sonar *s) {
    uint32_t pos = s->echoPin * 2U;
    s->echoPort->BSRR  = (1UL << (s->echoPin + 16U));
    s->echoPort->MODER = (s->echoPort->MODER & ~(3UL << pos)) | (1UL << pos);
    Delay_us(500U);
    s->echoPort->MODER &= ~(3UL << pos);       /* Restore pull-down input  */
    Delay_us(20U);
    return (s->echoPort->IDR & (1UL << s->echoPin)) == 0U;
}

static float Sonar_MeasureCm(int k) {
    const Sonar *s = &g_sonar[k];
    const uint32_t em = (1UL << s->echoPin);

    if ((s->echoPort->IDR & em) != 0U) {
        if (!Sonar_RecoverEcho(s)) return 0.0f;
    }

    s->trigPort->BSRR = (1UL << s->trigPin);
    Delay_us(12U);
    s->trigPort->BSRR = (1UL << (s->trigPin + 16U));

    uint32_t t = TIM5->CNT;
    while ((s->echoPort->IDR & em) == 0U) {
        if ((TIM5->CNT - t) > 3000UL) return 0.0f;
    }

    uint32_t start = TIM5->CNT;
    while (s->echoPort->IDR & em) {
        if ((TIM5->CNT - start) > ECHO_CAP_US) return 0.0f;
    }

    float d = (float)(TIM5->CNT - start) / 58.0f;
    return (d < RANGE_MIN_CM || d > DETECT_MAX_CM) ? 0.0f : d;
}

static void UART2_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_DMA1EN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;

    /* PA2 -> Alternate Function AF7 (USART2_TX) */
    GPIOA->MODER  &= ~(3UL << (2U * 2U));
    GPIOA->MODER  |=  (2UL << (2U * 2U));
    GPIOA->AFR[0] &= ~(0xFUL << (2U * 4U));
    GPIOA->AFR[0] |=  (7UL << (2U * 4U));

    USART2->BRR = (SYSCLK_HZ + 57600UL) / 115200UL; /* 115200 baud @ 16 MHz */
    USART2->CR3 = USART_CR3_DMAT;
    USART2->CR1 = USART_CR1_TE | USART_CR1_UE;

    /* DMA1 Stream 6, Channel 4 = USART2_TX (Memory -> Peripheral) */
    DMA1_Stream6->CR = 0;
    while (DMA1_Stream6->CR & DMA_SxCR_EN) { }
    DMA1_Stream6->PAR  = (uint32_t)&USART2->DR;
    DMA1_Stream6->M0AR = (uint32_t)g_uartTxBuf;
    DMA1_Stream6->CR   = (4UL << DMA_SxCR_CHSEL_Pos) |
                         DMA_SxCR_DIR_0               |
                         DMA_SxCR_MINC                |
                         DMA_SxCR_TCIE                |
                         DMA_SxCR_TEIE;
    NVIC_SetPriority(DMA1_Stream6_IRQn, 3);
    NVIC_EnableIRQ(DMA1_Stream6_IRQn);
}

static void UART2_Send(const char *s) {
    while (g_uartBusy) { }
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
    DMA1_Stream6->CR  |= DMA_SxCR_EN;
}

void DMA1_Stream6_IRQHandler(void) {
    if (DMA1->HISR & (DMA_HISR_TCIF6 | DMA_HISR_TEIF6)) {
        DMA1->HIFCR = DMA_HIFCR_CTCIF6 | DMA_HIFCR_CTEIF6;
        g_uartBusy = 0;
    }
}

static void Buzzer_I2C1_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;

    /* PB8 (SCL) & PB9 (SDA) -> AF4, Open-Drain, Pull-Up */
    GPIOB->MODER   &= ~((3UL << (8U * 2U)) | (3UL << (9U * 2U)));
    GPIOB->MODER   |=  ((2UL << (8U * 2U)) | (2UL << (9U * 2U)));
    GPIOB->OTYPER  |=  ((1UL << 8U) | (1UL << 9U));
    GPIOB->OSPEEDR |=  ((3UL << (8U * 2U)) | (3UL << (9U * 2U)));
    GPIOB->PUPDR   &= ~((3UL << (8U * 2U)) | (3UL << (9U * 2U)));
    GPIOB->PUPDR   |=  ((1UL << (8U * 2U)) | (1UL << (9U * 2U)));
    GPIOB->AFR[1]  &= ~((0xFUL << 0U) | (0xFUL << 4U));
    GPIOB->AFR[1]  |=  ((4UL << 0U)   | (4UL << 4U));

    I2C1->CR1 = I2C_CR1_SWRST;
    I2C1->CR1 = 0;

    /* 100 kHz Standard Mode @ 16 MHz APB1 */
    I2C1->CR2   = 16UL;
    I2C1->CCR   = 80UL;
    I2C1->TRISE = 17UL;
    I2C1->CR1  |= I2C_CR1_PE;
}

static void ModulinoBuzzer_Tone(uint32_t freq_hz, uint32_t duration_ms) {
    uint8_t payload[8] = {
        (uint8_t)(freq_hz & 0xFFU),
        (uint8_t)((freq_hz >> 8U) & 0xFFU),
        (uint8_t)((freq_hz >> 16U) & 0xFFU),
        (uint8_t)((freq_hz >> 24U) & 0xFFU),
        (uint8_t)(duration_ms & 0xFFU),
        (uint8_t)((duration_ms >> 8U) & 0xFFU),
        (uint8_t)((duration_ms >> 16U) & 0xFFU),
        (uint8_t)((duration_ms >> 24U) & 0xFFU)
    };

    uint32_t t0 = TIM5->CNT;
    while (I2C1->SR2 & I2C_SR2_BUSY) {
        if ((TIM5->CNT - t0) > I2C_TIMEOUT_US) return;
    }

    I2C1->CR1 |= I2C_CR1_START;
    t0 = TIM5->CNT;
    while (!(I2C1->SR1 & I2C_SR1_SB)) {
        if ((TIM5->CNT - t0) > I2C_TIMEOUT_US) goto stop_i2c;
    }

    I2C1->DR = MODULINO_BUZZER_ADDR_W;
    t0 = TIM5->CNT;
    while (!(I2C1->SR1 & I2C_SR1_ADDR)) {
        if ((I2C1->SR1 & I2C_SR1_AF) || ((TIM5->CNT - t0) > I2C_TIMEOUT_US)) {
            I2C1->SR1 &= ~I2C_SR1_AF;
            goto stop_i2c;
        }
    }
    (void)I2C1->SR1;
    (void)I2C1->SR2;

    for (int i = 0; i < 8; i++) {
        t0 = TIM5->CNT;
        while (!(I2C1->SR1 & I2C_SR1_TXE)) {
            if ((TIM5->CNT - t0) > I2C_TIMEOUT_US) goto stop_i2c;
        }
        I2C1->DR = payload[i];
    }

    t0 = TIM5->CNT;
    while (!(I2C1->SR1 & I2C_SR1_BTF)) {
        if ((TIM5->CNT - t0) > I2C_TIMEOUT_US) break;
    }

stop_i2c:
    I2C1->CR1 |= I2C_CR1_STOP;
}

/* ============================================================================
 * MEMBERS 2 & 3: Stereo Triangulation, Spatial Arbitration & Cooperative FSM
 * ============================================================================ */

static float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static float StepSmooth(float cur, float target, float max_step) {
    float err = target - cur;
    if (fabsf(err) < DEADBAND_DEG) {
        return cur; /* Hold steady inside deadband to prevent jitter */
    }
    float step = clampf(KP_TRACK * err, -max_step, max_step);
    return clampf(cur + step, AIM_MIN_DEG, AIM_MAX_DEG);
}

/* Two-phase Slave cueing: fast direct transit when far, smooth +/-10 deg search when close */
static void SlaveSearch(Track *t, float desSlave, float *angSlave) {
    if (fabsf(desSlave - *angSlave) > (SLAVE_SCAN_MAX_DEG + 4.0f)) {
        t->slave_scan = 0.0f;
        *angSlave = StepSmooth(*angSlave, desSlave, MAX_CUE_STEP);
        return;
    }

    float target = clampf(desSlave + t->slave_scan, AIM_MIN_DEG, AIM_MAX_DEG);
    *angSlave = StepSmooth(*angSlave, target, MAX_SERVO_STEP);

    t->slave_scan += t->slave_dir * SLAVE_SCAN_STEP_DEG;
    if (t->slave_scan >  SLAVE_SCAN_MAX_DEG) {
        t->slave_scan =  SLAVE_SCAN_MAX_DEG;
        t->slave_dir  = -1.0f;
    }
    if (t->slave_scan < -SLAVE_SCAN_MAX_DEG) {
        t->slave_scan = -SLAVE_SCAN_MAX_DEG;
        t->slave_dir  =  1.0f;
    }
}

static float Dist2(float ax, float ay, float bx, float by) {
    float dx = ax - bx;
    float dy = ay - by;
    return dx * dx + dy * dy;
}

static void Track_Init(Track *t) {
    t->locked     = 0U;
    t->hit_streak = 0U;
    t->angL       = START_LEFT_DEG;
    t->angR       = START_RIGHT_DEG;
    t->out_offset = 0.0f;
    t->out_dir    = 1.0f;
    t->tx         = 0.0f;
    t->ty         = 0.0f;
    t->misses     = 0U;
    t->slave_scan = 0.0f;
    t->slave_dir  = 1.0f;
    t->cand_x     = 0.0f;
    t->cand_y     = 0.0f;
}

static void Track_Update(Track *t, float aL, float dL, float aR, float dR) {
    /* Range gating: 20 cm primary lock zone, 26 cm secondary assist window */
    int lockL = (dL >= RANGE_MIN_CM && dL <= LOCK_MAX_CM);
    int lockR = (dR >= RANGE_MIN_CM && dR <= LOCK_MAX_CM);

    if (lockL && !lockR && dR >= RANGE_MIN_CM && dR <= ASSIST_MAX_CM) lockR = 1;
    if (lockR && !lockL && dL >= RANGE_MIN_CM && dL <= ASSIST_MAX_CM) lockL = 1;

    /* Member 2: Polar-to-Cartesian Forward Kinematics */
    float xL = 0.0f, yL = 0.0f, xR = 0.0f, yR = 0.0f;
    if (lockL) {
        xL = TURRET_L_X + dL * cosf(aL * D2R);
        yL =              dL * sinf(aL * D2R);
    }
    if (lockR) {
        xR = TURRET_R_X + dR * cosf(aR * D2R);
        yR =              dR * sinf(aR * D2R);
    }

    const float gate2  = TRACK_GATE_CM * TRACK_GATE_CM;
    const float cand2  = CAND_GATE_CM  * CAND_GATE_CM;
    const float agree2 = AGREE_MAX_CM  * AGREE_MAX_CM;
    int haveTrack = (t->locked && t->ty > 0.1f);

    /* Same-object check 1: reject readings far from active locked track */
    if (haveTrack) {
        if (lockL && Dist2(xL, yL, t->tx, t->ty) > gate2) lockL = 0;
        if (lockR && Dist2(xR, yR, t->tx, t->ty) > gate2) lockR = 0;
    }

    /* Same-object check 2: arbitrate if L and R see two different objects */
    if (lockL && lockR && Dist2(xL, yL, xR, yR) > agree2) {
        int keepL;
        if (haveTrack) {
            keepL = (Dist2(xL, yL, t->tx, t->ty) <= Dist2(xR, yR, t->tx, t->ty));
        } else {
            keepL = (dL <= dR);
        }
        if (keepL) lockR = 0;
        else       lockL = 0;
    }

    if (lockL || lockR) {
        /* Member 2: Sensor Fusion */
        float nx, ny;
        if (lockL && lockR) {
            nx = 0.5f * (xL + xR);
            ny = 0.5f * (yL + yR);
        } else if (lockL) {
            nx = xL;
            ny = yL;
        } else {
            nx = xR;
            ny = yR;
        }

        /* Strict 3-hit spatial confirmation gate (no 1-cycle bypass) */
        if (!t->locked) {
            if (t->hit_streak > 0U &&
                Dist2(nx, ny, t->cand_x, t->cand_y) > cand2) {
                t->hit_streak = 0U;
            }
            t->cand_x = nx;
            t->cand_y = ny;
            if (++t->hit_streak < CONFIRM_HITS) {
                return;
            }
            t->locked = 1U;
        }
        t->misses = 0U;

        /* Exponential low-pass filter on world coordinates */
        if (t->ty <= 0.1f) {
            t->tx = nx;
            t->ty = ny;
        } else {
            t->tx = (1.0f - ALPHA_POS) * t->tx + ALPHA_POS * nx;
            t->ty = (1.0f - ALPHA_POS) * t->ty + ALPHA_POS * ny;
        }

        /* Member 3: Inverse Kinematics (atan2f) & Master-Slave Cueing */
        float desL = atan2f(t->ty, t->tx - TURRET_L_X) * R2D;
        float desR = atan2f(t->ty, t->tx - TURRET_R_X) * R2D;

        if (lockL && lockR) {
            /* Dual-Sensor Stereo Lock */
            t->slave_scan = 0.0f;
            t->slave_dir  = 1.0f;
            t->angL = StepSmooth(t->angL, desL, MAX_SERVO_STEP);
            t->angR = StepSmooth(t->angR, desR, MAX_SERVO_STEP);
        } else if (lockL) {
            /* Left = Master, Right = Slave */
            t->angL = StepSmooth(t->angL, desL, MAX_SERVO_STEP);
            SlaveSearch(t, desR, &t->angR);
        } else {
            /* Right = Master, Left = Slave */
            t->angR = StepSmooth(t->angR, desR, MAX_SERVO_STEP);
            SlaveSearch(t, desL, &t->angL);
        }
        return;
    }

    t->hit_streak = 0U;

    /* LOST_DITHER STATE: hold steady for 2 misses, then gentle +/-1.2 deg dither */
    if (t->locked) {
        if (++t->misses > LOST_LIMIT) {
            t->locked     = 0U;
            t->tx         = 0.0f;
            t->ty         = 0.0f;
            t->cand_x     = 0.0f;
            t->cand_y     = 0.0f;
            t->slave_scan = 0.0f;
            t->slave_dir  = 1.0f;
            t->out_offset = 0.0f;
            t->out_dir    = 1.0f;
            t->angL       = START_LEFT_DEG;
            t->angR       = START_RIGHT_DEG;
        } else if (t->misses > 2U) {
            float dither = ((t->misses >> 1U) & 1U) ? 1.2f : -1.2f;
            t->angL = clampf(t->angL + dither, AIM_MIN_DEG, AIM_MAX_DEG);
            t->angR = clampf(t->angR - dither, AIM_MIN_DEG, AIM_MAX_DEG);
        }
        return;
    }

    /* SCANNING STATE: Smooth outward diverging sweep from 65/115 deg */
    t->out_offset += t->out_dir * SCAN_STEP_DEG;
    if (t->out_offset >= SWEEP_SPAN_DEG) { t->out_offset = SWEEP_SPAN_DEG; t->out_dir = -1.0f; }
    if (t->out_offset <= 0.0f)           { t->out_offset = 0.0f;           t->out_dir =  1.0f; }

    t->angL = START_LEFT_DEG  + t->out_offset;   /* 65 -> 150 deg */
    t->angR = START_RIGHT_DEG - t->out_offset;   /* 115 -> 30 deg */
}

/* ============================================================================
 * MAIN: Peripheral Init & 80 ms Deterministic Super-Loop
 * ============================================================================ */
int main(void) {
    /* Enable Cortex-M4 Hardware FPU (CP10 & CP11 Full Access) */
    SCB->CPACR |= (3UL << 20U) | (3UL << 22U);
    __DSB();
    __ISB();

    SysTick_1ms_Init();
    LED_Init();
    Servos_Init();
    Sonars_Init();           /* Starts TIM5 (required for I2C timeout too) */
    UART2_Init();
    Buzzer_I2C1_Init();

    Track trk;
    Track_Init(&trk);

    /* Move to initial 65/115 deg center-cross pose & play startup beep */
    Servo_SetAngle(0, trk.angL);
    Servo_SetAngle(1, trk.angR);
    ModulinoBuzzer_Tone(1000U, 150U);
    Delay_ms(1000UL);

    char msg[UART_MSG_MAX];
    uint8_t prevLocked = 0U;

    for (;;) {
        uint32_t t0 = g_msTicks;
        float aL = trk.angL;
        float aR = trk.angR;

        /* 1. Command both servos once at t=0 and wait 38 ms for full electrical/mechanical settle */
        Servo_SetAngle(0, aL);
        Servo_SetAngle(1, aR);
        while ((g_msTicks - t0) < SETTLE_MS) { }

        /* 2. Staggered ultrasonic pings (32 ms gap eliminates acoustic crosstalk) */
        float dL = Sonar_MeasureCm(0);
        while ((g_msTicks - t0) < (SETTLE_MS + PING_GAP_MS)) { }
        float dR = Sonar_MeasureCm(1);

        /* 3. Stereo triangulation & cooperative closed-loop angle update */
        Track_Update(&trk, aL, dL, aR, dR);

        /* 4. Update PA5 LED & Modulino Buzzer on lock/unlock transitions */
        if (trk.locked) GPIOA->BSRR = (1UL << 5U);
        else            GPIOA->BSRR = (1UL << (5U + 16U));

        if (trk.locked && !prevLocked) {
            ModulinoBuzzer_Tone(1800U, 120U); /* High chirp on target lock */
        } else if (!trk.locked && prevLocked) {
            ModulinoBuzzer_Tone(0U, 10U);     /* Mute on unlock            */
        }
        prevLocked = trk.locked;

        /* 5. Transmit CSV telemetry via non-blocking DMA */
        snprintf(msg, sizeof(msg), "%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%u\r\n",
                 aL, dL, aR, dR,
                 trk.locked ? trk.tx : 0.0f,
                 trk.locked ? trk.ty : 0.0f,
                 (unsigned)trk.locked);
        UART2_Send(msg);

        /* 6. Pad remainder of 80 ms cycle for deterministic sample rate */
        while ((g_msTicks - t0) < CYCLE_MS) { }
    }
}
