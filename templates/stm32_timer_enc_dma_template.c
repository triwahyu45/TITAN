/*
 * STM32Cube HAL starter (C11). Define TITAN_STM32_F4, TITAN_STM32_F7 or
 * TITAN_STM32_H7 in the build, plus the usual Cube device symbol.
 *
 * Board setup before calling titan_start():
 * - Configure clocks, TIM2 CH1/CH2 alternate-function pins, TIM1 CH1 PWM
 *   (PWM mode 1, active high, compare initially zero), UART/DMA and I2C.
 *   The board owns TIM1 break/dead-time, pin routing and motor enable.
 * - Dedicate TIM6 to this loop. Forward its update vector to
 *   titan_control_irq(); preserve handlers for any shared IRQ sources.
 * - Use byte-wide UART circular RX DMA, memory increment, and HT/TC IRQs.
 *   Forward UART and DMA IRQs to their HAL handlers at the same preemption
 *   priority. Merge the two HAL callbacks below if the project defines them.
 * - Set NVIC priority grouping before assigning board IRQ priorities.
 * Check titan_start() before enabling actuators. Keep the target at zero
 * until the board's motor safety checks have passed.
 */
#if defined(TITAN_STM32_F4)
#include "stm32f4xx_hal.h"
#elif defined(TITAN_STM32_F7)
#include "stm32f7xx_hal.h"
#elif defined(TITAN_STM32_H7)
#include "stm32h7xx_hal.h"
#else
#error Define TITAN_STM32_F4, TITAN_STM32_F7 or TITAN_STM32_H7
#endif

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* RM0090: PWM frequency uses the timer kernel clock (check APB/TIMPRE).
 * Center-aligned CNT traverses 0 -> ARR -> 0 in 2*ARR ticks (ARR > 0).
 * PWM frequency and update IRQ frequency can differ in center-aligned mode.
 */
#define TIMER_EDGE_HZ(f_tim, psc, arr) ((double)(f_tim) / (((psc) + 1.0) * ((arr) + 1.0)))
#define TIMER_CENTER_PWM_HZ(f_tim, psc, arr) ((double)(f_tim) / (2.0 * ((psc) + 1.0) * (arr)))
#define CACHE_ALIGNED __attribute__((aligned(32)))

enum { RX_DMA_SIZE = 256, RX_QUEUE_SIZE = 512 };
_Static_assert(ATOMIC_INT_LOCK_FREE == 2, "ISR handoff needs lock-free word atomics");
_Static_assert(RX_DMA_SIZE % 32 == 0, "DMA storage must occupy whole cache lines");

/* Place this buffer in DMA-accessible SRAM (check the part's bus matrix).
 * AN4839: prefer an MPU Non-Cacheable SRAM region, with a linker placement
 * for this buffer. Otherwise keep dedicated aligned lines, clean and
 * invalidate before handing them to DMA, then invalidate before CPU reads.
 * The CPU never writes the buffer during RX.
 */
static CACHE_ALIGNED uint8_t rx_dma[RX_DMA_SIZE];
static uint8_t rx_queue[RX_QUEUE_SIZE];
static atomic_uint rx_head, rx_tail, rx_dropped, rx_restart;
static uint16_t dma_previous;
static UART_HandleTypeDef *rx_uart;
static TIM_HandleTypeDef encoder = {.Instance = TIM2};
static TIM_HandleTypeDef control_timer = {.Instance = TIM6};
static uint32_t last_cnt;
static atomic_int target_counts_per_second;
static float dt, integral, derivative, prev_measurement;
static bool have_measurement;

void titan_nvic_init(void)
{
    HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
    /*
     * FreeRTOS BASEPRI split (unshifted NVIC priorities): numerically smaller
     * than configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY means zero-latency
     * with respect to RTOS critical sections. Those ISRs must not call
     * any *FromISR() API. At or numerically above the threshold, supported
     * *FromISR() APIs are allowed. TIM6 at priority 0 uses no RTOS calls.
     */
}

static HAL_StatusTypeDef encoder_start(void)
{
    encoder.Init.Prescaler = 0;
    encoder.Init.CounterMode = TIM_COUNTERMODE_UP;
    encoder.Init.Period = UINT32_MAX;
    encoder.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    TIM_Encoder_InitTypeDef config = {
        .EncoderMode = TIM_ENCODERMODE_TI12, /* Encoder mode 3: SMCR.SMS = 011. */
        .IC1Polarity = TIM_ICPOLARITY_RISING,
        .IC1Selection = TIM_ICSELECTION_DIRECTTI,
        .IC1Prescaler = TIM_ICPSC_DIV1,
        .IC1Filter = 6, /* ICxF: choose from fDTS and worst-case edge rate. */
        .IC2Polarity = TIM_ICPOLARITY_RISING,
        .IC2Selection = TIM_ICSELECTION_DIRECTTI,
        .IC2Prescaler = TIM_ICPSC_DIV1,
        .IC2Filter = 6,
    };
    __HAL_RCC_TIM2_CLK_ENABLE();
    if (HAL_TIM_Encoder_Init(&encoder, &config) != HAL_OK) {
        return HAL_ERROR;
    }
    TIM2->CNT = 0;
    return HAL_TIM_Encoder_Start(&encoder, TIM_CHANNEL_ALL);
}

/* Both delta helpers require movement strictly below half a turn of the
 * counter's numeric range between samples. Cast the 16-bit subtraction
 * back to uint16_t before int16_t to account for C integer promotions.
 */
int16_t titan_encoder_delta16(uint16_t now, uint16_t last)
{
    return (int16_t)(uint16_t)(now - last);
}

void titan_set_speed(int counts_per_second)
{
    atomic_store_explicit(&target_counts_per_second, counts_per_second, memory_order_relaxed);
}

void titan_control_irq(void)
{
    if ((TIM6->SR & TIM_SR_UIF) == 0U) {
        return;
    }
    TIM6->SR = (uint32_t)~TIM_SR_UIF;
    const uint32_t now = TIM2->CNT;
    const int32_t delta = (int32_t)(now - last_cnt);
    last_cnt = now;
    const float measurement = (float)delta / dt;
    if (!have_measurement) {
        prev_measurement = measurement;
        have_measurement = true;
    }

    /* Example gains, normalized duty in [0,1]. Tune for the plant. */
    const float kp = 0.001f, ki = 0.002f, kd = 0.00001f, tau = 0.02f;
    const float setpoint = (float)atomic_load_explicit(&target_counts_per_second, memory_order_relaxed);
    if (setpoint == 0.0f) {
        integral = 0.0f;
        derivative = 0.0f;
        prev_measurement = measurement;
        TIM1->CCR1 = 0;
        return;
    }
    const float error = setpoint - measurement;
    derivative = (tau * derivative - kd * (measurement - prev_measurement)) / (tau + dt);
    prev_measurement = measurement;
    const float delta_i = ki * error * dt;
    float duty = kp * error + integral + derivative;
    const float candidate = duty + delta_i;
    if ((candidate >= 0.0f && candidate <= 1.0f) ||
        (candidate > 1.0f && delta_i < 0.0f) ||
        (candidate < 0.0f && delta_i > 0.0f)) {
        integral += delta_i;
        duty = candidate;
    }
    if (duty < 0.0f) {
        duty = 0.0f;
    } else if (duty > 1.0f) {
        duty = 1.0f;
    }
    TIM1->CCR1 = (uint32_t)(duty * (float)TIM1->ARR);
}

static HAL_StatusTypeDef uart_start(void)
{
    dma_previous = 0;
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
        SCB_CleanDCache_by_Addr((uint32_t *)(void *)rx_dma, sizeof(rx_dma));
        SCB_InvalidateDCache_by_Addr((uint32_t *)(void *)rx_dma, sizeof(rx_dma));
    }
#endif
    return HAL_UARTEx_ReceiveToIdle_DMA(rx_uart, rx_dma, RX_DMA_SIZE);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    if (uart != rx_uart) {
        return;
    }
    /* HAL Size is an event position. Read the live DMA cursor to coalesce
     * late HT/TC/IDLE events in any order. Service each half-buffer within
     * its fill time at the configured baud, including worst-case IRQ delay.
     */
    (void)size;
    const unsigned next = (RX_DMA_SIZE - __HAL_DMA_GET_COUNTER(uart->hdmarx)) % RX_DMA_SIZE;
    if (next == dma_previous) {
        return;
    }
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
        SCB_InvalidateDCache_by_Addr((uint32_t *)(void *)rx_dma, sizeof(rx_dma));
    }
#endif
    unsigned head = atomic_load_explicit(&rx_head, memory_order_relaxed);
    const unsigned tail = atomic_load_explicit(&rx_tail, memory_order_acquire);
    while (dma_previous != next) {
        if (head - tail < RX_QUEUE_SIZE) {
            rx_queue[head % RX_QUEUE_SIZE] = rx_dma[dma_previous];
            ++head;
        } else {
            atomic_fetch_add_explicit(&rx_dropped, 1U, memory_order_relaxed);
        }
        dma_previous = (dma_previous + 1U) % RX_DMA_SIZE;
    }
    atomic_store_explicit(&rx_head, head, memory_order_release);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == rx_uart && uart->ErrorCode != HAL_UART_ERROR_NONE) {
        /* Includes FE/ORE and DMA errors. HAL may already have stopped RX. */
        atomic_store_explicit(&rx_restart, 1U, memory_order_release);
    }
}

/* Run from one foreground owner. On HAL_ERROR retry on the next service
 * cycle. Reset the application parser on HAL_BUSY (restarted) or overrun.
 */
HAL_StatusTypeDef titan_uart_service(void)
{
    if (atomic_exchange_explicit(&rx_restart, 0U, memory_order_acq_rel) == 0U) {
        return HAL_OK;
    }
    if (HAL_UART_AbortReceive(rx_uart) == HAL_OK) {
        __HAL_UART_CLEAR_FEFLAG(rx_uart);
        __HAL_UART_CLEAR_OREFLAG(rx_uart);
        atomic_store_explicit(&rx_tail, atomic_load_explicit(&rx_head, memory_order_acquire),
                              memory_order_release);
        if (uart_start() == HAL_OK) {
            return HAL_BUSY;
        }
    }
    atomic_store_explicit(&rx_restart, 1U, memory_order_release);
    return HAL_ERROR;
}

/* Foreground only. Drain arbitrary-length input and frame it in your parser.
 * 'dropped' receives the number of bytes lost since the last read call.
 */
size_t titan_uart_read(uint8_t *destination, size_t capacity, unsigned *dropped)
{
    *dropped = atomic_exchange_explicit(&rx_dropped, 0U, memory_order_relaxed);
    unsigned tail = atomic_load_explicit(&rx_tail, memory_order_relaxed);
    const unsigned head = atomic_load_explicit(&rx_head, memory_order_acquire);
    size_t copied = 0;
    while (copied < capacity && tail != head) {
        destination[copied++] = rx_queue[tail % RX_QUEUE_SIZE];
        ++tail;
    }
    atomic_store_explicit(&rx_tail, tail, memory_order_release);
    return copied;
}

/* Call once after Cube board setup. tim6_hz is the actual TIM6 kernel clock.
 * psc/arr are register values. Choose e.g. 1 kHz and confirm the ISR budget.
 */
HAL_StatusTypeDef titan_start(TIM_HandleTypeDef *pwm, UART_HandleTypeDef *uart,
                              IRQn_Type tim6_irq, uint32_t tim6_hz, uint16_t psc, uint16_t arr)
{
    if (pwm == NULL || pwm->Instance != TIM1 || uart == NULL || uart->hdmarx == NULL ||
        uart->hdmarx->Init.Mode != DMA_CIRCULAR || tim6_hz == 0U || arr == 0U) {
        return HAL_ERROR;
    }
    if (encoder_start() != HAL_OK) {
        return HAL_ERROR;
    }
    __HAL_RCC_TIM6_CLK_ENABLE();
    control_timer.Init.Prescaler = psc;
    control_timer.Init.CounterMode = TIM_COUNTERMODE_UP;
    control_timer.Init.Period = arr;
    dt = (float)(1.0 / TIMER_EDGE_HZ(tim6_hz, psc, arr));
    if (HAL_TIM_Base_Init(&control_timer) != HAL_OK) {
        return HAL_ERROR;
    }
    TIM1->CCR1 = 0;
    if (HAL_TIM_PWM_Start(pwm, TIM_CHANNEL_1) != HAL_OK) {
        return HAL_ERROR;
    }
    rx_uart = uart;
    if (uart_start() != HAL_OK) {
        return HAL_ERROR;
    }
    last_cnt = TIM2->CNT;
    __HAL_TIM_CLEAR_FLAG(&control_timer, TIM_FLAG_UPDATE);
    HAL_NVIC_SetPriority(tim6_irq, 0, 0);
    HAL_NVIC_EnableIRQ(tim6_irq);
    return HAL_TIM_Base_Start_IT(&control_timer);
}

static bool release_scl(GPIO_TypeDef *port, uint16_t pin, void (*delay_us)(uint32_t))
{
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
    for (unsigned attempt = 0; attempt < 100U; ++attempt) {
        delay_us(5);
        if (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_SET) {
            delay_us(5);
            return true;
        }
    }
    return false;
}

/* UM10204 section 3.1.16. Foreground only, with exclusive single-master
 * bus ownership and no I2C IRQ/DMA transfer in flight. Board GPIO clocks
 * and external pull-ups must stay enabled. Supply a microsecond delay.
 * HAL_I2C_MspInit must restore I2C alternate functions. Reapply any
 * board-specific filter configuration after HAL_I2C_Init.
 */
HAL_StatusTypeDef titan_i2c_bus_clear(I2C_HandleTypeDef *i2c,
                                      GPIO_TypeDef *scl_port, uint16_t scl,
                                      GPIO_TypeDef *sda_port, uint16_t sda,
                                      void (*delay_us)(uint32_t))
{
    if (HAL_I2C_DeInit(i2c) != HAL_OK) {
        return HAL_ERROR;
    }
    GPIO_InitTypeDef pin = {.Mode = GPIO_MODE_OUTPUT_OD, .Pull = GPIO_NOPULL,
                            .Speed = GPIO_SPEED_FREQ_LOW};
    HAL_GPIO_WritePin(scl_port, scl, GPIO_PIN_SET);
    HAL_GPIO_WritePin(sda_port, sda, GPIO_PIN_SET);
    pin.Pin = scl;
    HAL_GPIO_Init(scl_port, &pin);
    pin.Pin = sda;
    HAL_GPIO_Init(sda_port, &pin);

    bool clock_high = release_scl(scl_port, scl, delay_us);
    for (unsigned pulse = 0; clock_high && pulse < 9U &&
         HAL_GPIO_ReadPin(sda_port, sda) == GPIO_PIN_RESET; ++pulse) {
        HAL_GPIO_WritePin(scl_port, scl, GPIO_PIN_RESET);
        delay_us(5);
        clock_high = release_scl(scl_port, scl, delay_us);
    }
    bool bus_free = false;
    if (clock_high && HAL_GPIO_ReadPin(sda_port, sda) == GPIO_PIN_SET) {
        /* Manual STOP: hold SDA low, release SCL, then release SDA. */
        HAL_GPIO_WritePin(scl_port, scl, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(sda_port, sda, GPIO_PIN_RESET);
        delay_us(5);
        clock_high = release_scl(scl_port, scl, delay_us);
        HAL_GPIO_WritePin(sda_port, sda, GPIO_PIN_SET);
        delay_us(5);
        bus_free = clock_high && HAL_GPIO_ReadPin(sda_port, sda) == GPIO_PIN_SET;
    }
    const HAL_StatusTypeDef reinit = HAL_I2C_Init(i2c);
    return bus_free ? reinit : HAL_ERROR;
}
