/*
 * STM32F103RB 3-Level Voltage Warning System  (v0.3)
 * HAL + PlatformIO, no DMA, no external LED/buzzer needed.
 *
 * ADC1_IN0 (PA0/A0) : 0..3.3 V from AD2 W1
 * TIM2              : 1 ms interrupt -> start one ADC conversion
 * ADC1 IRQ          : save 12-bit sample, toggle PB0 debug output
 * TIM3_CH1 (PA6/D12): 20 kHz hardware PWM at 20/50/80% duty
 * LD2 (PA5/D13)     : normal=off, warning=1 Hz, danger=4 Hz
 * USART2 (PA2/PA3)  : 115200 8N1 to ST-LINK Virtual COM port
 * IWDG              : ~2 s timeout (nominal), refresh in main loop
 * B1 (PC13)         : hold ~1.2 s to simulate a hang for IWDG test
 *
 * SYSCLK=72 MHz from ST-LINK's 8 MHz MCO (HSE bypass, Nucleo F103RB).
 * ADC=12 MHz (PCLK2/6), TIM2/TIM3=72 MHz (APB1 timer clock doubled).
 */

#include "stm32f1xx_hal.h"
#include <stdio.h>
#include <string.h>

#define LED_PIN               GPIO_PIN_5
#define LED_PORT              GPIOA
#define BUTTON_PIN            GPIO_PIN_13
#define BUTTON_PORT           GPIOC
#define DEBUG_PIN             GPIO_PIN_0
#define DEBUG_PORT            GPIOB

#define WARNING_MV            1100U
#define DANGER_MV             2200U
#define UART_PERIOD_MS        250U
#define WDG_REFRESH_MS        100U
#define BUTTON_HOLD_MS        1200U

/* Set to 1 to test LED/PWM/UART states without attaching AD2.
 * ADC interrupts still run, but the state input cycles 0.5/1.5/2.8 V.
 * Restore to 0 for real AD2 tests and submission. */
#define FAKE_INPUT_FOR_DESK_TEST 0

static ADC_HandleTypeDef hadc1;
static TIM_HandleTypeDef htim2;
static TIM_HandleTypeDef htim3;
static UART_HandleTypeDef huart2;
static IWDG_HandleTypeDef hiwdg;

static volatile uint16_t adc_raw = 0U;
static volatile uint32_t adc_samples = 0U;
static volatile uint32_t adc_last_tick = 0U;
static volatile uint32_t adc_start_errors = 0U;
static volatile uint32_t adc_irq_errors = 0U;

typedef enum {
    STATE_NORMAL = 0,
    STATE_WARNING = 1,
    STATE_DANGER = 2
} WarningState;

static void Fatal_Error(void);
static void Clock_Init_72MHz(void);
static void GPIO_Init_All(void);
static void UART2_Init(void);
static void ADC1_Init(void);
static void TIM2_Init_1kHz(void);
static void TIM3_Init_20kHz(void);
static void IWDG_Init_2s(void);

static void uart_text(const char *text)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)text, (uint16_t)strlen(text), 100U);
}

static WarningState state_from_mv(uint32_t millivolts)
{
    if (millivolts < WARNING_MV) return STATE_NORMAL;
    if (millivolts < DANGER_MV) return STATE_WARNING;
    return STATE_DANGER;
}

static const char *state_name(WarningState state)
{
    switch (state) {
        case STATE_NORMAL:  return "NORMAL";
        case STATE_WARNING: return "WARNING";
        default:            return "DANGER";
    }
}

static uint32_t state_ccr(WarningState state)
{
    /* PWM period = ARR + 1 = 3600; duty = CCR / 3600. */
    if (state == STATE_NORMAL)  return 720U;   /* 20% */
    if (state == STATE_WARNING) return 1800U;  /* 50% */
    return 2880U;                             /* 80% */
}

static void update_led(WarningState state, uint32_t now)
{
    static WarningState previous = (WarningState)255;
    static uint32_t last_toggle_ms = 0U;
    uint32_t half_period_ms;

    if (state != previous) {
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
        last_toggle_ms = now;
        previous = state;
    }

    if (state == STATE_NORMAL) {
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
        return;
    }

    half_period_ms = (state == STATE_WARNING) ? 500U : 125U;
    if ((uint32_t)(now - last_toggle_ms) >= half_period_ms) {
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
        last_toggle_ms = now;
    }
}

int main(void)
{
    uint8_t reset_was_iwdg;
    uint32_t last_uart_ms = 0U;
    uint32_t last_watchdog_ms = 0U;
    uint32_t samples_at_previous_refresh = 0U;
    uint32_t button_pressed_ms = 0U;
    WarningState previous_state = (WarningState)255;
    char message[160];

    /* Save reset cause before clearing RCC CSR reset flags. */
    reset_was_iwdg = (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET) ? 1U : 0U;
    __HAL_RCC_CLEAR_RESET_FLAGS();

    HAL_Init();
    Clock_Init_72MHz();
    GPIO_Init_All();
    UART2_Init();
    ADC1_Init();
    TIM3_Init_20kHz();
    TIM2_Init_1kHz();

    /* ADC calibration must be done before timer-driven conversions begin. */
    if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK) Fatal_Error();
    if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK) Fatal_Error();
    if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK) Fatal_Error();

    /* Start IWDG LAST, only after initialisation and print capability are ready. */
    IWDG_Init_2s();
    uart_text("\r\n[BOOT] STM32 Voltage Warning System v0.3\r\n");
    uart_text("[INFO] ADC=1 ksample/s, PWM=20 kHz, USART2=115200 8N1\r\n");
    if (reset_was_iwdg != 0U) {
        uart_text("[IWDG] Previous run reset by independent watchdog\r\n");
    } else {
        uart_text("[BOOT] Power-on, pin reset, or programming reset\r\n");
    }
    uart_text("[INFO] Hold B1 ~1.2 s to test watchdog reset\r\n");
#if FAKE_INPUT_FOR_DESK_TEST
    uart_text("[TEST] Fake input ENABLED: not for ADC voltage verification!\r\n");
#endif

    while (1) {
        /* Read all sample fields before the ADC ISR can publish another sample. */
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        uint32_t local_count = adc_samples;
        uint32_t raw = (uint32_t)adc_raw;
        uint32_t local_adc_tick = adc_last_tick;
        __set_PRIMASK(primask);

        uint32_t now = HAL_GetTick();
        uint32_t millivolts = (raw * 3300U + 2047U) / 4095U;
        WarningState state;

#if FAKE_INPUT_FOR_DESK_TEST
        switch ((now / 3000U) % 3U) {
            case 0U: millivolts = 500U; break;
            case 1U: millivolts = 1500U; break;
            default: millivolts = 2800U; break;
        }
#endif

        if (local_count != 0U) {
            state = state_from_mv(millivolts);
            if (state != previous_state) {
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, state_ccr(state));
                previous_state = state;
            }
            update_led(state, now);
        }

        if ((uint32_t)(now - last_uart_ms) >= UART_PERIOD_MS) {
            last_uart_ms = now;
            if (local_count == 0U) {
                uart_text("[WAIT] Waiting for ADC sample\r\n");
            } else {
                uint32_t duty = (state == STATE_NORMAL) ? 20U :
                                (state == STATE_WARNING) ? 50U : 80U;
                (void)snprintf(message, sizeof(message),
                    "ADC=%4lu  V=%lu.%03lu V  %s  PWM=%lu%%  samples=%lu  errors=%lu/%lu\r\n",
                    (unsigned long)raw,
                    (unsigned long)(millivolts / 1000U),
                    (unsigned long)(millivolts % 1000U),
                    state_name(state),
                    (unsigned long)duty,
                    (unsigned long)local_count,
                    (unsigned long)adc_start_errors,
                    (unsigned long)adc_irq_errors);
                uart_text(message);
            }
        }

        /* Built-in USER B1 on PC13 is active-low. Hold to intentionally
           halt main processing; timer IRQ still fires, IWDG eventually resets. */
        if (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == GPIO_PIN_RESET) {
            if (button_pressed_ms == 0U) button_pressed_ms = now;
            if ((uint32_t)(now - button_pressed_ms) >= BUTTON_HOLD_MS) {
                uart_text("[TEST] B1 hold detected. Stop refreshing IWDG...\r\n");
                while (1) { /* Intentionally hung; no IWDG refresh. */ }
            }
        } else {
            button_pressed_ms = 0U;
        }

        /* Feed the watchdog only if ADC conversion is still making progress.
           A frozen main loop or broken ADC sampling will eventually reset. */
        if ((uint32_t)(now - last_watchdog_ms) >= WDG_REFRESH_MS) {
            if ((local_count != samples_at_previous_refresh) &&
                ((uint32_t)(now - local_adc_tick) < 50U)) {
                (void)HAL_IWDG_Refresh(&hiwdg);
            }
            samples_at_previous_refresh = local_count;
            last_watchdog_ms = now;
        }
        HAL_Delay(1U);
    }
}

/* TIM2 runs at exactly 1 kHz nominally; start ADC conversion every update. */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2) {
        if (HAL_ADC_Start_IT(&hadc1) != HAL_OK) {
            ++adc_start_errors;
        }
    }
}

/* PB0 toggles on EVERY completed ADC conversion; 1 ksample/s produces
   a 500 Hz square wave with successive edges 1 ms apart. */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) {
        adc_raw = (uint16_t)HAL_ADC_GetValue(hadc);
        ++adc_samples;
        adc_last_tick = HAL_GetTick();
        HAL_GPIO_TogglePin(DEBUG_PORT, DEBUG_PIN);
    }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) ++adc_irq_errors;
}

void TIM2_IRQHandler(void) { HAL_TIM_IRQHandler(&htim2); }
void ADC1_2_IRQHandler(void) { HAL_ADC_IRQHandler(&hadc1); }
void SysTick_Handler(void) { HAL_IncTick(); }

static void Clock_Init_72MHz(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    RCC_PeriphCLKInitTypeDef periph = {0};

    /* Nucleo F103RB HSE is normally fed with ST-LINK MCO 8 MHz. */
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE | RCC_OSCILLATORTYPE_HSI;
    osc.HSEState = RCC_HSE_BYPASS;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLMUL = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Fatal_Error();

    clk.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2; /* 36 MHz, timers run at 72 MHz */
    clk.APB2CLKDivider = RCC_HCLK_DIV1; /* 72 MHz */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) Fatal_Error();

    periph.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    periph.AdcClockSelection = RCC_ADCPCLK2_DIV6; /* 12 MHz < 14 MHz */
    if (HAL_RCCEx_PeriphCLKConfig(&periph) != HAL_OK) Fatal_Error();
}

static void GPIO_Init_All(void)
{
    GPIO_InitTypeDef io = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();

    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DEBUG_PORT, DEBUG_PIN, GPIO_PIN_RESET);

    io.Pin = LED_PIN;
    io.Mode = GPIO_MODE_OUTPUT_PP;
    io.Pull = GPIO_NOPULL;
    io.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_PORT, &io);

    io.Pin = DEBUG_PIN;
    io.Mode = GPIO_MODE_OUTPUT_PP;
    io.Pull = GPIO_NOPULL;
    io.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(DEBUG_PORT, &io);

    io.Pin = BUTTON_PIN;
    io.Mode = GPIO_MODE_INPUT;
    io.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(BUTTON_PORT, &io);
}

static void UART2_Init(void)
{
    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200U;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK) Fatal_Error();
}

static void ADC1_Init(void)
{
    ADC_ChannelConfTypeDef channel = {0};
    hadc1.Instance = ADC1;
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 1U;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) Fatal_Error();

    channel.Channel = ADC_CHANNEL_0;
    channel.Rank = ADC_REGULAR_RANK_1;
    channel.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;
    if (HAL_ADC_ConfigChannel(&hadc1, &channel) != HAL_OK) Fatal_Error();
}

static void TIM2_Init_1kHz(void)
{
    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 71U;   /* 72 MHz / 72 = 1 MHz */
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 999U;    /* 1 MHz / 1000 = 1 kHz */
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    if (HAL_TIM_Base_Init(&htim2) != HAL_OK) Fatal_Error();
}

static void TIM3_Init_20kHz(void)
{
    TIM_OC_InitTypeDef pwm = {0};
    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 0U;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 3599U;   /* 72 MHz / 3600 = 20 kHz */
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) Fatal_Error();

    pwm.OCMode = TIM_OCMODE_PWM1;
    pwm.Pulse = 720U;            /* initial duty 20% */
    pwm.OCPolarity = TIM_OCPOLARITY_HIGH;
    pwm.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim3, &pwm, TIM_CHANNEL_1) != HAL_OK)
        Fatal_Error();
}

static void IWDG_Init_2s(void)
{
    hiwdg.Instance = IWDG;
    hiwdg.Init.Prescaler = IWDG_PRESCALER_64;
    hiwdg.Init.Reload = 1249U; /* (1249+1) * 64 / 40000 Hz = 2.0s nominal */
    if (HAL_IWDG_Init(&hiwdg) != HAL_OK) Fatal_Error();
}

/* HAL calls these weak callbacks during peripheral initialisation. */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        GPIO_InitTypeDef io = {0};
        __HAL_RCC_GPIOA_CLK_ENABLE();
        __HAL_RCC_USART2_CLK_ENABLE();

        io.Pin = GPIO_PIN_2; /* PA2 USART2_TX -> ST-LINK VCP */
        io.Mode = GPIO_MODE_AF_PP;
        io.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIOA, &io);

        io.Pin = GPIO_PIN_3; /* PA3 USART2_RX */
        io.Mode = GPIO_MODE_INPUT;
        io.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(GPIOA, &io);
    }
}

void HAL_ADC_MspInit(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) {
        GPIO_InitTypeDef io = {0};
        __HAL_RCC_GPIOA_CLK_ENABLE();
        __HAL_RCC_ADC1_CLK_ENABLE();
        io.Pin = GPIO_PIN_0; /* PA0 = A0, ADC1_IN0 */
        io.Mode = GPIO_MODE_ANALOG;
        HAL_GPIO_Init(GPIOA, &io);
        HAL_NVIC_SetPriority(ADC1_2_IRQn, 2U, 0U);
        HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
    }
}

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2) {
        __HAL_RCC_TIM2_CLK_ENABLE();
        HAL_NVIC_SetPriority(TIM2_IRQn, 1U, 0U);
        HAL_NVIC_EnableIRQ(TIM2_IRQn);
    }
}

void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3) {
        GPIO_InitTypeDef io = {0};
        __HAL_RCC_GPIOA_CLK_ENABLE();
        __HAL_RCC_TIM3_CLK_ENABLE();
        io.Pin = GPIO_PIN_6;  /* PA6 = D12 = TIM3_CH1 */
        io.Mode = GPIO_MODE_AF_PP;
        io.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIOA, &io);
    }
}

static void Fatal_Error(void)
{
    GPIO_InitTypeDef io = {0};
    __disable_irq();
    /* Clock setup can fail before GPIO_Init_All runs. */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
    io.Pin = LED_PIN;
    io.Mode = GPIO_MODE_OUTPUT_PP;
    io.Pull = GPIO_NOPULL;
    io.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_PORT, &io);

    /* Fatal startup/config error: flash PA5 as a rough indication. */
    while (1) {
        LED_PORT->BSRR = (uint32_t)LED_PIN;
        for (volatile uint32_t i = 0U; i < 700000U; ++i) { }
        LED_PORT->BRR = (uint32_t)LED_PIN;
        for (volatile uint32_t i = 0U; i < 700000U; ++i) { }
    }
}
