#include "adc.h"
#include "hal_adc.h"
#include "hal_gpio.h"
#include "hal_time.h"
#include "main.h"

#if !defined(SBT_PEDAL_A_ADC_CHANNEL) || !defined(SBT_PEDAL_B_ADC_CHANNEL)
#error Define SBT_PEDAL_A_ADC_CHANNEL and SBT_PEDAL_B_ADC_CHANNEL for the board.
#endif
#if !defined(ENABLE_SWITCH_Pin) || !defined(ENABLE_SWITCH_GPIO_Port)
#error Define ENABLE_SWITCH_Pin and ENABLE_SWITCH_GPIO_Port in the Cube-generated board headers.
#endif
#if !defined(STATUS_LED_Pin) || !defined(STATUS_LED_GPIO_Port)
#error Define STATUS_LED_Pin and STATUS_LED_GPIO_Port in the Cube-generated board headers.
#endif
#if !defined(ENABLE_SWITCH_ACTIVE_STATE) || !defined(STATUS_LED_ACTIVE_STATE)
#error Define the active GPIO level for the switch and status LED.
#endif

static int read_adc_channel(uint32_t channel, uint16_t *value)
{
    ADC_ChannelConfTypeDef config = {0};

    config.Channel = channel;
    config.Rank = ADC_REGULAR_RANK_1;
    config.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
    config.SingleDiff = ADC_SINGLE_ENDED;
    config.OffsetNumber = ADC_OFFSET_NONE;
    if (HAL_ADC_ConfigChannel(&hadc1, &config) != HAL_OK) return -1;
    if (HAL_ADC_Start(&hadc1) != HAL_OK) return -1;
    if (HAL_ADC_PollForConversion(&hadc1, 5u) != HAL_OK) {
        (void)HAL_ADC_Stop(&hadc1);
        return -1;
    }

    *value = (uint16_t)HAL_ADC_GetValue(&hadc1);
    if (HAL_ADC_Stop(&hadc1) != HAL_OK) return -1;
    return 0;
}

uint16_t hal_adc_read(hal_adc_ch_t ch)
{
    uint32_t channel;
    uint16_t value = 0u;

    switch (ch) {
    case HAL_ADC_PEDAL_A: channel = SBT_PEDAL_A_ADC_CHANNEL; break;
    case HAL_ADC_PEDAL_B: channel = SBT_PEDAL_B_ADC_CHANNEL; break;
    default: return 0u;
    }

    /* Zero is outside the configured pedal range, so ADC errors fail into the critical pedal fault. */
    if (read_adc_channel(channel, &value) != 0) return 0u;
    return value;
}

bool hal_gpio_get(hal_gpio_pin_t pin)
{
    switch (pin) {
    case HAL_GPIO_ENABLE_SWITCH:
        return HAL_GPIO_ReadPin(ENABLE_SWITCH_GPIO_Port, ENABLE_SWITCH_Pin) ==
               ENABLE_SWITCH_ACTIVE_STATE;
    case HAL_GPIO_STATUS_LED:
        return HAL_GPIO_ReadPin(STATUS_LED_GPIO_Port, STATUS_LED_Pin) ==
               STATUS_LED_ACTIVE_STATE;
    default:
        return false;
    }
}

void hal_gpio_set(hal_gpio_pin_t pin, bool on)
{
    switch (pin) {
    case HAL_GPIO_STATUS_LED:
        HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin,
                          on ? STATUS_LED_ACTIVE_STATE :
                               (STATUS_LED_ACTIVE_STATE == GPIO_PIN_SET ? GPIO_PIN_RESET : GPIO_PIN_SET));
        break;
    case HAL_GPIO_ENABLE_SWITCH:
    default:
        break;
    }
}

uint32_t hal_time_tick_ms(void)
{
    return HAL_GetTick();
}
