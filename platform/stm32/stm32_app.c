#include "adc.h"
#include "control_node.h"
#include "main.h"
#include "sched.h"
#include "stm32_app.h"

void sbt_firmware_start(void)
{
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) {
        Error_Handler();
        return;
    }

    control_node_init();
    sched_run();
}
