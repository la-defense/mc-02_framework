#ifndef MC02_HOST_HEATER_RECOVERY_FAKE_ADC_H
#define MC02_HOST_HEATER_RECOVERY_FAKE_ADC_H
#include "../../../../framework/platform/mc02/bsp/adc/bsp_adc.h"
BSP_ADC_Status_e BSP_ADCGetSample(BSP_ADC_Sample_t *sample);
#endif
