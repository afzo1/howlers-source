/* Sustituto para la prueba en la PC (test/prueba_ulp.c). */
#pragma once
#include <stdint.h>
typedef enum { ADC_UNIT_1, ADC_UNIT_2 } adc_unit_t;
int32_t ulp_riscv_adc_read_channel(adc_unit_t adc_n, int channel);
