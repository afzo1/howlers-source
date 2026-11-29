/* Sustituto para la prueba en la PC (test/prueba_ulp.c). */
#pragma once
#include <stdint.h>
uint32_t sustituto_ccount(void);
void ulp_riscv_wakeup_main_processor(void);
#define ULP_RISCV_GET_CCOUNT() sustituto_ccount()
