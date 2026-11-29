/* Sustituto para la prueba en la PC (test/prueba_ulp.c). */
#pragma once
#include <stdint.h>
void sustituto_reg_set_bit(uint32_t reg, uint32_t bit);
#define REG_SET_BIT(reg, bit) sustituto_reg_set_bit((uint32_t)(reg), (uint32_t)(bit))
