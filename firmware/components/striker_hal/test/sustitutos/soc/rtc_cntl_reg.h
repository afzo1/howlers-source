/* Sustituto para la prueba en la PC (test/prueba_ulp.c): solo lo que usa
 * ulp/ulp_main.c, con los valores del ESP32-S3. */
#pragma once
#define RTC_CNTL_OPTIONS0_REG 0x60008000u
#define RTC_CNTL_SW_SYS_RST   (1u << 31)
