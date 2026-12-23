/*
 * Sustituto de easyprofile/include/BasicTypes.h para compilar la biblioteca
 * del fabricante en la PC (lo incluye probar_en_pc.sh con -include).
 *
 * El BasicTypes.h del fabricante elige la plataforma EP_STC32_C251_, donde
 * uint32 es "unsigned long": en el ESP32-S3 mide 32 bits, pero en una PC de 64
 * bits mide 64 y cambia el tamano de todas las estructuras del protocolo.
 * Aqui van los mismos tipos con stdint (la plataforma SA_PLATFORM_DEFAULT_ del
 * mismo archivo) y las mismas constantes. Al definir BASICTYPES_H, el archivo
 * del fabricante queda vacio.
 */
#ifndef BASICTYPES_H
#define BASICTYPES_H

#include <stdint.h>

typedef uint32_t uint32;
typedef int32_t int32;
typedef uint16_t uint16;
typedef int16_t int16;
typedef uint8_t uint8;
typedef int8_t int8;
typedef float float32;

#ifndef __IO
#define __IO volatile
#endif

#define EP_FAIL_        ((int16)1)
#define EP_NORMAL_EXIT_ ((int16)2)
#define EP_SUCC_        ((int16)4)
#define EP_BUSY_        ((int16)8)
#define EP_TIMEOUT_     ((int16)16)
#define EP_QUEUE_EMPTY_ ((int16)32)
#define EP_MUTEX_LOCKED_ ((int16)64)

#define EP_CHECKSUM_1_BYTE_SUM_  ((int8)1)
#define EP_CHECKSUM_2_BYTES_SUM_ ((int8)2)
#define EP_CHECKSUM_2_BYTES_CRC_ ((int8)4)

#endif /* BASICTYPES_H */
