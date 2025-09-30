/*
 * bno055.h
 *
 *  Created on: Sep 6, 2025
 *      Author: trung
 */

#ifndef INC_BNO055_H_
#define INC_BNO055_H_
#include "stm32f4xx_hal.h"   // HAL types
#define BNO_START       0xAA
#define BNO_READ        0x01
#define BNO_WRITE       0x00

#define BNO_RESP_OK     0xBB
#define BNO_RESP_ERR    0xEE

#define BNO_CHIP_ID     0x00  // expect 0xA0
#define BNO_PAGE_ID     0x07
#define BNO_OPR_MODE    0x3D
#define BNO_PWR_MODE    0x3E
#define BNO_UNIT_SEL    0x3B
#define BNO_SYS_TRIGGER 0x3F

#define BNO_MODE_CONFIG 0x00
#define BNO_MODE_NDOF   0x0C
#define BNO_PWR_NORMAL  0x00

// UNIT_SEL example: Euler in degrees (1 deg = 16 LSB), °C, m/s^2, dps.
#define BNO_UNITS_DEG   (0u << 0)
#define BNO_TEMP_C      (0u << 4)

#define BNO_EUL_H_LSB   0x1A  // H, R, P (6 bytes total)
HAL_StatusTypeDef bno_tx(const uint8_t* b, uint16_t n, uint32_t to);
void uart2_flush_rx();
HAL_StatusTypeDef bno_rx( uint8_t* b, uint16_t n, uint32_t to);

HAL_StatusTypeDef bno_write_retry(uint8_t reg, uint8_t len, const uint8_t* in, uint8_t max_attempts);
HAL_StatusTypeDef bno_to_ndof();
HAL_StatusTypeDef bno_read_retry(uint8_t reg, uint8_t len, uint8_t* out, uint8_t max_attempts);

#endif /* INC_BNO055_H_ */
