/*
 * bno055.c
 *
 *  Created on: Sep 6, 2025
 *      Author: trung
 */
#include "bno055.h"
#include "string.h"
#include "handles.h"
HAL_StatusTypeDef bno_tx( const uint8_t* b, uint16_t n, uint32_t to)
{ return HAL_UART_Transmit(&huart2, (uint8_t*)b, n, to); }

/* Drain any stale bytes BEFORE a new transaction, not before every Receive */
void uart2_flush_rx()
{
  // Clear ORE only if present; reading SR then DR will also remove one byte.
  if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE))
  {
    __HAL_UART_CLEAR_OREFLAG(&huart2);
  }

  // Drain any residual bytes so the next receive starts clean
  while (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE))
  {
    volatile uint8_t dump = (uint8_t)(huart2.Instance->DR);
    (void)dump;
  }
}

HAL_StatusTypeDef bno_rx( uint8_t* b, uint16_t n, uint32_t to)
{

  return HAL_UART_Receive(&huart2, b, n, to);
}


HAL_StatusTypeDef bno_read_retry(uint8_t reg, uint8_t len, uint8_t* out, uint8_t max_attempts)
{
    uint8_t cmd[4] = { BNO_START, BNO_READ, reg, len };
    uint8_t hdr[2];
    HAL_StatusTypeDef st;
    uint8_t attempt = 0;

    while (attempt < max_attempts)
    {
        attempt++;

        // Flush any stale data
        uart2_flush_rx();

        // Transmit the read command
        st = HAL_UART_Transmit(&huart2, cmd, 4, 100);
        if (st != HAL_OK) continue;

        // Ensure TX is actually finished
        while (!(huart2.Instance->SR & USART_SR_TC)) {}

        // Read 2-byte header
        st = HAL_UART_Receive(&huart2, hdr, 2, 100);
        if (st != HAL_OK) continue;

        // Header: OK, length matches
        if (hdr[0] == BNO_RESP_OK && hdr[1] == len)
        {
            return HAL_UART_Receive(&huart2, out, len, 100);
        }

        // Header: error
        if (hdr[0] == BNO_RESP_ERR)
        {


            if (hdr[1] == 0x07)   // busy, retry
            {
                HAL_Delay(10); // back off a bit
                continue;
            }
            else
            {
                // Other error code, stop trying
                return HAL_ERROR;
            }
        }
    }

    // If we reach here, retries exhausted
    return HAL_TIMEOUT;
}
HAL_StatusTypeDef bno_write_retry(uint8_t reg, uint8_t len, const uint8_t* in, uint8_t max_attempts)
{
  uint8_t attempt = 0;
  HAL_StatusTypeDef st;
  uint8_t cmd[4 + 8];
  if (len > 8) return HAL_ERROR; // keep it tiny here
  cmd[0]=BNO_START; cmd[1]=BNO_WRITE; cmd[2]=reg; cmd[3]=len;
  memcpy(&cmd[4], in, len);

  uint8_t hdr[2];
  while (attempt < max_attempts)
      {
          attempt++;
          uart2_flush_rx();
          // Transmit the write command
          st = HAL_UART_Transmit(&huart2, cmd , 4 + len, 100);
          if (st != HAL_OK) continue;

          // Ensure TX is actually finished
          while (!(huart2.Instance->SR & USART_SR_TC)) {}

          // Read 2-byte header
          st = HAL_UART_Receive(&huart2, hdr, 2, 100);
          if (st != HAL_OK) continue;

          // Header: OK, length matches
          if (hdr[0] == BNO_RESP_ERR && hdr[1] == 0x01)
          {
              return HAL_OK;
          }

          // Header: error
          if (hdr[0] != BNO_RESP_ERR || hdr[1] != 0x01)
          {


              if (hdr[1] == 0x07)   // busy, retry
              {
                  HAL_Delay(1000); // back off a bit
                  continue;
              }
              else
              {
                  // Other error code, stop trying
                  return HAL_ERROR;
              }
          }
      }
  // If we reach here, retries exhausted
  return HAL_TIMEOUT;

}

/* ==== BNO055 bring-up: CONFIG → units → NDOF ==== */
HAL_StatusTypeDef bno_to_ndof()
{
  uint8_t v;

  // Ensure Page 0
  v = 0; if (bno_write_retry( BNO_PAGE_ID, 1, &v, 10) != HAL_OK) return HAL_ERROR;

  // CONFIGMODE
  v = BNO_MODE_CONFIG;
  if (bno_write_retry( BNO_OPR_MODE, 1, &v,2) != HAL_OK) return HAL_ERROR;
  HAL_Delay(20);

  // Normal power
  v = BNO_PWR_NORMAL;
  bno_write_retry(BNO_PWR_MODE, 1, &v,2);

  // Units: degrees, °C
  v = (uint8_t)(BNO_UNITS_DEG | BNO_TEMP_C);
  bno_write_retry( BNO_UNIT_SEL, 1, &v,2);

  // (Optional) external crystal: set SYS_TRIGGER bit 7 if your board has it
  // v = 0x80; bno_write(BNO_SYS_TRIGGER, 1, &v); HAL_Delay(10);

  // NDOF
  v = BNO_MODE_NDOF;
  if (bno_write_retry( BNO_OPR_MODE, 1, &v,2) != HAL_OK) return HAL_ERROR;
  HAL_Delay(20);

  return HAL_OK;
}
