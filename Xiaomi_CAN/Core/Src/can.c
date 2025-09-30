/*
 * xiaomi_can.c
 *
 *  Created on: Sep 11, 2025
 *      Author: trung
 */


 #include <can.h>
#include "math.h"
#include "handles.h"
#include "stm32f4xx_hal.h"          // needed because we expose CAN_HandleTypeDef* in API
#include "main.h"
  float clampf(float x, float lo, float hi) {
    return (x < lo) ? lo : (x > hi ? hi : x);
}

  float rad_to_deg(float rad)
  {
	  return rad * 180.8 / M_PI;
  }
  float deg_to_rad(float deg)
  {
	  return deg * M_PI / 180.0;
  }
/* Map float x in [lo, hi] to uint16 0..65535 (same math as your Python) */
  uint16_t encode_u16(float x, float lo, float hi) {
    float lo2 = lo, hi2 = hi;
    if (lo2 > hi2) { float t = lo2; lo2 = hi2; hi2 = t; }
    x = clampf(x, lo2, hi2);
    float span = hi2 - lo2;
    if (span == 0.0f) return 0;
    float v = (x - lo2) * 65535.0f / span + 0.5f;
    if (v < 0.0f) v = 0.0f;
    if (v > 65535.0f) v = 65535.0f;
    return (uint16_t)v;
}

/* Inverse of encode_u16(): map uint16 0..65535 back to float in [lo,hi] */
  float decode_u16(uint16_t u, float lo, float hi) {
    float span = (hi - lo);
    return lo + ((float)u * span / 65535.0f);
}

  void cybergear_decode_feedback_payload(const uint8_t d[8],
                                                     CybergearFeedback *fb) {
    uint16_t a  = (uint16_t)((d[0]<<8) | d[1]);
    uint16_t v  = (uint16_t)((d[2]<<8) | d[3]);
    uint16_t tq = (uint16_t)((d[4]<<8) | d[5]);
    uint16_t r6 = (uint16_t)((d[6]<<8) | d[7]);

    fb->angle_rad   = decode_u16(a,  ANGLE_MIN_RAD, ANGLE_MAX_RAD);
    fb->speed_rad_s = decode_u16(v,  SPEED_MIN_RPS, SPEED_MAX_RPS);
    fb->torque_nm   = decode_u16(tq, TFF_MIN,       TFF_MAX);
    fb->raw6        = r6;
}

/* Pack >HHHH (big-endian) for operation payload */
  void pack_operation_payload(float angle_rad,
                                          float speed_rad_s,
                                          float kp, float kd,
                                          uint8_t out[8]) {
    uint16_t a   = encode_u16(angle_rad, ANGLE_MIN_RAD, ANGLE_MAX_RAD);
    uint16_t v   = encode_u16(speed_rad_s, SPEED_MIN_RPS, SPEED_MAX_RPS);
    uint16_t kpU = encode_u16(kp,          KP_MIN,        KP_MAX);
    uint16_t kdU = encode_u16(kd,          KD_MIN,        KD_MAX);

    out[0] = (uint8_t)(a >> 8);  out[1] = (uint8_t)(a & 0xFF);
    out[2] = (uint8_t)(v >> 8);  out[3] = (uint8_t)(v & 0xFF);
    out[4] = (uint8_t)(kpU >> 8);out[5] = (uint8_t)(kpU & 0xFF);
    out[6] = (uint8_t)(kdU >> 8);out[7] = (uint8_t)(kdU & 0xFF);
}

/* Build 29-bit EIDs per your layout:
   Type 1: bits28..24=1, bits23..8=torque_ff_u16, bits7..0=motor_id
   Type 3: bits28..24=3, bits15..8=host_id,       bits7..0=motor_id
   Type 4: bits28..24=4, bits15..8=host_id,       bits7..0=motor_id
*/
  uint32_t build_eid_operation(float torque_ff_nm, uint8_t motor_id) {
    uint16_t tff = encode_u16(torque_ff_nm, TFF_MIN, TFF_MAX);
    uint32_t eid = ((uint32_t)(CMD_TYPE_OP & 0x1F) << 24) |
                   ((uint32_t)tff << 8) |
                   ((uint32_t)motor_id);
    return (eid & 0x1FFFFFFF);
}
  uint32_t build_eid_enable(uint8_t host_id, uint8_t motor_id) {
    uint32_t eid = ((uint32_t)(CMD_TYPE_EN & 0x1F) << 24) |
                   ((uint32_t)host_id << 8) |
                   ((uint32_t)motor_id);
    return (eid & 0x1FFFFFFF);
}
  uint32_t build_eid_stop(uint8_t host_id, uint8_t motor_id) {
    uint32_t eid = ((uint32_t)(CMD_TYPE_STOP & 0x1F) << 24) |
                   ((uint32_t)host_id << 8) |
                   ((uint32_t)motor_id);
    return (eid & 0x1FFFFFFF);
}

  uint32_t build_eid_fb_req(uint8_t host_id, uint8_t motor_id) {
    uint32_t eid = ((uint32_t)(CMD_TYPE_STOP & 0x1F) << 24) |
                   ((uint32_t)host_id << 8) |
                   ((uint32_t)motor_id);
    return (eid & 0x1FFFFFFF);
}

  uint32_t build_eid_set_zero(uint8_t host_id, uint8_t motor_id) {
    uint32_t eid = ((uint32_t)(CMD_TYPE_SET & 0x1F) << 24) |
                   ((uint32_t)host_id << 8) |
                   ((uint32_t)motor_id);
    return (eid & 0x1FFFFFFF);
}
/* Low-level TX */
 HAL_StatusTypeDef cybergear_send( uint32_t eid, const uint8_t *data, uint8_t dlc) {
    CAN_TxHeaderTypeDef tx;
    uint32_t mailbox;
    tx.IDE = CAN_ID_EXT;
    tx.ExtId = (eid & 0x1FFFFFFF);
    tx.RTR = CAN_RTR_DATA;
    tx.DLC = dlc;
    tx.TransmitGlobalTime = DISABLE;
    HAL_GPIO_WritePin(CAN2_S_GPIO_Port, CAN2_S_Pin, GPIO_PIN_RESET);
    return HAL_CAN_AddTxMessage(&hcan2, &tx, (uint8_t*)data, &mailbox);
}

/* Read one CAN2 frame (FIFO0) and parse if Type==2 (feedback).
   Returns HAL_OK if a Type-2 frame was read and parsed into *out.
*/
 HAL_StatusTypeDef cybergear_read_feedback( CybergearFeedback *out, uint32_t timeout_ms) {
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < timeout_ms) {
        if (HAL_CAN_GetRxFifoFillLevel(&hcan2, CAN_RX_FIFO0) > 0) {
            CAN_RxHeaderTypeDef rxh;
            uint8_t data[8];
            if (HAL_CAN_GetRxMessage(&hcan2, CAN_RX_FIFO0, &rxh, data) != HAL_OK) {
                return HAL_ERROR;
            }


            uint32_t eid = (rxh.ExtId & 0x1FFFFFFF);
            uint8_t  typ = (uint8_t)((eid >> 24) & 0x1F);
            uint8_t  second = (uint8_t)((eid >> 8)  & 0xF);
            uint8_t first = (uint8_t)(eid  & 0xF);

            if (typ == 2U && rxh.DLC == 8U && second == CYBER_ID && first == HOST_ID) {
                CybergearFeedback fb = {0};
                fb.motor_id = second;
                fb.eid      = eid;
                cybergear_decode_feedback_payload(data, &fb);
                fb.angle_deg = fb.angle_rad * 360.0 / (2*(float)M_PI);
                if (out) *out = fb;
                return HAL_OK;
            }
            /* Not Type-2? You can inspect/log other frames here if desired. */
        } else {
            /* Nothing in FIFO yet; brief yield */
            __NOP();
        }
    }
    return HAL_TIMEOUT;  // no Type-2 seen within timeout
}

/* ------------------ High-level commands ------------------ */
HAL_StatusTypeDef cybergear_enable( uint8_t host_id, uint8_t motor_id) {
    uint8_t zeros[8] = {0};
    return cybergear_send( build_eid_enable(host_id, motor_id), zeros, 8);
}

HAL_StatusTypeDef cybergear_set_zero( uint8_t host_id, uint8_t motor_id) {
    uint8_t d[8] = {0};
    d[0] = 1;
    return cybergear_send(build_eid_set_zero(host_id, motor_id), d, 8);
}

HAL_StatusTypeDef cybergear_stop( uint8_t host_id, uint8_t motor_id) {
    uint8_t zeros[8] = {0};
    return cybergear_send( build_eid_stop(host_id, motor_id), zeros, 8);
}

/* Clear Fault: same Type 4 EID; DATA[0]=1, rest zero */
HAL_StatusTypeDef cybergear_clear_fault( uint8_t host_id, uint8_t motor_id) {
    uint8_t d[8] = {0};
    d[0] = 1;
    return cybergear_send( build_eid_stop(host_id, motor_id), d, 8);
}

/* Operation/control (Type 1) */
HAL_StatusTypeDef cybergear_operation( uint8_t motor_id,
                                      float angle_deg,
                                      float speed_rpm,
                                      float kp, float kd,
                                      float torque_ff_nm) {
    uint8_t payload[8];
    float angle_rad = angle_deg * 2*(float)M_PI / 360.0;
    float speed_rps = speed_rpm * 2*(float)M_PI /60.0;
    pack_operation_payload(angle_rad, speed_rps, kp, kd, payload);
    uint32_t eid = build_eid_operation(torque_ff_nm, motor_id);
    return cybergear_send( eid, payload, 8);
}
/* Operation/control (Type 1) */
HAL_StatusTypeDef cybergear_operation_with_fb( uint8_t motor_id,
                                      float angle_deg,
                                      float speed_rpm,
                                      float kp, float kd,
                                      float torque_ff_nm,
									  UnifiedFeedback* fb,
									  uint32_t fb_timeout_ms) {
	 HAL_StatusTypeDef st = cybergear_operation( motor_id, angle_deg, speed_rpm, kp, kd, torque_ff_nm);
	 if (st != HAL_OK) return st;

	 (void)can_read_unified_feedback( fb, fb_timeout_ms );
	     return HAL_OK; // even if feedback times out, we don't fail the op send
}

// VESC FUNCTIONS
uint16_t vesc_encode_u16(float x, float lo, float hi,  float scale) {

   if (lo > hi) { float t = lo; lo = hi; hi = t; }
   x = clampf(x, lo, hi);
   x *= scale;

   if (x < 0.0f) x = 0.0f;
   if (x > 65535.0f) x = 65535.0f;
   return (uint16_t)x;
}
uint32_t vesc_build_eid_mit(uint8_t motor_id) {
   uint32_t eid = ((uint32_t)(VESC_CMD_TYPE_MIT & 0x1FFFFF) << 8) |

                  ((uint32_t)motor_id & 0xFF);
   return (eid & 0x1FFFFFFF);
}
/* Pack >HHHH (big-endian) for operation payload */
  void vesc_pack_mit_payload(float kp, float kd, float angle_deg,
                                          float speed_rpm,

                                          uint8_t out[8]) {
	  float ang = fmodf(angle_deg, 360.0f);
	  if (ang < 0.0f) ang += 360.0f;
    uint16_t a   = vesc_encode_u16(ang, VESC_ANGLE_LO, VESC_ANGLE_HI, VESC_ANGLE_SCALE);
    uint16_t v   = vesc_encode_u16(speed_rpm, VESC_SPEED_LO, VESC_SPEED_HI, VESC_SPEED_SCALE);
    uint16_t kpU = vesc_encode_u16(kp,          VESC_KP_LO,        VESC_KP_HI, VESC_KP_SCALE);
    uint16_t kdU = vesc_encode_u16(kd,          VESC_KD_LO,        VESC_KD_HI, VESC_KD_SCALE);

    out[0] = (uint8_t)(kpU >> 8);  out[1] = (uint8_t)(kpU & 0xFF);
    out[2] = (uint8_t)(kdU >> 8);  out[3] = (uint8_t)(kdU & 0xFF);
    out[4] = (uint8_t)(a >> 8);out[5] = (uint8_t)(a & 0xFF);
    out[6] = (uint8_t)(v >> 8);out[7] = (uint8_t)(v & 0xFF);
}
  HAL_StatusTypeDef vesc_mit( uint8_t motor_id,
                                        float angle_deg,
                                        float speed_rpm,
                                        float kp, float kd) {
      uint8_t payload[8];

      vesc_pack_mit_payload(kp, kd, angle_deg, speed_rpm, payload);
      uint32_t eid = vesc_build_eid_mit(motor_id);
      return cybergear_send( eid, payload, 8);
  }

  Traj vesc_sine_track(float start_angle, float end_angle, float t_travel, uint8_t g_t0)
  {

	  float freq = 1 / (t_travel * 4.0);
	  float amp = end_angle - start_angle;
	  float t = (g_tick - g_t0) / 1000.0;
	  Traj traj;
	  traj.angle_deg = amp + start_angle + amp * sin(2*M_PI * freq * (t - t_travel));
	  traj.speed_rpm  = (amp * (2*M_PI * freq)*  cos(2*M_PI * freq * (t - t_travel)) )/6;
	  if (t >= t_travel)
		  {
		  traj.angle_deg = end_angle;
		  traj.speed_rpm = 0;
		  state = OPERATION;
		  }
	  return traj;

  }


  uint32_t pack_eid_filter(uint32_t eid, uint8_t ide, uint8_t rtr) {
      return ((eid & 0x1FFFFFFF) << 3) | ((ide & 1) << 2) | ((rtr & 1) << 1);
  }

  static inline uint32_t pack_eid(uint32_t eid, uint8_t ide, uint8_t rtr) {
      return ((eid & 0x1FFFFFFF) << 3) | ((ide & 1) << 2) | ((rtr & 1) << 1);
  }
  void CAN_AddFeedbackFilter_Type2_Motor(uint8_t bank, uint8_t first_byte, uint8_t second_byte ) {
      CAN_FilterTypeDef f = {0};

      // Type field (bits 28..24)
      //const uint32_t TYPE_MASK = (0x1Fu << 24);
     // const uint32_t TYPE_VAL  = (2u    << 24);   // Type == 2 (feedback)

      // motor_id field (bits 7..0)
      const uint32_t FIRST_MASK = 0xFFu;
      const uint32_t FIRST_VAL  = (first_byte & 0xFF);

      const uint32_t SECOND_MASK = (0xFFu << 8);
      const uint32_t SECOND_VAL  = ((uint32_t)second_byte << 8);
      // Must match both Type and motor_id
      uint32_t eid_mask = FIRST_MASK |SECOND_MASK;
      uint32_t eid_val  = FIRST_VAL  | SECOND_VAL;

      // Pack into bxCAN filter ID format
      uint32_t fid  = pack_eid(eid_val, 1, 0);   // IDE=1 (extended), RTR don’t care
      uint32_t fmsk = pack_eid(eid_mask, 1, 0);

      f.FilterBank = bank;                       // bank number
      f.FilterMode = CAN_FILTERMODE_IDMASK;
      f.FilterScale = CAN_FILTERSCALE_32BIT;
      f.FilterFIFOAssignment = CAN_RX_FIFO0;
      f.FilterActivation = ENABLE;
      f.FilterIdHigh      = (uint16_t)(fid  >> 16);
      f.FilterIdLow       = (uint16_t)(fid  & 0xFFFF);
      f.FilterMaskIdHigh  = (uint16_t)(fmsk >> 16);
      f.FilterMaskIdLow   = (uint16_t)(fmsk & 0xFFFF);

      HAL_CAN_ConfigFilter(&hcan2, &f);
  }


  // -------- EID helpers (per your latest mapping) --------
  static inline uint8_t cyber_eid_get_type(uint32_t eid29) {
      return (uint8_t)((eid29 >> 24) & 0x1F);        // bits 28..24
  }
  // Cybergear: host_id = [7:0], motor_id = [15:8]
  static inline uint8_t cyber_eid_get_host(uint32_t eid29)  { return (uint8_t)( eid29        & 0xFF); }
  static inline uint8_t cyber_eid_get_motor(uint32_t eid29) { return (uint8_t)((eid29 >> 8 ) & 0xFF); }

  // VESC: motor_id = [7:0]
  static inline uint8_t vesc_eid_get_motor(uint32_t eid29)  { return (uint8_t)(eid29 & 0xFF); }

  // Recognizers
  static inline int looks_like_cybergear_fb(uint32_t eid29, uint8_t dlc) {
      return (cyber_eid_get_type(eid29) == 2u) && (dlc == 8u);
  }
  // From your Excel: EID[23:8] == 0x0010, DLC == 8
  static inline int looks_like_vesc_status4(uint32_t eid29, uint8_t dlc) {
      uint16_t pat = (uint16_t)((eid29 >> 8) & 0xFFFF);
      return (pat == 0x0011)  && (dlc == 8u);
  }

  // -------- VESC STATUS 4 decoder (Excel row) --------
  // BYTE0..1 FET temp*10, BYTE2..3 Motor temp*10, BYTE4..5 Total current*10, BYTE6..7 Encoder u16 (big-endian)
  void vesc_decode_feedback_payload(const uint8_t d[8], UnifiedFeedback *fb) {
      for (int i=0;i<8;i++) fb->raw[i] = d[i];

      uint16_t fet_u  = (uint16_t)((d[0] << 8) | d[1]);
      uint16_t mot_u  = (uint16_t)((d[2] << 8) | d[3]);
      uint16_t cur_u  = (uint16_t)((d[4] << 8) | d[5]);
      uint16_t enc_u  = (uint16_t)((d[6] << 8) | d[7]);

      fb->vesc_fet_temp_c       = fet_u / 10.0f;
      fb->vesc_motor_temp_c     = mot_u / 10.0f;
      fb->vesc_total_current_a  = cur_u / 10.0f;
      fb->vesc_encoder_raw      = enc_u;

      // Angle from encoder (assume 0..65535 → 0..360°; adjust if your scale differs)
      //fb->angle_deg = (enc_u * 360.0f) / 65535.0f;
      //fb->angle_rad = fb->angle_deg * (2.0f*(float)M_PI/360.0f);

      //fb->speed_rpm   = 0.0f;
      //fb->speed_rad_s = 0.0f;
      //fb->torque_nm   = 0.0f;
  }

  // -------- Unified FIFO0 reader --------
  HAL_StatusTypeDef can_read_unified_feedback(UnifiedFeedback *out, uint32_t timeout_ms) {
      uint32_t t0 = HAL_GetTick();
      while ((HAL_GetTick() - t0) < timeout_ms) {
          if (HAL_CAN_GetRxFifoFillLevel(&hcan2, CAN_RX_FIFO0) == 0) { __NOP(); continue; }

          CAN_RxHeaderTypeDef rxh;
          uint8_t data[8] = {0};
          if (HAL_CAN_GetRxMessage(&hcan2, CAN_RX_FIFO0, &rxh, data) != HAL_OK) return HAL_ERROR;
          if (rxh.IDE != CAN_ID_EXT) continue;   // only extended

          uint32_t eid = (rxh.ExtId & 0x1FFFFFFF);

          // Cybergear first (type==2 & DLC==8)

          if (looks_like_cybergear_fb(eid, rxh.DLC)) {
                                CybergearFeedback cfb = {0};
                                // Decode payload with your existing function
                                cybergear_decode_feedback_payload(data, &cfb);   // angle_rad, speed_rad_s, torque_nm

                                if (out) {
                                    out->src         = FB_SRC_CYBERGEAR;
                                    out->host_id     = cyber_eid_get_host(eid);   // [7:0]
                                    out->motor_id    = cyber_eid_get_motor(eid);  // [15:8]
                                    out->eid         = eid;
                                    out->dlc         = rxh.DLC;

                                    out->angle_rad   = cfb.angle_rad;
                                    out->speed_rad_s = cfb.speed_rad_s;
                                    out->torque_nm   = cfb.torque_nm;
                                    out->angle_deg   = cfb.angle_rad * (360.0f / (2.0f*(float)M_PI));
                                    out->speed_rpm   = cfb.speed_rad_s * (60.0f / (2.0f*(float)M_PI));
                                    for (int i=0;i<rxh.DLC && i<8;i++) out->raw[i] = data[i];
                                }
                                return HAL_OK;
                            }
          // VESC STATUS 4 next (pattern in [23:8] & DLC==8)
          if (looks_like_vesc_status4(eid, rxh.DLC)) {
              if (out) {
                  out->src      = FB_SRC_VESC;
                  out->host_id  = 0;                      // not used
                  out->motor_id = vesc_eid_get_motor(eid); // [7:0]
                  out->eid      = eid;
                  out->dlc      = rxh.DLC;
                  vesc_decode_feedback_payload(data, out);
              }
              return HAL_OK;
          }


          // Unknown frame; keep scanning
      }
      return HAL_TIMEOUT;
  }
  // Drain up to max_frames from FIFO0; return number handled
  int can_drain_feedback(int max_frames, UnifiedFeedback* fb) {
      int handled = 0;
      while (handled < max_frames && HAL_CAN_GetRxFifoFillLevel(&hcan2, CAN_RX_FIFO0) > 0) {
          UnifiedFeedback uf = {0};
          int cyber =0 , vesc = 0;
          // Use a tiny timeout so we don't block; FIFO has data so this should return immediately
          if (can_read_unified_feedback(&uf, 1) == HAL_OK) {
              // TODO: route by uf.src
              if (uf.src == FB_SRC_CYBERGEAR) {cyber++; *fb = uf;}
                     else if (uf.src == FB_SRC_VESC)  { vesc ++, *fb = uf; }
              handled++;
          } else {
              break;
          }
      }
      return handled;
  }
  // Call this before MX_CAN2_Init()
  void CAN_SetSplit(void){
      CAN_FilterTypeDef f = {0};
      f.SlaveStartFilterBank = 8;            // e.g., CAN1: banks 0..13, CAN2: 14..27
      HAL_CAN_ConfigFilter(&hcan1, &f);       // must be via hcan1
  }

