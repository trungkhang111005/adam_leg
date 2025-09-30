/*
 * xiaomi_can.h
 *
 *  Created on: Sep 11, 2025
 *      Author: trung
 */

#ifndef INC_CAN_H_
#define INC_CAN_H_

#include "stm32f4xx_hal.h"   // HAL types

extern volatile uint32_t g_tick;        // increments each ISR (1 kHz)

#define HOST_ID    110   /* your host-id for Type 3/4 frames */
#define CYBER_ID 127    /* motor_id default if you want one */

/* Protocol ranges (from your working Python CAN CLI) */
#define ANGLE_MIN_RAD  (-4.0f * (float)M_PI)
#define ANGLE_MAX_RAD  ( 4.0f * (float)M_PI)
#define SPEED_MIN_RPS  (-30.0f)
#define SPEED_MAX_RPS  ( 30.0f)
#define KP_MIN         (0.0f)
#define KP_MAX         (500.0f)
#define KD_MIN         (0.0f)
#define KD_MAX         (5.0f)
#define TFF_MIN        (-12.0f)   /* Nm */
#define TFF_MAX        ( 12.0f)   /* Nm */

/* Command types (bits 28..24) */
#define CMD_TYPE_OP    1
#define CMD_TYPE_EN    3
#define CMD_TYPE_STOP  4
#define CMD_TYPE_SET   6

// VESC DEFINES
#define VESC_ID 106
#define VESC_CMD_TYPE_MIT 4

#define VESC_ANGLE_SCALE 1e2
#define VESC_SPEED_SCALE 1e2
#define VESC_KP_SCALE 1e6
#define VESC_KD_SCALE 1e7
#define VESC_ANGLE_HI 360
#define VESC_ANGLE_LO 0
#define VESC_SPEED_HI 300
#define VESC_SPEED_LO 0
#define VESC_KP_HI 0.05
#define VESC_KP_LO 0
#define VESC_KD_HI 0.0005
#define VESC_KD_LO 0.00005
/* Optional: a simple struct to hold decoded feedback */
typedef enum {
    FB_SRC_UNKNOWN = 0,
    FB_SRC_CYBERGEAR,
    FB_SRC_VESC
} FbSource;

typedef enum {
    INIT = 0,
    OPERATION,
} State;

extern volatile State state;

typedef struct {
    uint8_t  motor_id;
    float    angle_rad;     // decoded from payload[0..1]
    float    speed_rad_s;   // decoded from payload[2..3]
    float    torque_nm;     // decoded from payload[4..5]
    float    angle_deg;     // decoded from payload[0..1]
    float    speed_rpm;   // decoded from payload[2..3]
    uint16_t raw6;          // payload[6..7] left raw (unknown field)
    uint32_t eid;           // raw EID for inspection

} CybergearFeedback;

typedef struct {
    FbSource  src;
    uint8_t   motor_id;          // protocol-correct, per below
    uint8_t   host_id;           // valid for Cybergear
    uint32_t  eid;               // raw 29-bit EID
    uint8_t   dlc;

    // Common, fill what’s available
    float     angle_deg;
    float     angle_rad;
    float     speed_rpm;
    float     speed_rad_s;
    float     torque_nm;

    // VESC STATUS 4 extras
    float     vesc_fet_temp_c;
    float     vesc_motor_temp_c;
    float     vesc_total_current_a;
    uint16_t  vesc_encoder_raw;

    uint8_t   raw[8];
} UnifiedFeedback;

typedef struct {
    float angle_deg;
    float speed_rpm;
} Traj;

float clampf(float x, float lo, float hi);
uint16_t encode_u16(float x, float lo, float hi);
float rad_to_deg(float rad);
float deg_to_deg(float deg);
 float decode_u16(uint16_t u, float lo, float hi);
 void cybergear_decode_feedback_payload(const uint8_t d[8],
                                                     CybergearFeedback *fb);
 void pack_operation_payload(float angle_rad,
                                          float speed_rad_s,
                                          float kp, float kd,
                                          uint8_t out[8]);
 uint32_t build_eid_operation(float torque_ff_nm, uint8_t motor_id);
 uint32_t build_eid_enable(uint8_t host_id, uint8_t motor_id);
 uint32_t build_eid_stop(uint8_t host_id, uint8_t motor_id);
HAL_StatusTypeDef cybergear_set_zero( uint8_t host_id, uint8_t motor_id);
HAL_StatusTypeDef cybergear_send(uint32_t eid, const uint8_t *data, uint8_t dlc);
HAL_StatusTypeDef cybergear_enable( uint8_t host_id, uint8_t motor_id);
HAL_StatusTypeDef cybergear_stop( uint8_t host_id, uint8_t motor_id);
HAL_StatusTypeDef cybergear_clear_fault( uint8_t host_id, uint8_t motor_id);
HAL_StatusTypeDef cybergear_operation(uint8_t motor_id,
                                      float angle_rad,
                                      float speed_rad_s,
                                      float kp, float kd,
                                      float torque_ff_nm);
HAL_StatusTypeDef cybergear_operation_with_fb(uint8_t motor_id,
                                      float angle_deg,
                                      float speed_rpm,
                                      float kp, float kd,
                                      float torque_ff_nm,
									  UnifiedFeedback* fb,
									  uint32_t fb_timeout_ms);


//VESC
uint16_t vesc_encode_u16(float x, float lo, float hi,  float scale) ;
uint32_t vesc_build_eid_mit(uint8_t motor_id);
void vesc_pack_mit_payload(float kp, float kd, float angle_deg, float speed_rpm,uint8_t out[8]);
Traj vesc_sine_track(float start_angle, float end_angle, float t_travel, uint8_t g_t0);
HAL_StatusTypeDef vesc_mit( uint8_t motor_id,
                                        float angle_deg,
                                        float speed_rpm,
                                        float kp, float kd);

void CAN_AddFeedbackFilter_Type2_Motor(uint8_t bank, uint8_t first_byte, uint8_t second_byte );
HAL_StatusTypeDef can_read_unified_feedback(UnifiedFeedback *out, uint32_t timeout_ms);
void vesc_decode_feedback_payload(const uint8_t d[8], UnifiedFeedback *fb);
int can_drain_feedback(int max_frames, UnifiedFeedback* fb);
void CAN_SetSplit(void);
#endif /* INC_CAN_H_ */
