#ifndef INC_CAN_COMM_H_
#define INC_CAN_COMM_H_

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================================================
 *  CAN Communication Module  (CAN1, PA11=RX / PA12=TX, AF9)
 * ============================================================
 *  - Spec : CAN 2.0A (Standard, 11-bit), 500 kbps
 *      CAN1 on APB1 = 42MHz, Prescaler=6, BS1=11TQ, BS2=2TQ, SJW=1 (sample 85.7%)
 *      PA11=CAN1_RX, PA12=CAN1_TX (AF9), NVIC: CAN1 RX0 interrupt enable.
 *  - 본 모듈(CAN_Comm_Init)은 IOC가 만든 hcan1에 대해
 *      (1) 필터(ID 103, 16bit IDLIST) (2) HAL_CAN_Start (3) RX FIFO0 IT 활성화만 수행.
 *  - Node : MOTOR controller (this MCU)
 *
 *  Bus node IDs (11-bit, 낮을수록 우선순위 높음):
 *     MOTOR=1, VLM=101, YOLO=102, DRIVE=103, SERVICE=104, ALL=200
 *
 *  Received message: VLM_TO_DRIVE  (Header 103, 20ms, 8 bytes)
 *     D[0] PID        = 0x20  (message signature)
 *     D[1] ROAD       : 주행 환경 (차로/도보/횡단보도)
 *     D[2] RISK_LEV   : 0~2    (감속/비상정지용 위험도)
 *     D[3] Target Ang : INT16 LOW  byte
 *     D[4] Target Ang : INT16 HIGH byte  (scale x10, -1800~1800 = -180.0~180.0 deg)
 *     D[5] IMU_HEADING: FLOAT  (참고용, 본 모듈에서는 미사용)
 *
 *  본 모듈은 D[3]/D[4]를 합쳐 목표각(deg)을 만들고, 조향 하드리밋
 *  (ANGLE_LIMIT_DEG)로 클램프한 뒤 PID_SetTarget()으로 양쪽 모터를 제어한다.
 * ============================================================ */

/* --- Node / Message IDs (11-bit standard) --- */
#define CAN_ID_MOTOR            0x001u
#define CAN_ID_VLM              0x101u
#define CAN_ID_YOLO             0x102u
#define CAN_ID_DRIVE            0x103u
#define CAN_ID_SERVICE          0x104u
#define CAN_ID_ALL              0x0C8u

/* --- VLM_TO_DRIVE payload --- */
#define CAN_ID_VLM_TO_DRIVE     CAN_ID_DRIVE   /* 103 */
#define VLM_TO_DRIVE_PID        0x20u          /* D[0] signature */
#define VLM_TO_DRIVE_DLC_MIN    5u             /* D[0]..D[4]까지 필요 */

/* === Public API === */
void  CAN_Comm_Init(void);      /* CAN1 설정 + 필터(ID103) + start + RX IT */
void  CAN_Comm_Process(void);   /* main loop에서 주기 호출 (논블로킹) */

/* --- Status / debug getters --- */
uint32_t CAN_GetRxCount(void);          /* 누적 수신 프레임 수 */
int32_t  CAN_GetLastTargetX10(void);    /* 마지막 수신 목표각 (deg x10, raw) */
uint8_t  CAN_GetLastRoad(void);         /* D[1] */
uint8_t  CAN_GetLastRisk(void);         /* D[2] */
uint32_t CAN_GetLastRxTick(void);       /* 마지막 수신 시각(ms) */
bool     CAN_IsLinkAlive(uint32_t timeout_ms);  /* 최근 timeout_ms 내 수신 여부 */

#endif /* INC_CAN_COMM_H_ */
