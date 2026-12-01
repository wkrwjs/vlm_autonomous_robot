#include "can_comm.h"
#include "pid.h"
#include "motor.h"
#include "debug_uart.h"

extern CAN_HandleTypeDef hcan1;

/* ===== ISR <-> main loop 공유 상태 ===== */
static volatile int32_t  s_target_x10   = 0;      /* 수신 목표각 (deg x10) */
static volatile uint8_t  s_road         = 0;      /* D[1] */
static volatile uint8_t  s_risk         = 0;      /* D[2] */
static volatile bool     s_new_target   = false;  /* 새 프레임 수신 플래그 */
static volatile uint32_t s_rx_count     = 0;
static volatile uint32_t s_last_rx_tick = 0;

/* main loop 측: 직전에 PID에 적용한 값(중복 적용 방지). 첫 호출 강제 적용 */
static int32_t s_applied_x10 = 0x7FFFFFFF;

/* ============================================================
 *  CAN_Comm_Init
 *   - 비트타이밍/모드는 IOC(MX_CAN1_Init)에서 설정됨(500kbps).
 *   - 여기서는 (1) 필터(ID 103, 16bit IDLIST) (2) start (3) RX FIFO0 IT 활성화.
 *   - 반드시 MX_CAN1_Init() 이후(USER CODE 2)에서 호출할 것.
 * ============================================================ */
void CAN_Comm_Init(void)
{
    /* --- 필터: 16-bit list mode, ID 103만 통과 (FIFO0) ---
     * 16-bit 표준ID 포맷: 식별자가 비트[15:5]에 위치 (STID << 5). */
    CAN_FilterTypeDef sFilter = {0};
    const uint16_t id16 = (uint16_t)(CAN_ID_VLM_TO_DRIVE << 5);

    sFilter.FilterBank           = 0;
    sFilter.FilterMode           = CAN_FILTERMODE_IDLIST;   /* list mode */
    sFilter.FilterScale          = CAN_FILTERSCALE_16BIT;   /* 16bit bank */
    sFilter.FilterIdHigh         = id16;
    sFilter.FilterIdLow          = id16;
    sFilter.FilterMaskIdHigh     = id16;
    sFilter.FilterMaskIdLow      = id16;
    sFilter.FilterFIFOAssignment = CAN_RX_FIFO0;
    sFilter.FilterActivation     = ENABLE;
    sFilter.SlaveStartFilterBank = 14;
    if (HAL_CAN_ConfigFilter(&hcan1, &sFilter) != HAL_OK) {
        Error_Handler();
    }

    if (HAL_CAN_Start(&hcan1) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
        Error_Handler();
    }
}

/* ============================================================
 *  RX FIFO0 수신 콜백
 *  - IOC가 생성한 CAN1_RX0_IRQHandler -> HAL_CAN_IRQHandler가 호출.
 *  - 짧게: 파싱 후 공유변수에만 저장, 실제 PID 적용은 main loop에서.
 * ============================================================ */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance != CAN1) {
        return;
    }

    CAN_RxHeaderTypeDef rxHeader;
    uint8_t d[8];
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxHeader, d) != HAL_OK) {
        return;
    }

    /* 표준 프레임 + ID 103 + 최소 길이 + 시그니처 검증 */
    if (rxHeader.IDE != CAN_ID_STD)            return;
    if (rxHeader.StdId != CAN_ID_VLM_TO_DRIVE) return;
    if (rxHeader.DLC < VLM_TO_DRIVE_DLC_MIN)   return;
    if (d[0] != VLM_TO_DRIVE_PID)              return;

    /* D[3]=LOW, D[4]=HIGH -> INT16 (deg x10) */
    int16_t ang_x10 = (int16_t)((uint16_t)d[3] | ((uint16_t)d[4] << 8));

    s_road         = d[1];
    s_risk         = d[2];
    s_target_x10   = (int32_t)ang_x10;
    s_new_target   = true;
    s_rx_count++;
    s_last_rx_tick = HAL_GetTick();
}

/* ============================================================
 *  CAN_Comm_Process
 * ============================================================ */
void CAN_Comm_Process(void)
{
    if (!s_new_target) {
        return;
    }

    __disable_irq();
    int32_t tgt = s_target_x10;
    s_new_target = false;
    __enable_irq();

    /* 조향 하드리밋(±ANGLE_LIMIT_DEG)로 클램프.
     * 메시지 범위는 ±180.0°지만 본 시스템 기계 한계는 ±ANGLE_LIMIT_DEG. */
    const int32_t lim = ANGLE_LIMIT_X10;
    if (tgt >  lim) tgt =  lim;
    if (tgt < -lim) tgt = -lim;

    if (tgt != s_applied_x10) {
        s_applied_x10 = tgt;
        PID_SetTarget((float)tgt / 10.0f);   /* 양쪽 모터 동일 목표각 */
        PID_Enable(true);
    }
}

/* ============================================================
 *  Status / debug getters
 * ============================================================ */
uint32_t CAN_GetRxCount(void)        { return s_rx_count; }
int32_t  CAN_GetLastTargetX10(void)  { return s_target_x10; }
uint8_t  CAN_GetLastRoad(void)       { return s_road; }
uint8_t  CAN_GetLastRisk(void)       { return s_risk; }
uint32_t CAN_GetLastRxTick(void)     { return s_last_rx_tick; }

bool CAN_IsLinkAlive(uint32_t timeout_ms)
{
    if (s_rx_count == 0) return false;
    return (HAL_GetTick() - s_last_rx_tick) <= timeout_ms;
}
