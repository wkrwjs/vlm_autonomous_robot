#include "debug_uart.h"
/* huart1 is declared in main.c (extern below) */
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

extern UART_HandleTypeDef huart1;

static uint8_t  rx_byte;
static char     cmd_buf[DBG_CMD_BUF_SIZE];
static uint8_t  cmd_idx = 0;
static volatile bool cmd_ready = false;

/* -------- Init -------- */
void DBG_Init(void)
{
    /* Start receiving 1 byte at a time via interrupt */
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

/* -------- printf-style output -------- */
void DBG_Printf(const char *fmt, ...)
{
    char buf[128];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    if (len > 0) {
        HAL_UART_Transmit(&huart1, (uint8_t*)buf, len, 100);
    }
}

/* -------- Command handling -------- */
bool DBG_CommandReady(void)       { return cmd_ready; }
const char* DBG_GetCommand(void)  { return cmd_buf; }
void DBG_ClearCommand(void)       { cmd_idx = 0; cmd_buf[0] = '\0'; cmd_ready = false; }

/* Called from the UART RX complete callback */
void DBG_OnRxByte(void)
{
    char c = (char)rx_byte;

    if (c == '\r' || c == '\n') {
        if (cmd_idx > 0) {
            cmd_buf[cmd_idx] = '\0';
            cmd_ready = true;
        }
    } else if (c == '\b' || c == 127) {  /* Backspace */
        if (cmd_idx > 0) cmd_idx--;
    } else if (cmd_idx < DBG_CMD_BUF_SIZE - 1) {
        cmd_buf[cmd_idx++] = c;
    }

    /* Re-arm reception */
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

/* -------- HAL Callback -------- */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        DBG_OnRxByte();
    }
}

/* -------- printf retarget (optional) -------- */
int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart1, (uint8_t*)&ch, 1, 10);
    return ch;
}
