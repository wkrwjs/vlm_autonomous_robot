#ifndef INC_DEBUG_UART_H_
#define INC_DEBUG_UART_H_

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#define DBG_CMD_BUF_SIZE   32

void DBG_Init(void);
void DBG_Printf(const char *fmt, ...);

/* Returns true if a complete command line is ready */
bool DBG_CommandReady(void);
const char* DBG_GetCommand(void);
void DBG_ClearCommand(void);

/* Called from HAL_UART_RxCpltCallback */
void DBG_OnRxByte(void);

#endif /* INC_DEBUG_UART_H_ */
