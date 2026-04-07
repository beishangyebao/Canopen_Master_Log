#ifndef CAN_RXLOG_H
#define CAN_RXLOG_H

#include <stdint.h>
#include "canfestival.h"   // for Message / UNS8 / UNS16

// 开关：想关掉打印就改成 0
#define CAN_RXLOG_ENABLE  1

// 队列深度，按需调大
#define CAN_RXLOG_QSIZE   64

void can_rxlog_push_isr(const Message *m);  // 中断里调用，用于快速存储接收到的CAN帧
void can_rxlog_poll_print(void);            // 主循环调用，用于处理队列中的CAN帧
int can_rxlog_pop(Message *out);            // 内部函数：从队列中取出一个CAN帧

#endif /* CAN_RXLOG_H */

