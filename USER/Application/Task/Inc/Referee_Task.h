/**
 * @file Referee_Task.h
 * @brief 无人机裁判 UI 任务入口、重建请求与调试观察接口。
 */
#ifndef REFEREE_TASK_H
#define REFEREE_TASK_H

#include <stdint.h>

/* 由应用任务与 BSP 填写的调试镜像，不参与裁判协议编码。 */
typedef struct
{
    uint8_t ui_tx_enabled;
    uint8_t aim_group_added;
    uint8_t last_graph_op;
    uint8_t ui_seq;
    uint8_t robot_color;
    uint8_t robot_id;
    uint16_t client_id;
    uint8_t receiver_robot_id;
    uint32_t ui_send_count; /* 本地更新动作次数，不是成功发送包数或客户端显示次数。 */
    uint32_t last_send_tick_ms;
    uint16_t circle_x;
    uint16_t circle_y;
    uint16_t circle_radius;
    uint8_t circle_color;
    uint8_t circle_layer;
    uint16_t last_tx_cmd_id;
    uint16_t last_tx_sub_cmd_id;
    uint16_t last_tx_len;
    uint8_t last_tx_raw[32]; /* BSP 保存的最近发送帧前 32 字节，未必包含完整帧。 */
} Referee_UI_Debug_t;

/* 仅控制 UI 提交，不关闭裁判数据接收。 */
extern uint8_t g_referee_ui_tx_enabled;
extern Referee_UI_Debug_t g_referee_ui_debug;

void Referee_Task(void const *argument);

/* 请求任务重建界面，不在调用方直接执行阻塞发送。 */
void Referee_UI_RequestRefresh(void);

#endif
