/**
 * @file referee_UI.h
 * @brief 通用裁判 UI 组件接口，不定义无人机布局或业务状态。
 */
#ifndef REFEREE_UI_H
#define REFEREE_UI_H

#include "Referee_System.h"
#include "referee_protocol.h"

/* 构造图元但不发送；调用方负责布局、状态含义、刷新频率。
 * 输出指针须有效，name 至少有三个可读字节；文字格式化结果会截断至缓冲区容量。
 * 保留旧线上行为：文字名称反向存储，普通图形名称按输入顺序存储。
 */
void RefereeUI_BuildLine(Graph_Data_t *graph, const char name[3], uint32_t operation, uint32_t layer,
                         uint32_t color, uint32_t width, uint32_t start_x, uint32_t start_y, uint32_t end_x,
                         uint32_t end_y);
void RefereeUI_BuildCircle(Graph_Data_t *graph, const char name[3], uint32_t operation, uint32_t layer,
                           uint32_t color, uint32_t width, uint32_t center_x, uint32_t center_y,
                           uint32_t radius);
void RefereeUI_BuildText(String_Data_t *text, const char name[3], uint32_t operation, uint32_t layer,
                         uint32_t color, uint32_t font_size, uint32_t width, uint32_t start_x,
                         uint32_t start_y, const char *format, ...);

/* 提交完整帧，不代表客户端已显示；BSP 仍可能因限流或串口错误而未送达。
 * 发送函数只允许同一任务串行调用，内部共用静态缓冲区和序号。
 * 图形数量仅支持协议规定的 1/2/5/7，空输入或非法数量直接返回。
 */
void RefereeUI_SendGraphs(const referee_id_t *address, uint8_t count, const Graph_Data_t *graphs);
void RefereeUI_SendText(const referee_id_t *address, const String_Data_t *text);
void RefereeUI_Delete(const referee_id_t *address, uint8_t operation, uint8_t layer);

/* 当前保留图形与文字/删除两套序号；此接口仅用于观察后一套序号。 */
uint8_t RefereeUI_GetTextSequence(void);

#endif
