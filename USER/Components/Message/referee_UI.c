/**
 * @file referee_UI.c
 * @brief 通用裁判 UI 图元构造、协议打包与发送提交。
 *
 * 图形编码沿用 judgement_ui_compat.c，文字和删除编码沿用原 referee_UI.c。
 * 原作者归属：HNU YueLu EC, kidneygood。
 * Original referee_UI copyright (c) HNU YueLu EC 2022, all rights reserved.
 * 暂保留两种线上编码方式；布局、业务数据和发送调度由应用层负责。
 */
#include "referee_UI.h"
#include "CRC.h"
#include "bsp_uart.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* 删除帧包含完整帧头、命令、交互头、操作参数和 CRC16，必须按字节紧凑排列。 */
#pragma pack(1)
typedef struct
{
    xFrameHeader header;
    uint16_t command;
    ext_student_interactive_header_data_t interaction;
    uint8_t operation;
    uint8_t layer;
    uint16_t crc16;
} RefereeUIDeletePacket;
#pragma pack()

/* 编译器导致线上结构长度变化时直接报错；大小检查不能代替位域布局验证。 */
typedef char RefereeUIHeaderSizeCheck[(sizeof(xFrameHeader) == 5U) ? 1 : -1];
typedef char RefereeUIInteractionSizeCheck[(sizeof(ext_student_interactive_header_data_t) == 6U) ? 1 : -1];
typedef char RefereeUIGraphSizeCheck[(sizeof(Graph_Data_t) == 15U) ? 1 : -1];
typedef char RefereeUITextSizeCheck[(sizeof(String_Data_t) == 45U) ? 1 : -1];
typedef char RefereeUIDeleteSizeCheck[(sizeof(RefereeUIDeletePacket) == 17U) ? 1 : -1];

/* 保留区域赛行为：图形单独计数，文字与删除共用另一套序号。 */
static uint8_t s_graph_sequence;
static uint8_t s_text_sequence;
static uint8_t s_graph_packet[200];
static uint8_t s_text_packet[200];

/* 按低位优先写入已清零的目标区，显式编码可避免文字包依赖 C 位域布局。 */
static void RefereeUI_PackBitsLE(uint8_t *destination, uint32_t offset, uint32_t length, uint32_t value)
{
    uint32_t i;
    for (i = 0U; i < length; ++i)
    {
        if ((value & (1UL << i)) != 0U)
        {
            uint32_t position = offset + i;
            destination[position >> 3] |= (uint8_t)(1U << (position & 0x07U));
        }
    }
}

/* 三字节名称加十二字节属性；位宽或字段顺序变化时需同时修改本编码器。 */
static void RefereeUI_PackTextGraph(const Graph_Data_t *graph, uint8_t output[15])
{
    uint32_t bit = 0U;
    memset(output, 0, 15U);
    memcpy(output, graph->graphic_name, 3U);

    RefereeUI_PackBitsLE(&output[3], bit, 3U, graph->operate_tpye);
    bit += 3U;
    RefereeUI_PackBitsLE(&output[3], bit, 3U, graph->graphic_tpye);
    bit += 3U;
    RefereeUI_PackBitsLE(&output[3], bit, 4U, graph->layer);
    bit += 4U;
    RefereeUI_PackBitsLE(&output[3], bit, 4U, graph->color);
    bit += 4U;
    RefereeUI_PackBitsLE(&output[3], bit, 9U, graph->start_angle);
    bit += 9U;
    RefereeUI_PackBitsLE(&output[3], bit, 9U, graph->end_angle);
    bit += 9U;
    RefereeUI_PackBitsLE(&output[3], bit, 10U, graph->width);
    bit += 10U;
    RefereeUI_PackBitsLE(&output[3], bit, 11U, graph->start_x);
    bit += 11U;
    RefereeUI_PackBitsLE(&output[3], bit, 11U, graph->start_y);
    bit += 11U;
    RefereeUI_PackBitsLE(&output[3], bit, 10U, graph->radius);
    bit += 10U;
    RefereeUI_PackBitsLE(&output[3], bit, 11U, graph->end_x);
    bit += 11U;
    RefereeUI_PackBitsLE(&output[3], bit, 11U, graph->end_y);
}

/* 构造直线属性，不分配图形 ID，也不决定 ADD/CHANGE，均由调用方传入。 */
void RefereeUI_BuildLine(Graph_Data_t *graph, const char name[3], uint32_t operation, uint32_t layer,
                         uint32_t color, uint32_t width, uint32_t start_x, uint32_t start_y, uint32_t end_x,
                         uint32_t end_y)
{
    memset(graph, 0, sizeof(*graph));
    memcpy(graph->graphic_name, name, 3U);
    graph->operate_tpye = operation;
    graph->graphic_tpye = UI_Graph_Line;
    graph->layer = layer;
    graph->color = color;
    graph->width = width;
    graph->start_x = start_x;
    graph->start_y = start_y;
    graph->end_x = end_x;
    graph->end_y = end_y;
}

/* 构造圆形属性，圆心和半径属于应用布局参数。 */
void RefereeUI_BuildCircle(Graph_Data_t *graph, const char name[3], uint32_t operation, uint32_t layer,
                           uint32_t color, uint32_t width, uint32_t center_x, uint32_t center_y,
                           uint32_t radius)
{
    memset(graph, 0, sizeof(*graph));
    memcpy(graph->graphic_name, name, 3U);
    graph->operate_tpye = operation;
    graph->graphic_tpye = UI_Graph_Circle;
    graph->layer = layer;
    graph->color = color;
    graph->width = width;
    graph->start_x = center_x;
    graph->start_y = center_y;
    graph->radius = radius;
}

/* 格式化到固定文字区；协议有 30 字节，本实现保留结尾零，最多 29 字节正文。 */
void RefereeUI_BuildText(String_Data_t *text, const char name[3], uint32_t operation, uint32_t layer,
                         uint32_t color, uint32_t font_size, uint32_t width, uint32_t start_x,
                         uint32_t start_y, const char *format, ...)
{
    uint8_t i;
    va_list arguments;
    memset(text, 0, sizeof(*text));

    /* 文字名称的反向字节序不能随意更改，否则 CHANGE 会定位到不同对象。 */
    for (i = 0U; i < 3U && name[i] != '\0'; ++i)
    {
        text->Graph_Control.graphic_name[2U - i] = (uint8_t)name[i];
    }
    text->Graph_Control.graphic_tpye = UI_Graph_Char;
    text->Graph_Control.operate_tpye = operation;
    text->Graph_Control.layer = layer;
    text->Graph_Control.color = color;
    text->Graph_Control.width = width;
    text->Graph_Control.start_x = start_x;
    text->Graph_Control.start_y = start_y;
    text->Graph_Control.start_angle = font_size;

    va_start(arguments, format);
    vsnprintf((char *)text->show_Data, sizeof(text->show_Data), format, arguments);
    va_end(arguments);
    text->Graph_Control.end_angle = strlen((const char *)text->show_Data);
}

/* 根据图形数量选择交互子命令，发送方为机器人，接收方为对应客户端。 */
void RefereeUI_SendGraphs(const referee_id_t *address, uint8_t count, const Graph_Data_t *graphs)
{
    xFrameHeader header = {0};
    ext_student_interactive_header_data_t interaction;
    uint16_t command = ID_student_interactive;
    uint16_t subcommand;
    uint16_t frame_length;

    if (address == NULL || graphs == NULL)
    {
        return;
    }
    switch (count)
    {
    case 1U:
        subcommand = UI_Data_ID_Draw1;
        break;
    case 2U:
        subcommand = UI_Data_ID_Draw2;
        break;
    case 5U:
        subcommand = UI_Data_ID_Draw5;
        break;
    case 7U:
        subcommand = UI_Data_ID_Draw7;
        break;
    default:
        return;
    }

    memset(s_graph_packet, 0, sizeof(s_graph_packet));
    header.SOF = REFEREE_SOF;
    header.DataLength = (uint16_t)(Interactive_Data_LEN_Head + count * UI_Operate_LEN_PerDraw);
    header.Seq = s_graph_sequence;
    memcpy(s_graph_packet, &header, sizeof(header));
    Append_CRC8_Check_Sum(s_graph_packet, sizeof(header));

    interaction.data_cmd_id = subcommand;
    interaction.sender_ID = address->Robot_ID;
    interaction.receiver_ID = address->Cilent_ID;
    memcpy(s_graph_packet + LEN_HEADER, &command, LEN_CMDID);
    memcpy(s_graph_packet + LEN_HEADER + LEN_CMDID, &interaction, sizeof(interaction));
    /* 保留有效图形链路的位域内存拷贝；更换编译器或协议时要验证完整字节布局。 */
    memcpy(s_graph_packet + LEN_HEADER + LEN_CMDID + Interactive_Data_LEN_Head, graphs,
           count * sizeof(*graphs));

    frame_length = (uint16_t)(LEN_HEADER + LEN_CMDID + header.DataLength + LEN_TAIL);
    Append_CRC16_Check_Sum(s_graph_packet, frame_length);
    RefereeSend(s_graph_packet, frame_length);
    ++s_graph_sequence;
}

/* 文字包：显式小端帧头与地址 + 15 字节图元属性 + 30 字节文字区 + CRC16。 */
void RefereeUI_SendText(const referee_id_t *address, const String_Data_t *text)
{
    uint16_t data_length = Interactive_Data_LEN_Head + UI_Operate_LEN_DrawChar;
    uint16_t frame_length = LEN_HEADER + LEN_CMDID + data_length + LEN_TAIL;
    if (address == NULL || text == NULL)
    {
        return;
    }

    memset(s_text_packet, 0, sizeof(s_text_packet));
    s_text_packet[0] = REFEREE_SOF;
    s_text_packet[1] = (uint8_t)(data_length & 0xFFU);
    s_text_packet[2] = (uint8_t)((data_length >> 8) & 0xFFU);
    s_text_packet[3] = s_text_sequence;
    s_text_packet[4] = Get_CRC8_Check_Sum(s_text_packet, LEN_CRC8, 0xFF);
    s_text_packet[5] = (uint8_t)(ID_student_interactive & 0xFFU);
    s_text_packet[6] = (uint8_t)((ID_student_interactive >> 8) & 0xFFU);
    s_text_packet[7] = (uint8_t)(UI_Data_ID_DrawChar & 0xFFU);
    s_text_packet[8] = (uint8_t)((UI_Data_ID_DrawChar >> 8) & 0xFFU);
    s_text_packet[9] = (uint8_t)(address->Robot_ID & 0xFFU);
    s_text_packet[10] = (uint8_t)((address->Robot_ID >> 8) & 0xFFU);
    s_text_packet[11] = (uint8_t)(address->Cilent_ID & 0xFFU);
    s_text_packet[12] = (uint8_t)((address->Cilent_ID >> 8) & 0xFFU);
    RefereeUI_PackTextGraph(&text->Graph_Control, &s_text_packet[13]);
    memcpy(&s_text_packet[13U + UI_Operate_LEN_PerDraw], text->show_Data, sizeof(text->show_Data));
    Append_CRC16_Check_Sum(s_text_packet, frame_length);
    RefereeSend(s_text_packet, frame_length);
    ++s_text_sequence;
}

/* 删除指定层或全部图层；调用后没有客户端确认，后续 ADD 由应用调度。 */
void RefereeUI_Delete(const referee_id_t *address, uint8_t operation, uint8_t layer)
{
    static RefereeUIDeletePacket packet;
    uint16_t data_length = Interactive_Data_LEN_Head + UI_Operate_LEN_Del;
    if (address == NULL)
    {
        return;
    }

    packet.header.SOF = REFEREE_SOF;
    packet.header.DataLength = data_length;
    packet.header.Seq = s_text_sequence;
    packet.header.CRC8 = Get_CRC8_Check_Sum((uint8_t *)&packet, LEN_CRC8, 0xFF);
    packet.command = ID_student_interactive;
    packet.interaction.data_cmd_id = UI_Data_ID_Del;
    packet.interaction.receiver_ID = address->Cilent_ID;
    packet.interaction.sender_ID = address->Robot_ID;
    packet.operation = operation;
    packet.layer = layer;
    packet.crc16 = Get_CRC16_Check_Sum((uint8_t *)&packet, LEN_HEADER + LEN_CMDID + data_length, 0xFFFF);
    RefereeSend((uint8_t *)&packet, LEN_HEADER + LEN_CMDID + data_length + LEN_TAIL);
    ++s_text_sequence;
}

uint8_t RefereeUI_GetTextSequence(void) { return s_text_sequence; }
