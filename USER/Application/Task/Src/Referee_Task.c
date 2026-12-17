/**
 * @file Referee_Task.c
 * @brief 无人机裁判 UI 应用：布局、业务状态转换、刷新调度与重建。
 * @note 接收解析由 Referee_System 负责，图元构造与发包由 referee_UI 负责。
 */
#include "Referee_Task.h"
#include "Referee_System.h"
#include "referee_UI.h"
#include "Control_Task.h"
#include "VT03.h"
#include "shoot.h"
#include "bsp_uart.h"
#include "cmsis_os.h"
#include "main.h"

#ifndef REFEREE_UI_TX_ENABLE_DEFAULT
#define REFEREE_UI_TX_ENABLE_DEFAULT 1U
#endif

/* 界面布局参数只属于应用层，调整位置、字号时不应修改协议组件。 */
#define UI_AIM_CENTER_X 960U
#define UI_AIM_CENTER_Y 540U
#define UI_AIM_RADIUS 20U
#define UI_STATUS_TEXT_X (UI_AIM_CENTER_X + 530U)
#define UI_PITCH_TEXT_Y (UI_AIM_CENTER_Y + 100U)
#define UI_PITCH_TEXT_SIZE 36U
#define UI_STATUS_TEXT_SIZE 32U
/* 每 50ms 更新一项文字，七项轮询；首次 ADD 单独按 40ms 间隔发送。 */
#define UI_TEXT_REFRESH_INTERVAL_MS 50U
#define UI_TEXT_CREATE_INTERVAL_MS 40U
#define UI_TASK_INTERVAL_MS 10U

/* 日常刷新顺序；首次建立文字的顺序由 creation_order 单独指定。 */
typedef enum
{
    UI_TEXT_PITCH,
    UI_TEXT_VT03,
    UI_TEXT_FIRE_MODE,
    UI_TEXT_GIMBAL_ENABLE,
    UI_TEXT_FRICTION_CURRENT,
    UI_TEXT_LOADER_CURRENT,
    UI_TEXT_RECOVERY,
    UI_TEXT_COUNT
} RefereeUIStatusText;

/* 本任务的界面状态；BSP 只通过公开接口请求重建，不直接操作此结构。 */
typedef struct
{
    Referee_System_Info_TypeDef *referee; /* 接收组件的共享结果，不是数据副本。 */
    uint8_t aim_group_added;             /* 已提交准线 ADD，不代表客户端已显示。 */
    uint8_t last_key_g;                  /* 用于识别 G 键按下边沿。 */
    volatile uint8_t rebuild_requested;  /* 可由串口恢复路径异步置位；不是请求队列。 */
    uint8_t text_refresh_index;          /* 下一项要刷新的状态文字。 */
    uint32_t last_text_refresh_tick_ms;
    uint16_t last_robot_id;              /* 上次有效地址，用于检测身份变化。 */
    uint16_t last_client_id;
} RefereeUIAppContext;

static RefereeUIAppContext s_ui;
uint8_t g_referee_ui_tx_enabled = REFEREE_UI_TX_ENABLE_DEFAULT;
Referee_UI_Debug_t g_referee_ui_debug;

/* 只置位，不在串口回调中绘图、等待或发送；重建统一由任务执行。 */
void Referee_UI_RequestRefresh(void) { s_ui.rebuild_requested = 1U; }

/* 调试镜像只用于观察本地状态，序号显示的是文字/删除包序号。 */
static void RefereeUIApp_UpdateDebug(void)
{
    g_referee_ui_debug.ui_tx_enabled = g_referee_ui_tx_enabled;
    g_referee_ui_debug.aim_group_added = s_ui.aim_group_added;
    g_referee_ui_debug.ui_seq = RefereeUI_GetTextSequence();
}

/* 身份升级入口：依据裁判原始 robot_id 映射客户端，不修改接收的身份数据。
 * 当前分支使用十进制机器人编号；角色、阵营或客户端规则变化时需同步调整。
 */
static void RefereeUIApp_UpdateAddress(void)
{
    referee_id_t *address = &s_ui.referee->referee_id;
    uint16_t robot_id = s_ui.referee->robot_status.robot_id;
    if (robot_id == 0U)
    {
        /* 保留旧策略：ID 为零时沿用已知地址；地址有效不等于通信在线。 */
        return;
    }

    address->Robot_Color = (robot_id > 7U) ? Robot_Blue : Robot_Red;
    address->Robot_ID = robot_id;
    switch (robot_id)
    {
    case 1U:
        address->Cilent_ID = CLIENT_RED_HERO_ID;
        break;
    case 2U:
        address->Cilent_ID = CLIENT_RED_ENGINEER_ID;
        break;
    case 3U:
        address->Cilent_ID = CLIENT_RED_3_INFANTEY_ID;
        break;
    case 4U:
        address->Cilent_ID = CLIENT_RED_4_INFANTEY_ID;
        break;
    case 5U:
        address->Cilent_ID = CLIENT_RED_5_INFANTEY_ID;
        break;
    case 6U:
        address->Cilent_ID = CLIENT_RED_AERIAL_INFANTEY_ID;
        break;
    case 101U:
        address->Cilent_ID = CLIENT_BLUE_HERO_ID;
        break;
    case 102U:
        address->Cilent_ID = CLIENT_BLUE_ENGINEER_ID;
        break;
    case 103U:
        address->Cilent_ID = CLIENT_BLUE_3_INFANTEY_ID;
        break;
    case 104U:
        address->Cilent_ID = CLIENT_BLUE_4_INFANTEY_ID;
        break;
    case 105U:
        address->Cilent_ID = CLIENT_BLUE_5_INFANTEY_ID;
        break;
    case 106U:
        address->Cilent_ID = CLIENT_BLUE_AERIAL_INFANTEY_ID;
        break;
    default:
        address->Cilent_ID = 0U;
        break;
    }
    address->Receiver_Robot_ID = 0U;
    g_referee_ui_debug.robot_color = address->Robot_Color;
    g_referee_ui_debug.robot_id = address->Robot_ID;
    g_referee_ui_debug.client_id = address->Cilent_ID;
    g_referee_ui_debug.receiver_robot_id = address->Receiver_Robot_ID;
}

/* 七图准线共用稳定的三字节名称，后续 CHANGE/DELETE 依靠名称定位对象。 */
static void RefereeUIApp_DrawAim(uint32_t operation)
{
    Graph_Data_t graphs[7];
    uint16_t cx = UI_AIM_CENTER_X;
    uint16_t cy = UI_AIM_CENTER_Y;
    RefereeUI_BuildCircle(&graphs[0], "aim", operation, 2U, UI_Color_Main, 2U, cx, cy, UI_AIM_RADIUS);
    RefereeUI_BuildLine(&graphs[1], "aml", operation, 2U, UI_Color_Main, 2U, cx, cy + 20U, cx, cy - 20U);
    RefereeUI_BuildLine(&graphs[2], "amh", operation, 2U, UI_Color_Main, 2U, cx - 20U, cy, cx + 20U, cy);
    /* 上方阶梯准线用于补偿弹着点高于光学中心的情况。 */
    RefereeUI_BuildLine(&graphs[3], "a01", operation, 1U, UI_Color_Main, 2U, cx, cy + 28U, cx, cy + 110U);
    RefereeUI_BuildLine(&graphs[4], "a02", operation, 1U, UI_Color_Main, 2U, cx - 18U, cy + 42U, cx + 18U,
                        cy + 42U);
    RefereeUI_BuildLine(&graphs[5], "a03", operation, 1U, UI_Color_Main, 2U, cx - 26U, cy + 70U, cx + 26U,
                        cy + 70U);
    RefereeUI_BuildLine(&graphs[6], "a04", operation, 1U, UI_Color_Main, 2U, cx - 36U, cy + 98U, cx + 36U,
                        cy + 98U);
    RefereeUI_SendGraphs(&s_ui.referee->referee_id, 7U, graphs);

    g_referee_ui_debug.circle_x = UI_AIM_CENTER_X;
    g_referee_ui_debug.circle_y = UI_AIM_CENTER_Y;
    g_referee_ui_debug.circle_radius = UI_AIM_RADIUS;
    g_referee_ui_debug.circle_color = UI_Color_Main;
    g_referee_ui_debug.circle_layer = 2U;
}

/* 业务数据和显示含义在此转换，组件不读取控制任务、VT03 或通信状态。
 * operation 首次为 ADD，轮询为 CHANGE；这些本地状态没有客户端回执。
 */
static void RefereeUIApp_DrawStatusText(RefereeUIStatusText item, uint32_t operation)
{
    String_Data_t text;
    uint32_t color = UI_Color_White;
    switch (item)
    {
    case UI_TEXT_PITCH:
        RefereeUI_BuildText(&text, "pit", operation, 3U, UI_Color_Cyan, UI_PITCH_TEXT_SIZE, 2U,
                            UI_STATUS_TEXT_X, UI_PITCH_TEXT_Y, "P%.1f", (double)g_ui_pitch_deg);
        break;
    case UI_TEXT_VT03:
    {
        static const char heartbeat_chars[4] = {'|', '/', '-', '\\'};
        char heartbeat = heartbeat_chars[(HAL_GetTick() / 200U) & 0x03U];
        color = UI_Color_Green;
        if (vt03_info.is_lost)
        {
            color = UI_Color_Purplish_red;
            heartbeat = 'X';
        }
        RefereeUI_BuildText(&text, "v03", operation, 3U, color, UI_STATUS_TEXT_SIZE, 2U, UI_STATUS_TEXT_X,
                            UI_PITCH_TEXT_Y - 40U, "VT:%s %c", vt03_info.is_lost ? "OFF" : "ON", heartbeat);
        break;
    }
    case UI_TEXT_FIRE_MODE:
    {
        /* 显示选定射击模式；反转状态优先，并用摩擦轮状态决定提示颜色。 */
        const char *mode = "STOP";
        if (g_ui_loader_mode_state == LOAD_REVERSE)
        {
            color = UI_Color_Purplish_red;
            mode = "REV";
        }
        else if (g_ui_fire_mode_selected == LOAD_1_BULLET)
        {
            color = (g_ui_friction_state == FRICTION_ON) ? UI_Color_Green : UI_Color_White;
            mode = "SINGLE";
        }
        else if (g_ui_fire_mode_selected == LOAD_3_BULLET)
        {
            color = (g_ui_friction_state == FRICTION_ON) ? UI_Color_Green : UI_Color_White;
            mode = "TRIPLE";
        }
        else if (g_ui_fire_mode_selected == LOAD_BURSTFIRE)
        {
            color = (g_ui_friction_state == FRICTION_ON) ? UI_Color_Green : UI_Color_White;
            mode = "BURST";
        }
        else
        {
            color = (g_ui_friction_state == FRICTION_ON) ? UI_Color_White : UI_Color_Purplish_red;
        }
        RefereeUI_BuildText(&text, "fmd", operation, 3U, color, UI_STATUS_TEXT_SIZE, 2U, UI_STATUS_TEXT_X,
                            UI_PITCH_TEXT_Y - 120U, "FM:%s", mode);
        break;
    }
    case UI_TEXT_GIMBAL_ENABLE:
        color = g_ui_gimbal_enabled_state ? UI_Color_Green : UI_Color_Purplish_red;
        RefereeUI_BuildText(&text, "gmb", operation, 3U, color, UI_STATUS_TEXT_SIZE, 2U, UI_STATUS_TEXT_X,
                            UI_PITCH_TEXT_Y - 80U, "GM:%s", g_ui_gimbal_enabled_state ? "ON" : "OFF");
        break;
    case UI_TEXT_FRICTION_CURRENT:
        RefereeUI_BuildText(&text, "fct", operation, 3U, UI_Color_White, UI_STATUS_TEXT_SIZE, 2U,
                            UI_STATUS_TEXT_X, UI_PITCH_TEXT_Y - 160U, "FC:%d", (int)g_ui_friction_current);
        break;
    case UI_TEXT_LOADER_CURRENT:
        RefereeUI_BuildText(&text, "lct", operation, 3U, UI_Color_White, UI_STATUS_TEXT_SIZE, 2U,
                            UI_STATUS_TEXT_X, UI_PITCH_TEXT_Y - 200U, "LC:%d", (int)g_ui_loader_current);
        break;
    case UI_TEXT_RECOVERY:
    {
        /* 恢复后三秒高亮，之后显示累计恢复次数，不把恢复次数当作在线状态。 */
        const BSP_UART_Comm_State_t *comm = BSP_UART_GetCommState();
        uint32_t now_ms = HAL_GetTick();
        uint8_t recent_recovery;
        if (comm == NULL)
        {
            return;
        }
        recent_recovery =
            (((comm->referee_recover_count > 0U) && (now_ms - comm->referee_last_recover_tick_ms < 3000U)) ||
             ((comm->vt03_recover_count > 0U) && (now_ms - comm->vt03_last_recover_tick_ms < 3000U)))
                ? 1U
                : 0U;
        if (recent_recovery != 0U)
        {
            color = UI_Color_Yellow;
        }
        else if (comm->referee_recover_count > 0U || comm->vt03_recover_count > 0U)
        {
            color = UI_Color_Orange;
        }
        RefereeUI_BuildText(&text, "rcv", operation, 3U, color, UI_STATUS_TEXT_SIZE, 2U, UI_STATUS_TEXT_X,
                            UI_PITCH_TEXT_Y - 240U, "RC:R%lu V%lu%s",
                            (unsigned long)comm->referee_recover_count,
                            (unsigned long)comm->vt03_recover_count, recent_recovery ? " *" : "");
        break;
    }
    default:
        return;
    }
    RefereeUI_SendText(&s_ui.referee->referee_id, &text);
}

/* 首次创建全部文字；创建顺序和间隔保留区域赛有效链路的行为。 */
static void RefereeUIApp_CreateStatusText(void)
{
    static const RefereeUIStatusText creation_order[UI_TEXT_COUNT] = {UI_TEXT_PITCH,
                                                                      UI_TEXT_VT03,
                                                                      UI_TEXT_GIMBAL_ENABLE,
                                                                      UI_TEXT_FIRE_MODE,
                                                                      UI_TEXT_FRICTION_CURRENT,
                                                                      UI_TEXT_LOADER_CURRENT,
                                                                      UI_TEXT_RECOVERY};
    uint8_t i;
    for (i = 0U; i < UI_TEXT_COUNT; ++i)
    {
        RefereeUIApp_DrawStatusText(creation_order[i], UI_Graph_ADD);
        if (i + 1U < UI_TEXT_COUNT)
        {
            osDelay(UI_TEXT_CREATE_INTERVAL_MS);
        }
    }
}

/* 先绑定裁判状态再访问地址；此函数不配置串口，也不等待裁判上线。 */
static void RefereeUIApp_Init(void)
{
    s_ui.referee = &Referee_System_Info;
    /* 保留兼容元数据：表示应用执行了初始化，不是接收在线标志。 */
    s_ui.referee->init_flag = 1U;
    RefereeUIApp_UpdateDebug();
    RefereeUIApp_UpdateAddress();
    if (g_referee_ui_tx_enabled == 0U)
    {
        return;
    }

    s_ui.aim_group_added = 0U;
    s_ui.last_text_refresh_tick_ms = HAL_GetTick();
    s_ui.text_refresh_index = 0U;
    s_ui.last_robot_id = s_ui.referee->referee_id.Robot_ID;
    s_ui.last_client_id = s_ui.referee->referee_id.Cilent_ID;
    if (s_ui.last_robot_id == 0U || s_ui.last_client_id == 0U)
    {
        /* 启动时没有身份则暂不发送，主循环在取得有效地址后补建界面。 */
        return;
    }

    RefereeUI_Delete(&s_ui.referee->referee_id, UI_Data_Del_ALL, 0U);
    osDelay(200U);
    RefereeUIApp_DrawAim(UI_Graph_ADD);
    s_ui.aim_group_added = 1U;
    g_referee_ui_debug.last_graph_op = UI_Graph_ADD;
    ++g_referee_ui_debug.ui_send_count;
    g_referee_ui_debug.last_send_tick_ms = HAL_GetTick();
    /* 保留启动时准线双发及间隔，暂不在注释整理阶段改变传输行为。 */
    osDelay(150U);
    RefereeUIApp_DrawAim(UI_Graph_ADD);
    osDelay(UI_TEXT_CREATE_INTERVAL_MS);
    RefereeUIApp_CreateStatusText();
    g_referee_ui_debug.last_graph_op = UI_Graph_ADD;
    ++g_referee_ui_debug.ui_send_count;
    g_referee_ui_debug.last_send_tick_ms = HAL_GetTick();
}

/* 单轮调度：地址/G 键/恢复事件触发重建，否则按时间轮询一项文字。 */
static void RefereeUIApp_Update(void)
{
    uint16_t robot_id;
    uint16_t client_id;
    uint8_t address_valid;
    uint8_t key_g;
    RefereeUIApp_UpdateAddress();
    if (g_referee_ui_tx_enabled == 0U)
    {
        RefereeUIApp_UpdateDebug();
        return;
    }

    robot_id = s_ui.referee->referee_id.Robot_ID;
    client_id = s_ui.referee->referee_id.Cilent_ID;
    /* 这里只判断发送目标是否可用；串口接收在线与 CRC 校验是另外两层状态。 */
    address_valid = (robot_id != 0U && client_id != 0U) ? 1U : 0U;
    if (address_valid != 0U)
    {
        if (s_ui.last_robot_id != 0U && (s_ui.last_robot_id != robot_id || s_ui.last_client_id != client_id))
        {
            s_ui.rebuild_requested = 1U;
        }
        s_ui.last_robot_id = robot_id;
        s_ui.last_client_id = client_id;
    }
    else
    {
        s_ui.aim_group_added = 0U;
        s_ui.text_refresh_index = 0U;
        s_ui.last_text_refresh_tick_ms = HAL_GetTick();
        s_ui.last_robot_id = 0U;
        s_ui.last_client_id = 0U;
    }

    /* 长按不连续重建；只有在线 VT03 的 G 键按下边沿触发一次请求。 */
    key_g = (!vt03_info.is_lost && vt03_info.parsed.key.g != 0U) ? 1U : 0U;
    if (key_g != 0U && s_ui.last_key_g == 0U)
    {
        s_ui.rebuild_requested = 1U;
    }
    s_ui.last_key_g = key_g;

    if (address_valid != 0U && s_ui.rebuild_requested != 0U)
    {
        /* 先删除旧对象，再由下方 ADD 分支重建；删除没有客户端确认。 */
        RefereeUI_Delete(&s_ui.referee->referee_id, UI_Data_Del_ALL, 0U);
        s_ui.aim_group_added = 0U;
        s_ui.text_refresh_index = 0U;
        s_ui.last_text_refresh_tick_ms = 0U;
        osDelay(120U);
        s_ui.rebuild_requested = 0U;
    }
    if (address_valid != 0U && s_ui.aim_group_added == 0U)
    {
        RefereeUIApp_DrawAim(UI_Graph_ADD);
        osDelay(UI_TEXT_CREATE_INTERVAL_MS);
        RefereeUIApp_CreateStatusText();
        s_ui.aim_group_added = 1U;
        g_referee_ui_debug.last_graph_op = UI_Graph_ADD;
        ++g_referee_ui_debug.ui_send_count;
        g_referee_ui_debug.last_send_tick_ms = HAL_GetTick();
        s_ui.last_text_refresh_tick_ms = HAL_GetTick();
    }
    else if (address_valid != 0U &&
             HAL_GetTick() - s_ui.last_text_refresh_tick_ms >= UI_TEXT_REFRESH_INTERVAL_MS)
    {
        RefereeUIApp_DrawStatusText((RefereeUIStatusText)s_ui.text_refresh_index, UI_Graph_Change);
        s_ui.last_text_refresh_tick_ms = HAL_GetTick();
        s_ui.text_refresh_index = (uint8_t)((s_ui.text_refresh_index + 1U) % UI_TEXT_COUNT);
        ++g_referee_ui_debug.ui_send_count;
        g_referee_ui_debug.last_send_tick_ms = s_ui.last_text_refresh_tick_ms;
    }
    RefereeUIApp_UpdateDebug();
}

/* FreeRTOS 注册的任务入口；初始化和业务更新均走同一应用状态。 */
void Referee_Task(void const *argument)
{
    (void)argument;
    RefereeUIApp_Init();
    for (;;)
    {
        RefereeUIApp_Update();
        osDelay(UI_TASK_INTERVAL_MS);
    }
}
