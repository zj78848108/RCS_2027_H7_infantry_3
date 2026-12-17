/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Referee_System.c
  * @brief          : 裁判数据接收组件：帧校验、命令分发与字段解析。
  * @author         : GrassFan Wang
  * @date           : 2025/1/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : to be tested
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "Referee_System.h"
#include "CRC.h"
#include "string.h"

/* Exported variables ---------------------------------------------------------*/
/**
 * @brief USART1 的 DMA 双缓冲，放在 AXI SRAM 并按 32 字节对齐以配合缓存维护。
 */
__attribute__((section (".AXI_SRAM"), aligned(32))) uint8_t Referee_System_Info_MultiRx_Buf[2][160];




/**
 * @brief 裁判接收结果的共享实例；UI 应用读取 robot_status.robot_id 进行寻址。
 */
Referee_System_Info_TypeDef Referee_System_Info;
/* Private function prototypes -----------------------------------------------*/
static uint32_t bit8TObit32(uint8_t change_info[4]);
static uint64_t bit8TObit64(uint8_t change_info[8]);
static float    bit8TOfloat32(uint8_t change_info[4]);
static uint8_t bit32TObit8(uint8_t Index_need,uint32_t bit32);
static int16_t bit8TObit16(uint8_t change_info[2]);
static uint8_t bit16TObit8(uint8_t Index_need,int16_t bit16);
static void Referee_System_Info_Update(const uint8_t *Buff,Referee_System_Info_TypeDef *Referee_System_Info);

Referee_Debug_Info_t g_referee_debug_info;

/**
  * @brief 校验当前接收块内的完整裁判帧，校验通过后再按命令更新结果。
  * @param Buff DMA 接收块，只读；由 BSP 在缓存失效处理后传入。
  * @param rx_len 本次实际接收长度，不是固定缓冲区容量。
  * @note 当前不保存跨回调的半帧，遇到错误帧头或头 CRC 错误会结束本块解析。
  */
void Referee_System_Frame_Update(const uint8_t *Buff, uint16_t rx_len)
{
  uint16_t data_len_field;
  uint16_t frame_len;

  g_referee_debug_info.rx_event_count++;
  g_referee_debug_info.last_rx_size = rx_len;
  g_referee_debug_info.last_frame_len = 0U;

  if (Buff == NULL)
  {
    return;
  }

  if (rx_len > REFEREE_RXBUF_MAX_LEN)
  {
    rx_len = REFEREE_RXBUF_MAX_LEN;
  }
  memcpy(g_referee_debug_info.last_raw_data, Buff, rx_len);

  Referee_System_Info.Index = 0U;
  Referee_System_Info.DataLength = 0U;

  while ((Referee_System_Info.Index + FrameHeader_Length) <= rx_len)
  {
    if (Buff[Referee_System_Info.Index] != 0xA5U)
    {
      g_referee_debug_info.header_miss_count++;
      break;
    }

    if (Verify_CRC8_Check_Sum((uint8_t *)&Buff[Referee_System_Info.Index], FrameHeader_Length) != true)
    {
      g_referee_debug_info.crc8_fail_count++;
      break;
    }
    g_referee_debug_info.crc8_ok_count++;

    /* 帧头长度字段仅表示数据段，完整帧还包含帧头、命令码和尾 CRC16。 */
    data_len_field = (uint16_t)((Buff[Referee_System_Info.Index + 2] << 8) |
                                 Buff[Referee_System_Info.Index + 1]);
    frame_len = (uint16_t)(data_len_field + FrameHeader_Length + CMDID_Length + CRC16_Length);

    if (frame_len < (FrameHeader_Length + CMDID_Length + CRC16_Length))
    {
      g_referee_debug_info.frame_length_error_count++;
      break;
    }

    if ((Referee_System_Info.Index + frame_len) > rx_len)
    {
      g_referee_debug_info.index_overflow_count++;
      break;
    }

    Referee_System_Info.DataLength = frame_len;
    g_referee_debug_info.last_frame_len = frame_len;

    if (Verify_CRC16_Check_Sum((uint8_t *)&Buff[Referee_System_Info.Index], frame_len) == true)
    {
      g_referee_debug_info.crc16_ok_count++;
      Referee_System_Info_Update(Buff, &Referee_System_Info);
    }
    else
    {
      g_referee_debug_info.crc16_fail_count++;
    }

    Referee_System_Info.Index += frame_len;
  }

}

/**
  * @brief 按命令码解析有效载荷，不处理 UI 布局或业务模式。
  * @param Buff 已通过整帧 CRC16 校验的接收块。
  * @param Referee_System_Info Index 指向当前帧，DataLength 为完整帧长度。
  * @note 升级协议须同步修改头文件类型、命令码和此处偏移；CRC 正确不代表字段布局正确。
  *       旧固定字段分支尚未逐项检查最小载荷长度，新增/升级分支应补齐长度校验。
  */
static void Referee_System_Info_Update(const uint8_t *Buff,Referee_System_Info_TypeDef *Referee_System_Info)
{
  const uint8_t *payload = &Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length];
  uint16_t payload_len = 0U;
  uint16_t copy_len = 0U;

  if (Referee_System_Info->DataLength > (FrameHeader_Length + CMDID_Length + CRC16_Length))
  {
    payload_len = (uint16_t)(Referee_System_Info->DataLength - FrameHeader_Length - CMDID_Length - CRC16_Length);
  }

  switch (bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length]))
  {
#ifdef GAME_STATUS_ID 
    case GAME_STATUS_ID:
				Referee_System_Info->game_status.game_type         =  Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length] & 0x0F  ;
				Referee_System_Info->game_status.game_progress     = (Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length] & 0xF0) >> 4  ;
				Referee_System_Info->game_status.stage_remain_time = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 1]);
				Referee_System_Info->game_status.SyncTimeStamp     = bit8TObit64(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 3]);
    break;
#endif

#ifdef GAME_RESULT_ID
		case GAME_RESULT_ID:
		    Referee_System_Info->game_result.winner = Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length];
		break;
#endif

	#ifdef GAME_ROBOTHP_ID
    case GAME_ROBOTHP_ID:
        /* 阵容变更时同时核对血量字段顺序、保留位和总长度，不能只改成员名称。 */
				Referee_System_Info->game_robot_HP.ally_1_robot_HP = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length]);
				Referee_System_Info->game_robot_HP.ally_2_robot_HP = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 2]);
				Referee_System_Info->game_robot_HP.ally_3_robot_HP = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 4]);
				Referee_System_Info->game_robot_HP.ally_4_robot_HP = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 6]);
				Referee_System_Info->game_robot_HP.reserved        = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 8]);
				Referee_System_Info->game_robot_HP.ally_7_robot_HP = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 10]);
				Referee_System_Info->game_robot_HP.ally_outpost_HP = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 12]);
				Referee_System_Info->game_robot_HP.ally_base_HP    = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 14]);
    break;
#endif

#ifdef EVENE_DATA_ID
    case EVENE_DATA_ID:
        Referee_System_Info->event_data.event_data = bit8TObit32(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length]);
    break;
#endif

#ifdef REFEREE_WARNING_ID
    case REFEREE_WARNING_ID:
				Referee_System_Info->referee_warning.level = Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length];
				Referee_System_Info->referee_warning.offending_robot_id = Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length+1];
				Referee_System_Info->referee_warning.count = Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length+2];
	  break;
#endif

#ifdef DART_INFO_ID
    case DART_INFO_ID:
        Referee_System_Info->dart_info.dart_remaining_time = Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length];
		    Referee_System_Info->dart_info.dart_info = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length+1]);
		break;
#endif

#ifdef ROBOT_STATUS_ID
    case ROBOT_STATUS_ID:
        /* 保留裁判原始身份；身份到客户端的映射由 Referee_Task 完成。 */
		    Referee_System_Info->robot_status.robot_id  = 	 Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length];
		    Referee_System_Info->robot_status.robot_level =  Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 1];
		    Referee_System_Info->robot_status.current_HP =   bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 2]);
		    Referee_System_Info->robot_status.maximum_HP =   bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 4]);
		    Referee_System_Info->robot_status.shooter_barrel_cooling_value =  bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 6]);
		    Referee_System_Info->robot_status.shooter_barrel_heat_limit =     bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 8]);
		    Referee_System_Info->robot_status.chassis_power_limit =           bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 10]);
        Referee_System_Info->robot_status.mains_power_gimbal_output  = (Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 12] & 0x01);
        Referee_System_Info->robot_status.mains_power_chassis_output = (Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 12] & 0x02) >> 1;
        Referee_System_Info->robot_status.mains_power_shooter_output = (Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 12] & 0x04) >> 2;
    break;
#endif

#ifdef POWER_HEAT_ID
    case POWER_HEAT_ID:
				Referee_System_Info->power_heat_data.buffer_energy      = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 8]);
				Referee_System_Info->power_heat_data.shooter_17mm_1_barrel_heat = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 10]);
				Referee_System_Info->power_heat_data.shooter_42mm_barrel_heat   = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 12]);
    break;
#endif

#ifdef ROBOT_POSITION_ID
    case ROBOT_POSITION_ID:
				Referee_System_Info->robot_pos.x     = bit8TOfloat32(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length]);
				Referee_System_Info->robot_pos.y     = bit8TOfloat32(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 4]);
				Referee_System_Info->robot_pos.angle = bit8TOfloat32(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 8]);
    break;
#endif

#ifdef ROBOT_BUFF_ID
    case ROBOT_BUFF_ID:
				Referee_System_Info->buff.recovery_buff = Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length];
				Referee_System_Info->buff.cooling_buff  = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 1]);
				Referee_System_Info->buff.defence_buff  = Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 3];
				Referee_System_Info->buff.vulnerability_buff  = Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 4];
				Referee_System_Info->buff.attack_buff = bit8TObit16 (&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 5]);
				Referee_System_Info->buff.remaining_energy = Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 7];
    break;
#endif

#ifdef ROBOT_HURT_ID
    case ROBOT_HURT_ID:
      Referee_System_Info->hurt_data.armor_id  = Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length] & 0x0F ;
      Referee_System_Info->hurt_data.HP_deduction_reason = (Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length] & 0xF0) >>4;
    break;
#endif

#ifdef SHOOT_DATA_ID
    case SHOOT_DATA_ID:
      Referee_System_Info->shoot_data.bullet_type  = Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length];
      Referee_System_Info->shoot_data.shooter_number   = Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 1];
      Referee_System_Info->shoot_data.launching_frequency  = Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 2];
      Referee_System_Info->shoot_data.initial_speed = bit8TOfloat32(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 3]);
    break;
#endif

#ifdef PROJECTILE_ALLOWANCE_ID
    case PROJECTILE_ALLOWANCE_ID:
      Referee_System_Info->projectile_allowance.projectile_allowance_17mm = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length]);
      Referee_System_Info->projectile_allowance.projectile_allowance_42mm = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 2]);
      Referee_System_Info->projectile_allowance.remaining_gold_coin       = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 4]);
    break;
#endif

#ifdef RFID_STATUS_ID
    case RFID_STATUS_ID:
      Referee_System_Info->rfid_status.rfid_status = bit8TObit32(&Buff[Referee_System_Info->Index+FrameHeader_Length+CMDID_Length]);
      Referee_System_Info->rfid_status.rfid_status_2 = Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 4];
    break;
#endif

#ifdef DART_CLIENT_CMD_ID
    case DART_CLIENT_CMD_ID:
      Referee_System_Info->dart_client_cmd.dart_launch_opening_status = Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length];
      Referee_System_Info->dart_client_cmd.reserved = Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 1];
      Referee_System_Info->dart_client_cmd.target_change_time = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 2]);
      Referee_System_Info->dart_client_cmd.latest_launch_cmd_time = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 4]);
    break;
#endif

#ifdef GROUND_ROBOT_POSITION_ID
    case GROUND_ROBOT_POSITION_ID:
        /* 角色对应位置和固定字节偏移相关，机器人合并可能改变整段布局。 */
      Referee_System_Info->ground_robot_position.hero_x       = bit8TOfloat32(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length]);
      Referee_System_Info->ground_robot_position.hero_y       = bit8TOfloat32(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 4]);
      Referee_System_Info->ground_robot_position.engineer_x   = bit8TOfloat32(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 8]);
      Referee_System_Info->ground_robot_position.engineer_y   = bit8TOfloat32(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 12]);
      Referee_System_Info->ground_robot_position.standard_3_x = bit8TOfloat32(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 16]);
      Referee_System_Info->ground_robot_position.standard_3_y = bit8TOfloat32(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 20]);
      Referee_System_Info->ground_robot_position.standard_4_x = bit8TOfloat32(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 24]);
      Referee_System_Info->ground_robot_position.standard_4_y = bit8TOfloat32(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 28]);
      Referee_System_Info->ground_robot_position.reserved_1   = bit8TOfloat32(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 32]);
      Referee_System_Info->ground_robot_position.reserved_2   = bit8TOfloat32(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 36]);
    break;
#endif

#ifdef RADAR_MARAKING_DATA_ID
	 case RADAR_MARAKING_DATA_ID :
     Referee_System_Info->radar_mark_data.mark_progress = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length]);
     
   break;
#endif
	
#ifdef SENTRY_INFO_ID
	 case SENTRY_INFO_ID:
		 Referee_System_Info->sentry_info.sentry_info   = bit8TObit32(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length]);
	   Referee_System_Info->sentry_info.sentry_info_2 = bit8TObit16(&Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length + 4]);
	   
	 break;
#endif
#ifdef RADAR_INFO_ID
	 case RADAR_INFO_ID:
		 Referee_System_Info->radar_info.radar_info = Buff[Referee_System_Info->Index + FrameHeader_Length + CMDID_Length];
	 break;
#endif	 

#ifdef INTERACTIVE_DATA_ID
    case INTERACTIVE_DATA_ID:
    {
      /* 交互数据前六字节是子命令、发送方和接收方，剩余部分限长保存。 */
      uint16_t interaction_data_len;
      uint16_t user_len;
      if (payload_len < 6U)
      {
        break;
      }
      Referee_System_Info->robot_interaction_data.data_cmd_id = bit8TObit16((uint8_t *)&payload[0]);
      Referee_System_Info->robot_interaction_data.sender_id = bit8TObit16((uint8_t *)&payload[2]);
      Referee_System_Info->robot_interaction_data.receiver_id = bit8TObit16((uint8_t *)&payload[4]);

      interaction_data_len = (uint16_t)(Referee_System_Info->DataLength - FrameHeader_Length - CMDID_Length - CRC16_Length);
      user_len = (interaction_data_len > 6U) ? (uint16_t)(interaction_data_len - 6U) : 0U;
      if (user_len > sizeof(Referee_System_Info->robot_interaction_data.user_data))
      {
        user_len = sizeof(Referee_System_Info->robot_interaction_data.user_data);
      }
      memset(Referee_System_Info->robot_interaction_data.user_data, 0, sizeof(Referee_System_Info->robot_interaction_data.user_data));
      memcpy(Referee_System_Info->robot_interaction_data.user_data, &payload[6], user_len);
      break;
    }
#endif

#ifdef CUSTOM_CONTROLLER_ID
    case CUSTOM_CONTROLLER_ID:
      /* 直接拷贝结构的分支依赖紧凑布局；改字段时同步检查 sizeof 和协议字节序。 */
      memset(&Referee_System_Info->custom_controller_data, 0, sizeof(custom_robot_data_t));
      copy_len = (payload_len < sizeof(custom_robot_data_t)) ? payload_len : sizeof(custom_robot_data_t);
      memcpy(&Referee_System_Info->custom_controller_data, payload, copy_len);
    break;
#endif

#ifdef MINIMAP_INTERACTIVE_ID
    case MINIMAP_INTERACTIVE_ID:
      if (payload_len < 12U)
      {
        break;
      }
      Referee_System_Info->map_command.target_position_x = bit8TOfloat32((uint8_t *)&payload[0]);
      Referee_System_Info->map_command.target_position_y = bit8TOfloat32((uint8_t *)&payload[4]);
      Referee_System_Info->map_command.commd_keyboard = payload[8];
      Referee_System_Info->map_command.target_robot_ID = payload[9];
      Referee_System_Info->map_command.cmd_source = bit8TObit16((uint8_t *)&payload[10]);
    break;
#endif

#ifdef MINIMAP_RECV_ID
    case MINIMAP_RECV_ID:
      memset(&Referee_System_Info->map_robot_data, 0, sizeof(ext_client_map_command_t));
      copy_len = (payload_len < sizeof(ext_client_map_command_t)) ? payload_len : sizeof(ext_client_map_command_t);
      memcpy(&Referee_System_Info->map_robot_data, payload, copy_len);
    break;
#endif

#ifdef CUSTOM_CONTROLLER_INTERACTIVE_ID
    case CUSTOM_CONTROLLER_INTERACTIVE_ID:
      memset(&Referee_System_Info->keyboard_mouse_control, 0, sizeof(custom_client_data_t));
      copy_len = (payload_len < sizeof(custom_client_data_t)) ? payload_len : sizeof(custom_client_data_t);
      memcpy(&Referee_System_Info->keyboard_mouse_control, payload, copy_len);
    break;
#endif

#ifdef MAP_SENTRY_DATA_ID
    case MAP_SENTRY_DATA_ID:
      memset(&Referee_System_Info->map_sentry_data, 0, sizeof(map_sentry_data_t));
      copy_len = (payload_len < sizeof(map_sentry_data_t)) ? payload_len : sizeof(map_sentry_data_t);
      memcpy(&Referee_System_Info->map_sentry_data, payload, copy_len);
    break;
#endif

#ifdef MAP_ROBOT_DATA_ID
    case MAP_ROBOT_DATA_ID:
      memset(&Referee_System_Info->custom_info, 0, sizeof(custom_info_t));
      copy_len = (payload_len < sizeof(custom_info_t)) ? payload_len : sizeof(custom_info_t);
      memcpy(&Referee_System_Info->custom_info, payload, copy_len);
    break;
#endif

#ifdef CUSTOM_CONTROLLER_RECV_ID
    case CUSTOM_CONTROLLER_RECV_ID:
      memset(&Referee_System_Info->custom_controller_recv_data, 0, sizeof(robot_custom_data_t));
      copy_len = (payload_len < sizeof(robot_custom_data_t)) ? payload_len : sizeof(robot_custom_data_t);
      memcpy(&Referee_System_Info->custom_controller_recv_data, payload, copy_len);
    break;
#endif

#ifdef ROBOT_TO_CUSTOM_CLIENT_ID
    case ROBOT_TO_CUSTOM_CLIENT_ID:
      memset(&Referee_System_Info->robot_to_custom_client_data, 0, sizeof(robot_custom_data_2_t));
      copy_len = (payload_len < sizeof(robot_custom_data_2_t)) ? payload_len : sizeof(robot_custom_data_2_t);
      memcpy(&Referee_System_Info->robot_to_custom_client_data, payload, copy_len);
    break;
#endif

#ifdef CUSTOM_CLIENT_TO_ROBOT_ID
    case CUSTOM_CLIENT_TO_ROBOT_ID:
      memset(&Referee_System_Info->custom_client_to_robot_data, 0, sizeof(robot_custom_data_t));
      copy_len = (payload_len < sizeof(robot_custom_data_t)) ? payload_len : sizeof(robot_custom_data_t);
      memcpy(&Referee_System_Info->custom_client_to_robot_data, payload, copy_len);
    break;
#endif
	 
    default:break;
  }
}

/**
 * @brief 将四个低字节在前的协议字节还原为 32 位整数，依赖目标为小端。
*/
static uint32_t bit8TObit32(uint8_t change_info[4])
{
	union
	{
    uint32_t bit32;
		uint8_t  byte[4];
	}u32val;

  u32val.byte[0] = change_info[0];
  u32val.byte[1] = change_info[1];
  u32val.byte[2] = change_info[2];
  u32val.byte[3] = change_info[3];

	return u32val.bit32;
}
//------------------------------------------------------------------------------
/* 八字节时间戳解码，同样沿用目标小端内存布局。 */
static uint64_t bit8TObit64(uint8_t change_info[8]){
 	union
	{
    uint64_t bit64;
		uint8_t  byte[8];
	}u64val;

  u64val.byte[0] = change_info[0];
  u64val.byte[1] = change_info[1];
  u64val.byte[2] = change_info[2];
  u64val.byte[3] = change_info[3];
  u64val.byte[4] = change_info[4];
  u64val.byte[5] = change_info[5];
  u64val.byte[6] = change_info[6];
  u64val.byte[7] = change_info[7];

	return u64val.bit64;
}

/**
 * @brief 将四个协议字节还原为 float，依赖目标小端及 IEEE 754 单精度表示。
*/
static float bit8TOfloat32(uint8_t change_info[4])
{
	union
	{
    float float32;
		uint8_t  byte[4];
	}u32val;

  u32val.byte[0] = change_info[0];
  u32val.byte[1] = change_info[1];
  u32val.byte[2] = change_info[2];
  u32val.byte[3] = change_info[3];

	return u32val.float32;
}
//------------------------------------------------------------------------------

/**
 * @brief 读取 32 位整数中的指定字节，旧辅助接口当前没有有效调用。
*/
static uint8_t bit32TObit8(uint8_t Index_need,uint32_t bit32)
{
	union
	{
    uint32_t  bit32;
		uint8_t  byte[4];
	}u32val;

  u32val.bit32 = bit32;

	return u32val.byte[Index_need];
}
//------------------------------------------------------------------------------

/**
 * @brief 将两个低字节在前的协议字节还原为 16 位整数。
*/
static int16_t bit8TObit16(uint8_t change_info[2])
{
	union
	{
    int16_t  bit16;
		uint8_t  byte[2];
	}u16val;

  u16val.byte[0] = change_info[0];
  u16val.byte[1] = change_info[1];

	return u16val.bit16;
}
//------------------------------------------------------------------------------

/**
 * @brief 读取 16 位整数中的指定字节，旧辅助接口当前没有有效调用。
*/
static uint8_t bit16TObit8(uint8_t Index_need,int16_t bit16)
{
	union
	{
    int16_t  bit16;
		uint8_t  byte[2];
	}u16val;

  u16val.bit16 = bit16;
	return u16val.byte[Index_need];
}
//------------------------------------------------------------------------------

/* 返回校验统计用于诊断；该统计不代表 UI 下行发送或客户端显示成功。 */
const Referee_Debug_Info_t *Referee_System_GetDebugInfo(void)
{
  return &g_referee_debug_info;
}





