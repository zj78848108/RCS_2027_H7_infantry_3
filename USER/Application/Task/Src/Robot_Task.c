#include "bsp_mcu.h"
#include "Robot_Task.h"
#include "robot_def.h"
#include "bsp_dwt.h"
#include "cmsis_os.h"
//#include "robot_task.h"



// 编译提示：板型在 robot_def.h，机械/控制参数在各模块，INS 映射在 INS_Task.h。
#ifndef ROBOT_DEF_PARAM_WARNING
#define ROBOT_DEF_PARAM_WARNING
#pragma message "Check board role in robot_def.h and parameters in gimbal/shoot modules and INS_Task.h before flashing."
#endif // !ROBOT_DEF_PARAM_WARNING

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
//#include "chassis.h"
#endif

#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
#include "gimbal.h"
#include "shoot.h"
#include "board_comm.h"
//#include "robot_cmd.h"
#endif


void RobotInit()
{


#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)

        GimbalInit();
        ShootInit();
#ifdef GIMBAL_BOARD
        /* 注册共享 FDCAN1（Yaw/拨弹同总线）的 0x311/0x315 接收过滤器；CANServiceInit() 之后才会启动外设。 */
        BoardCommInit();
#endif

#endif

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
    //    ChassisInit();
#endif

}

void Robot_Task(void const * argument)
{

    for(;;)
    {


#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)

            GimbalTask();
            ShootTask();
#endif

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
        //    ChassisTask();
#endif


        osDelay(1);
    }

}
