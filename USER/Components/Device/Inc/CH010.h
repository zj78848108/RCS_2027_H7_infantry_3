/**
 * @file CH010.h
 * @brief HiPNUC CH010 串口 IMU 驱动（0x5A 0xA5 帧头，0x91 姿态数据包，CRC-16/XMODEM 校验）。
 * @note 单实例设备驱动；串口/DMA 初始化与 DCache 失效由 BSP 层负责，本模块只负责帧解析、
 *       姿态缓存、多圈 Yaw 展开、线程安全快照与在线监控。
 *       原始角度/角速度/加速度保持协议原生值与顺序（HiPNUC 0x91 默认：欧拉角 deg，角速度 deg/s，加速度 g）。
 */
#ifndef CH010_H
#define CH010_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/* 协议常量 */
#define CH010_FRAME_HEADER_0      0x5AU
#define CH010_FRAME_HEADER_1      0xA5U
#define CH010_FRAME_HEADER_LEN    6U   /* 2B 帧头 + 2B 数据长度 + 2B CRC16 */
#define CH010_PACKET_TYPE_91      0x91U
#define CH010_PAYLOAD_MIN_LEN     60U  /* 覆盖 0x91 包中的加速度、角速度与欧拉角 */
#define CH010_PAYLOAD_QUAT_LEN    76U  /* 覆盖 0x91 标准包末尾四元数 (w, x, y, z) */
#define CH010_RX_MAX_FRAME_LEN    128U

/* BSP 专用 DMA 双缓冲区容量：192 字节为 32 字节 D-Cache 行整数倍，可容纳单帧(82B)或连续两帧 */
#define CH010_RX_BUFFER_SIZE      192U
#define CH010_DEFAULT_TIMEOUT_MS  100U

typedef struct
{
    float roll;
    float pitch;
    float yaw;
} CH010_Euler_t;

typedef struct
{
    float roll;
    float pitch;
    float yaw;
} CH010_Gyro_t;

typedef struct
{
    float x;
    float y;
    float z;
} CH010_Accel_t;

typedef struct
{
    CH010_Euler_t angle;   /* 协议原生欧拉角（0x91 偏移 +48/+52/+56） */
    CH010_Gyro_t gyro;     /* 协议原生角速度（0x91 偏移 +24/+28/+32，兼容旧字段命名） */
    CH010_Accel_t accel;   /* 协议原生加速度（0x91 偏移 +12/+16/+20：x/y/z，单位 g） */
    float gyro_xyz[3];     /* 传感器本体三轴角速度 [Gx(+24), Gy(+28), Gz(+32)]，单位 deg/s */
    float accel_xyz[3];    /* 传感器本体三轴加速度 [Ax(+12), Ay(+16), Az(+20)]，单位 g */
    float quat[4];         /* 可选四元数 [w, x, y, z]（当载荷长度 >= 76B 时更新） */
    bool has_quat;
    float yaw_total;       /* 跨 ±180° 连续展开后的多圈 Yaw 角，便于云台连续闭环 */
    float yaw_zero;        /* 相对零点偏移 */
    int32_t yaw_round;     /* Yaw 累计圈数 */
} CH010_Data_t;

typedef struct
{
    CH010_Data_t data;
    bool is_online;
    uint32_t rx_event_count; /* 进入串口 IDLE 回调的总次数，用于确认硬件串口有数据到达 */
    uint16_t last_rx_len;    /* 最近一次串口 IDLE 回调收到的字节数（标准 0x91 帧为 82） */
    uint8_t last_raw_head[12]; /* 最近一次收到数据的前 12 字节（正常应以 0x5A 0xA5 开头） */
    uint32_t frame_count;    /* CRC 校验通过并成功解析的 0x91 帧计数 */
    uint32_t err_count;      /* 帧头缺失、CRC 校验失败或浮点异常计数 */
    uint32_t last_rx_ms;
    uint16_t last_crc_calc;
    uint16_t last_crc_recv;
    uint32_t quat_frames;
    uint32_t quat_changes;
    uint32_t last_quat_ms;
    uint16_t payload_len;
    bool frame_has_quat; /* 仅当前帧，区别于 data.has_quat 缓存标志 */
} CH010_Info_t;

typedef struct
{
    CH010_Euler_t angle;
    CH010_Gyro_t gyro;
    CH010_Accel_t accel;
    float gyro_xyz[3];
    float accel_xyz[3];
    float yaw_total;
    float quat[4];
    bool has_quat;
    bool is_online;
    uint32_t frame_count;
    uint32_t age_ms;
    uint32_t quat_frames;
    uint32_t quat_changes;
    uint32_t quat_age_ms;
    uint32_t err_count;
    uint16_t payload_len;
    bool frame_has_quat;
} CH010_Sample_t;

/* BSP 专用 DMA 双缓冲（AXI_SRAM + 32 字节对齐），不作为上层业务数据接口 */
extern uint8_t CH010_RxDMABuffer[2][CH010_RX_BUFFER_SIZE];

/* 导出全局实例便于硬件仿真 Live Watch 观测；业务代码优先通过下方 API 读取 */
extern CH010_Info_t ch010_info;

/**
 * @brief 初始化/复位 CH010 模块运行状态。
 */
void CH010_Init(void);

/**
 * @brief 解析一段串口接收缓冲区中的 CH010 0x91 数据帧。
 * @param buf 指向已完成 D-Cache Invalidate 的接收缓冲区。
 * @param len 本次接收到的有效字节数。
 * @return 至少成功解析一帧有效 0x91 数据返回 true，否则返回 false。
 */
bool CH010_ParseBuffer(const uint8_t *buf, uint16_t len);

/**
 * @brief 监控 CH010 在线状态（由 Detect_Task 周期调用，超时置离线）。
 */
void CH010_Monitor(void);

/**
 * @brief 查询 CH010 当前在线标志。
 */
bool CH010_IsOnline(void);

/**
 * @brief 查询 CH010 最近一帧是否在 timeout_ms 内更新过。
 */
bool CH010_IsFresh(uint32_t timeout_ms);

/**
 * @brief 在任务上下文获取原子一致的姿态快照（关中断短临界区拷贝）。
 * @param sample 输出快照指针。
 * @return 已收到过至少一帧有效数据返回 true，否则返回 false。
 */
bool CH010_ReadSample(CH010_Sample_t *sample);

/**
 * @brief 获取只读运行状态视图（地址稳定）。
 */
const CH010_Info_t *CH010_GetInfo(void);

/**
 * @brief 获取地址稳定的姿态数据指针（便于绑定到电机 float* 反馈接口，消费者不得写入）。
 */
CH010_Data_t *CH010_GetOutput(void);

/**
 * @brief 设定 Yaw 零点偏移（指定值或当前值）。
 */
void CH010_SetYawZero(float zero_yaw);
void CH010_SetYawZeroCurrent(void);

/**
 * @brief 获取扣除零点后的相对 Yaw 角（angle.yaw - yaw_zero）。
 */
float CH010_GetYawRelative(void);

/**
 * @brief HiPNUC CRC-16/XMODEM（poly=0x1021, init=0x0000）增量计算接口。
 */
uint16_t CH010_CRC16_Update(uint16_t crc, const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* CH010_H */
