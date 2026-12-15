#ifndef __IMU_H
#define __IMU_H

#include "sys.h"

//////////////////////////////////////////////////////////////////////////////////
// STM32F407VET6 —— 新 IMU 模块（I2C，7 位地址 0x23）驱动
//
//============================ 一、接线 ============================
//
//   模块丝印       接到 STM32       说明
//   ------------   --------------   ------------------------------------------
//   VCC            3.3V             模块 3.3~5V 都能工作，接 3.3V 最稳
//   GND            GND              必须共地
//   SCL            PD10             软件模拟 I2C 时钟
//   SDA            PD11             软件模拟 I2C 数据
//
//   这组线就是原来 IMU660 用的那组，换模块不用换线。
//   原来的 INT1（PD4）这根线新模块用不上，已经从工程里去掉，PD4 空出来了。
//
//   为什么不是参考工程里的 PB10/PB11：这块板的 PB10/PB11 已经给
//   步进编码器轴 1 的 A/B 相用了（见 stepper_config.h），不能动。
//
//============================ 二、和原来 IMU660RB 的区别 ============================
//
//   1) 姿态融合在模块内部完成，STM32 不再跑 Fusion。模块直接输出
//      欧拉角 / 四元数，单片机读寄存器即可；
//   2) 模块的数据是“功能寄存器”：读 IMU_FUNC_EULER 一次返回 3 个
//      float（roll / pitch / yaw），单位【度】（模块内部从弧度换算好了）；
//   3) 新模块没有数据就绪中断，主循环里 IMU_Task() 每 10ms 轮询一次；
//   4) main.c 不调用校准（接线不稳时校准可能失败或改变输出坐标）。
//      IMU_Task() 会丢弃 0/0/0、NaN、离谱值，以及单帧变化超过 10° 的
//      跳变帧，保持上一次有效角度。
//   5) 上电后 IMU_Task() 会自动做一次静止漂移校准（IMU_CALIB_TIME_MS，
//      默认 3 秒）：这段时间车要静止，OLED 右上角显示 IMU CAL，完成后变 IMU OK。
//
//============================ 三、用法 ============================
//
//       IMU_Init();            // 上电一次：配置 I2C 引脚并探测模块
//
//       while (1)
//       {
//           IMU_Task();        // 每圈都调，内部按 IMU_POLL_PERIOD_MS 限速
//
//           if (IMU_IsReady() != 0U)
//           {
//               yaw = IMU_GetYaw();     // 单位：度
//           }
//       }
//
//   IMU_Init() 返回 0 = 模块有应答，1 = 没找到（线没接好 / 没供电 /
//   地址不对）。没找到也不影响 CarPID 的轮速闭环，只是没有航向修正，
//   原地转会被拒绝。
//
//============================ 四、yaw 正方向 ============================
//
//   模块平放、Z 轴朝上时，它的 yaw 按右手定则变化（逆时针为正）。
//   如果实车发现 CarPID_TurnAngle(+90) 转反了，把 car_pid.h 里的
//   CAR_PID_YAW_SIGN 改成 -1.0f，不要在这个文件里改，免得两处符号打架。
//////////////////////////////////////////////////////////////////////////////////

/*===================== UART mode (default) =====================*/
/* PD10/PD11 have no USART TX/RX alternate function on STM32F407
   (only USART3_CK/USART3_CTS), so this is a timer-based software UART:
     PD10 (old SCL) = MCU TX -> module RX
     PD11 (old SDA) = MCU RX <- module TX
   115200 8N1. Set IMU_USE_UART to 0 to restore the old I2C driver. */
#define IMU_USE_UART            1
#define IMU_UART_BAUD           115200U
#define IMU_UART_TX_PIN         GPIO_Pin_10
#define IMU_UART_RX_PIN         GPIO_Pin_11

void IMU_SoftUart_Init(void);
void IMU_SoftUart_Poll(void);
u8   IMU_SoftUart_IsAlive(void);
u8   IMU_SoftUart_TakeEuler(float out[3]);
u32  IMU_SoftUart_LastFrameAge(void);
void IMU_SoftUart_RequestEuler(void);
void IMU_SoftUart_ExtiIRQHandler(void);
void IMU_SoftUart_TimerIRQHandler(void);

/* Debug counters for Keil Watch / USART1 debug text. */
typedef struct
{
    volatile u32 rx_bytes;        /* bytes popped from the UART ring */
    volatile u32 frames;          /* checksum-valid frames (any function) */
    volatile u32 euler_frames;    /* valid 0x26 Euler frames */
    volatile u32 raw_frames;      /* valid 0x04 raw frames (gyro Z integration) */
    volatile u32 checksum_errors; /* bad checksum frames */
    volatile u8  alive;           /* 1 = Euler frame within 500ms */
    volatile float yaw;           /* last valid Euler yaw, degrees */
} imu_uart_debug_t;

extern imu_uart_debug_t g_imu_uart_dbg;

/*===================== 引脚定义(这里只定义一次) =====================*/
#define IMU_I2C_SCL_PIN         GPIO_Pin_10
#define IMU_I2C_SDA_PIN         GPIO_Pin_11
#define IMU_I2C_GPIO_CLK        RCC_AHB1Periph_GPIOD
#define IMU_I2C_GPIO_PORT       GPIOD
#define IMU_I2C_GPIO_PINS       (GPIO_Pin_10 | GPIO_Pin_11)

/*===================== 模块参数 =====================*/
/* 7 位从机地址：模块说明里写的是 0x23 */
#define IMU_I2C_ADDR            0x23

/* 主循环轮询周期（ms）。原来 IMU660 也是 52Hz（约 19ms）更新一次，
   这里取 10ms，和 CarPID 的 10ms 控制周期对齐；一次只读 12 字节，
   软件 I2C 约 2ms，CPU 占用可以接受。嫌慢可以改 20。 */
#define IMU_POLL_PERIOD_MS      10U

/* 上电静止校准时间（ms）：上电后保持静止这段时间，用 yaw 的变化估计残余漂移，
   校准完成后按时间把漂移减掉。这段时间车动了，本次校准作废（不补偿）。 */
#define IMU_CALIB_TIME_MS       3000U

/* 模块内部的功能寄存器地址（来自厂商驱动 imu_i2c_driver.h） */
#define IMU_FUNC_VERSION        0x01
#define IMU_FUNC_RAW_ACCEL      0x04
#define IMU_FUNC_RAW_GYRO       0x0A
#define IMU_FUNC_RAW_MAG        0x10
#define IMU_FUNC_QUAT           0x16
#define IMU_FUNC_EULER          0x26
#define IMU_FUNC_BARO           0x32
#define IMU_FUNC_CALIB_IMU      0x70
#define IMU_FUNC_CALIB_MAG      0x71
#define IMU_FUNC_CALIB_BARO     0x72
#define IMU_FUNC_CALIB_TEMP     0x73
#define IMU_FUNC_REQUEST_DATA   0x80
#define IMU_FUNC_RETURN_STATE   0x81
#define IMU_FUNC_RESET_FLASH    0xA0
#define IMU_FUNC_REBOOT_DEVICE  0xA1

/*===================== 数据结构 =====================*/
/* 各字段单位：
     accel  g
     gyro   rad/s
     mag    uT
     quat   w, x, y, z（顺序和厂商驱动一致）
     euler  roll, pitch, yaw，单位【度】
     baro   高度(m), 温度(C), 气压(Pa), 气压差(Pc) */
typedef struct
{
    float accel[3];
    float gyro[3];
    float mag[3];
    float quat[4];
    float euler[3];
    float baro[4];
    char  version[8];
} imu_measurement_t;

/* IMU_Task() 最近一次读到的数据；euler[2] 就是 CarPID 用的 yaw。
   其他字段只有在调用 IMU_ReadAll() 时才会更新。 */
extern imu_measurement_t g_imu;

/* 上电扫描 I2C 总线找到的地址（0 = 一个设备都没应答）。
   正常模块应该在 0x23；如果显示别的地址，说明模块地址和厂商代码不一致。 */
extern u8 g_imu_scan_addr;

/*===================== 初始化 / 周期任务 =====================*/
/**
  * 上电初始化一次：配 PD10/PD11 为开漏输出 + 上拉，然后读模块版本
  * 寄存器做探测。内部最多重试 5 次（约 0.4 秒），【不做任何校准】。
  * 返回 0 = 模块有应答；1 = 没找到。
  */
u8 IMU_Init(void);

/**
  * 主循环每圈调用。内部按 IMU_POLL_PERIOD_MS 限速，读一次欧拉角，
  * 更新 g_imu.euler。连续多次读失败会把 IMU_IsReady() 清零。
  */
void IMU_Task(void);

/* 1 = 模块在线且最近一次欧拉角读取成功；0 = 没找到或连续读失败 */
u8 IMU_IsReady(void);

/* 最近一次读到的 yaw（度）。没就绪时返回 0 */
float IMU_GetYaw(void);

/* 上电静止校准中返回 1，校准完成（或放弃）返回 0。
   校准期间车必须静止，否则这次校准作废、不补偿。 */
u8 IMU_IsCalibrating(void);

/* 主循环每圈告诉 IMU：1 = 车停着，0 = 正在跑。
   停车期间会继续用 2 秒窗口修正漂移估计；跑的时候冻结。 */
void IMU_SetStationary(u8 stationary);

/*===================== 单次读取（一般不用自己调） =====================*/
int IMU_ReadBytes(u8 dev_addr, u8 reg_addr, u8 *buf, u16 len);
int IMU_WriteBytes(u8 dev_addr, u8 reg_addr, const u8 *buf, u16 len);

int IMU_ReadAccelerometer(float out[3]);   /* g */
int IMU_ReadGyroscope(float out[3]);       /* rad/s */
int IMU_ReadMagnetometer(float out[3]);    /* uT */
int IMU_ReadQuaternion(float out[4]);      /* w, x, y, z */
int IMU_ReadEuler(float out[3]);           /* roll, pitch, yaw，单位度 */
int IMU_ReadBarometer(float out[4]);       /* 高度, 温度, 气压, 气压差 */
int IMU_ReadVersion(u8 out[3]);            /* 3 字节固件版本 */
int IMU_ReadAll(imu_measurement_t *out);   /* 一次读全部（较慢，约 10ms） */

/*===================== 校准（当前一律不调用） =====================*/
/**
  * 让模块自己校准 IMU（陀螺 / 加速度计零偏）。调用期间车必须完全静止。
  * timeout_ms = 0 表示一直等；建议 7000。
  * 返回 0 = 成功；-1 = 超时；-2 = I2C 通信失败；其他负值 = 模块报的失败码。
  *
  * 【注意】main.c 当前不调用它：接线不稳时校准可能失败或改变输出坐标，
  * 需要时再手动加；调用期间车必须完全静止。
  */
int IMU_CalibrateImu(u32 timeout_ms);
int IMU_CalibrateMag(u32 timeout_ms);
int IMU_CalibrateTemp(float now_temperature);

#endif
