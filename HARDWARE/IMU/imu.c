#include "imu.h"
#include "delay.h"
#include "tick.h"
#include <string.h>

//////////////////////////////////////////////////////////////////////////////////
// STM32F407VET6 —— 新 IMU 模块（I2C 地址 0x23）驱动
//
// 引脚、协议、用法都在 imu.h 的文件头，这里只写实现。
//
// 软件 I2C 的写法借用了本工程 HARDWARE/OLED/oled_i2c.c：
//   两根线都配成【开漏输出 + 内部上拉】，需要读 SDA 时先把 ODR 写 1
//   松开总线，再直接读 IDR。STM32 的输入通路一直挂在引脚上，所以
//   不用像 F103 参考代码那样来回切 CRH 的输入/输出模式。
//
// 时序：SCL 半周期 5us（约 66kHz），比厂商例程还慢一点，先求稳。
// 模块那边有上拉就能跑；长线不稳时把 IMU_IIC_HALF_US 加大即可。
//////////////////////////////////////////////////////////////////////////////////

#define IMU_IIC_HALF_US         10U     /* SCL 半周期，单位 us（约 50kHz，先求稳） */
#define IMU_IIC_READ_US         2U      /* 读数据时采样前后的短延时 */
#define IMU_IIC_ACK_TIMEOUT     50U     /* 等 ACK 最多循环 50 次（约 250us） */

/* yaw 单帧跳变限幅：10ms 轮询周期内，车再快也不可能真的转过 10 度。
   接线 / 电机干扰偶尔会把某一帧 yaw 打成一个看着合理的错误值，
   超过这个变化量就直接丢掉，不让它进 CarPID 的航向环。 */
#define IMU_YAW_MAX_STEP_DEG    10.0f
/* 连续这么多帧（约 100ms）都在跳，才认为模块真的重新解算了，接受新值。 */
#define IMU_YAW_JUMP_CONFIRM    10U
/* 车停着的时候一帧 yaw 根本不可能变 1.5 度：抓料时舵机/步进电机的干扰
   会甩出“看着合理”的错误角度（比如一下子跳 8 度），按 10 度放过去，
   回正就按这个假角度转，抓完那一下就会忽多忽少。停车时收紧到 1.5 度，
   这种单帧假跳变要连续 10 帧都一致才会被接受。 */
#define IMU_YAW_MAX_STEP_STILL_DEG  1.5f   /* 动态限幅的固定余量（度） */

/* 上电静止校准参数（单片机侧软件补偿，不是模块自带的校准命令） */
#define IMU_CALIB_MIN_CNT       50U     /* 至少采到这么多帧才认可结果 */
#define IMU_CALIB_MOVE_DEG      0.5f    /* 单帧变化超过它（约 50°/s）算车在动 */
#define IMU_CALIB_MAX_DPS       2.0f    /* 估出的漂移超过 ±2°/s 视为校准失败 */

/* 停车时持续修正漂移：每 IMU_DRIFT_WINDOW_MS 毫秒统计一次平均漂移速率，
   再用 IMU_DRIFT_LPF 的慢速滤波更新估计，跟着零偏 / 温度变化走。 */
#define IMU_DRIFT_WINDOW_MS     2000U
#define IMU_DRIFT_LPF           0.3f
/* 一帧 yaw 变化超过这个值就认为车真的在转（10ms 一帧，0.10 度约 10 度/秒）。
   转弯时不做漂移补偿，否则补偿量会直接从转过的角度里被扣掉。 */
#define IMU_DRIFT_SKIP_DEG      0.10f

/*===================== SCL / SDA 操作 =====================*/
/* 开漏输出：写 1 = 松开总线（靠上拉拉高），写 0 = 主动拉低 */
#define IMU_SCL_H()             GPIO_SetBits(IMU_I2C_GPIO_PORT, IMU_I2C_SCL_PIN)
#define IMU_SCL_L()             GPIO_ResetBits(IMU_I2C_GPIO_PORT, IMU_I2C_SCL_PIN)
#define IMU_SDA_H()             GPIO_SetBits(IMU_I2C_GPIO_PORT, IMU_I2C_SDA_PIN)
#define IMU_SDA_L()             GPIO_ResetBits(IMU_I2C_GPIO_PORT, IMU_I2C_SDA_PIN)
#define IMU_SDA_READ()          GPIO_ReadInputDataBit(IMU_I2C_GPIO_PORT, IMU_I2C_SDA_PIN)

/*===================== 内部状态 / 数据 =====================*/
imu_measurement_t g_imu;

static u8 s_present = 0U;       /* 1 = 模块在总线上有应答 */
static u8 s_ready   = 0U;       /* 1 = 最近一次欧拉角读取成功 */
static u8 s_fail    = 0U;       /* 连续读取失败次数 */
static float s_last_yaw = 0.0f; /* 上一次有效的原始 yaw，用于跳变限幅 */
static u8    s_yaw_jump = 0U;   /* 连续被跳变限幅丢掉的帧数 */
static u32   s_last_ok_ms = 0U; /* 上一帧有效 yaw 的时间，动态限幅用 */

/* 上电静止校准状态 */
static u8    s_calib_state = 0U;   /* 0 = 等第一帧，1 = 采集中，2 = 校准完成 */
static u32   s_calib_tick  = 0U;   /* 上一次采样的时刻 */
static u32   s_calib_ms    = 0U;   /* 已累计的采样时间（ms） */
static u16   s_calib_cnt   = 0U;   /* 采样帧数 */
static u16   s_calib_moved = 0U;   /* 变化超过门限的帧数 */
static float s_calib_sum   = 0.0f; /* yaw 变化量累加（度） */
static float s_drift_dps   = 0.0f; /* 估计出的漂移速率（度/秒） */
static float s_yaw_corr    = 0.0f; /* 已经补偿掉的角度累计（度） */
static u32   s_corr_tick   = 0U;   /* 上一次补偿累计的时刻 */
static u8    s_stationary  = 1U;   /* 1 = 车停着，可以继续修正漂移估计 */
static float s_stat_sum    = 0.0f; /* 静止窗口内的 yaw 变化累加（度） */
static u32   s_stat_ms     = 0U;   /* 静止窗口已累计时间（ms） */
static u8 s_addr    = IMU_I2C_ADDR;  /* 实际使用的 7 位地址，扫描后可能会改 */

u8 g_imu_scan_addr = 0U;        /* 上电扫描到的地址，0 = 没扫到 */

/*===================== 小工具 =====================*/
static int16_t to_int16(const u8 *bytes)
{
    return (int16_t)((u16)bytes[0] | ((u16)bytes[1] << 8));
}

static float to_float(const u8 *bytes)
{
    float value;
    memcpy(&value, bytes, sizeof(float));
    return value;
}

/*===================== 软件 I2C 基本时序 =====================*/
static void imu_i2c_gpio_init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(IMU_I2C_GPIO_CLK, ENABLE);

    gpio.GPIO_Pin   = IMU_I2C_GPIO_PINS;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;        /* 普通输出 */
    gpio.GPIO_OType = GPIO_OType_OD;        /* 开漏：I2C 是线与总线，不能推挽 */
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;         /* 内部上拉，模块上一般也有 4.7k */
    GPIO_Init(IMU_I2C_GPIO_PORT, &gpio);

    IMU_SCL_H();                            /* 空闲：两根线都松开（高） */
    IMU_SDA_H();
}

static void imu_i2c_stop(void);

/* 总线恢复：如果模块上次通信到一半、或者单片机复位时 SDA 还被拽低，
   先发 9 个时钟把它“冲”出来，再补一个停止信号，总线就回到空闲高电平。
   上电初始化时调一次，能避免偶发的“第一次怎么都读不到”。 */
static void imu_i2c_bus_recover(void)
{
    u8 i;

    IMU_SDA_H();
    for (i = 0U; i < 9U; i++)
    {
        IMU_SCL_L();
        delay_us(IMU_IIC_HALF_US);
        IMU_SCL_H();
        delay_us(IMU_IIC_HALF_US);
    }
    imu_i2c_stop();
}

/* 起始信号：SCL 高电平期间，SDA 由高变低。
   返回 1 = 成功；0 = SDA 被外部一直拉低（总线卡死 / 没上拉）。 */
static u8 imu_i2c_start(void)
{
    IMU_SDA_H();
    /* 开漏输出写 1 只是“松开”总线，要靠上拉电阻把 SDA 拉高。
       如果上一位刚好是 0、或者从机还没松开 SDA，立刻读 IDR 会读到低，
       这里必须等一下。原来的写法没有这个延时，重复起始信号会随机失败，
       表现就是模块能应答第一个地址、但读寄存器总是失败。 */
    delay_us(IMU_IIC_HALF_US);
    if (IMU_SDA_READ() == Bit_RESET)
    {
        return 0U;
    }

    IMU_SCL_H();
    delay_us(IMU_IIC_HALF_US);

    IMU_SDA_L();
    delay_us(IMU_IIC_HALF_US);

    IMU_SCL_L();
    delay_us(IMU_IIC_HALF_US);      /* 起始后稍等，再发第一个数据位 */
    return 1U;
}

/* 停止信号：SCL 高电平期间，SDA 由低变高 */
static void imu_i2c_stop(void)
{
    IMU_SCL_L();
    IMU_SDA_L();
    delay_us(IMU_IIC_HALF_US);

    IMU_SCL_H();
    delay_us(IMU_IIC_HALF_US);

    IMU_SDA_H();
    delay_us(IMU_IIC_HALF_US);
}

/* 等从机 ACK：第 9 个时钟，SDA 被从机拉低。
   返回 1 = 有应答；0 = 超时。超时后不在这里发停止，
   由调用者统一 imu_i2c_stop()，避免发两次停止信号。 */
static u8 imu_i2c_wait_ack(void)
{
    u8 t = 0U;

    IMU_SDA_H();                    /* 松开 SDA，让从机能拉低 */
    delay_us(IMU_IIC_HALF_US);

    IMU_SCL_H();
    delay_us(IMU_IIC_HALF_US);

    while (IMU_SDA_READ() != Bit_RESET)
    {
        t++;
        if (t > IMU_IIC_ACK_TIMEOUT)
        {
            IMU_SCL_L();
            return 0U;
        }
        delay_us(IMU_IIC_HALF_US);
    }

    IMU_SCL_L();
    delay_us(IMU_IIC_HALF_US);      /* 给从机时间松开 SDA，再发重复起始 */
    return 1U;
}

/* 发一个字节，高位先发 */
static void imu_i2c_send_byte(u8 txd)
{
    u8 i;

    IMU_SCL_L();

    for (i = 0U; i < 8U; i++)
    {
        if ((txd & 0x80U) != 0U)
        {
            IMU_SDA_H();
        }
        else
        {
            IMU_SDA_L();
        }
        txd <<= 1;

        delay_us(IMU_IIC_HALF_US);
        IMU_SCL_H();
        delay_us(IMU_IIC_HALF_US);
        IMU_SCL_L();
        delay_us(IMU_IIC_HALF_US);
    }
}

/* 读一个字节。ack = 1 读完给 ACK（还要继续读），0 给 NACK（最后一个字节） */
static u8 imu_i2c_read_byte(u8 ack)
{
    u8 i;
    u8 receive = 0U;

    IMU_SDA_H();                    /* 松开 SDA，交给从机驱动 */

    for (i = 0U; i < 8U; i++)
    {
        IMU_SCL_L();
        delay_us(IMU_IIC_READ_US);

        IMU_SCL_H();
        delay_us(IMU_IIC_READ_US);

        receive <<= 1;
        if (IMU_SDA_READ() != Bit_RESET)
        {
            receive++;
        }

        delay_us(IMU_IIC_READ_US);
    }

    IMU_SCL_L();

    if (ack != 0U)
    {
        IMU_SDA_L();                /* ACK：把 SDA 拉低 */
    }
    else
    {
        IMU_SDA_H();                /* NACK：松开 SDA */
    }

    delay_us(IMU_IIC_HALF_US);
    IMU_SCL_H();
    delay_us(IMU_IIC_HALF_US);
    IMU_SCL_L();
    IMU_SDA_H();

    return receive;
}

/* 写寄存器：起始 + 地址(写) + 寄存器 + 数据... + 停止
   返回 0 = 成功；1 = 失败 */
static u8 imu_i2c_write(u8 addr, u8 reg, u8 len, const u8 *data)
{
    u8 i;

    if (imu_i2c_start() == 0U)
    {
        return 1U;
    }

    imu_i2c_send_byte((u8)(addr << 1));
    if (imu_i2c_wait_ack() == 0U)
    {
        imu_i2c_stop();
        return 1U;
    }

    imu_i2c_send_byte(reg);
    if (imu_i2c_wait_ack() == 0U)
    {
        imu_i2c_stop();
        return 1U;
    }

    for (i = 0U; i < len; i++)
    {
        imu_i2c_send_byte(data[i]);
        if (imu_i2c_wait_ack() == 0U)
        {
            imu_i2c_stop();
            return 1U;
        }
    }

    imu_i2c_stop();
    return 0U;
}

/* 读寄存器：起始 + 地址(写) + 寄存器 + 重复起始 + 地址(读) + 数据... + 停止
   返回 0 = 成功；1 = 失败 */
static u8 imu_i2c_read(u8 addr, u8 reg, u8 len, u8 *buf)
{
    if (imu_i2c_start() == 0U)
    {
        return 1U;
    }

    imu_i2c_send_byte((u8)(addr << 1));
    if (imu_i2c_wait_ack() == 0U)
    {
        imu_i2c_stop();
        return 1U;
    }

    imu_i2c_send_byte(reg);
    if (imu_i2c_wait_ack() == 0U)
    {
        imu_i2c_stop();
        return 1U;
    }

    if (imu_i2c_start() == 0U)
    {
        imu_i2c_stop();
        return 1U;
    }

    imu_i2c_send_byte((u8)((addr << 1) | 0x01U));
    if (imu_i2c_wait_ack() == 0U)
    {
        imu_i2c_stop();
        return 1U;
    }

    while (len > 0U)
    {
        *buf = imu_i2c_read_byte((len > 1U) ? 1U : 0U);
        buf++;
        len--;
    }

    imu_i2c_stop();
    return 0U;
}

/*===================== 模块寄存器读写 =====================*/
int IMU_ReadBytes(u8 dev_addr, u8 reg_addr, u8 *buf, u16 len)
{
    if ((buf == 0) || (len == 0U) || (len > 255U))
    {
        return -1;
    }
    return (imu_i2c_read(dev_addr, reg_addr, (u8)len, buf) == 0U) ? 0 : -1;
}

int IMU_WriteBytes(u8 dev_addr, u8 reg_addr, const u8 *buf, u16 len)
{
    if ((buf == 0) || (len == 0U) || (len > 255U))
    {
        return -1;
    }
    return (imu_i2c_write(dev_addr, reg_addr, (u8)len, buf) == 0U) ? 0 : -1;
}

static int imu_read_reg(u8 reg, u8 *buf, u8 len)
{
    return (imu_i2c_read(s_addr, reg, len, buf) == 0U) ? 0 : -1;
}

static int imu_write_reg(u8 reg, const u8 *buf, u8 len)
{
    return (imu_i2c_write(s_addr, reg, len, buf) == 0U) ? 0 : -1;
}

/* 读版本寄存器，顺便当“模块在不在”的探测。返回 0 = 有应答 */
static u8 imu_probe(void)
{
    u8 version[3];

    if (imu_read_reg(IMU_FUNC_VERSION, version, 3U) == 0)
    {
        return 1U;
    }
    return 0U;
}

/* 扫一遍 7 位地址 0x08~0x77，看哪个地址有 ACK。
   只在 0x23 读失败时用一次，用来区分“线/供电问题”和“地址不对”。
   返回 1 = 找到一个设备，*found_addr 里是地址；0 = 一个都没有。 */
static u8 imu_scan_bus(u8 *found_addr)
{
    u8 addr;

    for (addr = 0x08U; addr <= 0x77U; addr++)
    {
        if (imu_i2c_start() == 0U)
        {
            return 0U;          /* 总线被拽住，扫也没意义 */
        }

        imu_i2c_send_byte((u8)(addr << 1));
        if (imu_i2c_wait_ack() != 0U)
        {
            imu_i2c_stop();
            if (found_addr != 0)
            {
                *found_addr = addr;
            }
            return 1U;
        }
        imu_i2c_stop();
    }

    return 0U;
}

/*===================== 初始化 / 周期任务 =====================*/
u8 IMU_Init(void)
{
    u8 i;

    imu_i2c_gpio_init();
    imu_i2c_bus_recover();

    s_present = 0U;
    s_ready   = 0U;
    s_fail    = 0U;
    s_addr    = IMU_I2C_ADDR;
    g_imu_scan_addr = 0U;
    memset(&g_imu, 0, sizeof(g_imu));

    /* 模块上电到能应答需要一点时间。这里最多试 5 次（约 0.4 秒），
       失败也不死等，主循环里 IMU_Task() 会继续每 500ms 重新探测。 */
    delay_ms(50);
    for (i = 0U; i < 5U; i++)
    {
        if (imu_probe() != 0U)
        {
            s_present = 1U;
            g_imu_scan_addr = s_addr;
            return 0U;
        }
        delay_ms(80);
    }

    /* 0x23 一直读不通：扫一遍地址。扫到了就换用扫到的地址再试，
       这样万一模块地址不是 0x23，也能直接跑起来。 */
    {
        u8 found = 0U;

        if (imu_scan_bus(&found) != 0U)
        {
            g_imu_scan_addr = found;
            s_addr = found;

            if (imu_probe() != 0U)
            {
                s_present = 1U;
                g_imu_scan_addr = s_addr;
                return 0U;
            }
        }
    }

    return 1U;          /* 没找到：线 / 供电 / 地址检查一下 */
}

/*===================== 上电静止校准 + 慢漂移补偿 =====================*/
/**
  * 上电后模块静止的前 IMU_CALIB_TIME_MS 毫秒里，把每帧的 yaw 变化累加，
  * 估出残余漂移速率（度/秒）。之后：
  *   1) 每帧按 drift × dt 累计补偿量，从输出 yaw 里减掉；
  *   2) 车停着（IMU_SetStationary(1)）时，再用 2 秒窗口持续修正漂移估计，
  *      零偏 / 温度变了也能跟上，不是只在开机时校一次。
  *
  * d_yaw  本帧相对上一帧的 yaw 变化（已归一化到 ±180 度）
  *
  * 注意：这是单片机侧的软件补偿，不是模块自带的 IMU 校准命令。
  *       校准时车必须静止；检测到明显转动就放弃补偿（漂移按 0 处理）。
  */
static void IMU_CalibUpdate(float d_yaw)
{
    u32   now;
    u32   dt;
    float inst;

    if (s_calib_state == 0U)
    {
        /* 收到第一帧有效数据，开始计时 */
        s_calib_state = 1U;
        s_calib_tick  = Tick_Get();
        s_calib_ms    = 0U;
        s_calib_cnt   = 0U;
        s_calib_moved = 0U;
        s_calib_sum   = 0.0f;
        s_yaw_corr    = 0.0f;
        s_corr_tick   = s_calib_tick;
        s_stat_sum    = 0.0f;
        s_stat_ms     = 0U;
        return;
    }

    now = Tick_Get();

    /* ---------- 阶段 1：上电后静止采集 ---------- */
    if (s_calib_state == 1U)
    {
        dt = Tick_Elapsed(s_calib_tick);
        s_calib_tick = now;

        /* 中间丢帧太久（比如阻塞动作）的时间不算；
           上限放宽到 500ms，OLED 刷新把主循环拖慢时校准也能继续 */
        if ((dt > 0U) && (dt <= 500U))
        {
            s_calib_sum += d_yaw;
            s_calib_ms  += dt;

            if (s_calib_cnt < 65535U)
            {
                s_calib_cnt++;
            }

            if ((d_yaw > IMU_CALIB_MOVE_DEG) || (d_yaw < -IMU_CALIB_MOVE_DEG))
            {
                s_calib_moved++;
            }
        }

        if (s_calib_ms < IMU_CALIB_TIME_MS)
        {
            return;
        }

        /* 时间到：绝大多数帧都基本不动，才算这次校准有效 */
        if ((s_calib_cnt >= IMU_CALIB_MIN_CNT) &&
            (s_calib_moved <= (s_calib_cnt / 10U)))
        {
            s_drift_dps = s_calib_sum / ((float)s_calib_ms / 1000.0f);

            if ((s_drift_dps > IMU_CALIB_MAX_DPS) ||
                (s_drift_dps < -IMU_CALIB_MAX_DPS))
            {
                s_drift_dps = 0.0f;     /* 漂得太离谱，按“车动了”处理 */
            }
        }
        else
        {
            s_drift_dps = 0.0f;
        }

        s_yaw_corr    = 0.0f;
        s_corr_tick   = now;
        s_stat_sum    = 0.0f;
        s_stat_ms     = 0U;
        s_calib_state = 2U;
        return;
    }

    /* ---------- 阶段 2：逐帧累计补偿 + 停车时修正漂移 ---------- */
    dt = Tick_Elapsed(s_corr_tick);
    s_corr_tick = now;

    if ((dt == 0U) || (dt > 250U))
    {
        /* 断档太久，别把这一大段都算成补偿；静止统计也重新开始 */
        s_stat_sum = 0.0f;
        s_stat_ms  = 0U;
        return;
    }

    /* 只有“这一帧基本没转”才累计漂移补偿。
       转弯（包括转弯收尾）时按模块原始角度走，不扣补偿：
       这份漂移率是长时间静止（原料区抓取、加工区放置）时学出来的，
       那段时间机械臂/步进电机一直振动，学到的很可能不是真漂移。
       扣错了，车实际转过的角度就会比指令多，而且每次多的量不一样。 */
    if ((d_yaw <= IMU_DRIFT_SKIP_DEG) && (d_yaw >= -IMU_DRIFT_SKIP_DEG))
    {
        s_yaw_corr += s_drift_dps * ((float)dt / 1000.0f);
    }

    if (s_stationary == 0U)
    {
        /* 车在跑，yaw 变化是真实转动，不能拿来估漂移 */
        s_stat_sum = 0.0f;
        s_stat_ms  = 0U;
        return;
    }

    if ((d_yaw > IMU_CALIB_MOVE_DEG) || (d_yaw < -IMU_CALIB_MOVE_DEG))
    {
        /* 静止窗口里出现明显转动（比如手动挪车），这次统计作废 */
        s_stat_sum = 0.0f;
        s_stat_ms  = 0U;
        return;
    }

    s_stat_sum += d_yaw;
    s_stat_ms  += dt;

    if (s_stat_ms >= IMU_DRIFT_WINDOW_MS)
    {
        inst = s_stat_sum / ((float)s_stat_ms / 1000.0f);

        /* 平均漂移速率在合理范围内才更新，避免把慢速挪车当成漂移 */
        if ((inst > -IMU_CALIB_MAX_DPS) && (inst < IMU_CALIB_MAX_DPS))
        {
            s_drift_dps += IMU_DRIFT_LPF * (inst - s_drift_dps);

            if (s_drift_dps > IMU_CALIB_MAX_DPS)
            {
                s_drift_dps = IMU_CALIB_MAX_DPS;
            }
            else if (s_drift_dps < -IMU_CALIB_MAX_DPS)
            {
                s_drift_dps = -IMU_CALIB_MAX_DPS;
            }
        }

        s_stat_sum = 0.0f;
        s_stat_ms  = 0U;
    }
}


void IMU_Task(void)
{
    static u32 last_poll  = 0U;
    static u32 last_probe = 0U;
    float euler[3];
    float d;
    float step_limit;
    u32   dt_ms;

    /* 上电时没探测到模块：每 500ms 再试一次，支持中途插上 */
    if (s_present == 0U)
    {
        if (Tick_Elapsed(last_probe) < 500U)
        {
            return;
        }
        last_probe = Tick_Get();

        if (imu_probe() == 0U)
        {
            return;
        }
        s_present = 1U;
        s_fail    = 0U;
        g_imu_scan_addr = s_addr;
    }

    /* 按固定周期读欧拉角；读太快没意义，还白占 CPU */
    if (Tick_Elapsed(last_poll) < IMU_POLL_PERIOD_MS)
    {
        return;
    }
    last_poll = Tick_Get();

    if (IMU_ReadEuler(euler) == 0)
    {
        /* 接线不稳时模块偶尔会读回 0,0,0（或 NaN / 明显离谱的值）。
           这一帧不是有效姿态，丢掉并保持上一次的有效角度：
           否则 CarPID 会把 40° -> 0° -> 40° 当成真的转动，猛地纠一下，
           车就跟着漂。 */
        /* 全 0 只有在“之前已经有过非 0 的有效 yaw”时才算坏帧：
           6 轴模块静止/刚上电时可能真的输出 0,0,0，不能一律丢掉，
           否则永远等不到第一帧有效数据（OLED 一直 WAIT IMU）。 */
        if ((((euler[0] == 0.0f) && (euler[1] == 0.0f) && (euler[2] == 0.0f)) &&
             (s_ready != 0U) &&
             ((s_last_yaw > 1.0f) || (s_last_yaw < -1.0f))) ||
            (euler[0] != euler[0]) || (euler[1] != euler[1]) || (euler[2] != euler[2]) ||
            (euler[0] > 720.0f) || (euler[0] < -720.0f) ||
            (euler[1] > 720.0f) || (euler[1] < -720.0f) ||
            (euler[2] > 720.0f) || (euler[2] < -720.0f))
        {
            if (s_fail < 255U)
            {
                s_fail++;
            }

            if (s_fail >= 50U)      /* 连续约 500ms 坏帧才判定掉线 */
            {
                s_ready = 0U;
            }
            return;
        }

        /* 单帧跳变过滤：10ms 内 yaw 不可能真的变化超过 IMU_YAW_MAX_STEP_DEG 度。
           接线 / 电机干扰偶尔会把某一帧 yaw 打成一个看着合理的错误值，
           上面的 0/NaN 检查拦不住，但 CarPID 会当成真的转动猛纠一下。
           连续 IMU_YAW_JUMP_CONFIRM 帧都跳到新值，才认为模块真的换了方向。 */
        d = 0.0f;
        if (s_ready != 0U)
        {
            d = euler[2] - s_last_yaw;

            while (d > 180.0f)  { d -= 360.0f; }
            while (d < -180.0f) { d += 360.0f; }

            /* 限幅按“距上一帧有效数据过了多久”算：车最快也就 300 度/秒，
               再加 1.5 度余量。正常 10ms 一帧约 3 度，舵机/电机干扰甩出来的
               单帧假跳变会被直接丢掉；主循环偶尔被拖长时限幅自动放宽，
               不会把真的转动当成坏帧。 */
            dt_ms = Tick_Elapsed(s_last_ok_ms);
            if (dt_ms > 300U) { dt_ms = 300U; }
            step_limit = 0.10f * (float)dt_ms + IMU_YAW_MAX_STEP_STILL_DEG;
            if (step_limit > IMU_YAW_MAX_STEP_DEG) { step_limit = IMU_YAW_MAX_STEP_DEG; }

            if ((d > step_limit) || (d < -step_limit))
            {
                if (s_yaw_jump < 255U)
                {
                    s_yaw_jump++;
                }

                if (s_yaw_jump < IMU_YAW_JUMP_CONFIRM)
                {
                    return;         /* 丢掉这一帧，保持上一次的有效 yaw */
                }
            }
        }

        s_yaw_jump   = 0U;
        s_last_yaw   = euler[2];
        s_last_ok_ms = Tick_Get();

        IMU_CalibUpdate(d);     /* 上电静止校准 + 慢漂移补偿量累计 */

        g_imu.euler[0] = euler[0];
        g_imu.euler[1] = euler[1];
        g_imu.euler[2] = euler[2] - s_yaw_corr;

        s_fail  = 0U;
        s_ready = 1U;
    }
    else
    {
        if (s_fail < 255U)
        {
            s_fail++;
        }

        /* 连续约 500ms 读不到才判定掉线：接线偶尔抖零点几秒时，
           航向环继续用上一次的有效角度，不会中途停掉。 */
        if (s_fail >= 50U)
        {
            s_ready = 0U;
        }
    }
}

u8 IMU_IsReady(void)
{
    return s_ready;
}

float IMU_GetYaw(void)
{
    return g_imu.euler[2];
}

u8 IMU_IsCalibrating(void)
{
    return (s_calib_state == 1U) ? 1U : 0U;
}

/* 主循环告诉 IMU 车是不是停着：停车时才继续修正漂移估计。 */
void IMU_SetStationary(u8 stationary)
{
    s_stationary = (stationary != 0U) ? 1U : 0U;
}

/*===================== 各数据读取 =====================*/
int IMU_ReadAccelerometer(float out[3])
{
    u8 data[6];

    if (imu_read_reg(IMU_FUNC_RAW_ACCEL, data, 6U) != 0)
    {
        return -1;
    }

    if (out != 0)
    {
        const float ratio = 16.0f / 32767.0f;
        out[0] = (float)to_int16(&data[0]) * ratio;
        out[1] = (float)to_int16(&data[2]) * ratio;
        out[2] = (float)to_int16(&data[4]) * ratio;
    }
    return 0;
}

int IMU_ReadGyroscope(float out[3])
{
    u8 data[6];

    if (imu_read_reg(IMU_FUNC_RAW_GYRO, data, 6U) != 0)
    {
        return -1;
    }

    if (out != 0)
    {
        const float ratio = (2000.0f / 32767.0f) * (3.1415926f / 180.0f);
        out[0] = (float)to_int16(&data[0]) * ratio;
        out[1] = (float)to_int16(&data[2]) * ratio;
        out[2] = (float)to_int16(&data[4]) * ratio;
    }
    return 0;
}

int IMU_ReadMagnetometer(float out[3])
{
    u8 data[6];

    if (imu_read_reg(IMU_FUNC_RAW_MAG, data, 6U) != 0)
    {
        return -1;
    }

    if (out != 0)
    {
        const float ratio = 800.0f / 32767.0f;
        out[0] = (float)to_int16(&data[0]) * ratio;
        out[1] = (float)to_int16(&data[2]) * ratio;
        out[2] = (float)to_int16(&data[4]) * ratio;
    }
    return 0;
}

int IMU_ReadQuaternion(float out[4])
{
    u8 data[16];

    if (imu_read_reg(IMU_FUNC_QUAT, data, 16U) != 0)
    {
        return -1;
    }

    if (out != 0)
    {
        out[0] = to_float(&data[0]);    /* w */
        out[1] = to_float(&data[4]);    /* x */
        out[2] = to_float(&data[8]);    /* y */
        out[3] = to_float(&data[12]);   /* z */
    }
    return 0;
}

/* 模块存的是弧度，这里乘 57.2957795 换成度。
   注意：厂商头文件注释写的是“弧度”，但 .c 里实际做了 RAD2DEG，
   并且厂商 main.c 打印时也标的是 [deg]，所以对外统一按【度】用。 */
int IMU_ReadEuler(float out[3])
{
    u8 data[12];

    if (imu_read_reg(IMU_FUNC_EULER, data, 12U) != 0)
    {
        return -1;
    }

    if (out != 0)
    {
        const float RAD2DEG = 57.2957795f;
        out[0] = to_float(&data[0]) * RAD2DEG;   /* roll  */
        out[1] = to_float(&data[4]) * RAD2DEG;   /* pitch */
        out[2] = to_float(&data[8]) * RAD2DEG;   /* yaw   */
    }
    return 0;
}

int IMU_ReadBarometer(float out[4])
{
    u8 data[16];

    if (imu_read_reg(IMU_FUNC_BARO, data, 16U) != 0)
    {
        return -1;
    }

    if (out != 0)
    {
        out[0] = to_float(&data[0]);    /* 高度 m */
        out[1] = to_float(&data[4]);    /* 温度 C */
        out[2] = to_float(&data[8]);    /* 气压 Pa */
        out[3] = to_float(&data[12]);   /* 气压差 */
    }
    return 0;
}

int IMU_ReadVersion(u8 out[3])
{
    if (out == 0)
    {
        return -1;
    }
    return imu_read_reg(IMU_FUNC_VERSION, out, 3U);
}

int IMU_ReadAll(imu_measurement_t *out)
{
    if (out == 0)
    {
        return -1;
    }

    if (IMU_ReadAccelerometer(out->accel) != 0) { return -1; }
    if (IMU_ReadGyroscope(out->gyro) != 0)      { return -1; }
    if (IMU_ReadMagnetometer(out->mag) != 0)    { return -1; }
    if (IMU_ReadQuaternion(out->quat) != 0)     { return -1; }
    if (IMU_ReadEuler(out->euler) != 0)         { return -1; }
    if (IMU_ReadBarometer(out->baro) != 0)      { return -1; }

    return 0;
}

/*===================== 校准（当前不调用） =====================*/
/**
  * 模块的校准命令：往功能寄存器写 1，然后轮询同一个寄存器，
  * 读到 1 = 成功，其他非 0 值 = 模块报的失败码，一直读到 0 = 还没完成。
  */
static int imu_wait_calibration(u8 reg, u32 timeout_ms)
{
    u32 elapsed = 0U;
    u8  state;

    for (;;)
    {
        if (imu_read_reg(reg, &state, 1U) != 0)
        {
            return -2;
        }

        if (state != 0U)
        {
            return (state == 1U) ? 0 : -(int)state;
        }

        if ((timeout_ms != 0U) && (elapsed >= timeout_ms))
        {
            return -1;
        }

        delay_ms(100);
        elapsed += 100U;
    }
}

int IMU_CalibrateImu(u32 timeout_ms)
{
    u8 cmd = 0x01U;

    if (imu_write_reg(IMU_FUNC_CALIB_IMU, &cmd, 1U) != 0)
    {
        return -2;
    }
    return imu_wait_calibration(IMU_FUNC_CALIB_IMU, timeout_ms);
}

int IMU_CalibrateMag(u32 timeout_ms)
{
    u8 cmd = 0x01U;

    if (imu_write_reg(IMU_FUNC_CALIB_MAG, &cmd, 1U) != 0)
    {
        return -2;
    }
    return imu_wait_calibration(IMU_FUNC_CALIB_MAG, timeout_ms);
}

int IMU_CalibrateTemp(float now_temperature)
{
    int16_t raw;
    u8 data[2];

    if ((now_temperature > 50.0f) || (now_temperature < -50.0f))
    {
        return -1;
    }

    raw = (int16_t)(now_temperature * 100.0f);
    data[0] = (u8)((u16)raw & 0xFFU);
    data[1] = (u8)(((u16)raw >> 8) & 0xFFU);

    if (imu_write_reg(IMU_FUNC_CALIB_TEMP, data, 2U) != 0)
    {
        return -2;
    }
    return imu_wait_calibration(IMU_FUNC_CALIB_TEMP, 2000U);
}
