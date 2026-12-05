STM32F407VET6 智能搬运机器人（2027 工程实践）

一、项目简介
    基于 STM32F407VET6 的麦克纳姆轮智能搬运小车：
    A* 栅格导航 + MaixCAM2 视觉对位 + 二维码任务码 + 两轴机械臂。
    开发环境：Keil MDK（ARMCC 5.06），工程文件 USER/PWM.uvprojx。

二、硬件配置
    主控        STM32F407VET6
    底盘        麦克纳姆轮 x4，ZDT X42S 闭环步进
                TTL 串口单总线：STM32 PC6(TX) -> 四台 R/A/H，PC7(RX) <- 四台 T/B/L
                115200 8N1，ID = 1/2/3/4，F6 速度模式，多机同步 00 FF 66 6B
    机械臂      两轴 X42S 闭环步进
                轴1 Stp1 PA8 / Dir1 PC0；轴2 Stp2 PE11 / Dir2 PC4（TIM1 脉冲）
                位置/误差反馈：USART2(PD5/PD6)、UART4(PC10/PC11)
    舵机        3 路（TIM4）：PD12 / PD13 / PD14
    视觉        MaixCAM2，USART3 PD8(TX)/PD9(RX)，YOLO11 识别物料和圆环
    二维码      QL3301L，UART5 PC12(TX)/PD2(RX)
    陀螺仪      软件 I2C：PD10/PD11
    串口屏      USART1 PA9/PA10
    OLED        0.96 寸 I2C：PA11/PA12

三、主要功能
    1. A* 栅格导航（HARDWARE/NAV），每站重新锚定绝对航向，IMU 纠偏。
    2. 原料区：视觉对位 + 三件物料抓取。
    3. 粗加工区：三圆视觉对位 + 放置 3 件。
    4. 暂存区：两轮放置（第二轮用 MID2 模式只识别 2 号物料）。
    5. 二维码任务码解析，控制抓放顺序。
    6. 底盘四轮闭环步进：速度模式、位置轮询里程计、堵转保护自动清除、
       四台多机同步；停机按左、右、右、左顺序发帧，抵消停车偏转。

四、目录结构
    USER/        main.c（入口 + 主循环）、app_task.c/.h（任务函数）、
                 app_config.h（所有可调参数集中在这里）
    HARDWARE/    PID、NAV、MECANUM、STEPPER、SERVO、IMU、USART、OLED、KEY、LED
    VISION/      MaixCAM2 端 Python 脚本（UTF-8）
    SYSTEM/      delay、sys、tick、usart
    CORE/        CMSIS 启动文件
    FWLIB/       STM32F4 标准外设库

五、编译与下载
    Keil MDK 打开 USER/PWM.uvprojx，编译下载。
    命令行：UV4.exe -b USER/PWM.uvprojx -j0 -o OBJ/PWM.build_log.htm
    目标：0 Error(s), 0 Warning(s)。

六、调参与约定
    - 速度、PID、转弯补偿、导航、麦轮、抓放参数都在 USER/app_config.h。
    - C/H 源码为 GBK 编码 + CRLF；VISION 下 Python 为 UTF-8。
    - 底盘步进固件类型：WHEEL_X_FIRMWARE = 0（Emm）/ 1（X），四台必须一致。
    - 转弯融合（轮编码器 + 陀螺仪）默认 FUSE_W = 0（纯陀螺仪），
      装车后按 app_config.h 注释标定 WHEELBASE / TRACK / GAIN 再开启。

七、当前状态
    新底盘 X42S 电机尚未装车验证，当前为测试版本。
    装车后先核对：四台固件和菜单一致、四轮方向、位置计数，再跑导航。
