#ifndef __PWM_H
#define __PWM_H

#include "sys.h"

//////////////////////////////////////////////////////////////////////////////////
//STM32F407VET6 —— 四路 D24A / TB6612 电机驱动（TIM2 四通道 PWM）
//
//【谁是谁】编号按轮子在车上的【位置】叫，不按驱动板的字母叫。
//     位置   驱动板    PWM 脚                方向脚
//     左上    A路      PA5   TIM2_CH1       AIN1 = PC13   AIN2 = PC1
//     左下    B路      PA1   TIM2_CH2       BIN1 = PB12   BIN2 = PB13
//     右下    C路      PA2   TIM2_CH3       CIN1 = PB0    CIN2 = PB1
//     右上    D路      PA3   TIM2_CH4       DIN1 = PC2    DIN2 = PC3
//     STBY 跳帽接 3.3V 使能，不占 IO。
//
//     为什么按位置叫：写底盘逻辑的时候想的是"左上那个轮子该转多快"，
//     不是"驱动板 A 路该转多快"。位置跟驱动板字母的对应关系就是上表，
//     而驱动板字母跟桌面《电机引脚定义表》是一致的，两头都对得上。
//     代码里对外的名字是 MOTOR_leftup / MOTOR_leftdown /
//     MOTOR_rightdown / MOTOR_rightup，下面 MOTOR_ENABLE_A~D 和
//     MOTOR_AIN1_H 这类保留字母，是因为它们说的是驱动板本身那一路。
//
//     GPIO 初始化顺序：Motor_Init() 只配 8 个方向脚；4 个 PWM 脚在
//     TIM2_PWM_Init() 里配成复用。两个都要调，先调哪个都行。
//     下面 MOTOR_ENABLE_A/B/C/D 全是 1，四路这一版都放开了。
//     想临时关掉某一路（比如那一路还没接线），把对应的改成 0，
//     Motor_Init() 和 TIM2_PWM_Init() 就都不会去碰它的引脚。
//
//【和桌面《电机引脚定义表》的唯一一处出入：PWMA 从 PA0 挪到了 PA5】
//     桌面表上 PWMA 写的是 PA0，但 PA0 是板载 WK_UP 按键，这个按键要留着
//     （按一下触发一轮演示，见 main.c 的 DEMO_USE_KEY），所以让路了。
//     TIM2_CH1 一共就 PA0 / PA5 / PA15 三个落脚点，PA15 是板载 W25QXX
//     Flash 占的（见《引脚分配表.txt》第四节第 3 条），所以只能去 PA5。
//     PA5 在本工程里完全空闲（《引脚分配表.txt》第五节"空闲引脚"里的 PA4 PA5）。
//     **接线的时候 PWMA 那根要插 PA5，不是 PA0。**
//
//【PWMB 就没这么好运气了：PA1 必须让，LED2 挪走了】
//     TIM2_CH2 只有 PA1 / PB3 两个落脚点，PB3 同样被板载 Flash 占着，
//     所以 PWMB 只能落在 PA1 —— 而 PA1 是板载 LED2(D2)。
//     处理办法：LED2 挪到 PE0，见 HARDWARE/LED/led.h。
//     代价是板载那颗 D2 不会再亮了（它就焊死在 PA1 上，改不了）。
//     要指示灯就自己拿个 LED 串 1k 电阻接到 PE0；不想接也没事，
//     状态全看 OLED 屏幕，那个比一颗灯直观得多。
//     方向脚、PWMC、PWMD 都按桌面表原样，一根没动。
//
//【和步进编码器的关系（别乱改）】
//     TIM2_CH3/CH4 另有一份重映射落在 PB10/PB11 上，而 PB10/PB11 正是
//     步进轴1 编码器的 A/B。本文件不做任何 GPIO_PinRemapConfig，
//     走的是默认映射 PA2/PA3，所以两边不打架。
//     TIM2 还有 PA6/PA7（完全重映射）和 PA15/PB3（部分重映射）两套脚，
//     本文件同样一律不用。想改 PWM 脚的人，先看工程根目录《引脚分配表.txt》。
//
//【怎么用】
//     Motor_Init();                                // 上电初始化一次
//     Motor_SetSpeed(MOTOR_leftup,  250);          // 左上轮往前，50% 速度
//     Motor_SetSpeed(MOTOR_leftup, -250);          // 左上轮往后，同样 50%
//     Motor_SetSpeed(MOTOR_leftup,    0);          // 刹车
//     Motor_Brake(MOTOR_leftup);                   // 同上，刹车
//     Motor_SetDir(MOTOR_leftup, 1);               // 只改方向，速度保持不变
//     Motor_SetCcr(MOTOR_leftup, 250);             // 直接写 CCR，和原来的 MOTORA_PWM() 一回事
//     Motor_BrakeAll();                            // 四路一起刹车
//
//     speed 是带符号的：正 = 往前、负 = 往后、0 = 刹车，|speed| 越大越快，
//     范围 ±MOTOR_SPEED_MAX，超出去会被自动限住。
//     "往前/往后"已经按每路的倒转开关换算过了，见下面那一节。
//
//     左右两侧以后要成对用，自己写两行就行（左边 = 左上 + 左下）：
//         Motor_SetSpeed(MOTOR_leftup,  300);
//         Motor_SetSpeed(MOTOR_leftdown, 300);
//     想省事就在这边再加个 Motor_SetLeftSpeed() 之类的小函数包一下，
//     主循环的逻辑不用重写。
//
//【接线那一侧别忘了】D24A 的 GND 必须和单片机 GND 共地，
//     VM 接 12V 那套电池，逻辑电源 VCC 接 3.3V/5V。
//     不共地的话电机要么不动，要么乱转。
//////////////////////////////////////////////////////////////////////////////////

/*========================= 放开哪几路（字母=驱动板那一路） =========================*/
/* 1 = 配置该路的 GPIO（PWM 脚 + 两个方向脚），0 = 一根都不碰 */
#define MOTOR_ENABLE_A          1       /* 左上 */
#define MOTOR_ENABLE_B          1       /* 左下 */
#define MOTOR_ENABLE_C          1       /* 右下 */
#define MOTOR_ENABLE_D          1       /* 右上 */

/*========================= 每路"正没正"的倒转开关 =========================*/
/* 四个轮子在车上的安装方向不一样（常见的是前后两个电机对着装），
   所以同一个"正转"信号，四个轮子看起来不一定都朝前转。
   这里标 1 的那一路，Motor_SetDir(id,1) 会被翻译成"反着给方向脚"，
   于是对外的语义统一成：

       Motor_SetDir(id, 1)        让这个轮子朝【车前进的方向】转
       Motor_SetSpeed(id, +250)   四路都是往前

   实测（2026-09-25，麦轮装车后按按键跑 Motor_Demo 看出来的）：
       左上、右上 给正速度就是朝前 —— 标的 0
       左下、右下 给正速度是朝后   —— 标的 1

   哪一路看着不对，把对应那个 0/1 翻过来即可。
   也可以不动代码、直接把那一路驱动板上的两根电机线对调 —— 效果一样，
   但换过线的话记得把这里的值也一起改，不然两处抵消又反回去了。 */
#define MOTOR_leftup_INVERT     0
#define MOTOR_leftdown_INVERT   1
#define MOTOR_rightdown_INVERT  1
#define MOTOR_rightup_INVERT    0

/*========================= PWM 参数 =========================*/
/* PWM 频率 = 84MHz / (PSC+1) / (ARR+1) = 84MHz / 84 / 500 = 2kHz */
#define MOTOR_PWM_ARR           499U    /* 自动重装载值：ARR+1 = 500 格 */
#define MOTOR_PWM_PSC           83U     /* 预分频：84MHz / 84 = 1MHz */
#define MOTOR_PWM_PERIOD        500U    /* 一个周期多少格（= ARR+1） */
#define MOTOR_SPEED_MAX         500     /* Motor_SetSpeed 的绝对值上限 */

/* OC 输出极性。原工程用的是"低有效"：CCR 越大，输出高电平越少，电机越慢。
   本文件把这件事藏在 Motor_SetSpeed() 里翻过来了，所以 speed 越大越快。
   哪天发现 speed 越大反而越慢，把这个改成 0 即可。 */
#define MOTOR_PWM_ACTIVE_LOW    1

/*========================= 方向脚宏（原样保留，字母=驱动板那一路） =========================*/
/* 【2026-09-26 更正】这里原来写的是"两个方向脚都拉低 = TB6612 短路刹车"，
   写错了。TB6612FNG 真值表（STBY 拉高）：
       两个都【拉高】            -> Short brake（输出都拉低，真刹）
       两个都拉低 + PWM 为高     -> Stop / High impedance（输出断开 = 滑行）
       两个都拉低 + PWM 为低     -> Short brake（这一半是刹的）
   也就是说"拉低"只是断断续续地刹一下，刹车力跟占空比有关，PWM 高的时候在滑。
   实测也对得上：轮子到点断电之后还会往前滑 0.2 圈（WHL1 要 3 圈，停在 3.2）。 */
/* 停车方式（2026-09-26 新增。默认 0 = 行为跟以前完全一样，不用改）
   0 = 两个方向脚拉低（原来的做法）
       停车之后轮子还会滑 0.1~0.2 圈。
       好处：停下以后轮子能自由转 —— 手推车轻松、ENCS 手动转轮子轻松、
             WHL1 这种只转一个轮子的动作不会拖着另外三个轮子走。
   1 = 两个方向脚拉高（短路制动）
       停下之后绕组被短接，几乎立刻停住；落点准，而且跟速度无关
       （不用再靠"把速度降下来减少滑行"那一套）。
       代价：停下之后四个轮子都抱死 —— 推车发涩、ENCS 手动转轮子变沉、
             WHL1 只转一个轮子要拖着另外三个抱死的轮子走（很可能原地打滑）。
       开的时候 mecanum_move.h 的 MOTION_MIN_SPEED 可以调回 100，
       MOTION_STOP_AT_REVS 保持 0.04 就够。
   想试就把这个数改成 1，Rebuild，【先架空跑】确认停下之后轮子真的不转再落地。 */
#define MOTOR_STOP_SHORT_BRAKE  0
#define MOTOR_AIN1_H  GPIO_SetBits(GPIOC,GPIO_Pin_13)
#define MOTOR_AIN1_L  GPIO_ResetBits(GPIOC,GPIO_Pin_13)
#define MOTOR_AIN2_H  GPIO_SetBits(GPIOC,GPIO_Pin_1)
#define MOTOR_AIN2_L  GPIO_ResetBits(GPIOC,GPIO_Pin_1)

#define MOTOR_BIN1_H  GPIO_SetBits(GPIOB,GPIO_Pin_12)
#define MOTOR_BIN1_L  GPIO_ResetBits(GPIOB,GPIO_Pin_12)
#define MOTOR_BIN2_H  GPIO_SetBits(GPIOB,GPIO_Pin_13)
#define MOTOR_BIN2_L  GPIO_ResetBits(GPIOB,GPIO_Pin_13)

#define MOTOR_CIN1_H  GPIO_SetBits(GPIOB,GPIO_Pin_0)
#define MOTOR_CIN1_L  GPIO_ResetBits(GPIOB,GPIO_Pin_0)
#define MOTOR_CIN2_H  GPIO_SetBits(GPIOB,GPIO_Pin_1)
#define MOTOR_CIN2_L  GPIO_ResetBits(GPIOB,GPIO_Pin_1)

#define MOTOR_DIN1_H  GPIO_SetBits(GPIOC,GPIO_Pin_2)
#define MOTOR_DIN1_L  GPIO_ResetBits(GPIOC,GPIO_Pin_2)
#define MOTOR_DIN2_H  GPIO_SetBits(GPIOC,GPIO_Pin_3)
#define MOTOR_DIN2_L  GPIO_ResetBits(GPIOC,GPIO_Pin_3)

/*========================= PWM 占空比宏（原样保留） =========================*/
#define MOTORA_PWM(val) TIM_SetCompare1(TIM2,(val))
#define MOTORB_PWM(val) TIM_SetCompare2(TIM2,(val))
#define MOTORC_PWM(val) TIM_SetCompare3(TIM2,(val))
#define MOTORD_PWM(val) TIM_SetCompare4(TIM2,(val))
#define MOTOR_PWM(val)  MOTORA_PWM(val)     /* 旧名兼容 = 左上 */

/*========================= 按位置统一接口 =========================*/
typedef enum
{
    MOTOR_leftup = 0,   /* 左上：驱动板 A 路，PWM=PA5  方向=PC13/PC1  */
    MOTOR_leftdown,     /* 左下：驱动板 B 路，PWM=PA1  方向=PB12/PB13 */
    MOTOR_rightdown,    /* 右下：驱动板 C 路，PWM=PA2  方向=PB0/PB1   */
    MOTOR_rightup,      /* 右上：驱动板 D 路，PWM=PA3  方向=PC2/PC3   */
    MOTOR_COUNT         /* 一共几路，给 for 循环当上界用 */
} MotorId_t;

void TIM2_PWM_Init(u32 arr,u32 psc);            /* TIM2 四通道 PWM 初始化 */
void Motor_Init(void);                          /* 方向脚初始化 + 上电刹车 */
void Motor_SetDir(MotorId_t id,u8 dir);         /* 0 = 往后，1 = 往前（已含倒转开关） */
void Motor_SetCcr(MotorId_t id,u16 ccr);        /* 直接写 CCR（0 ~ 500），绕开倒转开关 */
void Motor_SetSpeed(MotorId_t id,s16 speed);    /* 带符号速度，负 = 往后，0 = 刹车 */
void Motor_Brake(MotorId_t id);                 /* 该路刹车（两个方向脚都拉低） */
void Motor_BrakeAll(void);                      /* 四路一起刹车 */
void Motor_ShortBrakeAll(void);                /* 四路一起短路制动，转弯停稳用 */
void Motor_ShortBrake(MotorId_t id);            /* 短路制动（两根输入都拉高）：锁轮时用，停住也有保持力 */

#endif
