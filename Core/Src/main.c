/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
//#include "motor.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
//【调参区】
#define NOT_RECEIVE    4000  // 4 秒没收到有效指令，车轮停车，夹爪停止连调。
#define CLAW_HOLD_MS    100  // 按住按钮 200 毫秒，舵机才开始连调。(不要写成400，否则短按按钮之后舵机停不下来）
#define CLAW_REPEAT_MS  50  // 舵机连调时，每隔 100 毫秒调 1 度。

/* 装好连夹爪，按实际开口大小修改下面三个数。
   这里假设角度越大，夹爪越紧。
	 到时候通过蓝牙不断发送 18、17 来观察是否角度越大，夹爪越紧。
*/
#define CLAW_OPEN_ANGLE     75   // 张开，放下方块
#define CLAW_50MM_ANGLE    100   // 夹 50 mm 大方块
#define CLAW_30MM_ANGLE    115   // 夹 30 mm 小方块
// 【调参区】 ===== 后轮升降（19 上升，1A 和 1E 下降）。先量准第一项，再调距离和时间。=====
#define LIFT_LEAD_UM       3000U   // 【最新改动】 电机转一圈，后轮下降多少微米。3 mm 填 3000，2.5 mm 填 2500。
#define LIFT_DISTANCE_MM     60U   // 【最新改动】 从当前位置最多升降多少毫米。10 厘米填 100，7 厘米填 70。
#define LIFT_TIME_MS       20000U   // 【最新改动】 一次升降的总时间上限，含加减速。行程不变时用时越短越快，4 秒填 4000，5 秒填 5000。
#define LIFT_RAMP_MS        400U   // 【最新改动】 起步加速、正常到位前减速各用多少毫秒。400 表示两端各用 0.4 秒，松手则直接停。
#define STEP_PER_TURN     1600U    // 【最新改动】照抄驱动器的 Pulse/rev。1.8 度电机用 8 细分（S123)，一圈是 200 × 8 个脉冲。4细分，转得更快
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define STEP_PUL_PIN      GPIO_PIN_0 // 【最新改动】PA0 接 TB6600 的 PUL+，每个脉冲走一个细分步。
#define STEP_DIR_PIN      GPIO_PIN_1 // 【最新改动】PA1 接 DIR+，共阴接法下两个负端接信号地。
#define STEP_FORWARD      1          // 【最新改动】正转，PA1 输出低电平。
#define STEP_REVERSE      (-1)       // 【最新改动】反转，PA1 输出高电平。
#define LIFT_RESERVE_MS 50U // 【最新改动】 在总时间内预留 50 毫秒，给定时器取整和最后一个脉冲收尾。
#if STEP_PER_TURN < 1 || LIFT_LEAD_UM < 1 || LIFT_DISTANCE_MM < 1 // 【最新改动】 检查每圈脉冲数、每圈移动量和单次行程。
#error "Check STEP_PER_TURN, LIFT_LEAD_UM and LIFT_DISTANCE_MM" // 【最新改动】 这三项都必须大于 0。
#elif LIFT_RAMP_MS < 1 || LIFT_TIME_MS <= LIFT_RESERVE_MS + 2ULL * LIFT_RAMP_MS // 【最新改动】 扣掉预留、加速、减速后，还要有匀速时间。
#error "Check LIFT_RAMP_MS and LIFT_TIME_MS" // 【最新改动】 加减速时间要大于 0，总时间要足够长。
#endif // 【最新改动】 参数不合理就让编译器报错，避免把错误设置烧进小车。
// 【最新改动】 毫米乘 1000 变成微米，先乘每圈脉冲数再除以导程，保留不足一圈的行程。
#define LIFT_PULSES ((LIFT_DISTANCE_MM * 1000ULL * STEP_PER_TURN + LIFT_LEAD_UM / 2U) / LIFT_LEAD_UM) // 【最新改动】 四舍五入。100 mm 行程、4 mm 导程、每圈 1600 个脉冲，共 40000 步。
#define LIFT_RUN_MS (LIFT_TIME_MS - LIFT_RESERVE_MS) // 【最新改动】 计划用 3950 毫秒走完整段，脉冲发够就停。
#define LIFT_AVG_HZ (LIFT_PULSES * 1000ULL / LIFT_RUN_MS) // 【最新改动】 每秒平均需要多少个脉冲。
#define LIFT_START_HZ ((LIFT_AVG_HZ < 500U) ? LIFT_AVG_HZ : 500U) // 【最新改动】 从原来的慢速起步，短行程可以更慢。
// 【最新改动】 加速和减速各走一段斜坡。两段合起来相当于一段起步速度加一段最高速度。
#define LIFT_TOP_HZ ((LIFT_PULSES * 1000ULL - LIFT_START_HZ * LIFT_RAMP_MS) / (LIFT_RUN_MS - LIFT_RAMP_MS)) // 【最新改动】
#if LIFT_START_HZ < 140U || LIFT_TOP_HZ > 20000U || LIFT_PULSES > 0xFFFFFFFFULL // 【最新改动】
#error "Lift rate out of range: check lead, distance, time and pulse/rev" // 【最新改动】 防止定时器溢出或中断过密。
#endif // 【最新改动】
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
//int8_t Speed=0;

uint8_t RxData = 0x00;          // 接收缓冲区：存1个字节。 蓝牙

static volatile uint32_t lastCmdTick = 0;//上次按钮命令时间戳
static volatile uint8_t carMoving = 0;//小车运动状态：1（动），0（停）

/* 串口中断要读写待发送的角度。有效角度是 0 到 180 度，所以选择-1 表示没有待发数据。
tim.c----static int16_t servoTargetAngle = 90;它负责记住舵机当前设定的目标角度。
*/
static volatile int16_t pendingAngle = -1; 
static volatile int8_t clawDir = 0;        // 夹爪状态，对应carMoving小车运动状态。1 表示连续加，-1 表示连续减，0 表示保持当前角度。
static volatile uint32_t clawStepTick = 0; // 上次调了 1 度的时刻，只用来算下一步，不会延长蓝牙断连保护超时。
static volatile uint32_t clawWaitMs = 0;   // 从上一步算起，要等多少毫秒才可以再调 1 度。
static volatile uint32_t stepperCmdTick = 0;           // 【最新改动】单独记时间，开车或调夹爪不会让步进电机一直转。
static volatile uint32_t liftLeft = 0; // 【最新改动】 升降还要发几个脉冲，减到 0 就停车。
static volatile uint8_t liftLocked = 0; // 【最新改动】 按一次只走一段，停稳后用 1B 或 05 允许下一次。
static volatile uint8_t pulHigh = 0;                        // 【最新改动】1 表示这一个脉冲还没结束。
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void SendClawAngle(void); // 先告诉编译器，后面有一个把目标角度发给手机的函数。
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


//_1电机A，左前轮
void SetSpeedA(int16_t Speed)//有符号16位整数,所以SetSpeedA() 可以传正数、负数
{
	// Speed > 0 ：电机A正转
// Speed < 0 ：电机A反转
	if(Speed>=0)
	{
		// 正转方向
        // PA4 = 高电平，PA5 = 低电平
	    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
	    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
		
		// 设置 TIM2 通道3 的PWM比较值
        // Speed越大，高电平时间越长，电机转得越快
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, Speed);
	}
	
	
	else
	{// 反转方向
        // PA4 = 低电平，PA5 = 高电平
	    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
	    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
		
		// Speed是负数，但是PWM比较值不能填负数
        // 所以这里用 -Speed，把负数变成正数
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, -Speed);
	}
}


//_1电机B，左后轮
void SetSpeedB(int16_t Speed)
{
    if(Speed >= 0) {
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET); //特殊的轮子，因为装电机的朝向  
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_SET); 
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, Speed);
    } else {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, -Speed);
    }
}


//_2电机C，右前轮
void SetSpeedC(int16_t Speed)
{
	if(Speed>=0)
	{
		// 正转方向
        // PB4 = 高电平，PB5 = 低电平
	    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET);
	    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
		
		
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, Speed);
	}
	
	
	else
	{// 反转方向
        
	    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET);
	    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);
		
		
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, -Speed);
	}
}

//_2电机D，右后轮
void SetSpeedD(int16_t Speed)
{
    if(Speed >= 0) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET); 
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, Speed);
    } 
		else {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, -Speed);
    }
}


//橡胶轮运动函数和俯视X型麦轮运动函数通用：
void Advance_SlowSpeed(void) //慢速前进（停车微调、颠簸路段）
{
    SetSpeedA(28);
    SetSpeedB(28);
    SetSpeedC(30);
    SetSpeedD(30);
	
	  carMoving = 1;
}

void Advance_MediumSpeed(void) //中速前进(平路)
{
    SetSpeedA(58);
    SetSpeedB(58);
    SetSpeedC(60);
    SetSpeedD(60);
	
	  carMoving = 1;
}

void Advance_HighSpeed(void) //高速前进(平路)
{
    SetSpeedA(83);
    SetSpeedB(83);
    SetSpeedC(85);
    SetSpeedD(85);
	
	  carMoving = 1;
}

void Advance_FullSpeed(void) //全速前进（爬坡）
{
    SetSpeedA(97);
    SetSpeedB(97);
    SetSpeedC(99);
    SetSpeedD(99);
	
	  carMoving = 1;
}


void Recoil_SlowSpeed(void) //慢速后退（停车微调）
{
    SetSpeedA(-28);
    SetSpeedB(-28);
    SetSpeedC(-30);
    SetSpeedD(-30);
	
	  carMoving = 1;
}


void Left_InPlace(void) //原地左转（停车微调）//橡胶轮和俯视X型麦轮都是一样的正负号：
{
    SetSpeedA(-30);
    SetSpeedB(-30);
    SetSpeedC(30);
    SetSpeedD(30);
	
	  carMoving = 1;
}


void Left_Turn(void) //正常左转
{
    SetSpeedA(30);
    SetSpeedB(30);
    SetSpeedC(70);
    SetSpeedD(70);
	
	  carMoving = 1;
}

//void Recoil_Left(void) //后退同时左转//橡胶轮独有参数大小不同
//{
//    SetSpeedA(-30);
//    SetSpeedB(-30);
//    SetSpeedC(-70);
//    SetSpeedD(-70);
//	
//	  carMoving = 1;
//}

void Recoil_Left(void) //后退同时左转//俯视X型麦轮独有参数大小不同
{
    SetSpeedA(-70);
    SetSpeedB(-30);
    SetSpeedC(-30);
    SetSpeedD(-70);
	
	  carMoving = 1;
}

void Right_InPlace(void) //原地右转（停车微调）
{
    SetSpeedA(30);
    SetSpeedB(30);
    SetSpeedC(-30);
    SetSpeedD(-30);
	
	  carMoving = 1;
}

void Right_Turn(void) //正常右转
{
    SetSpeedA(70);
    SetSpeedB(70);
    SetSpeedC(30);
    SetSpeedD(30);
	
	  carMoving = 1;
}

//void Recoil_Right(void) //后退同时右转//橡胶轮独有参数大小不同
//{
//    SetSpeedA(-70);
//    SetSpeedB(-70);
//    SetSpeedC(-30);
//    SetSpeedD(-30);
//	
//	  carMoving = 1;
//}

void Recoil_Right(void) //后退同时右转//俯视X型麦轮独有参数大小不同
{
    SetSpeedA(-30);
    SetSpeedB(-70);
    SetSpeedC(-70);
    SetSpeedD(-30);
	
	  carMoving = 1;
}

void Stop(void) //小车停止
{
    SetSpeedA(0);
    SetSpeedB(0);
    SetSpeedC(0);
    SetSpeedD(0);
	
	  carMoving = 0;
}


void Left_Parallel(void) //左平移//俯视X型麦轮运动函数独有正负号：
{
    SetSpeedA(-30);
    SetSpeedB(30);
    SetSpeedC(30);
    SetSpeedD(-30);
	
	  carMoving = 1;
}

//俯视X型麦轮独有运动函数：
void Right_Parallel(void) //右平移
{
    SetSpeedA(30);
    SetSpeedB(-30);
    SetSpeedC(-30);
    SetSpeedD(30);
	
	  carMoving = 1;
}

void UpperLeft_Parallel(void) //左上平移
{
    SetSpeedA(0);
    SetSpeedB(30);
    SetSpeedC(30);
    SetSpeedD(0);
	
	  carMoving = 1;
}

void UpperRight_Parallel(void) //右上平移
{
    SetSpeedA(30);
    SetSpeedB(0);
    SetSpeedC(0);
    SetSpeedD(30);
	
	  carMoving = 1;
}

void BottomLeft_Parallel(void) //左下平移
{
    SetSpeedA(-30);
    SetSpeedB(0);
    SetSpeedC(0);
    SetSpeedD(-30);
	
	  carMoving = 1;
}

void BottomRight_Parallel(void) //右下平移
{
    SetSpeedA(0);
    SetSpeedB(-30);
    SetSpeedC(-30);
    SetSpeedD(0);
	
	  carMoving = 1;
}

static void ClawStep(int8_t dir, uint32_t waitMs) { // dir 决定舵机加还是减角度，1 是加，-1 是减。waitMs 表示下一步要等多久。
    clawDir = dir;                                 // 记住方向，1 是加，-1 是减。
    clawStepTick = HAL_GetTick();                  // 记住这次调角度的时间。
    clawWaitMs = waitMs;                           // 第一步后等 400 毫秒，之后每步等 100 毫秒。
	pendingAngle = Servo_AdjustAngle(dir);         // 舵机调 1 度，记下新的目标角度。
    if (pendingAngle == 0 || pendingAngle == 180)  // 到达程序允许的最小或最大角度时，
			clawDir = 0;                               // 舵机停止连调。
    SendClawAngle();                               // 把目标角度发给手机。
}                                                  // 本次只调 1 度。
//记住舵机的转动方向（加角度还是减角度）
//          ↓
//记住本次调节角度的时间
//          ↓
//记住下一次调节需要等待多久
//          ↓
//舵机增加1度或者减少1度
//          ↓
//记住调节后的目标角度
//          ↓
//是否已经达到0度或者180度？
//       /           \
//      是            否
//      ↓             ↓
//停止连续调节    保持转动方向
//      ↓             ↓
//      └──────┬──────┘
//             ↓
//    将目标角度发送给手机
//             ↓
//          函数结束


static void Stepper_Init(void)                         // 【最新改动】上电只准备引脚，等手机发指令才转。
{                                                      // 【最新改动】MX_GPIO_Init 已经打开了 GPIOA 的时钟。
    GPIO_InitTypeDef pin = {0};                        // 【最新改动】只配置 PA0 和 PA1，保留车轮和夹爪的引脚。
    pin.Pin = STEP_PUL_PIN | STEP_DIR_PIN;             // 【最新改动】两个引脚都用普通输出模式。
    pin.Mode = GPIO_MODE_OUTPUT_PP;                    // 【最新改动】推挽输出，可以主动拉高和拉低。
    pin.Speed = GPIO_SPEED_FREQ_LOW;                   // 【最新改动】这里设置引脚翻转速度，电机转速由 TIM4 发脉冲的频率决定。
    HAL_GPIO_WritePin(GPIOA, pin.Pin, GPIO_PIN_RESET); // 【最新改动】先准备低电平，避免启动时误发脉冲。
    HAL_GPIO_Init(GPIOA, &pin);                        // 【最新改动】再将两个脚切换为输出。
    __HAL_RCC_TIM4_CLK_ENABLE(); // 【最新改动】 TIM1、2、3 留给舵机和车轮，TIM4 只负责后轮升降。
    TIM4->CR1 = TIM_CR1_ARPE | TIM_CR1_URS; // 【最新改动】 先不开表。新周期在下次溢出时生效，手动更新时不产生中断。
    TIM4->PSC = 3U; // 【最新改动】 本工程 TIM4 时钟 72 MHz，除以 4 后每秒计数 1800 万次。
    TIM4->SR = 0U; // 【最新改动】 清除旧标志。
    TIM4->DIER = TIM_DIER_UIE; // 【最新改动】 每到一个半周期，请求一次中断。
    HAL_NVIC_SetPriority(TIM4_IRQn, 0, 0); // 【最新改动】 和串口、SysTick 同级，避免三者互相打断。
    HAL_NVIC_EnableIRQ(TIM4_IRQn); // 【最新改动】 收到 19、1A 或 1E 后才启动计数。
}                                                      // 【最新改动】空闲时 PUL 保持低电平。
static void Lift_SetSpeed(uint32_t hz) // 【最新改动】 hz 是每秒发多少个完整脉冲。
{ // 【最新改动】
    TIM4->ARR = 9000000U / hz - 1U; // 【最新改动】 一个脉冲要翻转两次 PA0，所以用 1800 万的一半。
} // 【最新改动】
static void Lift_Start(int8_t dir) // 【最新改动】 两个方向共用同一条加减速曲线，只有 PA1 的电平不同。
{ // 【最新改动】
    if (liftLocked || (TIM4->CR1 & TIM_CR1_CEN)) return; // 【最新改动】 连发不会增加行程，换方向前先松手。
    liftLocked = 1; // 【最新改动】 完成后保持锁定，避免按键连发又启动。
    HAL_GPIO_WritePin(GPIOA, STEP_DIR_PIN, dir == STEP_FORWARD ? GPIO_PIN_RESET : GPIO_PIN_SET); // 【最新改动】 PA1 低电平正转上升，高电平反转下降。
    liftLeft = LIFT_PULSES; // 【最新改动】 只在起步时装入一次总步数。
    stepperCmdTick = HAL_GetTick(); // 【最新改动】 从现在开始计时，其他按键不能延长本次升降。
    Lift_SetSpeed(LIFT_START_HZ); // 【最新改动】 先慢速起步，也给方向信号留出稳定时间。
    TIM4->EGR = TIM_EGR_UG; // 【最新改动】 装入分频和周期，并让计数器从零开始。
    TIM4->CR1 |= TIM_CR1_CEN; // 【最新改动】 开始计时，第一个半周期结束才发第一步。
} // 【最新改动】
static void Lift_UpdateSpeed(uint32_t elapsed) // 【最新改动】 每毫秒算一次速度，具体的脉冲由 TIM4 发。
{ // 【最新改动】
    uint32_t ramp = LIFT_RAMP_MS; // 【最新改动】 中间匀速时用完整的斜坡高度。
    uint32_t hz; // 【最新改动】
    if (elapsed >= LIFT_TIME_MS) { // 【最新改动】 即使脉冲没有发完，到时间也要停。
        liftLeft = 0; // 【最新改动】
        return; // 【最新改动】
    } // 【最新改动】
    if (elapsed < LIFT_RAMP_MS) ramp = elapsed; // 【最新改动】 刚起步，速度逐渐增加。
    if (elapsed >= LIFT_RUN_MS) ramp = 0; // 【最新改动】 末尾只用起步速度补足取整相差的几步。
    else if (LIFT_RUN_MS - elapsed < LIFT_RAMP_MS) ramp = LIFT_RUN_MS - elapsed; // 【最新改动】 快停时逐渐减速。
    hz = LIFT_START_HZ + (uint32_t)(LIFT_TOP_HZ - LIFT_START_HZ) * ramp / LIFT_RAMP_MS; // 【最新改动】
    Lift_SetSpeed(hz); // 【最新改动】
} // 【最新改动】
void Lift_Pulse(void) // 【最新改动】 TIM4 每次中断只处理半个脉冲，不在这里等待。
{ // 【最新改动】
    if (!(TIM4->CR1 & TIM_CR1_CEN)) return; // 【最新改动】 已经停车，忽略残留中断。
    if (pulHigh) { // 【最新改动】 前半拍已拉高，即使刚收到停止命令也要把这个脉冲发完整。
        HAL_GPIO_WritePin(GPIOA, STEP_PUL_PIN, GPIO_PIN_RESET); // 【最新改动】
        pulHigh = 0; // 【最新改动】
    } else if (liftLeft > 0) { // 【最新改动】 只在上升沿记一步。
        HAL_GPIO_WritePin(GPIOA, STEP_PUL_PIN, GPIO_PIN_SET); // 【最新改动】
        pulHigh = 1; // 【最新改动】
        liftLeft--; // 【最新改动】
        return; // 【最新改动】 先保持高电平，下一次中断再拉低。
    } // 【最新改动】
    if (liftLeft == 0) TIM4->CR1 &= ~TIM_CR1_CEN; // 【最新改动】 停表，PA0 保持低电平。
} // 【最新改动】
static void Stepper_Stop(void) // 【最新改动】 收到 1B 或 05，停止本次升降并允许下一次按键。
{ // 【最新改动】
    liftLeft = 0; // 【最新改动】 不再发新脉冲，TIM4 会把已经拉高的 PA0 拉低。
    liftLocked = 0; // 【最新改动】 到位后必须松手或按停止键，连发不能多走一段。
} // 【最新改动】
void Stepper_Tick(void) // 【最新改动】 SysTick 每毫秒检查一次用时，TIM4 负责发脉冲。
{ // 【最新改动】
    if (TIM4->CR1 & TIM_CR1_CEN) { // 【最新改动】 只有升降过程中才需要调速和检查超时。
        Lift_UpdateSpeed(HAL_GetTick() - stepperCmdTick); // 【最新改动】 传入这次升降已经过了多少毫秒。
    } // 【最新改动】
} // 【最新改动】
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  // 主循环用这个变量记住当前时间，单位是毫秒。
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
lastCmdTick = HAL_GetTick();//初始化，获取按钮命令时间戳
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_TIM1_Init();  // 配置舵机专用的 50 Hz 定时器。
  /* USER CODE BEGIN 2 */
  Stepper_Init();                                      // 【最新改动】蓝牙开始接收前，把步进电机的脉冲和方向脚准备好。
	// 上电后，先让两个电机速度为0
// 刚开机先别乱动，保证安全
	SetSpeedA(0);
	SetSpeedB(0);
	
	SetSpeedC(0);
	SetSpeedD(0);

//这里的5不是在任何ARR下都固定等于5%
// 它本质上是PWM比较值CCR
// 因为我的TIM2周期ARR设置为99，那么CCR=5就是5%占空比

////	SetSpeedA(30);// 电机A %占空比.-100~100！
////	HAL_Delay(2000);
//	
//	SetSpeedA(-30);
//	HAL_Delay(2000);
////	
////	SetSpeedB(30);// 电机B %占空比。-100~100！
////	HAL_Delay(2000);
//	
//	SetSpeedB(-30);
//	HAL_Delay(2000);
//	
//	SetSpeedC(30);
//	
//	SetSpeedD(30);


// 启动 TIM2 通道3\4 的PWM输出
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_3);// PWMA
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);// PWMB
	
	// 启动 TIM3 通道3\4 的PWM输出
	HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_3);// PWMA
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);// PWMB

  /* 启动 TIM1 通道1 的PWM输出,只写(HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);也可以。
	[MG996] TIM1 的初始脉宽是 1500 微秒，上电先回到 90 度。
     PWM 只启动一次，之后定时器会自动重复输出，停车时也能保持夹爪角度。 
		 尝试启动舵机PWM
        ↓
    是否启动成功？
       /       \
     成功       失败
      ↓          ↓
继续执行程序   Error_Handler()
                 ↓
              停在死循环
							*/
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

	//开启接收中断
	HAL_UART_Receive_IT(&huart1, &RxData, 1);
	
	

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
    // 新版由串口中断执行连调和超时保护，不启用主循环，避免增加元件后主循环卡死。旧版主循环进行以下动作：
//		4秒没收到有效蓝牙指令？
//          ↓
//    对 → 车轮停车，舵机停止连调
//          ↓
//    错
//          ↓
//    是否还按着加1度或减1度按钮？
//          ↓
//    是否已经等够时间？
//          ↓
//    是 → 舵机再调1度

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* 把目标角度发给手机，例如 Angle=91。舵机本身没有回传实测角度。 */
static void SendClawAngle(void)
//负责把舵机的目标角度通过HC05蓝牙发送给你的手机，你就知道目前已经调到多少度了
//它可以直接读取前面定义的pendingAngle
{
    static char text[16]; 
/* 串口HAL_UART_Transmit_IT(...)在SendClawAngle函数结束后还要读这段文字，所以用 static 保留char text[16]
	数组位置	存放内容
text[0]	'A'
text[1]	'n'
text[2]	'g'
text[3]	'l'
text[4]	'e'
text[5]	'='
text[6]	'9'
text[7]	'1'
text[8]	'\r' 回车
text[9]	'\n' 换行
text[10]	'\0' 字符串结束标志*/
    int length;//保存这次需要发送的字节数量。因为串口发送函数需要知道：从哪里开始发送，一共发送多少个字节

    /* 上一条还没发完就先返回，避免改坏正在发送的文字。
       连续按键时，每次微调都生效，串口空闲后再发最新的角度。 */
    if (pendingAngle < 0 || huart1.gState != HAL_UART_STATE_READY)
			//检查：现在有没有角度需要发送？现在串口能不能发送？||或
/*		gState 负责记录串口的一般状态和发送状态。
HAL_UART_STATE_READY	已经准备好，可以启动发送
HAL_UART_STATE_BUSY_TX	正在发送数据
HAL_UART_STATE_RESET	尚未初始化或已复位*/
    {
        return;//退出函数
    }

    length = snprintf(text, sizeof(text), "Angle=%d\r\n", pendingAngle);//把数字形式的角度转换成手机能够直接看懂的文字，并存入数组。
    // [MG996] 用中断发送，不在这里等手机收完，车轮仍能及时响应指令。
    if (HAL_UART_Transmit_IT(&huart1, (uint8_t *)text, (uint16_t)length) == HAL_OK)//使用串口中断发送数据,从 text 数组开头开始，一共发送 10 个字节
    {
        pendingAngle = -1;//发送数据成功后执行pendingAngle = -1，表示现在没有新的角度需要发送
    }
}

/* [MG996] 使用串口中断发送数据后，HAL 自动调用这里，检查有没有新的角度要发。 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        SendClawAngle();
    }
}

// [新改动] 手机按下只发一次也能连调。系统每毫秒看一次是否到时间，串口 1 负责执行动作。
//学长建议：可以写个函数，按着“加1度”就一直加，不用隔多少毫秒。或把加1度改为距离，因为舵机和夹爪是有个轴左右移动。
uint8_t Bluetooth_TimerDue(void) {                 // [新改动] 返回 1 表示到时间了，返回 0 表示继续等。
    uint32_t now = HAL_GetTick();                  // [新改动] 读一次当前的毫秒数。
    if (carMoving == 0 && clawDir == 0) return 0;  // [新改动] 车轮和夹爪都没有动作，不用唤醒串口。
    if (now - lastCmdTick >= NOT_RECEIVE) return 1; // [新改动] 满 4 秒没收到有效指令，需要停车并停止连调。
    if (clawDir == 0) return 0;                    // [新改动] 没有按住加减键，不用调角度。
    return now - clawStepTick >= clawWaitMs;       // [新改动] 按下后等 200 毫秒，以后每一步等 100 毫秒。
}                                                  // [新改动] 这里只看时间，不转舵机，也不发送数据。

void Bluetooth_ProcessTimer(void) {                // [新改动] 串口先收发数据，再决定要不要执行定时动作。
    if (!Bluetooth_TimerDue()) return;             // [新改动] 再核对一次。若刚收到松手的 05，就不会多走一步。
    if (HAL_GetTick() - lastCmdTick >= NOT_RECEIVE) { // [新改动] 如果超时和连调同时到点，优先停止。
        clawDir = 0;                               // [新改动] 不再改变夹爪目标角度。
        if (carMoving) Stop();                     // [新改动] 车轮还在转，就立即停车。
    } else {                                       // [新改动] 没超时，说明轮到夹爪再走一步。
        ClawStep(clawDir, CLAW_REPEAT_MS);         // [新改动] 只调 1 度，记下下次间隔后立刻退出，不在中断里等。
    }                                              // [新改动] 不补做延误的步数，避免一次跳好几度。
}                                                  // [新改动] 本次串口定时处理完成。

//接收完成回调（每收到1个字节，HAL自动调用这里）
	void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
			HAL_UART_Receive_IT(&huart1,&RxData,1);// 重新开启下一次接收（必须加！否则只能收一次），放到最前面，防止就点一下按钮但小车不停车
			
			// 调试：把收到的原始字节发回手机APP，看看到底是什么值
//        HAL_UART_Transmit(&huart1,&RxData,1,100);
			
        if (RxData >= 0x01 && RxData <= 0x18 && RxData != 0x09) { // 【最新改动】只有原车和夹爪的有效按键才给它们续时。
			lastCmdTick = HAL_GetTick();  // 收到有效按钮命令，车轮和舵机都从现在重新计时。
        }                                              // 【最新改动】步进按键和未知字节不会推迟车轮停车。
			
        switch (RxData)
        {
            case 0x01: Advance_SlowSpeed();break;
					  case 0x02: Advance_MediumSpeed();break;
					  case 0x03: Advance_HighSpeed();break;
					  case 0x04: Recoil_Left();break;
					
            case 0x05:       // 松开按钮或按下stop，手机都会发 05。
                Stepper_Stop();                        // 【最新改动】05 同时停止步进电机、车轮和夹爪连调。
                clawDir = 0; // 立即停止加减角度，夹爪保持当前目标角度。
                Stop();      // 再把四个车轮的速度设为 0。
                break;       // 这条指令处理完了，退出 switch。
					
					  case 0x06: Recoil_SlowSpeed();break;
					
					  case 0x07: Left_Turn();break;
					  case 0x08: Left_InPlace();break;
//					  case 0x09: Recoil_Left();break;
					  
					  case 0x0A: Right_Turn();break;
					  case 0x0B: Right_InPlace();break;
					  case 0x0C: Recoil_Right();break;
					  
					  //麦轮
					  case 0x0D: Left_Parallel();  break;
            case 0x0E: Right_Parallel(); break;
					
					  case 0x0F: UpperLeft_Parallel();  break;
            case 0x10: UpperRight_Parallel(); break;//16进制，超过16
					  case 0x11: BottomLeft_Parallel();  break;
            case 0x12: BottomRight_Parallel(); break;
						//break：退出当前 switch
						
            //手机用 HEX 发送。下面的夹爪指令也已经更新了上面的收信时间。
            case 0x13: Servo_SetAngle(CLAW_OPEN_ANGLE);  return; // 张开，放下方块
            case 0x14: Servo_SetAngle(CLAW_50MM_ANGLE); return; // 夹大方块
            case 0x15: Servo_SetAngle(CLAW_30MM_ANGLE); return; // 夹小方块
            case 0x16: Servo_SetAngle(90);               return; // 回中，安装舵盘时用

            case 0x17:                          // 按下加 1 度按钮。
                if (clawDir == 1) return;       // 已经在加，手机连发时不重复走第一步。
                ClawStep(1, CLAW_HOLD_MS);     // 现在加 1 度，再等 400 毫秒。static void ClawStep(int8_t dir, uint32_t waitMs)
                return;                         // 后面交给主循环，随时可以松手。
//STM32收到手机发送的17
//          ↓
//现在是否已经处于连续加1度的状态？
//       /           \
//      是            否
//      ↓             ↓
//直接退出回调    立即增加1度
//                    ↓
//              记住方向是加
//                    ↓
//              下次等待400毫秒
//                    ↓
//              向手机发送角度
//                    ↓
//                退出回调，后面交给主循环：每隔100毫秒调1度

            case 0x18:                          // 按下减 1 度。
                if (clawDir == -1) return;      // 已经在减，手机连发时不重复走第一步。
                ClawStep(-1, CLAW_HOLD_MS);    // 先减 1 度，再等 400 毫秒。
                return;                         // 后面交给主循环，随时可以松手。

            case 0x19: Lift_Start(STEP_FORWARD); return; // 【最新改动】按住正转，松手发 1B。上升速度和 1A 相同。
            case 0x1A: Lift_Start(STEP_REVERSE); return; // 【最新改动】按住反转，松手发 1B。和 1E 共用 TIM4，长按最多走一段。
            case 0x1B: Stepper_Stop();                                return; // 【最新改动】单独停步进电机，不打断车轮和夹爪。
            case 0x1E: Lift_Start(STEP_REVERSE); return; // 【最新改动】 兼容原来的单次下降，关闭连发，松手留空。
            default: return; // 未知指令直接忽略
						//return：直接结束当前函数，不继续执行 switch 后面的代码
        }
    }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
