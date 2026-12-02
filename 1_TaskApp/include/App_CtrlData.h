/*************************************************************************************************
 * App_CtrlData.h — DAB 控制数据与任务侧接口
 *
 * 数据沿给定往下走：
 *   Ramp / RampTarget     1ms 斜坡当前值与终点（Ramp 跨 ISR 共享，volatile）
 *   g_CtrlBusRef_V        发布给 ISR 的电压给定 = Ramp.v + CurShare.voltAdj（volatile）
 *   Bus                   共用电压外环（纯 ISR 运行态），输出总电流给定
 *   stDabPi0 / stDabPi1   两路电流环，各取总给定的一半
 *   stDabDuty0 / 1        两路发波记忆
 *   stDabParam            当前充/放电工况；任务装载，充电 ISR 更新 f32SrRatio
 *
 * 任务接口（本模块零依赖 RunState / CurShare，编排由状态机与 Task_1ms 完成）：
 *   Ctrl_Init           INIT 复位斜坡、外环与两路内环/发波
 *   Ctrl_SetMode        封波关中断窗装工况，并清两路内环/发波记忆
 *   Ctrl_CalcGiven      合成有效电流限值并返回禁向位图（含 8200W 功率降额与 20A 硬上限）
 *   Ctrl_RampStep1ms    闭环 1ms 步进：读配置推斜坡，返回禁向位图
 *   Ctrl_RampDone       电压和两向电流限值是否都到位
 *   Ctrl_RampInitCold   冷启播种：清 Bus + 装 Ramp（放电≤10A / 充电≥−2A）
 *   Ctrl_RampInitSwitch 换向播种：清 Bus + 装 Ramp（放电满额 / 充电压差增益 + 电压快爬）
 *
 * 环路计算在 Interrupt_CtrlDab.c。双桥 PWM 均启用。
 * 使用本头的 .c 须先包含 Includes.h。
 *************************************************************************************************/
#ifndef APP_CTRL_DATA_H
#define APP_CTRL_DATA_H

/*==============================================================================
 * 变压器、母线电压范围与整机电流硬上限
 *============================================================================*/
#define DAB_TURNS_RATIO       (14.0f)     /* 匝比 n：高压/低压。电池 22~26V 机型从 8 改到 14；E=n·Vbat，充电压差、放电前馈、SR 都用它 */
#define DAB_VOLT_MIN          (360.0f)    /* 闭环电压下限(V)，再低会倒灌 */
#define DAB_VOLT_MAX          (450.0f)    /* 闭环电压上限(V) */
#define DAB_CURR_LIMIT        (20.0f)     /* 整机母线电流给定硬上限(A)：由 Ctrl_CalcGiven 收口 */
/* 整机限功率 DAB_POWER_LIMIT / 充电功率 DAB_CHARGE_POWER_MAX 在 App_DabModel.h */

/*==============================================================================
 * 工况
 *============================================================================*/
/* 任务在封波窗口装载工况字段；充电 ISR 每拍更新 f32SrRatio。
 * 任务与 ISR 共享，必须 volatile。
 * 充电硬件占空比上限用宏 DAB_CHG_D_LOW_MAX，不再镜像到本结构体。 */
typedef struct
{
    float  f32SrRatio;                     /* 同步整流：高压 / (匝比 × 低压) */
    Uint16 u16IsCharge;                    /* 1 充电，0 放电。符号由它推导 */
} ST_DAB_PARAM;

/*==============================================================================
 * 电压外环（两路共用，纯 ISR 运行态）
 * 正电流放电，负电流充电。1ms 发布斜坡，位置式 PI 出总电流，两路各取 1/2。
 * 无电压环电流前馈：f32Integ 单独保存，f32Out 是限速、限幅后的 I+Kp·e，f32Ref 来自 f32Out。
 * 大信号 = Ki_FAST 助推 + 连续预测退坡 + 加载向输出限步。
 *============================================================================*/
typedef struct
{
    float  f32Vref;        /* 本拍电压给定：g_CtrlBusRef_V = Ramp.v + CurShare.voltAdj */
    float  f32Err;         /* 滤波后电压误差，低通系数 DAB_BUS_ALPHA */
    float  f32Err1;        /* 上一拍未夹位误差：差分与预测基准 */
    float  f32Integ;       /* 电压外环积分(A)。输出限幅不回写这里 */
    float  f32Out;         /* 限速、限幅后的 I+Kp·e，总电流给定主通道 */
    float  f32Ref;         /* 总电流给定(A)：正放电、负充电 */
    Uint16 u16Tick;        /* ISR 相位：0 外环，3 电流和陷波，4 电压陷波 */
} ST_DAB_BUS;

/*==============================================================================
 * 电流内环（每路一份）
 * 增量式 PI 系数固定走宏（放电 DAB_DISCHARGE_K1/K2，充电 DAB_CHARGE_K1/K2），不存本结构体。
 * 占空比前馈叠在电流环输出上：放电为模型反解 u_ff，充电为开方 d_ff。发波占空比在 ST_DAB_DUTY。
 * 放电 PI 输出上限不随路/随工况变化，固定在宏 DAB_DIS_U_MAX（App_DabModel.h），本结构体不存。
 *============================================================================*/
typedef struct
{
    float  f32Ref;                         /* 本路电流给定(A)：带符号——充电存负幅值、放电存正 */
    float  f32Err1;                        /* 上一拍误差 */

    float  f32Out;                         /* 充电：电流修正(A)；放电：增量 PI 校正 */

    float  f32DutyFf;                      /* 占空比前馈：放电 u_ff；充电直接存本拍实际占空比（CAN 观测用） */

    Uint16 u16DutySat;                     /* 上一拍内环输出顶上限标志：放电=Out夹位(OutMax-Ff)处判定，充电=电流指令SAT或占空比fmin夹位。均在夹位点精确比较，避免回加Ff的ULP漂移，供外环抗饱和判据读 */
} ST_DAB_PI;

/*==============================================================================
 * 发波记忆（每路一份）
 * 充电存低压侧占空比；放电存 0~1 相对档，再换算成发波。
 *============================================================================*/
typedef struct
{
    float  f32Duty;                        /* 交给 ePWM 的占空比 */
    float  f32SrDuty;                      /* 充电同步整流占空比；放电不用 */
    Uint16 u16SrEnable;                    /* SR：关断看瞬时功率单拍即撤，开通需连续确认 */
    Uint16 u16SrOnCnt;                     /* SR 开通确认计数：连续 N 拍过门限才置使能 */
    Uint16 u16SrSoft;                      /* SR 软起计数：使能后窗口按 u16SrSoft/N 线性放开 */
} ST_DAB_DUTY;

/*==============================================================================
 * 1ms 斜坡
 * v：电压给定。iPos：放电上限(≥0)。iNeg：充电下限(≤0)。
 * 电压常规 1V/ms，换向后按偏差分档加快。电流限值每毫秒最多放宽 2A，收紧立即生效。
 * 任务侧逐字段写入，ISR 只读 iPos / iNeg；运行中换向在封波关中断窗口内提交。
 *============================================================================*/
typedef struct
{
    float v;
    float iPos;
    float iNeg;
} ST_DAB_RAMP;

/*==============================================================================
 * 对象
 *============================================================================*/
extern volatile ST_DAB_PARAM stDabParam;
extern volatile ST_DAB_BUS   Bus;
extern volatile ST_DAB_PI    stDabPi0, stDabPi1;
extern volatile ST_DAB_DUTY  stDabDuty0, stDabDuty1;

extern volatile ST_DAB_RAMP  Ramp;                     /* 当前电压给定 / 放电限 / 充电限（ISR 读） */
extern ST_DAB_RAMP           RampTarget;               /* 终点，供 Ctrl_RampDone 与均流 Iset（任务侧） */
extern volatile float        g_CtrlBusRef_V;           /* ISR 电压给定 = Ramp.v + CurShare.voltAdj */
/* g_stDabIsrState 由 Interrupt_CtrlDab.h 发布 */

/*==============================================================================
 * 任务接口
 *============================================================================*/
void   Ctrl_Init(void);                                /* INIT：复位斜坡、外环与两路内环/发波 */
void   Ctrl_SetMode(Uint16 workMode);                  /* 封波关中断窗：装工况并清内环/发波 */

Uint16 Ctrl_CalcGiven(float *pf32Dis, float *pf32Chg); /* 有效电流限值 + 禁向位图（含功率降额与硬上限） */
Uint16 Ctrl_RampStep1ms(void);                         /* 闭环 1ms 步进：读配置推斜坡，返回禁向位图 */
Uint16 Ctrl_RampDone(void);                            /* 1：电压和两向限值都到位 */

void   Ctrl_RampInitCold(Uint16 workMode, float f32VoltFbk, float f32Dis, float f32Chg); /* 冷启播种 */
void   Ctrl_RampInitSwitch(float f32VoltFbk, float f32Dis, float f32Chg); /* 换向播种 */

#endif /* APP_CTRL_DATA_H */
