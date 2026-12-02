/**
 * ============================================================================
 * 文件名称: App_StateMachine.h
 * 模块功能: DAB (双有源全桥变换器) 主状态机头文件
 * 控制核心: 充放电全工况统一闭环控制高压直流母线电压 (Vbus) 与母线电流 (Ibus)
 * 任务周期：主状态处理 2 ms，待机与换向 100 µs，软起超时计时 5 ms
 * 版权说明: 最终量产定版 (Production Ready)
 * ============================================================================
 *
 * 状态怎么走（大白话版）：
 *   正常起机：INIT(初始化) -> RELAY(合继电器) -> GPIO(等电平建立) -> PRECHECK(预检)
 *             -> RAMP_CLOSE(软起爬坡) -> RUN(闭环发波干活)；起机不经过 STANDBY。
 *   STANDBY(待机)只在换向/停机待命时进：100µs 封波清控制量，待机延时数满再走。
 *   上位机发的 standby 命令不算一个状态，程序里只认 RunState.state。
 *   换向节奏：换向在 100µs 任务里仲裁+提交；强制/CAN 换向在待机等 5 拍(0.5ms)，
 *             环路自己确认的约 400µs 再加 1 拍后离开 RUN。
 *   电流给定约等于 0：不进待机，靠 curLowSealing 把对应方向封住不发波。
 *   出故障或关机：不管走到哪一步，一律回 INIT。状态 4 原来叫 RAMP_OPEN，现在给 STANDBY 用。
 * ============================================================================
 */

#ifndef APP_STATE_MACHINE_H
#define APP_STATE_MACHINE_H

#include "Includes.h"

/* ==========================================================================
 * 1. 工作模式与控制指令枚举
 * ========================================================================== */

/**
 * @brief 工作模式枚举（这台机器现在干哪一行：待机 / 充电 / 放电）
 */
typedef enum
{
    WORK_MODE_STANDBY   = 0U,                       /**< 待机：把波封死，输出占空比为 0，不干活 */
    WORK_MODE_CHARGE    = 1U,                       /**< 充电：高压母线的电充进电池存起来 */
    WORK_MODE_DISCHARGE = 2U                        /**< 放电：电池放出来顶住高压母线 */
} WorkMode_e;

/**
 * @brief 主状态机状态枚举（7 个正常状态 + 1 个预留值；编号已经通过串口和 CAN 对外上报，不能改）
 */
typedef enum
{
    SM_STATE_INIT         = 0,                      /**< [状态0] 刚上电做初始化；硬件故障保护停机也锁死在这里 */
    SM_STATE_PRECHECK     = 1,                      /**< [状态1] 预检查：先把采样初值建起来，顺便判断该充电还是放电 */
    SM_STATE_RELAY        = 2,                      /**< [状态2] 合继电器，等高低压侧的压差平稳下来 */
    SM_STATE_GPIO         = 3,                      /**< [状态3] 继电器动完之后，再给硬件电平留点时间稳一稳 */
    SM_STATE_STANDBY      = 4,                      /**< [状态4] 待机/换向中转站：100us 一拍封波清控制量（起机不走这里） */
    SM_STATE_RAMP_CLOSE   = 5,                      /**< [状态5] 闭环给定从 0 慢慢往上爬的软起阶段（充放电共用一套） */
    SM_STATE_RUN          = 6,                      /**< [状态6] 稳稳发波闭环干活（支持在线调参数不跳变） */
    SM_STATE_MODE_SWITCH  = 7                       /**< [状态7] 预留（原来的 MODE_SWITCH）；误进这里就回 INIT */
} SmState_e;

/**
 * @brief CAN 通信外部调度模式指令枚举（上位机通过 CAN 让我们切充电还是放电）
 */
typedef enum
{
    CAN_CMD_NONE      = 0U,                         /**< 没有外部指令 */
    CAN_CMD_CHARGE    = 1U,                         /**< 远程指令：请切到充电 */
    CAN_CMD_DISCHARGE = 2U                          /**< 远程指令：请切到放电 */
} CanCmd_e;

/* ==========================================================================
 * 2. 2ms 一拍的计时参数宏（换算口诀：拍数 = 要等的时间(ms) ÷ 2ms）
 * ========================================================================== */
#define SM_T_RELAY_STABLE             (250U)        /**< 继电器压差要连续平稳 500ms(250拍) 才算过关 */
#define SM_T_RELAY_TIMEOUT            (750U)        /**< 继电器闭合超过 1500ms(750拍) 还没弄好就报故障 */
#define SM_T_GPIO_DELAY               (25U)         /**< 继电器动完后留 50ms(25拍) 缓冲，等电平稳住 */
#define SM_T_RAMP_CLOSE_MIN           (5U)          /**< 软起状态至少待 10ms(5拍) 才准进 RUN，防止一拍直穿 */
#define SM_T_STANDBY_FORCE            (5U)          /**< 强制/CAN 换向：在待机里等 5 拍(0.5ms)再走 */
#define SM_T_STANDBY_AUTO             (1U)          /**< 环路自己确认的换向：待机里等 1 拍就走 */

/* ==========================================================================
 * 3. 电压/电流的工程判断门限 与 100µs 换向防抖拍数
 * ========================================================================== */
#define SM_V_BUS_DIFF_MAX             (30.0f)       /**< 合继电器前，高低压侧压差超过 30V 就不许合 */
#define SM_V_MODE_BAND_LO             (10.0f)       /**< 放→充：母线电压比设定电压高出 10V 以上，才开始数票 */
#define SM_V_MODE_BAND                (20.0f)       /**< 充→放：母线电压比设定低 20V 直接 300µs 切放电 / 放→充：1ms 参考带 */

#define SM_V_PRECHECK_CHG_BAND        (8.0f)        /**< 预检判充电偏置：母线电压高出设定 8V 以上（vBus > Vset + 8V）才记充电票，默认走放电 */
#define SM_N_PRECHECK_WIN             (20U)         /**< 预检滑动窗一共 20 拍(40ms) */
#define SM_N_PRECHECK_TH              (15U)         /**< 20 拍的窗里凑够 15 拍「vBus > Vset + 8V」就判充电，不够就判放电 */
#define SM_N_IREF_SWITCH              (4U)          /**< RUN：电流给定换向要连数 4 拍(400µs)才算确认（两个方向现在一样长；以后要不一样再拆成两个宏） */
#define SM_N_VOLT_TO_DISCH            (3U)          /**< RUN：充→放 电压比设定低 20V 时，连数 3 拍(300µs)就切放电 */

/* 放→充 的电压数票（100µs 一拍，数满 SM_VOLT_ACC_FULL = 500 就换向）：
 * 规矩是「电压差越大，数票越快，等的时间越短」：
 *   ΔV <= 10V   → 不数票，清零重新等
 *   ΔV 刚过 10V（比如 10.1V）→ 每拍 +10 票 → 50 拍数满，约 5.0ms
 *   ΔV = 20V    → 每拍 +50 票 → 10 拍数满 = 1.0ms
 *   ΔV >= 32.5V → 每拍 +100 票 → 5 拍数满 = 0.5ms（最快就这个速度，防止单拍毛刺直接换向） */
#define SM_VOLT_ACC_FULL              (500U)        /**< 放→充 数票的满票数：数满就换向 */
#define SM_VOLT_ACC_STEP_MIN          (10.0f)       /**< 刚过 10V 门槛时，每拍只加 10 票 */
#define SM_VOLT_ACC_STEP_MAX          (100.0f)      /**< 每拍最多加 100 票（500÷100 = 5拍 = 0.5ms，这是最快的换向速度） */
#define SM_VOLT_ACC_SLOPE             (4.0f)        /**< 加票斜率 4票/V：(50-10)÷(20-10)；电压差 20V 时刚好 1ms 数满 */


/* ==========================================================================
 * 4. 浮点收敛死区 与 禁止方向的电流设定门限
 * ========================================================================== */
#define SM_EPS_CURR                   (0.5f)        /**< 母线电流环收敛判断的死区：误差在 0.5A 以内就算到位 */

/* 禁止方向门限：某个方向的电流设定 <= 0.5A，就认为这个方向不让干活
 * （只封这一个方向，另一个方向照常发波） */
#define SM_IBUS_DISCHAR_STANDBY_MIN   (0.5f)        /**< 放电电流设定 <= 0.5A 就禁止放电 */
#define SM_IBUS_CHAR_STANDBY_MIN      (0.5f)        /**< 充电电流设定 <= 0.5A 就禁止充电 */

/* 禁止方向开关组（RunState.curLowSealing）：16 位里的一个个 bit 当开关用。
 * 1ms 由 Task1ms 调 Ctrl_RampStep1ms 重新算，
 * 发波中断只在「现在干的活正好是被禁的方向」时封波，另一个方向照常。 */
#define SM_SEAL_NO_CHARGE             (1U)          /**< bit0: 禁止充电（充电设定 <= 0.5A） */
#define SM_SEAL_NO_DISCHARGE          (2U)          /**< bit1: 禁止放电（放电设定 <= 0.5A） */

/* ==========================================================================
 * 5. 系统控制命令字结构体（每一位都要和 16 位协议寄存器对上，顺序不能乱动）
 * ========================================================================== */
typedef struct
{
    Uint16 shutdown  : 1;                           /**< Bit 0: 关机/停机开关 (0:要求关机, 1:正常运行) */
    Uint16 standby   : 1;                           /**< Bit 1: 保留（待机以 SM_STATE_STANDBY 状态为准，这里不再镜像协议位） */
    Uint16 rsvdMode  : 2;                           /**< Bit 2..3: 保留（原来的 workMode 挪到 RunState.workMode 了，避免中断和任务同时改同一个位域打架） */
    Uint16 fault     : 1;                           /**< Bit 4: 硬件综合故障标志 */
    Uint16 update    : 1;                           /**< Bit 5: IAP 在线升级固件进行中 */
    Uint16 openTest  : 1;                           /**< Bit 6: 开环发波工程测试模式开关 */
    Uint16 forceMode : 2;                           /**< Bit 7..8: 强制模式 (0:自适应, 1:强制放电, 2:强制充电) */
    Uint16 rsvd      : 7;                           /**< Bit 9..15: 协议保留位，占位不使用 */
} SysCmdBits_t;

typedef union
{
    Uint16        all;                              /**< 整个 16 位一次读写，收发报文用这个 */
    SysCmdBits_t  bit;                              /**< 一位一位单独看/改用这个 */
} SysCmd_t;

/* ==========================================================================
 * 6. 运行状态上报位图（每个 bit 对应一个状态，编号和 SmState_e 一一对应，专门给上位机看的）
 * ========================================================================== */
typedef struct
{
    Uint16 init       : 1;                          /**< Bit 0: 处在 INIT */
    Uint16 precheck   : 1;                          /**< Bit 1: 处在 PRECHECK */
    Uint16 relay      : 1;                          /**< Bit 2: 处在 RELAY */
    Uint16 gpio       : 1;                          /**< Bit 3: 处在 GPIO */
    Uint16 standby    : 1;                          /**< Bit 4: 处在 STANDBY */
    Uint16 rampClose  : 1;                          /**< Bit 5: 处在 RAMP_CLOSE */
    Uint16 run        : 1;                          /**< Bit 6: 处在 RUN */
    Uint16 modeSwitch : 1;                          /**< Bit 7: 预留 MODE_SWITCH */
    Uint16 rsvd       : 8;                          /**< Bit 8..15: 占位不用 */
} RunStaBits_t;

typedef union
{
    Uint16        all;                              /**< 整个 16 位一次读写 */
    RunStaBits_t  bit;                              /**< 一位一位单独看 */
} RunSta_t;

/* ==========================================================================
 * 7. 状态机全局运行上下文（状态机干活要用的一摊变量都在这里）
 * ========================================================================== */
typedef struct
{
    SmState_e  state;                               /**< 现在走到哪个状态（SmState_e） */
    RunSta_t   staFlag;                             /**< 给上位机看的状态位图：处在哪个状态就点亮哪个 bit */
    Uint16     workMode;                            /**< 现在实际干的活（WorkMode_e）：中断和任务共用，16 位一次读写不会撕开 */

    Uint16     stateTick;                           /**< 通用阶段计时：RELAY/GPIO/PRECHECK/RAMP_CLOSE 的最短停留计数；每进一个新状态就清零 */
    Uint16     softStartTick;                       /**< 软起本态计时(5ms 加一，SM_SoftStartTick5ms)；进状态清零；数满→报软起超时 Fault_SetSoftTo */
    /* 软起超时监视开关：1 = 这趟起机还没跑到 RUN，5ms 那个计时器才肯数数。
     * 谁置 1：INIT 放行起机、吸继电器那一拍（Handle_Init）。
     * 谁清 0：第一次进 RUN 当场清（Handle_RampClose）—— 到站了就不用再盯；
     *         故障/关机回 INIT 也清（SM_ForceInit）—— 这趟作废，下次起机重新武装。
     * 干什么用：它为 0 时 SM_SoftStartTick5ms 直接返回；为 1 时才累加 softStartTick，
     *           数满 50s 还没进 RUN 就报软起超时。
     * 换向不算新起机：STANDBY → RAMP_CLOSE 期间它一直是 1，但每进一个状态 softStartTick
     *           都清零，所以 50s 是「单个状态连续停留」的上限，不是整趟起机的累计时间。 */
    Uint16     softStartArmed;
    Uint16     relayStable;                         /**< RELAY 状态里压差连续平稳的计数（和超时计时各走各的，不能塞进 stateTick） */
    Uint16     precheckChgCnt;                      /**< 预检窗里「母线 > 设定 + 8V」命中的次数（只是计数，不是计时） */

    Uint16     irefDebounce;                        /**< RUN 换向数拍①：给定方向反了、而且这个方向的电流已经退光（充电 iAct>-0.5A / 放电 iAct<0.5A），连数 4 拍(400µs) 才算确认换向 */
    Uint16     voltDebounce;                        /**< RUN 换向数拍②：充→放 电压比设定低 20V 连数 3 拍(300µs)就切；放→充 电压高过设定 10V 才开始数票，差得越多数得越快，5ms~0.5ms 数满 */
    Uint16     standbyDelayN;                       /**< 这趟待机延时：要等多少个 100µs 拍，数满才准出待机 */

    Uint32     openTestTime;                        /**< 开环测试/发波累计跑了多久的计数器（调试用） */

    CanCmd_e   canCmd;                              /**< CAN 上位机发来的调度指令（切充/放电） */
    Uint16     isMaster;                            /**< 主/从机角色 (1:主机, 0:从机) */
    Uint16     curLowSealing;                       /**< 禁止方向开关组（bit0:禁充电, bit1:禁放电, 0:两个方向都能干） */
} RunState_t;

/* ==========================================================================
 * 8. 对外暴露的全局变量和函数
 * ========================================================================== */
extern volatile SysCmd_t    SysCmd;                  /**< 全局命令控制字本体（任务写、中断读，必须 volatile；workMode 挪到 RunState.workMode 了） */
extern volatile RunState_t  RunState;                /**< 状态机运行上下文本体（含 workMode：中断和任务共用，16 位一次读写不会撕开） */

/**
 * @brief  状态机冷启动初始化：上电把软件变量清零、硬件配到位
 * @param  无
 * @return 无
 */
void SM_Init(void);

/**
 * @brief  2ms 一拍：主状态机往前走一步的核心函数
 * @param  无
 * @return 无
 */
void SM_Step_2ms(void);

/**
 * @brief  从 CfgParam.SysCmd 把命令字同步过来（串口 0x00 / CAN 0x20 / 2ms 三处共用）
 */
void SM_SyncSysCmd(void);

/**
 * @brief  5ms 一拍：软起超时计时；armed 且本态数满 FAULT_N_SOFT_TO → Fault_SetSoftTo
 */
void SM_SoftStartTick5ms(void);

/**
 * @brief  100µs 一拍：判断要不要换向 → 进待机封波（强制等 5 拍 / 自动等 1 拍）→ 待机延时数满装回 RAMP_CLOSE
 */
void SM_Standby_100us(void);

/**
 * @brief  返回 1 = 现在正在闭环充/放电干活（RAMP_CLOSE 或 RUN，且模式是充或放）
 */
static inline Uint16 SM_IsClosedLoopActive(void)
{
    const Uint16 u16State = (Uint16)RunState.state;
    const Uint16 u16Mode  = RunState.workMode;

    return (((u16State == (Uint16)SM_STATE_RAMP_CLOSE) ||
             (u16State == (Uint16)SM_STATE_RUN)) &&
            ((u16Mode == (Uint16)WORK_MODE_CHARGE) ||
             (u16Mode == (Uint16)WORK_MODE_DISCHARGE))) ? 1U : 0U;
}

#endif /* APP_STATE_MACHINE_H */
