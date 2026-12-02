/**
 * ============================================================================
 * 文件名称: App_StateMachine.c
 * 这个文件管什么: DAB 主状态机。起机、换向、停机全部串成一条链,统一盯着
 *                母线电压(Vbus)和母线电流(Ibus)。该起机就起机,该换向就换向,
 *                出事就当拍封波。
 * 谁在什么时候叫它:
 *   Task_2ms   → SM_Step_2ms():每 2ms 推一次状态,先判要不要停机,再按状态分发;
 *   Task_100us → SM_Standby_100us():每 100µs 数一次换向票,管 STANDBY 待几拍;
 *   EPWM10_ISR → 只读 state / workMode / curLowSealing,从不改状态机变量。
 *
 * 状态怎么走:
 *   正常起机: INIT → RELAY → GPIO → PRECHECK → RAMP_CLOSE → RUN
 *   换向:     外部指令(RAMP_CLOSE/RUN 都认,待 5 拍)
 *             或自动数票(只在 RUN,待 1 拍) → STANDBY
 *             → 按最新方向重新装载 → RAMP_CLOSE → RUN
 *   停机:     任意状态 --(故障 | 上位机清故障 | 协议关机 | 升级中)--> INIT,
 *             用 OstStop 硬件锁波;升级中不许吸继电器,一直保持 PowerSafeOff。
 *   注意: 起机不从 STANDBY 过。STANDBY 只是换向中转站,
 *         占的是原来 RAMP_OPEN 的槽位。
 *
 * 封波三道门,越往下越硬(和 Interrupt_CtrlDab.c 里那三道对齐):
 *   ① ISR 里: state 不是 RAMP_CLOSE/RUN → 这一拍直接 FORCE_LOW,连 Dab_Ctrl_Loop
 *      都不进。STANDBY/PRECHECK/INIT 全被这道门拦住。
 *   ② 方向封波位: curLowSealing 记着"禁充/禁放",在 Dab_Ctrl_Loop 之后、
 *      Dab_Pwm_*Update 之前把输出压死。外环照算给定,当前工况正好被禁才不发波。
 *   ③ OST 硬件锁存: DAB_PWM_OstStop() 触发一次 TZ Trip,只有
 *      Fault_PreStartHwOk() 复核通过、随后 DAB_PWM_Start() 显式 TZCLR 才解开。
 *      停机走这一层。
 *
 * 几个跨节拍共用的变量,改之前先看这里:
 *   · state / workMode 是 16 位单字,任务写、ISR 读,天生原子,加 volatile 就够。
 *   · stateTick 一个字段按状态复用:
 *       RELAY/GPIO/PRECHECK 在 2ms 句柄里加;RAMP_CLOSE 在 2ms 分发末尾加;
 *       STANDBY 在 100µs 任务里加。同一时刻只有一个上下文动它,进态统一清 0
 *       (SM_EnterState),所以不用加锁。
 *   · irefDebounce / voltDebounce / standbyDelayN 只有 100µs 任务写,不用锁。
 *   · curLowSealing: 1ms 的 Ctrl_RampStep1ms 和换向/预检点写,
 *     100µs 仲裁和 ISR 读;位图单字,读写原子。
 *   · Bus.f32Ref 是 ISR 写的,100µs 仲裁读到的是上一拍的数。只拿来判方向,
 *     不参与闭环,读到旧值没关系。
 * ============================================================================
 */

#include "App_StateMachine.h"
#include <string.h>
#include <math.h>

/* ==========================================================================
 * 全局对象
 *
 * SysCmd   命令镜像:2ms/串口/CAN/清故障都往它写,ISR 只读。
 * RunState 状态机自己的上下文:任务读写,ISR 只读 state/workMode/curLowSealing。
 * 两个都跨上下文共享,所以加 volatile。字段全是 16 位,单个读写不会撕裂,
 * 一个变量不用关中断;只有连着装一串的时候除外(见 SM_StartClosedLoop)。
 * ========================================================================== */
volatile SysCmd_t    SysCmd;    /* 命令控制字: 任务侧写, ISR 只读 */
volatile RunState_t  RunState;  /* 状态机运行上下文: 任务读写, ISR 只读三个字段 */

/*------------------------------------------------------------------------------
 * 函数：SM_EnterState
 * 说明：切到新状态,顺手把两个计时字段清 0。进状态都走它,别处不用再清。
 * 参数：eNext — 要切过去的状态(SmState_e)
 * 返回：无(void)
 * 备注：stateTick 是几个状态共用的一个计时字段(RELAY 超时、GPIO 缓冲、
 *       PRECHECK 滑窗、RAMP_CLOSE 待几拍、STANDBY 待几拍)。进新状态不清 0,
 *       下一态就带着上一态的数,超时和窗口判断会整体漂。
 *       超时和窗口判断会整体漂。
 *       state 是 16 位单字,ISR 先抓个快照再判,不会读到半截;static inline 是为了
 *       就地展开到这 8 个调用点,也免得头文件里多定义一份。
 *----------------------------------------------------------------------------*/
static inline void SM_EnterState(SmState_e eNext)
{
    RunState.state        = eNext;
    RunState.stateTick    = 0U;
    RunState.softStartTick = 0U;                          /* 软起超时按"本态连续 50s"算, 进态清 0 */
}

/*------------------------------------------------------------------------------
 * 函数：SM_ForceInit
 * 说明：不管现在在哪个状态,一律切回 INIT。原来不在 INIT 就先 OstStop 硬件封波,
 *       切完再把功率 GPIO 全关到安全态。
 * 参数：intm — 调用方关中断之前存下的中断状态
 * 返回：无(void)
 * 备注：关中断窗里只做 OstStop 和切状态;门极和功率 GPIO 放到恢复中断之后再关。
 *       进来的前提是调用方已经关了中断,而且把原来的中断状态传了进来。
 *----------------------------------------------------------------------------*/
static void SM_ForceInit(uint16_t intm)
{
    const Uint16 leavingInit = (RunState.state != SM_STATE_INIT);

    if (leavingInit != 0U)
    {
        DAB_PWM_OstStop();
    }
    RunState.softStartArmed = 0U;
    SM_EnterState(SM_STATE_INIT);
    __restore_interrupts(intm);

    if (leavingInit != 0U)
    {
        AppGpio_PowerSafeOff();
    }
}

/*------------------------------------------------------------------------------
 * 函数：SM_StopReq
 * 说明：问一句"这拍该停机吗"。四个理由里任意一个成立就算要停。
 * 参数：无
 * 返回：1 = 该停机(也不许起机、不许从 STANDBY 出来);0 = 可以接着跑
 * 备注：四个理由是: 故障字非零 / 上位机下 faultcmd / 协议要求关机(shutdown=0) /
 *       正在刷固件。这三处共用: STANDBY 出态复查、UpdateShutdownFlag、放行。
 *       共用同一个判断,免得哪一处漏抄升级标志,换向窗口里又偷偷发一拍波。
 *----------------------------------------------------------------------------*/
static inline Uint16 SM_StopReq(void)
{
    return (Uint16)(FAULT_ANY() ||
                    (CfgParam.SysCmd.bit.faultcmd != 0U) ||
                    (SysCmd.bit.shutdown == 0U) ||
                    (stBootProto.u16FlashUpdateFlag != 0U));
}

/*------------------------------------------------------------------------------
 * 函数：SM_ClearModeDebounce
 * 说明：把两个换向票箱清空。什么时候该清、什么时候要留,看备注。
 * 参数：无
 * 返回：无(void)
 * 备注：两个票箱只记"反向条件连着成立了几拍",里面没存方向。
 *       只要这一拍没资格计票(停机、状态不对、软起期、方向被禁、已换向),票清掉;
 *       条件还成立只是还没数满,票留着,下一拍接着数。
 *----------------------------------------------------------------------------*/
static void SM_ClearModeDebounce(void)
{
    RunState.irefDebounce = 0U;
    RunState.voltDebounce = 0U;
}

/*------------------------------------------------------------------------------
 * 函数：SM_ResolveForcedMode
 * 说明：看有没有人在外面指方向。强制优先,没有强制才看 CAN 指令。
 * 参数：u16ForceMode — SysCmd.bit.forceMode,0=不强制 / 1=强放 / 2=强充
 * 返回：WORK_MODE_DISCHARGE / WORK_MODE_CHARGE;没人指方向返回 WORK_MODE_STANDBY
 * 备注：只在本文件用。返回 WORK_MODE_STANDBY 不是"要进待机",是"没有外部指令"。
 *----------------------------------------------------------------------------*/
static Uint16 SM_ResolveForcedMode(Uint16 u16ForceMode)
{
    Uint16 u16CanCmd = (Uint16)RunState.canCmd;

    if (u16ForceMode == 1U)
    {
        return (Uint16)WORK_MODE_DISCHARGE;
    }
    if (u16ForceMode == 2U)
    {
        return (Uint16)WORK_MODE_CHARGE;
    }
    if (u16CanCmd == (Uint16)CAN_CMD_DISCHARGE)
    {
        return (Uint16)WORK_MODE_DISCHARGE;
    }
    if (u16CanCmd == (Uint16)CAN_CMD_CHARGE)
    {
        return (Uint16)WORK_MODE_CHARGE;
    }
    return (Uint16)WORK_MODE_STANDBY;
}

/* ==========================================================================
 * CfgParam.SysCmd → SysCmd 命令镜像
 *
 * 为什么绕这一道:CfgParam 是协议层的参数区,串口 0x00、CAN 0x20、清故障好几个
 * 地方都能改它,还是位域。SysCmd 是运行侧的一份稳定快照,状态机只认它,
 * 就不会碰上"位域只改了一半"的组合。什么时候刷:2ms 的 UpdateShutdownFlag 开头,
 * 加上各通讯命令入口。所以哪个入口写完 CfgParam,最迟 2ms 就对状态机生效。
 * ========================================================================== */

/*------------------------------------------------------------------------------
 * 函数：SM_SyncSysCmd
 * 说明：把协议层的 CfgParam.SysCmd 抄一份到运行侧的 SysCmd,状态机只认这一份。
 * 参数：无
 * 返回：无(void)
 * 备注：CfgParam 好几个地方都能改(串口 0x00、CAN 0x20、清故障),还是位域;
 *       直接读容易碰上只改了一半的组合。2ms 的 UpdateShutdownFlag 开头也调一次,
 *       所以哪个入口改完 CfgParam,最迟 2ms 就生效。
 *       standby 那条命令故意不搬: 运行侧只看 RunState.state,免得两处说法打架。
 *----------------------------------------------------------------------------*/
void SM_SyncSysCmd(void)
{
    SysCmd.bit.forceMode = CfgParam.SysCmd.bit.ReCharForce;  /* 强制方向: 0=自适应 1=强放 2=强充 */
    SysCmd.bit.openTest  = CfgParam.SysCmd.bit.openTest;     /* 开环测试标志, 原样搬过来 */
    SysCmd.bit.shutdown  = (CfgParam.SysCmd.bit.onoffcmd || CfgParam.SysCmd.bit.openTest) ? 1U : 0U;
    /* shutdown 这一位的意思是"允许运行":onoffcmd 或 openTest 有一个为 1 就是 1。
     * 两个都是 0 时 shutdown=0,表示协议层要求关机。openTest=1 也算运行请求,
     * 这样台架才能正常走 INIT→PRECHECK 起机(压差那一关在继电器检查里旁路掉)。 */
    /* standby 那条命令不搬:SysCmd 里不放 standby 位。运行侧只看 RunState.state,
     * 免得位域和状态两处说法打架。 */
}

/*------------------------------------------------------------------------------
 * 函数：SM_EnterStandby
 * 说明：换向唯一的提交点,由 100µs 任务调用。切到 STANDBY,把封波、目标方向、
 *       待几拍都记好,顺手清掉换向过程里用过的辅助量。
 * 参数：u16Target — 换完以后要去哪个方向(WORK_MODE_CHARGE / DISCHARGE)
 *       u16DwellN — 这趟 STANDBY 待几拍;传 0 当非法,按强制档 5 拍(500µs)兜底
 * 返回：无(void)
 * 备注：①切状态和②软停之间夹着一拍正在跑的 ISR。那一拍 ISR 抓到的还是旧 state
 *       (还在白名单里),会把 Dab_Ctrl_Loop 和 Dab_Pwm_*Update 跑完;Update 里清
 *       AQCSFRC 又会把②刚压下去的输出顶回来,最坏漏一拍旧占空比(≈16.7µs)。
 *       这是原来就有的取舍:换向本来就是封波前奏,一拍旧波幅值有限。
 *       要彻底断掉,得把①②包进一个关中断窗。
 *       BUS/PI/占空比不在这里清:此刻 ISR 已不跑 Dab_Ctrl_Loop,残留数据没人消费,
 *       留到出态关中断窗里由 Ctrl_SetMode + RampInit 一起清。
 *----------------------------------------------------------------------------*/
static void SM_EnterStandby(Uint16 u16Target, Uint16 u16DwellN)
{
    SM_EnterState(SM_STATE_STANDBY);                      /* ① 先切状态: 下一拍 ISR 封波门就拦下 */
    DAB_PWM_Stop();                                       /* ② 软停: 这一拍立刻压死输出, 和①双保险 */
    RunState.workMode = u16Target;                        /* ③ 记下目标方向, 出去时按它装载 */
    /* ④ 待几拍;传 0 当非法, 按强制档 5 拍兜底 */
    RunState.standbyDelayN = (u16DwellN == 0U) ? SM_T_STANDBY_FORCE : u16DwellN;
    SM_ClearModeDebounce();                               /* ⑤a 票作废: 这一趟换向已经定了 */
    RunState.canCmd = CAN_CMD_NONE;                       /* ⑤b CAN 指令用掉了, 别再来一次 */
    CurShare_ResetComp();                                 /* ⑤c 只清均流; BUS/PI/占空比留到出态再清 */
}

/*------------------------------------------------------------------------------
 * 函数：SM_StartClosedLoop
 * 说明：闭环启动只有这一个口子。冷启(PRECHECK 判完方向)和换向(STANDBY 待到期)
 *       都从这里进,整段在关中断窗里做完:清环 → 播种 → 解封 → 公布状态。
 * 参数：u16Mode — 目标工况(WORK_MODE_CHARGE / DISCHARGE)
 *       u16IsSwitch — 0=冷启播种,用传进来的 f32ColdDis/f32ColdChg
 *                     1=换向播种,窗里按当前母线重算给定和禁向位
 *       f32ColdDis — 冷启那一拍算好的放电给定,换向时不用
 *       f32ColdChg — 冷启那一拍算好的充电给定,换向时不用
 * 返回：无(void)。成没成看 state:成了是 RAMP_CLOSE,没成是 INIT
 * 备注：清 OST 前后各复核一次 CMPSS:前一次挡"装载期间已经跳闸",后一次挡
 *       "清完 TZCLR、还没来得及反应过来又跳了"这条窄缝。
 *       两个方向共用一套 TZCLR 解锁,所以复核必须紧贴着清 OST,不能拆成两条 API。
 *----------------------------------------------------------------------------*/
static void SM_StartClosedLoop(Uint16 u16Mode, Uint16 u16IsSwitch,
                               float f32ColdDis, float f32ColdChg)
{
    float    f32Vbus;
    float    f32Dis;
    float    f32Chg;
    uint16_t intm;
    Uint16   u16HwOk;

    f32Vbus = stADC.VmBusVolt.f32Notch;                   /* VM 侧陷波值, 斜坡和外环都拿它当起点 */

    intm = __disable_interrupts();
    DAB_PWM_SetMode(u16Mode);
    Ctrl_SetMode(u16Mode);
    Dab_Ctrl_SessionReset();                               /* 清上一趟充电迟滞锁存 */
    if (u16IsSwitch != 0U)
    {
        RunState.curLowSealing = Ctrl_CalcGiven(&f32Dis, &f32Chg);
        Ctrl_RampInitSwitch(f32Vbus, f32Dis, f32Chg);
    }
    else
    {
        Ctrl_RampInitCold(u16Mode, f32Vbus, f32ColdDis, f32ColdChg);
    }

    /* 先复核 → 再 Start 清 OST → 清完立刻再复核。中间那道就是 TZCLR 窄缝。
     * 两次里有一次没过,就当拍封波、关功率 IO,回 INIT。 */
    u16HwOk = Fault_PreStartHwOk();
    if (u16HwOk != 0U)
    {
        DAB_PWM_Start();
        u16HwOk = Fault_PreStartHwOk();
    }
    if (u16HwOk == 0U)
    {
        SM_ForceInit(intm);
        return;
    }
    SM_EnterState(SM_STATE_RAMP_CLOSE);
    __restore_interrupts(intm);
}

/*------------------------------------------------------------------------------
 * 函数：SM_ModeArbitrate_100us
 * 说明：100µs 数一次换向票。只数票、不改方向,真换由 SM_Standby_100us 拍板。
 * 参数：无
 * 返回：1 = 有一路票数满了,该换向;0 = 还没到,接着数
 * 备注：在充电: 母线跌破"设定 − 20V",连数 3 拍(300µs) → 建议换放电;
 *         或给定 > +0.5A 且本向电流退到 −0.5A 以上,连数 4 拍(400µs)。
 *       在放电: 母线高出设定 10V,电流 < 0.5A,按压差加分:
 *         ΔV=10V 清票,10.1V 约 5ms,20V 约 1ms,≥32.5V 约 0.5ms → 换充电;
 *         或给定 < −0.5A 且本向电流退到 0.5A 以下,连数 4 拍(400µs)。
 *       两路谁先数满就返回 1。
 *       为什么数票不一拍就切:电压电流都有毛刺,连着成立才算数,断一拍就清成 0。
 *       Bus.f32Ref 是 ISR 算的给定,这里读到的是上一拍的数,只判方向,不影响闭环。
 *----------------------------------------------------------------------------*/
static Uint16 SM_ModeArbitrate_100us(void)
{
    /* 现在是不是在充电。进这个函数之前,调用方已经保证只可能是充或放 */
    const Uint16 charging    = (RunState.workMode == (Uint16)WORK_MODE_CHARGE);
    /* 电压这一路要数满多少: 充→放固定 3 拍, 放→充攒满 500 分 */
    const Uint16 u16VoltNeed = charging ? SM_N_VOLT_TO_DISCH : SM_VOLT_ACC_FULL;
    /* 母线电压, 两路 ADC 去掉工频干扰后的值, 后面都拿它比 */
    const float  vbus        = stADC.VmBusVolt.f32Notch;
    /* 外环真正在用的电压基准(含均流补偿 voltAdj)。单机就等价于 RampTarget.v,
     * 多机时用它才不会和均流打架 */
    const float  f32Vref     = g_CtrlBusRef_V;
    /* 两路母线电流加起来就是总电流;按系统约定放电为正、充电为负 */
    const float  iAct        = stADC.BusCurr1.f32IsrResult + stADC.BusCurr2.f32IsrResult;
    float        iRef;                                    /* 电流给定, 下面从 Bus.f32Ref 取 */

    /* ===== ① 电压这一路: 看母线偏离真基准多少 ===== */
    if (charging != 0U)
    {
        /* ---- 在充电: 母线往下掉, 跌破"基准 − 20V"就开始数 ---- */
        if (vbus < (f32Vref - SM_V_MODE_BAND))
        {
            /* 破线了: 还没数满 3 拍就再加一拍 */
            if (RunState.voltDebounce < SM_N_VOLT_TO_DISCH)
            {
                RunState.voltDebounce++;
            }
        }
        else
        {
            /* 电压回到带内: 之前的票全作废, 从头数 */
            RunState.voltDebounce = 0U;
        }
    }
    else
    {
        /* ---- 在放电: 母线往上冲才考虑换充电, 而且要求基本没电流 ---- */
        /* 比基准高多少: 正数偏高, 负数偏低 */
        const float f32Dv = vbus - f32Vref;

        /* 两个条件同时成立才数: 电压高出设定 10V 以上, 而且电流 < 0.5A */
        if ((f32Dv > SM_V_MODE_BAND_LO) && (iAct < SM_EPS_CURR))
        {
            /* 压差越大加得越多: 底 10 分, 每多 1V 再加 4 分 */
            float  f32Step = SM_VOLT_ACC_STEP_MIN + SM_VOLT_ACC_SLOPE * (f32Dv - SM_V_MODE_BAND_LO);
            Uint16 u16Step;                               /* 这一拍要加的票, 取整以后 */

            /* 一拍最多 100 分, 压差再大也别一拍跳满, 给毛刺留点余地 */
            if (f32Step > SM_VOLT_ACC_STEP_MAX)
            {
                f32Step = SM_VOLT_ACC_STEP_MAX;
            }
            /* 转成整数, 就是这一拍要加进去的数 */
            u16Step = (Uint16)f32Step;

            /* 还没攒满 500 分才继续加 */
            if (RunState.voltDebounce < SM_VOLT_ACC_FULL)
            {
                /* 先算出加完是多少 */
                Uint16 u16NextAcc = RunState.voltDebounce + u16Step;
                /* 超过 500 就记 500, 顶住不溢出 */
                RunState.voltDebounce = (u16NextAcc >= SM_VOLT_ACC_FULL) ? SM_VOLT_ACC_FULL : u16NextAcc;
            }
        }
        else
        {
            /* 压差不到 10V, 或者电流到了 0.5A: 清票重来 */
            RunState.voltDebounce = 0U;
        }
    }

    /* ===== ② 电流给定这一路: 外环要反向, 而且本向电流已经退出去 ===== */
    /* 取外环给的电流给定: 正是要放电, 负是要充电 */
    iRef = Bus.f32Ref;

    /* 本向电流得先退出去才算数: 充电要 iAct > −0.5A, 放电要 iAct < 0.5A */
    if (charging ? ((iRef > SM_EPS_CURR) && (iAct > -SM_EPS_CURR))
                 : ((iRef < -SM_EPS_CURR) && (iAct < SM_EPS_CURR)))
    {
        /* 成立: 还没数满 4 拍就再加一拍 */
        if (RunState.irefDebounce < SM_N_IREF_SWITCH)
        {
            RunState.irefDebounce++;
        }
    }
    else
    {
        /* 要么给定没反向, 要么本向电流没退出去: 清票重来 */
        RunState.irefDebounce = 0U;
    }

    /* ===== 收尾: 电压票满, 或者电流票满, 就告诉调用方该换向了 ===== */
    return ((RunState.voltDebounce >= u16VoltNeed) ||
            (RunState.irefDebounce >= SM_N_IREF_SWITCH)) ? 1U : 0U;
}

/*------------------------------------------------------------------------------
 * 函数：SM_Standby_100us
 * 说明：100µs 换向总入口,整个状态机只有它在 100µs 跑。管两件事:在 STANDBY 里 →
 *       数拍子,到点按最新方向重新装载出来(A 段);在 RAMP_CLOSE/RUN 里 → 判这一拍
 *       该不该进 STANDBY(B 段)。
 * 参数：无
 * 返回：无(void)。大部分拍都是从某条 return 走掉的
 * 备注：A 段顺序: 加一拍 → 没到 standbyDelayN 返回 → 停机四条件复查(命中不出态,
 *       保持封波等 2ms 收回 INIT) → 到点重读强制方向(有人改方向就认新的,
 *       没人改就沿用进来时记的) → 消费 canCmd → StartClosedLoop(mode, 1)
 *       走换向播种,回 RAMP_CLOSE。
 *       B 段顺序: 该停机 → 清票返回;不是 CLOSE/RUN → 清票返回;有强制/CAN 指令 →
 *       待 5 拍,直接按指令方向;没有 → RAMP_CLOSE 里清票返回(软起期不自动换向),
 *       RUN 里先定反向、先查禁向,通过了才数票,数满待 1 拍;目标跟当前一样 →
 *       清票、消费指令、返回;真不一样才 SM_EnterStandby。
 *       为什么强制等 5 拍、自动只等 1 拍:人给的方向没确认过,多停一会儿让软停
 *       和均流复位做干净;自动那条方向已经连数过 300µs~1ms,拍一下就够了。
 *       STANDBY 期间用户把强放改成强充,出来就按强充起机 —— 用户最后的意图优先,
 *       免得换到一半又被换一次。
 *----------------------------------------------------------------------------*/
void SM_Standby_100us(void)
{
    Uint16 u16Next;
    Uint16 u16DwellN;
    Uint16 u16SealBit;

    /* ================= A. 已经在 STANDBY: 数拍子, 到点出来 ================= */
    if (RunState.state == SM_STATE_STANDBY)
    {
        if (++RunState.stateTick < RunState.standbyDelayN)  /* 100µs 加一拍, 没到就接着待着 */
        {
            return;
        }
        /* 出来之前再问一次该不该停机(升级也算在内)。待着的时候有人新下了停机,
         * 这一拍就不能重新装载发波,保持封波让 2ms 那边收回 INIT。 */
        if (SM_StopReq() != 0U)
        {
            return;
        }
        /* 到点了: 有人指方向就按最新的来, 没人指挥就沿用进来时记的 */
        u16Next = SM_ResolveForcedMode((Uint16)SysCmd.bit.forceMode);
        if (u16Next != (Uint16)WORK_MODE_STANDBY)         /* 有外部指令: 盖掉进来时记的方向 */
        {
            RunState.workMode = u16Next;
        }
        RunState.canCmd = CAN_CMD_NONE;                   /* 出去时消费 CAN 指令 */
        /* 1=换向播种: 后两个 0.0f 只是占位不读; 待机里设定可能改过,
         * 真给定和 curLowSealing 由关中断窗里的 Ctrl_CalcGiven 现算 */
        SM_StartClosedLoop(RunState.workMode, 1U, 0.0f, 0.0f);  /* 走换向播种这条路, 回 RAMP_CLOSE */
        return;
    }

    /* ================= B. 没在 STANDBY: 判这一拍要不要进去 ================= */
    /* 停机空窗: 1ms 那边已经记了停机, 2ms 的裁决还没轮到。这段时间不许再进
     * STANDBY 改 workMode, 不然状态就乱了 */
    if (SM_StopReq() != 0U)
    {
        SM_ClearModeDebounce();
        return;
    }

    /* 只有 RAMP_CLOSE 和 RUN 这两个阶段才有换向这回事 */
    if ((RunState.state != SM_STATE_RAMP_CLOSE) && (RunState.state != SM_STATE_RUN))
    {
        SM_ClearModeDebounce();                           /* 这些阶段没有换向概念, 清票防残留 */
        return;
    }

    /* 三个入口: 强制、CAN 待 5 拍;自动数满待 1 拍。
     * 真正改方向是 SM_EnterStandby: 把 workMode 写成目标并封波,
     * 出去时再按新方向重新装载闭环。 */
    u16DwellN = SM_T_STANDBY_FORCE;                       /* 先按强制档 5 拍 */
    u16Next = SM_ResolveForcedMode((Uint16)SysCmd.bit.forceMode);  /* 看有没有人指方向 */
    if (u16Next == (Uint16)WORK_MODE_STANDBY)             /* 没人指方向, 才轮到自动数票 */
    {
        /* 软起期不让自动换向。RAMP_CLOSE 里母线还在跟着斜坡走,判向条件没熟,
         * 数票会被起机落差反复触发,出现刚换完又换回去的来回切。
         * 强制/CAN 是人给的,不受这条限制。 */
        if (RunState.state == SM_STATE_RAMP_CLOSE)
        {
            SM_ClearModeDebounce();                       /* 软起期: 票作废, 走人 */
            return;
        }

        /* 先把反向目标定下来, 两个票箱共用这一次禁向检查 */
        if (RunState.workMode == (Uint16)WORK_MODE_CHARGE)
        {
            u16Next = (Uint16)WORK_MODE_DISCHARGE;        /* 充→放 */
            u16SealBit = SM_SEAL_NO_DISCHARGE;            /* 要换去放电, 就看"禁放"那一位 */
        }
        else if (RunState.workMode == (Uint16)WORK_MODE_DISCHARGE)
        {
            u16Next = (Uint16)WORK_MODE_CHARGE;           /* 放→充 */
            u16SealBit = SM_SEAL_NO_CHARGE;               /* 要换去充电, 就看"禁充"那一位 */
        }
        else
        {
            SM_ClearModeDebounce();                       /* workMode 既不是充也不是放: 票作废 */
            return;
        }

        /* 要去的那边被禁了(比如充电设定不到 0.5A): 票作废, 这一拍不许换过去 */
        if ((RunState.curLowSealing & u16SealBit) != 0U)
        {
            SM_ClearModeDebounce();
            return;
        }

        /* 数票: 没满就返回, 票留在箱里下一拍接着数 */
        if (SM_ModeArbitrate_100us() == 0U)
        {
            return;
        }
        u16DwellN = SM_T_STANDBY_AUTO;                    /* 自动档: 待 1 拍 */
    }

    /* 目标和当前方向一样(强放遇上正在放): 清票、消费指令、走人 */
    if (u16Next == RunState.workMode)
    {
        SM_ClearModeDebounce();                           /* 同向: 票作废 */
        RunState.canCmd = CAN_CMD_NONE;
        return;
    }

    SM_EnterStandby(u16Next, u16DwellN);                  /* 真不一样: 提交换向, 进待机时顺手清票 */
}

/* ==========================================================================
 * 关机 / 故障 —— 每 2ms 一拍, 排在所有状态处理最前面
 * ========================================================================== */

/*------------------------------------------------------------------------------
 * 函数：UpdateShutdownFlag
 * 说明：每 2ms 最先执行。四个停机理由任一成立,就收回 INIT、OstStop 硬件封波,
 *       顺手把故障码存一份快照给上位机查。
 * 参数：无
 * 返回：无(void)
 * 备注：四个理由就是 SM_StopReq 里那四个: 故障字非零、上位机下 faultcmd、
 *       协议要求关机(shutdown=0)、正在刷固件。
 *       faultcmd 要先回 INIT 才好清,因为清故障动作只允许在 INIT 里做
 *       (Fault_ClearCmd5ms 自己看 CfgParam 判门槛),所以先把它收回 INIT。
 *       为什么停机用 OstStop 不用 DAB_PWM_Stop: Stop 是 AQCSFRC 软强制,
 *       后面谁误清一下 AQCSFRC 就又发波了;OST 是 TZ 单向锁存,
 *       只有起机提交点显式 TZCLR 才解开,软件漏写也不会出波。
 *       快照只在非零时写,所以存下来的是"最后一次非零故障",不会被后面的 0 盖掉。
 *       主动关机(shutdown=0)时要复位两个过程性故障:继电器超时、软起超时 ——
 *       停机本身就算复位完成,下次起机别被上一次的历史卡住(硬故障没这么松)。
 *----------------------------------------------------------------------------*/
static void UpdateShutdownFlag(void)
{
    SM_SyncSysCmd();                                      /* ① 先把命令刷成最新的, 后面全按新值判 */

    if (SM_StopReq() != 0U)                               /* ② 四个理由有一个成立就停机 */
    {
        if (stFault.fast != 0U)                           /* ③ 故障码非零才写快照, 0 不覆盖 */
        {
            g_CanMon.SaveAlarm.savefastfault = stFault.fast;
        }
        if (stFault.slow != 0U)
        {
            g_CanMon.SaveAlarm.saveslowfault1 = stFault.slow;
        }
        if (stFault.alm != 0U)
        {
            g_CanMon.SaveAlarm.savealarm = stFault.alm;
        }

        SM_ForceInit(__disable_interrupts());             /* ④ 回 INIT, 这一拍就关断功率 IO */
    }

    if (SysCmd.bit.shutdown == 0U)                        /* ⑥ 主动关机: 两个过程性故障一起复位 */
    {
        Fault_ClearRelay();                               /* 继电器超时, 可以复位 */
        Fault_ClearSoftTo();                              /* 软起超时, 可以复位 */
    }
}

/* ==========================================================================
 * 每个状态一个句柄(2ms) —— 由 SM_Step_2ms 按 state 分发
 * ========================================================================== */

/*------------------------------------------------------------------------------
 * 函数：Handle_Init
 * 说明：[状态 0] INIT。每 2ms 重压一次安全面,起机条件满足就吸继电器去 RELAY。
 * 参数：无
 * 返回：无(void)
 * 备注：从机(isMaster=0)方向写死 STANDBY,不自己判方向,等主机调度
 *       (这条调度链路还没接)。
 *       每拍三件: 清 CAN 指令、DAB_PWM_Stop 软兜底、PowerSafeOff 把功率 IO
 *       压到安全态。INIT 停多久,安全面就保持多久。
 *       起机门槛用 !SM_StopReq(),和停机裁决、STANDBY 出态是同一个判断。
 *       升级中必须在这里也拦住: 不拦的话同一拍还会因为开机请求吸继电器进 RELAY,
 *       下一拍又被拉回来,变成每 2ms 一次"关掉→再吸合"的抖动。
 *       软起继电器和主继电器同拍吸合,前提是软起支路已预充完成(VM 侧有电,
 *       靠外部上电时序保证)。要是硬件上 SOFT_RLY 串着预充电阻,同拍闭合会把电阻
 *       短路,那就得改成分拍吸合 —— 这条要对着原理图确认。
 *----------------------------------------------------------------------------*/
static void Handle_Init(void)
{
    if (RunState.isMaster == 0U)                          /* ① 从机: 方向不自己定 */
    {
        RunState.workMode = WORK_MODE_STANDBY;
    }

    RunState.canCmd = CAN_CMD_NONE;                       /* ② 外部指令残留清掉 */
    DAB_PWM_Stop();                                       /*    软停兜底, 和 OST 双保险 */
    AppGpio_PowerSafeOff();                               /*    功率 IO 全压到安全态 */

    if (SM_StopReq() == 0U)                               /* ③ 四个停机理由都没有, 才放行起机 */
    {
        Ctrl_Init();                                      /* ④ 控制模块冷复位, 斜坡和环路状态一起清 */
        CurShare_ResetComp();                             /*    均流补偿复位 */

        RunState.relayStable = 0U;                        /*    RELAY 平稳计数清成 0 */
        SM_ClearModeDebounce();                           /*    换向票箱清成 0 */
        RunState.curLowSealing = 0U;                      /*    禁向位清成 0, 两个方向都放开 */
        RunState.softStartArmed = 1U;                     /*    软起超时监视开始计时 */
        AppGpio_SoftRlySet(1U);
        AppGpio_RelayBusSet(1U);                          /*    主继电器和软起继电器同拍吸合 */
        SM_EnterState(SM_STATE_RELAY);                    /*    去 RELAY 等压差收敛 */
    }
}

/*------------------------------------------------------------------------------
 * 函数：Handle_Precheck
 * 说明：[状态 1] PRECHECK。用 40ms 窗子看母线,窗满那一拍定方向,
 *       直接冷启进 RAMP_CLOSE。
 * 参数：无
 * 返回：无(void)
 * 备注：前 19 拍只统计"母线 < 设定值"命中几次,窗不满直接返回 —— 给采样和陷波
 *       留建立时间。第 20 拍判方向,三级优先:
 *       a. 强制/CAN 外部指令,人和上位机最大;
 *       b. 禁向评估: Ctrl_CalcGiven()(和冷启、1ms 的 sLimitSealSynth 同源),
 *          包含设定不到 0.5A 和充电降额/电池限压;单边被禁就直接定另一边,
 *          两边都禁或两边都能用,落到 c;
 *       c. 电压多数票: 窗里 ≥15/20 拍欠压就放电,不然就充电。
 *       判完写 workMode、清 CAN 指令、清票,StartClosedLoop(mode, 0) 冷启,
 *       直接进 RAMP_CLOSE。
 *       判向基准别和在线换向混: 预检是一次性判方向,没有"当前方向"可回差,
 *       所以不要 ±20V 滞回带,抗噪靠 15/20 多数票;在线换向 100µs 判一次,
 *       必须有 ±20V 带,不然两个方向乒乓。
 *       倾向是"持续欠压才放电,不然充电": 母线一直低于设定说明缺电,要电池顶上;
 *       票不够说明母线本身有能量,判充电只是往母线灌,判错代价小。
 *       precheckLowCnt 记的是"命中次数",不是连续计数,和换向票"断一拍清 0"不同,
 *       窗里的毛刺它不管,靠多数票门槛兜。
 *----------------------------------------------------------------------------*/
static void Handle_Precheck(void)
{
    Uint16 workMode = WORK_MODE_DISCHARGE;               /* 判向结果, 初值只为消警告, ②一定覆盖 */
    Uint16 u16Seal;
    float vBus = stADC.VmBusVolt.f32Notch;                /* VM 侧陷波值, 和电压环用的是同一个 */
    float f32Vset = __fmin(__fmax((float)CfgParam.BusVolSet * 0.1f, DAB_VOLT_MIN), DAB_VOLT_MAX);
    /* 设定电压,限幅到 [360V, 450V],和闭环斜坡同一个口径 */
    float f32Dis;
    float f32Chg;

    /* 窗里统计: 母线比设定低就记一笔放电票。这里故意不留死区, 原因见上面备注 */
    if (vBus < (f32Vset))
    {
        RunState.precheckLowCnt++;
    }

    if (++RunState.stateTick < SM_N_PRECHECK_WIN)         /* ① 40ms 的窗还没满, 接着记 */
    {
        return;
    }

    workMode = SM_ResolveForcedMode((Uint16)SysCmd.bit.forceMode);  /* ②a 先看有没有人指方向 */
    u16Seal = Ctrl_CalcGiven(&f32Dis, &f32Chg);           /* ②b 判向这一拍唯一一次全量算给定和禁向位 */
    if (workMode == (Uint16)WORK_MODE_STANDBY)           /* 无外部指令 → 禁向/多数票判向 */
    {
        /* 把两个禁向位拆出来, 好判是不是单边被禁 */
        Uint16 u16NoDis = (Uint16)((u16Seal & SM_SEAL_NO_DISCHARGE) != 0U);
        Uint16 u16NoChg = (Uint16)((u16Seal & SM_SEAL_NO_CHARGE) != 0U);

        if ((u16NoDis != 0U) && (u16NoChg == 0U))         /* ②b 只禁了放电, 那就充电 */
        {
            workMode = (Uint16)WORK_MODE_CHARGE;
        }
        else if ((u16NoChg != 0U) && (u16NoDis == 0U))    /* 只禁了充电, 那就放电 */
        {
            workMode = (Uint16)WORK_MODE_DISCHARGE;
        }
        else                                              /* ②c 两边都能用(或都禁), 看电压多数票 */
        {
            workMode = (RunState.precheckLowCnt >= SM_N_PRECHECK_TH)
                     ? (Uint16)WORK_MODE_DISCHARGE        /* 20 拍里有 15 拍以上欠压, 放 */
                     : (Uint16)WORK_MODE_CHARGE;          /* 不够就充 */
        }
    }

    RunState.workMode = workMode;                         /* ③ 方向定下来 */
    RunState.curLowSealing = u16Seal;
    RunState.canCmd = CAN_CMD_NONE;                       /*    CAN 指令用掉了 */
    RunState.precheckLowCnt = 0U;                         /*    票清掉, 下一趟从头数 */

    /* 起机不从 STANDBY 过: 把这一拍算好的给定直接传下去, 走 RampInitCold 进 RAMP_CLOSE */
    SM_StartClosedLoop(workMode, 0U, f32Dis, f32Chg);     /* 冷启播种, 这条不清禁向位 */
}

/*------------------------------------------------------------------------------
 * 函数：Handle_Relay
 * 说明：[状态 2] RELAY。等高低压两侧压差收敛,确认继电器是真吸合了。
 * 参数：无
 * 返回：无(void)
 * 备注：每拍两条线一起跑 ——
 *       超时线: stateTick 数到 750 拍(1500ms)还没收敛,记继电器故障,当拍关断;
 *       收敛线: vDiff = |VM 100ms 滤波 − PCS 100ms 滤波|,两边同一口径,≥30V 当成没吸合或触点还在弹,
 *              relayStable 清 0 重数;连 250 拍(500ms)<30V 才算吸合好 → GPIO。
 *       两个计数器不能合并: stateTick 必须一直往上走,relayStable 允许反复清 0。
 *       合到一起的话,每次弹跳都会把超时线一起重置,继电器卡死就永远报不出故障。
 *       openTest 旁路: 台架没接高压源时两侧压差恒超限,开环测试时直接当成已闭合,
 *       跳过压差检查。只有工程测试会置这个标志,量产跑不到。
 *----------------------------------------------------------------------------*/
static void Handle_Relay(void)
{
	float vDiff;

    if (++RunState.stateTick >= SM_T_RELAY_TIMEOUT)       /* 超时线: 1500ms 还没收敛 */
    {
        Fault_SetRelay();
        SM_ForceInit(__disable_interrupts());
        return;
    }

    /* 两边压差: VM 100ms 滤波对 PCS 100ms 滤波, 同一滤波档好比较。母线到底接没接通, 就看它 */
    vDiff = fabsf(stADC.VmBusVolt.Filt.f32Filt100ms - stADC.PcsBusVolt.Filt.f32Filt100ms);
    if (CfgParam.SysCmd.bit.openTest == 1U)
    {
        vDiff = 0.0f;                                     /* openTest: 压差检查旁路掉 */
    }

    if (vDiff >= SM_V_BUS_DIFF_MAX)                       /* 压差还大, 当没吸合或触点在弹 */
    {
        RunState.relayStable = 0U;                        /* 收敛计数清 0, 重数 */
        return;
    }

    if (++RunState.relayStable < SM_T_RELAY_STABLE)       /* 收敛线: 还没连稳 500ms */
    {
        return;
    }

    RunState.relayStable = 0U;                            /* 清 0, 下一趟起机接着用 */
    SM_EnterState(SM_STATE_GPIO);                         /* 吸合确认了, 去 GPIO 缓一下 */
}

/*------------------------------------------------------------------------------
 * 函数：Handle_Gpio
 * 说明：[状态 3] GPIO。继电器动完先空等 25 拍(50ms),再放开门极驱动,
 *       然后去 PRECHECK。
 * 参数：无
 * 返回：无(void)
 * 备注：这 50ms 是给触点弹跳余波和驱动电源轨建立留的。
 *       驱动使能一定排在吸合确认之后: 母线没接通就使能,软起阶段变压器会带着
 *       空载/半载母线发波,电流冲击根本控不住。
 *----------------------------------------------------------------------------*/
static void Handle_Gpio(void)
{
    if (++RunState.stateTick < SM_T_GPIO_DELAY)           /* 50ms 缓冲没满, 接着等 */
    {
        return;
    }

    AppGpio_DrvEnSet(1U);                                 /* 放开 PWM 驱动电源 */
    RunState.precheckLowCnt = 0U;                         /* 预检票数清 0 */
    SM_EnterState(SM_STATE_PRECHECK);                     /* 去 PRECHECK 判方向 */
}

/*------------------------------------------------------------------------------
 * 函数：Handle_RampClose
 * 说明：[状态 5] RAMP_CLOSE。只判斜坡到没到位,真发波在 1ms 任务和 ISR 里。
 * 参数：无
 * 返回：无(void)
 * 备注：前 5 拍只数拍子,第 6 拍才开始看完成条件,给斜坡留点起步时间。
 *       workMode 不是充也不是放,这一拍不判完成(防御)。
 *       Ctrl_RampDone() 要电压和限值都到位才算数。
 *       软起超时按"本态连续 50s"算,进态清 0;进 RUN 当场把 softStartArmed 清掉。
 *       stateTick 就在本函数里加,到门槛封顶。
 *----------------------------------------------------------------------------*/
static void Handle_RampClose(void)
{
    Uint16 workMode;

    /* 前 5 拍只数拍子, 不给过 */
    if (RunState.stateTick < SM_T_RAMP_CLOSE_MIN)
    {
        RunState.stateTick++;
        return;
    }

    workMode = RunState.workMode;
    if ((workMode != (Uint16)WORK_MODE_CHARGE) &&
        (workMode != (Uint16)WORK_MODE_DISCHARGE))
    {
        return;                                           /* 工况不是充也不是放: 这一拍不判完成, 防着 */
    }

    if (Ctrl_RampDone() == 0U)                            /* ③ 斜坡没到位(电压或限值还有一边差着) */
    {
        return;
    }

    RunState.softStartArmed = 0U;                         /* 这是唯一的 RUN 入口: 当场把冷启监视停掉 */
    SM_EnterState(SM_STATE_RUN);                          /* 进 RUN */
}

/* ==========================================================================
 * 对外接口
 * ========================================================================== */

/*------------------------------------------------------------------------------
 * 函数：SM_Init
 * 说明：上电调一次。SysCmd 和 RunState 全清 0,状态摆到 INIT,默认当主机。
 * 参数：无
 * 返回：无(void)
 * 备注：从机角色是通讯层运行时改 RunState.isMaster,不在这里定。
 *----------------------------------------------------------------------------*/
void SM_Init(void)
{
    memset((void *)&SysCmd, 0, sizeof(SysCmd));           /* 命令镜像全清, 都是默认值 */
    memset((void *)&RunState, 0, sizeof(RunState));       /* 运行上下文全清 */
    RunState.state = SM_STATE_INIT;                       /* 初始态 INIT, 等着放行 */
    RunState.staFlag.all = (Uint16)(1U << (Uint16)SM_STATE_INIT);  /* 观测位图跟着状态走 */
    RunState.isMaster = 1U;                               /* 默认主机 */
}

/*------------------------------------------------------------------------------
 * 函数：SM_Step_2ms
 * 说明：2ms 主步进。先裁停机,再按 state 分发,最后发观测位图和发波时长。
 * 参数：无
 * 返回：无(void)
 * 备注：停机裁决必须排第一: 故障/关机响应最迟 2ms,而且这一拍后面的句柄看到的
 *       都是已经处理过停机的状态(一触发就回 INIT)。
 *       ①和②的顺序不能换: 先分发后裁决的话,故障那一拍旧状态的句柄还会跑一次
 *       (比如 RAMP_CLOSE 判完成进了 RUN),下一拍再被拉回来,白多一拍动作。
 *       STANDBY 和 RUN 没有 2ms 句柄: STANDBY 在 100µs 里管,RUN 闭环全在 ISR。
 *       状态值异常走 default: 当拍封波、回 INIT、关功率 IO。
 *       软起超时在 Task_5ms 里由 SM_SoftStartTick5ms 数,排 Fault_Detect5ms 前。
 *----------------------------------------------------------------------------*/
void SM_Step_2ms(void)
{
    UpdateShutdownFlag();                                 /* ① 最先做: 关机/故障裁决 */

    switch (RunState.state)                               /* ② 按状态分发 */
    {
        case SM_STATE_INIT:         Handle_Init();       break;
        case SM_STATE_RELAY:        Handle_Relay();      break;
        case SM_STATE_GPIO:         Handle_Gpio();       break;
        case SM_STATE_PRECHECK:     Handle_Precheck();   break;
        case SM_STATE_STANDBY:      break;                /*    STANDBY 在 100µs 任务里管 */
        case SM_STATE_RAMP_CLOSE:   Handle_RampClose();  break;
        case SM_STATE_RUN:          break;                /*    稳态全在 ISR, 这里没事干 */
        default:
            SM_ForceInit(__disable_interrupts());         /*    状态值不对: 当拍回 INIT */
            break;
    }

    RunState.staFlag.all = (Uint16)(1U << (Uint16)RunState.state);  /* ③ 上位机看的位图 */

    if ((CfgParam.SysCmd.bit.openTest != 0U) || (RunState.state == SM_STATE_RUN))
    {
        RunState.openTestTime++;                          /* ④ 发波时长计数 */
    }
}

/*------------------------------------------------------------------------------
 * 函数：SM_SoftStartTick5ms
 * 说明：5ms 数一次软起时间。数满 FAULT_N_SOFT_TO 就调 Fault_SetSoftTo 记故障。
 * 参数：无
 * 返回：无(void)
 * 备注：计时归本模块管: 进状态时清 0,进了 RUN 就停掉监视。
 *       这个函数要排在 Fault_Detect5ms 前面跑。
 *       开环测试时 Fault_SetSoftTo 不会真记成 1。
 *----------------------------------------------------------------------------*/
void SM_SoftStartTick5ms(void)
{
    /* 没在监视, 或者还在 INIT: 不数 */
    if ((RunState.softStartArmed == 0U) || (RunState.state == SM_STATE_INIT))
    {
        return;
    }
    /* 还没到门槛就加一拍,到了就不再加 */
    if (RunState.softStartTick < FAULT_N_SOFT_TO)
    {
        RunState.softStartTick++;
    }
    /* 到门槛了: 报软起超时, 记成 1 交给 Fault_SetSoftTo */
    if (RunState.softStartTick >= FAULT_N_SOFT_TO)
    {
        Fault_SetSoftTo();
    }
}
