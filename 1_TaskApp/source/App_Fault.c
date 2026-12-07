/**
 * ============================================================================
 * 文件名称: App_Fault.c
 * 模块功能: 只做故障判断与置位（安克 FaultDetect 角色）。
 *   状态机 / ISR 直接读 stFault；软起计时在 SM，满则调 Fault_SetSoftTo。
 *   本模块是检测层，不改状态流转，不写 RunState。
 * ----------------------------------------------------------------------------
 * 阅读顺序：§1 类型/变量 → §2 RAM → §3 状态判据 → §4 去抖 → §5 慢保护
 *           → §6 支撑 → §7 快恢复 → §8 对外接口
 * ============================================================================
 */
#include "Includes.h"          /* 全局头文件：含 stADC、RunState、CfgParam、Bus 等声明 */
#include "Interrupt_CtrlDab.h" /* ISR 发布的充电发波状态（PwmOn 判据使用） */

/* ==========================================================================
 * §1 本文件类型与变量（不对外；CCS 观察 stFaultCnt）
 * ========================================================================== */

typedef struct
{
    Uint16 hits;
    Uint16 win;
} RetryLock_t;

typedef struct
{
    struct
    {
        Uint16 batUv;
        Uint16 vbusOv;
        Uint16 ibusOv;
        Uint16 powerOv;
        Uint16 vbusUn;
        Uint16 modeOv;
        Uint16 parVbal;
        Uint16 busShort;
        Uint16 sci;
        Uint16 offCurrHit;
        Uint16 mainOpenHit;
        Uint16 fastOvHit;
        Uint16 fastI1Hit;
        Uint16 fastI2Hit;
        Uint16 fastImbHit;
        volatile Uint16 fastRec[FAST_BIT_COUNT];
        Uint16 cmpssVRec;
        Uint16 cmpssI1Rec;
        Uint16 cmpssI2Rec;
        Uint16 u16LockPrev;
    } run;
    struct
    {
        RetryLock_t shortLock;
        RetryLock_t cmpssLock;
    } retry;
} FaultCnt_t;

volatile FaultData_t stFault;
FaultCnt_t           stFaultCnt;

/* ==========================================================================
 * §2 RAM 执行函数（ISR 热路径）
 *   带 #pragma CODE_SECTION(..., ".TI.ramfunc") 的函数全部集中在本节：
 *   链接到 RAM 执行，避免 Flash 等待周期与在线升级期间取指失败。
 * ========================================================================== */

/**
 * @brief 浮点绝对值：负的变正，正的原样返回。
 * @note  什么时候调：本文件里所有“只要幅度、不看方向”的判据都先过它。
 * @param x 要取绝对值的量，单位跟调用者一致（V 或 A）。
 * @return |x|，一定 >= 0，单位不变。
 * @note  故意不用库函数：三目写法在三个优化级别下都只生成 1 条内联指令，
 *        不会退化成函数调用，ISR 里不掉拍。
 */
#pragma CODE_SECTION(Fault_Abs, ".TI.ramfunc");
static inline float Fault_Abs(float x)
{
    return (x >= 0.0f) ? x : -x;
}

/**
 * @brief 连续 N 拍确认：条件连续成立就加拍，条件一断立刻清零。
 * @note  什么时候调：ISR 里每拍一次，或 5ms 任务里每 5ms 一次，两边共用同一套写法。
 * @param pu16Cnt 调用者自己的计数器地址，必须是常驻变量（不能传函数局部变量，
 *                函数返回后它就没地方住，计数会乱）。不满足时函数清 0，
 *                满足时 +1，加到 u16N 就不再涨。
 * @param u16Hit  这一拍条件成不成立，只传 0 或 1；传 0 等于“条件断了”，
 *                计数立刻清零，从头再数。
 * @param u16N    要连续数满多少拍才算确认，最小 1；3 就是“连续 3 拍都成立”。
 * @return 0 = 还没数满（或这一拍就不成立），调用者这时不要动作；
 *         1 = 已经连续数满 u16N 拍，调用者可以置故障位。
 * @note  用法：
 *        if (Fault_Confirm(&stFaultCnt.run.fastOvHit, hit, 3U) != 0U) { 置位 }
 * @note  参数带 volatile 不能去掉：一边 ISR 写、一边 5ms 读，
 *        去掉后编译器可能把它优化进寄存器，计数就不涨了。
 */
#pragma CODE_SECTION(Fault_Confirm, ".TI.ramfunc");
static inline Uint16 Fault_Confirm(volatile Uint16 *pu16Cnt, Uint16 u16Hit, Uint16 u16N)
{
    if (u16Hit == 0U)
    {
        *pu16Cnt = 0U;
        return 0U;
    }
    if (*pu16Cnt < u16N)
    {
        (*pu16Cnt)++;
    }
    return (Uint16)(*pu16Cnt >= u16N);
}

/**
 * @brief 两通道电流“不平衡”判据：总电流够大、且两路差得太多，才算不平衡。
 * @note  什么时候调：ISR 每拍一次（快保护触发）；5ms 恢复时用返回值判断
 *        “已经平衡了吗”（返回 0 才算回到安全区）。
 * @param i0 通道 0 电流，单位 A；ISR 里传瞬时值，5ms 恢复里传 10ms 滤波值。
 * @param i1 通道 1 电流，单位 A，同上。
 * @return 1 = 判为不平衡；0 = 正常（总电流小，或两路差值在允许范围内）。
 * @note  判据：先看总电流 |i0+i1| 是否大于 FAULT_CH_IMB_A，
 *        再看差值 |i0-i1| 是否大于 max(FAULT_CH_IMB_A, 0.3×|i0+i1|)。
 *        两个门槛见 App_Fault.h 的 FAULT_CH_IMB_A / FAULT_CH_IMB_RATIO。
 * @note  为什么要先看总电流：总电流很小时两路差一点也算平衡，
 *        否则零点漂移就能报不平衡。
 */
#pragma CODE_SECTION(Fault_ImbHit, ".TI.ramfunc");
static inline Uint16 Fault_ImbHit(float i0, float i1)
{
    /* 只在并联用：总电流 |i0+i1|，差 |i0-i1|；两路该均流，差太大才报 */
    float f32Sum  = Fault_Abs(i0 + i1);
    float f32Diff = Fault_Abs(i0 - i1);
    float f32Lim  = FAULT_CH_IMB_RATIO * f32Sum;

    if (f32Lim < FAULT_CH_IMB_A)
    {
        f32Lim = FAULT_CH_IMB_A;
    }

    return (Uint16)((f32Sum > FAULT_CH_IMB_A) && (f32Diff > f32Lim));
}

/**
 * @brief 快保护（ISR）：每拍扫 4 个条件，连续满足就置 stFault.fast 对应位；只置位不恢复。
 * @note  什么时候调：DAB 的 PWM 中断服务函数里，每拍一次，是最热的一条路径。
 * @param f32BusCurr0 通道 0 母线电流，单位 A，传 ISR 刚采到的瞬时值。
 * @param f32BusCurr1 通道 1 母线电流，单位 A，同上。
 * @param f32Vbus 输出母线电压，单位 V，传继电器 VM 的瞬时值 VmBusVolt.f32IsrResult；
 *        不能传 10ms 滤波值——滤波慢，快保护会迟十毫秒才动。
 * @return 无。
 * @note  四个条件与拍数：过压 3 拍、过流 3 拍（FAULT_FAST_OV_N / FAULT_FAST_OC_N），
 *        不平衡 300 拍（FAULT_FAST_IMB_N，防瞬态误锁）。
 * @note  恢复不在这里做，在 5ms 的 Fault_FastRecover5ms()：ISR 只管“出事立刻记下”。
 * @note  和 5ms 任务共用 stFault.fast，靠 C28x 对 16 位字的单指令读改写才不用加锁，
 *        所以这里不能写“先读出来、改完再写回”。
 * @note  开路测试期间不屏蔽，照样判。
 */
#pragma CODE_SECTION(Fault_FastProtect, ".TI.ramfunc");
void Fault_FastProtect(float f32BusCurr0, float f32BusCurr1,float f32Vbus)
{

    if (Fault_Confirm(&stFaultCnt.run.fastOvHit,
                      (Uint16)(f32Vbus > FAULT_FAST_OV_THR()),
                      FAULT_FAST_OV_N) != 0U)
    {
        stFault.fast |= FAST_MASK_VOUT_OV;
        stFaultCnt.run.fastRec[FAST_BIT_VOUT_OV] = 0U;
    }
    if (Fault_Confirm(&stFaultCnt.run.fastI1Hit,
                      (Uint16)(Fault_Abs(f32BusCurr0) > FAULT_CH_OC),
                      FAULT_FAST_OC_N) != 0U)
    {
        stFault.fast |= FAST_MASK_I1_OV;
        stFaultCnt.run.fastRec[FAST_BIT_I1_OV] = 0U;
    }
    if (Fault_Confirm(&stFaultCnt.run.fastI2Hit,
                      (Uint16)(Fault_Abs(f32BusCurr1) > FAULT_CH_OC),
                      FAULT_FAST_OC_N) != 0U)
    {
        stFault.fast |= FAST_MASK_I2_OV;
        stFaultCnt.run.fastRec[FAST_BIT_I2_OV] = 0U;
    }
    /* 电流不平衡只在并联判：两桥该均流；串联同一股线，本来就没有分流差 */
    if (Fault_Confirm(&stFaultCnt.run.fastImbHit,
                      (Uint16)((stRelay.mode == (Uint16)RELAY_MODE_PARALLEL) &&
                               (Fault_ImbHit(f32BusCurr0, f32BusCurr1) != 0U)),
                      FAULT_FAST_IMB_N) != 0U)
    {
        stFault.fast |= FAST_MASK_IBALANCE;
        stFaultCnt.run.fastRec[FAST_BIT_IBALANCE] = 0U;
    }
}

/* ==========================================================================
 * §3 状态判据
 * ========================================================================== */

/**
 * @brief 判断当前是不是“真的在发波”（只有母线欠压这一条用它）。
 * @note  什么时候调：5ms 的 Fault_SlowProtect5ms() 里，作为母线欠压判据的前置条件。
 * @param 无。
 * @return 1 = 状态机在 RAMP_CLOSE 或 RUN、该方向没被禁；充电向还要求充电 ISR
 *         确认有脉冲能力。0 = 没在发波，这时不要报母线欠压。
 * @note  为什么要这道门：停机时母线电压本来就低，不判“到底在不在发波”，
 *        就会把正常停机报成母线欠压。
 */
static Uint16 Fault_PwmOn(void)
{
    Uint16 u16Seal = RunState.curLowSealing;

    if ((RunState.state != SM_STATE_RAMP_CLOSE) &&
        (RunState.state != SM_STATE_RUN))
    {
        return 0U;
    }
    if (RunState.workMode == (Uint16)WORK_MODE_CHARGE)
    {
        return (Uint16)(((u16Seal & SM_SEAL_NO_CHARGE) == 0U) &&
                        (g_stDabIsrState.u16ChgPwmActive != 0U));
    }
    if (RunState.workMode == (Uint16)WORK_MODE_DISCHARGE)
    {
        return (Uint16)((u16Seal & SM_SEAL_NO_DISCHARGE) == 0U);
    }
    return 0U;
}

/* ==========================================================================
 * §4 通用去抖
 * ========================================================================== */

/**
 * @brief 迟滞置位/清除：没置位时连续 tripN 拍条件成立就置位；
 *        已置位时连续 recN 拍恢复条件成立才清位。
 * @note  什么时候调：5ms 慢保护每一路各调一次（母线过压/过流/功率/欠压/短路/通讯）。
 * @param pu16Cnt 这一路自己的去抖计数器地址，必须常驻；置位和清位共用这一个计数器。
 * @param u16Bit  slow 里的位号（FAULT_BIT_*），用来查这一位现在是置着还是没置。
 * @param u16Hit  这一拍的置位条件成不成立（0/1），只在不置位时才用它数拍。
 * @param u16TripN 置位要连续多少拍，例如 FAULT_N_VBUS_OV。
 * @param u16RecHit 这一拍的恢复条件成不成立（0/1），只在已置位时才用它。
 * @param u16RecN 恢复要连续多少拍，例如 FAULT_N_VBUS_OV_REC。
 * @return 无。
 * @note  一个计数器两用：没置位时数“满足了几拍”，已置位时数“恢复了几拍”，
 *        靠 u16Set 切换门槛，省一半 RAM。
 * @note  置位/清位用异或写回（stFault.slow ^= u32Mask）：同一位连按两次会翻回来，
 *        所以只在计数刚好满拍那一拍执行一次。
 */
static void Fault_Level(Uint16 *pu16Cnt, Uint16 u16Bit,
                        Uint16 u16Hit, Uint16 u16TripN,
                        Uint16 u16RecHit, Uint16 u16RecN)
{
    Uint32 u32Mask = FAULT_MASK(u16Bit);
    Uint16 u16Set  = (Uint16)((stFault.slow & u32Mask) != 0UL);
    Uint16 u16Act  = (u16Set == 0U) ? u16Hit : (Uint16)((u16Hit == 0U) && (u16RecHit != 0U));
    Uint16 u16Lim  = (u16Set == 0U) ? u16TripN : u16RecN;

    if (u16Act == 0U)
    {
        *pu16Cnt = 0U;
    }
    else if (++(*pu16Cnt) >= u16Lim)
    {
        *pu16Cnt = 0U;
        stFault.slow ^= u32Mask;
    }
}

/**
 * @brief 固定窗口重复触发锁定：窗口内上升沿攒够 hitMax 次就置 alm，并重新开窗。
 * @note  什么时候调：5ms 主流程里，短路和 CMPSS 过流各用一份
 *        （短路 30s 窗口 3 次，CMPSS 5min 窗口 5 次）。
 * @param pLock 这一组自己的计数和窗口（hits 攒次数，win 记窗口走了多少拍），必须常驻。
 * @param u16Rising 只在“这一拍刚从没故障变成有故障”时传 1；一直高电平不重复计数。
 * @param u16HitMax 窗口内够几次才锁定，例如 FAULT_N_SHORT_LOCK_HIT。
 * @param u16WinMax 窗口多长（单位 5ms 拍），例如 6000 就是 30 秒。
 * @param u16AlmMask 锁定后要置的 alm 位，例如 ALM_MASK_LOCK。
 * @return 无。
 * @note  两个上限都必须能装进 Uint16；头文件里有编译期断言卡着，别改成更大的窗口。
 * @note  窗口到期还没攒够就清零重来：慢慢地撞三次不会锁，短时间内连撞三次才锁。
 */
static void Fault_RetryLockTick(RetryLock_t *pLock, Uint16 u16Rising,
                                Uint16 u16HitMax, Uint16 u16WinMax,
                                Uint16 u16AlmMask)
{
    if (u16Rising != 0U)
    {
        pLock->hits++;
    }

    if (pLock->hits >= u16HitMax)
    {
        stFault.alm |= u16AlmMask;
        pLock->hits = 0U;
        pLock->win  = 0U;
    }
    else if ((pLock->hits != 0U) && (++pLock->win >= u16WinMax))
    {
        pLock->hits = 0U;
        pLock->win  = 0U;
    }
}

/**
 * @brief 通用“连续 N 拍安全才允许恢复”计数：快保护和 CMPSS 恢复共用。
 * @note  什么时候调：5ms 恢复里；本函数只回答“现在能不能清位”，清不清由调用者决定。
 * @param pu16Cnt 这一位的恢复计数器地址，必须常驻。
 * @param u16BitSet 这一位现在还置着吗（0/1）；没置位就不用数，直接返回 0。
 * @param u16Ok 实测是否已经回到恢复门槛以内（0/1）；0 表示还在故障区，计数清零。
 * @param u16RecN 要连续数满多少拍，例如 FAULT_FAST_REC_N=1000 就是 1000×5ms=5 秒。
 * @return 1 = 可以清位了（函数内部已把计数清 0，下次从 0 重新数）；
 *         0 = 继续等。
 * @note  u16BitSet 和 u16Ok 必须同时为 1 才计数：故障位还置着、但实测已经安全，
 *        才叫“正在恢复”。
 */
static Uint16 Fault_RecCntTick(volatile Uint16 *pu16Cnt, Uint16 u16BitSet,
                               Uint16 u16Ok, Uint16 u16RecN)
{
    if (Fault_Confirm(pu16Cnt, (Uint16)((u16BitSet != 0U) && (u16Ok != 0U)), u16RecN) == 0U)
    {
        return 0U;
    }
    *pu16Cnt = 0U;
    return 1U;
}

/* ==========================================================================
 * §5 慢保护判据（5ms）
 * ========================================================================== */

/**
 * @brief 5ms 慢保护：用 10ms/100ms 滤波值判故障
 *        （电池欠压、母线过压、模式电压、过流/欠压、功率、短路、通讯、关断残留电流）。
 * @note  什么时候调：只由 Fault_Detect5ms() 调，内部顺序不能换。
 * @param f32Vbus 输出母线电压，单位 V，传 10ms 滤波值。
 * @param f32I0 通道 0 母线电流，单位 A，传 10ms 滤波值。
 * @param f32I1 通道 1 母线电流，单位 A，同上。
 * @param u16OpenTest 是不是开路测试模式（0/1）；测试期间旁路电池欠压、通讯、
 *        软起超时这些“非过类”故障。
 * @return 无。
 * @note  顺序敏感：④ 母线欠压要读前面几路的最终态（u16OtherFault），
 *        所以必须排在过压/过流/功率之后；改了顺序，欠压的判定结果就变了。
 * @note  ⑦ 通讯超时用的命令空闲时长是 UartProto_CmdIdleMs()，不是本函数的入参。
 */
static void Fault_SlowProtect5ms(float f32Vbus, float f32I0, float f32I1, Uint16 u16OpenTest)
{
    /* 端口电流幅值：并 |I0+I1|；串 (|I0|+|I1|)/2。过流/短路/关断残流共用。
     * Bus.f32Ref 就是最终母线电流，不分模式；短路门槛 |Ref|−2 与 f32Ibus 同口径。 */
    float  f32Ibus     = (stRelay.mode == (Uint16)RELAY_MODE_SERIES)
                       ? (0.5f * (Fault_Abs(f32I0) + Fault_Abs(f32I1)))
                       : Fault_Abs(f32I0 + f32I1);
    float  f32Islow    = (stRelay.mode == (Uint16)RELAY_MODE_SERIES)
                       ? (0.5f * (Fault_Abs(stADC.BusCurr1.Filt.f32Filt100ms) +
                                  Fault_Abs(stADC.BusCurr2.Filt.f32Filt100ms)))
                       : Fault_Abs(stADC.BusCurr1.Filt.f32Filt100ms +
                                   stADC.BusCurr2.Filt.f32Filt100ms);
    float  f32Lim      = __fmin(__fmax(Fault_Abs(Bus.f32Ref) - 2.0f, FAULT_I_SHORT_LO),
                                FAULT_I_SHORT_HI);
    float  f32Vbus1    = stADC.BusVolt1.Filt.f32Filt10ms;
    float  f32Vbus2    = stADC.BusVolt2.Filt.f32Filt10ms;
    float  f32Vpbus    = stADC.PcsBusVolt.Filt.f32Filt10ms;
    float  f32Vmode    = (stRelay.mode == (Uint16)RELAY_MODE_SERIES)
                       ? (f32Vbus1 + f32Vbus2) : __fmax(f32Vbus1, f32Vbus2);
    Uint16 u16ModeHit  = (Uint16)((f32Vmode > FAULT_VBUS_OV_THR()) ||
                                  ((stRelay.mode == (Uint16)RELAY_MODE_PARALLEL) &&
                                   (f32Vpbus > FAULT_VBUS_OV_PAR)));
    Uint16 u16ModeRec  = (Uint16)((f32Vmode <= FAULT_VBUS_OV_REC_THR()) &&
                                  ((stRelay.mode != (Uint16)RELAY_MODE_PARALLEL) ||
                                   (f32Vpbus <= (FAULT_VBUS_OV_PAR - FAULT_VBUS_OV_HYST))));
    /* 闭环短路：斜坡超过 80 V、端口电流够且 VM 低于 35 V 才计数。B4 预充不单凭电压报短路。 */
    Uint16 u16ShortHit = (Uint16)((SM_IsClosedLoopActive() != 0U) &&
                                  (Ramp.v > FAULT_VBUS_SHORT_RAMP_MIN) &&
                                  (f32Ibus >= f32Lim) && (f32Vbus < FAULT_VBUS_SHORT));
    Uint16 u16OtherFault;
    Uint32 u32IdleMs   = UartProto_CmdIdleMs();
    Uint16 u16SciHit   = (Uint16)((u16OpenTest == 0U) &&
                                  (u32IdleMs >= ((Uint32)FAULT_SCI_TIMEOUT_N * 5UL)));

    /* 电池欠压（开路测试不判；100ms 滤波） */
    Fault_Level(&stFaultCnt.run.batUv, FAULT_BIT_BAT_UV,
                (Uint16)((u16OpenTest == 0U) &&
                         (stADC.BatVolt.Filt.f32Filt100ms < FAULT_BAT_UV_V)),
                FAULT_N_BAT_UV,
                (Uint16)(stADC.BatVolt.Filt.f32Filt100ms > FAULT_BAT_UV_REC_V),
                FAULT_N_BAT_UV_REC);

    /* ① 母线过压（并 500 V / 串 850 V，迟滞 40 V） */
    Fault_Level(&stFaultCnt.run.vbusOv, FAULT_BIT_VBUS_OV,
                (Uint16)(f32Vbus > FAULT_VBUS_OV_THR()), FAULT_N_VBUS_OV,
                (Uint16)(f32Vbus <= FAULT_VBUS_OV_REC_THR()), FAULT_N_VBUS_OV_REC);

    /* 模式电压保护：串看 V1+V2，并看 max(V1,V2) 与 VPBUS；跟 stRelay.mode，不耦合继电器流程 */
    Fault_Level(&stFaultCnt.run.modeOv, FAULT_BIT_MODE_OV,
                u16ModeHit, FAULT_N_MODE_OV,
                u16ModeRec, FAULT_N_MODE_OV_REC);

    /* 并联母线不平衡：只在 INIT 与 RELAY 的 STATIC_CHK（400 ms 全断静置）置位；
     * 进 B_DRV_WAIT/B12/B3 后不再置，交给 B12 超时 / B3 拒动；开环测试不判。
     * 置位：并联 + max(V1,V2)>140 + |V1-V2|>10。
     * 清除：已有故障 &（max<140 或 |差|≤10），不限状态。 */
    {
        float  f32Vhi          = __fmax(f32Vbus1, f32Vbus2);
        float  f32Vdiff        = Fault_Abs(f32Vbus1 - f32Vbus2);
        Uint16 u16InWin        = (Uint16)((RunState.state == SM_STATE_INIT) ||
                                          ((RunState.state == SM_STATE_RELAY) &&
                                           (stRelay.step == (Uint16)RLY_STEP_STATIC_CHK)));
        Uint16 u16ParVbalHit   = (Uint16)(
            (u16OpenTest == 0U) &&
            (stRelay.mode == (Uint16)RELAY_MODE_PARALLEL) &&
            (u16InWin != 0U) &&
            (f32Vhi > RELAY_V_B1_TARGET) &&
            (f32Vdiff > FAULT_V_PAR_VBAL));
        Uint16 u16ParVbalRec   = (Uint16)(
            ((stFault.slow & FAULT_MASK(FAULT_BIT_PAR_VBAL)) != 0UL) &&
            ((f32Vhi < RELAY_V_B1_TARGET) ||
             (f32Vdiff <= FAULT_V_PAR_VBAL)));

        Fault_Level(&stFaultCnt.run.parVbal, FAULT_BIT_PAR_VBAL,
                    u16ParVbalHit, FAULT_N_PAR_VBAL,
                    u16ParVbalRec, FAULT_N_PAR_VBAL_REC);
    }

    /* ② 母线过流（并 30 A / 串 15 A） */
    Fault_Level(&stFaultCnt.run.ibusOv, FAULT_BIT_IBUS_OV,
                (Uint16)(f32Ibus > FAULT_IBUS_OV_THR()), FAULT_N_IBUS_OV,
                (Uint16)(f32Ibus <= FAULT_IBUS_OV_REC_THR()), FAULT_N_IBUS_REC);

    /* ③ 功率过限 */
    Fault_Level(&stFaultCnt.run.powerOv, FAULT_BIT_POWER_OV,
                (Uint16)(stADC.f32BusPowerFilt > FAULT_POWER_OV), FAULT_N_POWER,
                (Uint16)(stADC.f32BusPowerFilt <= FAULT_POWER_REC), FAULT_N_POWER_REC);

    /* ④ 母线欠压：实际发波中 + 非开路测试 + 无其它故障 + VM<350V；无其它故障时定时恢复 */
    u16OtherFault = (Uint16)(((stFault.slow & ~(FAULT_MASK(FAULT_BIT_VBUS_UN))) != 0UL) ||
                             (stFault.fast != 0U) ||
                             (stFault.alm != 0U));
    Fault_Level(&stFaultCnt.run.vbusUn, FAULT_BIT_VBUS_UN,
                (Uint16)((Fault_PwmOn() != 0U) &&
                         (u16OpenTest == 0U) &&
                         (u16OtherFault == 0U) &&
                         (f32Vbus < FAULT_VBUS_UV)),
                FAULT_N_VBUS_UV,
                (Uint16)(u16OtherFault == 0U),
                FAULT_N_VBUS_UV_REC);

    /* ⑤ 母线短路：闭环段走 Level；开环/B3 塌压由 Relay_AbortOnBusShort 置同一位 */
    Fault_Level(&stFaultCnt.run.busShort, FAULT_BIT_SHORT,
                u16ShortHit, FAULT_N_SHORT,
                (Uint16)(u16ShortHit == 0U), FAULT_N_SHORT_REC);

    /* ⑥ 关断电流异常（停在 INIT 态后仍有电流；锁存，仅确认置位） */
    if (Fault_Confirm(&stFaultCnt.run.offCurrHit,
                      (Uint16)((RunState.state == SM_STATE_INIT) &&
                               (u16OpenTest == 0U) &&
                               (f32Islow >= FAULT_I_STUCK)),
                      FAULT_N_STUCK) != 0U)
    {
        stFault.alm |= ALM_MASK_OFF_CURR;
    }

    /* ⑥b K_main 拒动：闭环 + |VPBUS−VMBUS|≥30 V 连续 50 ms。
     * 跟继电器起机流程解耦——预充断了就断，拒动交给这里判。 */
    if (Fault_Confirm(&stFaultCnt.run.mainOpenHit,
                      (Uint16)((u16OpenTest == 0U) &&
                               (SM_IsClosedLoopActive() != 0U) &&
                               (Fault_Abs(f32Vpbus - f32Vbus) >= FAULT_V_MAIN_OPEN)),
                      FAULT_N_MAIN_OPEN) != 0U)
    {
        stRelay.err = (Uint16)RELAY_ERR_MAIN_OPEN;
        Alarm_SetRelay();
    }

    /* ⑦ SCI 通讯超时 */
    Fault_Level(&stFaultCnt.run.sci, FAULT_BIT_SCI,
                u16SciHit, FAULT_N_SCI,
                (Uint16)(u32IdleMs < ((Uint32)FAULT_SCI_TIMEOUT_N * 5UL)),
                FAULT_N_SCI_REC);
}

/* ==========================================================================
 * §6 支撑
 * ========================================================================== */

/**
 * @brief 单路 CMPSS 跳闸的恢复：安全连续 10s，先清本路硬件锁存、
 *        再读回确认真的没了，才清软件故障位。复核失败就锁定停机，等清故障。
 * @note  什么时候调：只由 Fault_CmpssSrc5ms() 调，母线过压 / 通道 0 / 通道 1 各一次。
 * @param u32Bit 要恢复的那一位 slow 掩码，例如 FAULT_MASK(FAULT_BIT_CMPSS_IDD1_OCP)。
 * @param u16Ok 这一路实测是否回到安全区（0/1）。
 * @param pu16Rec 这一路自己的恢复计数器地址，必须常驻。
 * @param u16LatchSrc 这一路对应的 CMPSS 锁存源位图，可以是几个源相“或”
 *        （例如 IDD1 的正向和负向共用一个软件位）。
 * @return 无。
 * @note  顺序不能反：必须先清硬件锁存、再读回 DabCmpss_ReadTripSrc()，
 *        读回还是 0 才清软件位；否则硬件还在跳，软件位清了就是假恢复。
 */
static void Fault_CmpssRecTick(Uint32 u32Bit, Uint16 u16Ok, Uint16 *pu16Rec,
                               Uint16 u16LatchSrc)
{
    if (Fault_RecCntTick(pu16Rec,
                         (Uint16)((stFault.slow & u32Bit) != 0UL),
                         u16Ok, FAULT_N_CMPSS_REC) != 0U)
    {
        DabCmpss_ClearFilterLatchSrc(u16LatchSrc);
        if ((DabCmpss_ReadTripSrc() & u16LatchSrc) == 0U)
        {
            stFault.slow &= ~u32Bit;
        }
        else
        {
            stFault.alm |= ALM_MASK_CMPSS_REC_FAIL;
        }
    }
}

/**
 * @brief 把 CMPSS 的“哪几路跳了”位图，翻译成 stFault.slow 里对应的故障位。
 * @note  什么时候调：5ms 登记故障（Fault_CmpssSrc5ms）和起机前复核
 *        （Fault_PreStartHwOk）两处共用。
 * @param u16Src DabCmpss_ReadTripSrc() 读到的位图，一位一路，见 DAB_CMPSS_SRC_*。
 * @return 把 u16Src 原样返回，不是“成功/失败”；只是为了调用者能写成一行。
 * @note  别把返回值当检测结果用：它只表示“当时传进来的位图”。
 * @note  用法：if (Fault_CmpssApplySrc(DabCmpss_ReadTripSrc()) == 0U) { 可以清 OST }
 */
static Uint16 Fault_CmpssApplySrc(Uint16 u16Src)
{
    if ((u16Src & DAB_CMPSS_SRC_VBUS_OVP) != 0U)
    {
        stFault.slow |= FAULT_MASK(FAULT_BIT_CMPSS_VBUS_OVP);
    }
    if ((u16Src & (DAB_CMPSS_SRC_IDD1_POS | DAB_CMPSS_SRC_IDD1_NEG)) != 0U)
    {
        stFault.slow |= FAULT_MASK(FAULT_BIT_CMPSS_IDD1_OCP);
    }
    if ((u16Src & (DAB_CMPSS_SRC_IDD2_POS | DAB_CMPSS_SRC_IDD2_NEG)) != 0U)
    {
        stFault.slow |= FAULT_MASK(FAULT_BIT_CMPSS_IDD2_OCP);
    }
    return u16Src;
}

/**
 * @brief CMPSS 跳闸登记 + 三路分头恢复：母线过压、通道 0、通道 1，各路满 10s 才清位。
 * @note  什么时候调：Fault_Detect5ms() 每 5ms 一次，排在慢保护之前。
 * @param f32Vbus 输出母线电压，单位 V，10ms 滤波值，用来判母线过压这一路回没回安全区。
 * @param f32I0 通道 0 电流，单位 A，判恢复时取绝对值。
 * @param f32I1 通道 1 电流，单位 A，同上。
 * @return 无。
 * @note  登记用的是实时位图：就算 ISR 那边没来得及记，只要硬件锁存还在，这里会补登记。
 */
static void Fault_CmpssSrc5ms(float f32Vbus, float f32I0, float f32I1)
{
    (void)Fault_CmpssApplySrc(DabCmpss_ReadTripSrc());

    Fault_CmpssRecTick(FAULT_MASK(FAULT_BIT_CMPSS_VBUS_OVP),
                       (Uint16)(f32Vbus < FAULT_CMPSS_V_REC_THR()),
                       &stFaultCnt.run.cmpssVRec,
                       DAB_CMPSS_SRC_VBUS_OVP);
    Fault_CmpssRecTick(FAULT_MASK(FAULT_BIT_CMPSS_IDD1_OCP),
                       (Uint16)(Fault_Abs(f32I0) < FAULT_CMPSS_I_REC),
                       &stFaultCnt.run.cmpssI1Rec,
                       (Uint16)(DAB_CMPSS_SRC_IDD1_POS | DAB_CMPSS_SRC_IDD1_NEG));
    Fault_CmpssRecTick(FAULT_MASK(FAULT_BIT_CMPSS_IDD2_OCP),
                       (Uint16)(Fault_Abs(f32I1) < FAULT_CMPSS_I_REC),
                       &stFaultCnt.run.cmpssI2Rec,
                       (Uint16)(DAB_CMPSS_SRC_IDD2_POS | DAB_CMPSS_SRC_IDD2_NEG));
}

/**
 * @brief 清全部故障字、全部计数（run + retry + 快保护恢复计数）和 CMPSS 滤波锁存。
 * @note  什么时候调：上电 Fault_Init()，以及 INIT 态收到“清故障”命令时。
 * @param 无。
 * @return 无。
 * @note  不动 ePWM 的 OST（硬封波）：封波留到起机流程里解除。
 *        这里顺手解了，会出现“命令还没到、PWM 先放出来”。
 */
static void Fault_ClearAll(void)
{
    memset((void *)&stFault, 0, sizeof(stFault));
    memset(&stFaultCnt, 0, sizeof(stFaultCnt));
    DabCmpss_ClearFilterLatch();
}

/**
 * @brief 开路测试门控：测试期间屏蔽“非过类”故障，并清掉对应计数。
 * @note  什么时候调：Fault_Detect5ms() 开头，排在整条 5ms 流程之前。
 * @param u16OpenTest 是不是开路测试模式（0/1）；传 0 直接返回，什么都不做。
 * @return 无。
 * @note  保留的是“真会炸”的：母线过压/过流、功率过限、CMPSS、短路、锁定；
 *        屏蔽的是测试时本来就不成立的：母线欠压、电池欠压、并联母线不平衡、
 *        通讯、软起超时。继电器硬件故障改走 alm，这里不碰。
 */
static void Fault_OpenTestGate5ms(Uint16 u16OpenTest)
{
    if (u16OpenTest == 0U)
    {
        return;
    }

    stFault.slow &= ~(FAULT_MASK(FAULT_BIT_VBUS_UN) |
                      FAULT_MASK(FAULT_BIT_BAT_UV) |
                      FAULT_MASK(FAULT_BIT_PAR_VBAL) |
                      FAULT_MASK(FAULT_BIT_SCI) |
                      FAULT_MASK(FAULT_BIT_SOFT_TO));
    stFault.alm &= (Uint16)(~ALM_MASK_OFF_CURR);

    stFaultCnt.run.vbusUn     = 0U;
    stFaultCnt.run.batUv      = 0U;
    stFaultCnt.run.parVbal    = 0U;
    stFaultCnt.run.sci        = 0U;
    stFaultCnt.run.offCurrHit = 0U;
}

/**
 * @brief 清故障命令处理：只有进到 INIT 态才真正清，其它态把命令留着等。
 * @note  什么时候调：Fault_Detect5ms() 每 5ms 一次，排在 CMPSS 登记之后、慢保护之前。
 * @param 无（命令位读 CfgParam.SysCmd.bit.clearfaultcmd，状态读 RunState.state）。
 * @return 无。
 * @note  逻辑：命令没置 → 直接返回；命令置了但不在 INIT → 也返回，命令位留着，
 *        等状态机走到 INIT 再清，避免带载清故障。
 * @note  清完会把命令位自己清 0，防止下次又清一遍。
 */
static void Fault_ClearCmd5ms(void)
{
    if ((CfgParam.SysCmd.bit.clearfaultcmd == 0U) ||
        (RunState.state != SM_STATE_INIT))
    {
        return;
    }

    CfgParam.SysCmd.bit.clearfaultcmd = 0U;
    Fault_ClearAll();
    /* 继电器硬件故障需要人工确认；但只要 clearfaultcmd 被主动下发，
       上位机就要能看到清掉后的细分诊断码。 */
    Relay_ClearErr();
}

/**
 * @brief 清 OST 之前的最后一道复核：CMPSS 硬件锁存还有没有。
 * @note  什么时候调：起机流程里，必须紧挨 DAB_PWM_Start()，不能提前到装载参数之前。
 * @param 无。
 * @return 1 = 硬件锁存已清干净，可以 TZCLR.OST 放波；
 *         0 = 还有锁存（已置 slow），调用方不得解 OST。
 * @note  为什么必须紧挨着：中间只要有时间差，硬件可能又跳一次，
 *        前面复核的结果就过期了。
 */
Uint16 Fault_PreStartHwOk(void)
{
    return (Uint16)(Fault_CmpssApplySrc(DabCmpss_ReadTripSrc()) == 0U);
}

/* ==========================================================================
 * §7 快保护恢复（5ms 任务级；ISR 置位在 §2 Fault_FastProtect）
 * ========================================================================== */

/**
 * @brief 快保护恢复（5ms 任务级）：4 位各自独立，哪位连续安全 1000 拍就清哪位。
 * @note  什么时候调：Fault_Detect5ms() 最后一步；ISR 只置位，恢复全在这里做。
 * @param f32Vbus 输出母线电压，单位 V，10ms 滤波值（恢复看均值，不看瞬时）。
 * @param f32I0 通道 0 电流，单位 A，10ms 滤波值。
 * @param f32I1 通道 1 电流，单位 A，同上。
 * @return 无。
 * @note  先一次性算出 u16OkMask（这一拍哪几位已经安全），再按位循环数拍；
 *        没安全的位 u16Ok=0，它的恢复计数会被清零，等于重新计时。
 * @note  1000 拍 × 5ms = 5 秒，是防“连撞不停”的抑制，不是故障判据本身。
 */
static void Fault_FastRecover5ms(float f32Vbus, float f32I0, float f32I1)
{
    Uint16 u16OkMask = (Uint16)(
        ((f32Vbus <= FAULT_FAST_OV_REC_THR())  ? FAST_MASK_VOUT_OV  : 0U) |
        ((Fault_Abs(f32I0) <= FAULT_CH_OC_REC) ? FAST_MASK_I1_OV    : 0U) |
        ((Fault_Abs(f32I1) <= FAULT_CH_OC_REC) ? FAST_MASK_I2_OV    : 0U) |
        ((Fault_ImbHit(f32I0, f32I1) == 0U)    ? FAST_MASK_IBALANCE : 0U));
    Uint16 u16Idx;
    Uint16 u16Mask;

    for (u16Idx = 0U; u16Idx < (Uint16)FAST_BIT_COUNT; u16Idx++)
    {
        u16Mask = FAULT_MASK16(u16Idx);
        if (Fault_RecCntTick(&stFaultCnt.run.fastRec[u16Idx],
                             (Uint16)((stFault.fast & u16Mask) != 0U),
                             (Uint16)((u16OkMask & u16Mask) != 0U),
                             FAULT_FAST_REC_N) != 0U)
        {
            stFault.fast &= (Uint16)(~u16Mask);
        }
    }
}

/* ==========================================================================
 * §8 对外接口
 * ========================================================================== */

/**
 * @brief 故障模块上电初始化，整个程序只调一次。
 * @note  什么时候调：main() 初始化阶段，在起机流程之前。
 * @param 无。
 * @return 无。
 * @note  里面就是 Fault_ClearAll()：清故障字和计数、清 CMPSS 锁存；
 *        ePWM 的 OST 硬封波保持不动，留到起机再解。
 */
void Fault_Init(void)
{
    /* Fault_ClearAll() 已清 CMPSS 滤波锁存，保留上电 ePWM OST 硬封波到起机再解 */
    Fault_ClearAll();
}

/**
 * @brief 置母线短路位（slow.short）。
 * @note  什么时候调：继电器起机窗抓到拓扑/桥臂短路时。开路测试不置。
 */
void Fault_SetShort(void)
{
    if (!FAULT_OPEN_TEST())
    {
        stFault.slow |= FAULT_MASK(FAULT_BIT_SHORT);
    }
}

/**
 * @brief 置继电器硬件故障告警位（alm.relay）。
 * @note  起机粘连/拒动/预充超时，以及闭环压差判出的 K_main 拒动；
 *        仅 clearfaultcmd / Alarm_ClearRelay 清。
 */
void Alarm_SetRelay(void)
{
    stFault.alm |= ALM_MASK_RELAY_HARD;
}

/**
 * @brief 清继电器硬件故障告警位（alm.relay）。
 */
void Alarm_ClearRelay(void)
{
    stFault.alm &= (Uint16)(~ALM_MASK_RELAY_HARD);
}

/**
 * @brief 置开环建压超时告警位（alm.probe_to）。
 * @note  B12 未建满；细分看 stRelay.err（10/11）。仅 clearfaultcmd 清。开路测试不置。
 */
void Alarm_SetProbeTo(void)
{
    if (!FAULT_OPEN_TEST())
    {
        stFault.alm |= ALM_MASK_PROBE_TO;
    }
}

/**
 * @brief 置软起超时位（slow.soft_to）。
 * @note  什么时候调：SM_SoftStartTick5ms() 在本态数满 10000×5ms=50s 还没收敛时。
 * @param 无。
 * @return 无。
 * @note  开路测试期间直接不置位（FAULT_OPEN_TEST()）：测试本来就是空载慢慢升压，
 *        按正常软起时间去卡它只会误报。
 */
void Fault_SetSoftTo(void)
{
    if (!FAULT_OPEN_TEST())
    {
        stFault.slow |= FAULT_MASK(FAULT_BIT_SOFT_TO);
    }
}

/**
 * @brief 清软起超时位。
 * @note  什么时候调：状态机切到新状态时（本态计时重新开始）。
 * @param 无。
 * @return 无。
 */
void Fault_ClearSoftTo(void)
{
    stFault.slow &= ~FAULT_MASK(FAULT_BIT_SOFT_TO);
}

/**
 * @brief 5ms 故障主流程：门控 → 清故障命令 → CMPSS 登记/恢复 → 慢保护
 *        → 重复触发锁定 → 快保护恢复。
 * @note  什么时候调：5ms 周期任务里固定每 5ms 一次（本文件所有“拍数”都以它为基准）。
 * @param 无；电压电流自己从 stADC 的 10ms 滤波值取。
 * @return 无。
 * @note  顺序敏感：门控必须最前（否则测试期间会误报）；快保护恢复必须最后
 *        （它要读前面判完的最终故障位）。
 * @note  本模块是检测层：只置位/清位，不改状态机、不写 RunState。
 */
void Fault_Detect5ms(void)
{
    float  f32Vbus     = stADC.VmBusVolt.Filt.f32Filt10ms;
    float  f32I0       = stADC.BusCurr1.Filt.f32Filt10ms;
    float  f32I1       = stADC.BusCurr2.Filt.f32Filt10ms;
    Uint16 u16OpenTest = (Uint16)FAULT_OPEN_TEST();
    Uint16 u16LockCur;

    Fault_OpenTestGate5ms(u16OpenTest);
    Fault_ClearCmd5ms();
    Fault_CmpssSrc5ms(f32Vbus, f32I0, f32I1);
    Fault_SlowProtect5ms(f32Vbus, f32I0, f32I1, u16OpenTest);

    /* 上升沿计次 → shortLock / cmpssLock（过流两位整组，不含 bit7） */
    u16LockCur = (Uint16)(stFault.slow & (FAULT_MASK(FAULT_BIT_SHORT) | CMPSS_OCP_MASK));
    Fault_RetryLockTick(&stFaultCnt.retry.shortLock,
                        (Uint16)(((stFaultCnt.run.u16LockPrev & FAULT_MASK16(FAULT_BIT_SHORT)) == 0U) &&
                                 ((u16LockCur & FAULT_MASK16(FAULT_BIT_SHORT)) != 0U)),
                        FAULT_N_LOCK_HIT, FAULT_N_SHORT_LOCK_WIN,
                        ALM_MASK_LOCK);
    Fault_RetryLockTick(&stFaultCnt.retry.cmpssLock,
                        (Uint16)(((stFaultCnt.run.u16LockPrev & (Uint16)CMPSS_OCP_MASK) == 0U) &&
                                 ((u16LockCur & (Uint16)CMPSS_OCP_MASK) != 0U)),
                        FAULT_N_CMPSS_LOCK_HIT, FAULT_N_CMPSS_LOCK_WIN,
                        ALM_MASK_HARDALM);
    stFaultCnt.run.u16LockPrev = u16LockCur;

    Fault_FastRecover5ms(f32Vbus, f32I0, f32I1);
}
