/*************************************************************************************************
 * App_CurShare.c — 多机并联均流（几台机器的输出电流拉平）
 *
 * 【这份注释怎么读】
 *   先看各段要解决什么问题，再看公式和参数。
 *   建议顺序：词表 → 三个时间尺度 → 参数怎么来的 → 从 CurShare_ResetComp 往下读。
 *
 * 【先认几个词】
 *   均流      几台机器并在一起给同一个母线供电。各干各的就会有快有慢：快的先撞限流，
 *             慢的闲着不出力。均流就是按“能力”把总电流重新分，让每台干的活跟能力成正比。
 *   能力      本机这一向还能出多少电流（A）。放电取 RampTarget.iPos；
 *             充电取 ISR 算出来的 f32ChgLimitA（充电到底能出多少，只有 ISR 知道）。
 *   权重      本工程拿“设定电流”当权重，不是简单平均。能力大的多分一点。
 *   对端      总线上除自己以外的模块，用 CAN 门牌号里的逻辑地址 0~recnum 区分。
 *   打票      收到对端一帧，就在 MDADDRID[对端号] 记 1。
 *   销票      算完这一窗均流，把票清 0。下一窗要用，就得重新收到帧。
 *   下垂      电流越大，越把自己电压目标压低一点，让别家多出力（硬件级的“让”）。
 *   trim      慢速电压修正：发现自己出的电流比“应分的”多，就慢慢把电压目标加一点；
 *             少了就减一点。本质上是一个电压外环的积分。
 *   voltAdj   最终加在母线电压给定上的修正量（V），= trimOut − droop。
 *
 * 【三个时间尺度，各管一件事】
 *   81ms   发 0x41：把“在不在线、什么方向、能力多少、实测电流多少”喊给所有机器。
 *   200ms  算一次应分电流并积分 trim（50ms 任务分频 4 次，见 CurShare_Task_50ms）。
 *   1ms    算下垂、限速，更新 voltAdj；电压环每拍直接读 CurShare.voltAdj 加上去。
 *
 * 【200ms 窗口为什么取 81ms 的两倍以上】
 *   81ms 发一帧，200ms 一个窗口 → 200 ÷ 81 ≈ 2.47 帧/窗，任意窗口至少能收到 2 帧；
 *   丢 1 帧还剩 1 帧，不会因为一次没收着就把一台好机器踢出均流。
 *
 * 【谁、什么时候来调这里】
 *   上电一次      CurShare_ResetComp   清补偿
 *   串口报完号    CurShare_ResetPeers  换地址后旧对端样本全部作废
 *   收到 0x41     CurShare_Rx41        收帧打票
 *   收到 0x42     CurShare_Rx42        跟机命令（接口保留，当前未接入调度）
 *   每 50ms       CurShare_Task_50ms   内部再分频 4 次 → 200ms 算均流
 *   每 81ms       CurShare_FillTx41    组包给 CAN 发出去
 *   每 1ms        CurShare_Update1ms   下垂 + trim → voltAdj
 *
 * 【最要紧的一条规矩：不是 RUN 就立刻清零，不做斜坡】
 *   CurShare_IsRunOnline() 一为 0（离开 RUN、有故障、或停机命令封住），
 *   CurShare_ResetComp() 当拍把 voltAdj / droop / trim 全清 0。
 *   原因：这时候电压环已经不靠均流修正了，留着旧补偿等于给一个没人管的偏置。
 *   反过来，在 RUN 里只是“这一向暂时封住、能力暂时退出”，就不清零，
 *   只把目标置 0：下垂按 0.5V/ms、trim 按 0.04V/ms 各自斜坡退零，避免电压阶跃。
 *
 * 【本模块的边界】
 *   本文件只算数、只存数：对端 0x41/0x42 解包、本机 0x41/0x42 组包、均流电流、voltAdj。
 *   什么时候发、用哪条 ID 发，在 App_CanComm.c；电压环怎么用 voltAdj，在 Task_1ms.c。
 *************************************************************************************************/
#include "Includes.h"
#include "Interrupt_CtrlDab.h"       /* ISR 发布的充电发波状态（均流判据使用） */

/*------------------------------------------------------------------------------
 * 参数
 *----------------------------------------------------------------------------*/
/* 【下垂参数：公式、数、为什么这么取】
 * 下垂量 V = Rd · I。为了“小电流柔和、大电流扛事”，Rd 分两段：
 *   |I| ≤ 10A：Rd1 = 0.20 Ω → 10A 时正好 2.0V（轻载少压一点，几台机器不互相抢）
 *   |I| > 10A：继续按 Rd2 = 0.60 Ω 往上爬 → 20A 时 2.0 + 0.6×(20−10) = 8.0V（重载快速分账）
 * 两段在 10A 处接得上：V(10) = 0.20×10 = 2.0V，走哪一段都是这个数，折线不断。
 * 符号：放正充负（本工程母线电流口径），所以下垂也跟着带符号。
 * 只在“还有别的机器和我同向出力”（workCount > 1）时才压；最后一台退出后按原斜率回零。 */
#define CUR_SHARE_DROOP_I_BREAK     (10.0f)
#define CUR_SHARE_DROOP_RD_LO       (0.20f)     /* Ω，≤10A */
#define CUR_SHARE_DROOP_RD_HI       (0.60f)     /* Ω，>10A */
#define CUR_SHARE_DROOP_MAX_V       (8.0f)      /* 下垂幅值封顶，避免大电流时补偿继续加大 */
/* trim：I 环 @200ms。原设计是 |err| 大时加大 Ki（非线性积分），该写法在函数里已注释掉，
 * 当前等效 Ki 固定 0.08；下面 KI_BOOST、I_MAX 只服务于那段注释掉的代码，
 * 改参数时别以为它们还在起作用。 */
#define CUR_SHARE_TRIM_KI           (0.08f)     /* V/A / 200ms（0.08=0.04×2，保持原积分速率） */
#define CUR_SHARE_TRIM_KI_BOOST     (0.004f)    /* V/A²：×|err| */
#define CUR_SHARE_TRIM_MAX_V        (4.0f)      /* 电压修正 ±4V */
#define CUR_SHARE_I_MAX             (20.0f)
#define CUR_SHARE_DROOP_STEP_V      (0.6f)      /* 下垂每 1ms 最多走 0.6V */
#define CUR_SHARE_TRIM_STEP_V       (0.04f)     /* trimOut 每 1ms 最多走 0.04V */
#define CUR_SHARE_AVER_DIV          (4U)        /* 50ms×4 = 200ms 均流窗口 */
/* 【这些参数是怎么算出来的（改之前先看这几行数）】
 * 下垂：读两桥电流和 100Hz 陷波值（stADC.f32BusCurrSumNotch）；0A→0V；10A→2.0V；20A→8.0V；再大封顶 8V。
 *   斜率切换点在 10A，两段在这一点必须相等；改 Rd1/Rd2 时别把这个连续破坏了。
 * trim 积分：每 200ms 加 0.08V × 误差(A)。
 *   例：差 10A → 一拍加 0.8V，两拍就到 +1.6V。积分结果限幅 ±4V，
 *   下垂封顶 8V，两个补偿叠加最多需要 12V 的给定余量。
 *   “误差大时加大增益”的旧写法在函数里还留着、已被注释掉：现在等效 Ki 固定 0.08。
 * 爬坡：下垂 0.5V/1ms → 0→8V 最多 16ms；trim 0.04V/1ms → 0→4V 要 100ms。
 * 窗口：AVER_DIV = 4，50ms × 4 = 200ms 一窗，配合 81ms 一帧的 0x41。 */

#define CS_CLAMP(x, lo, hi)     (__fmin(__fmax((x), (lo)), (hi)))
#define CS_SLEW(now, tgt, step) ((now) + CS_CLAMP((tgt) - (now), -(step), (step)))

ST_CUR_SHARE CurShare;

/**
 * 本机“这一向还能出多少电流”的正数（A）——均流里的权重。
 * 放电：用 RampTarget.iPos（电压环爬坡给出的电流限值）。
 * 充电：用 g_stDabIsrState.f32ChgLimitA（ISR 算出来的实时充电能力），
 *       这样 0x41 发出去的权重和本机自己算均流用的权重是同一个数，不会对不上。
 * 其它状态一律 0：既不在充也不在放，没有资格参与分账。
 * 为什么要取绝对值：母线电流口径是“放为正、充为负”，而权重只讲大小。
 */
static float CurShare_LocalIsetPos(void)
{
    float x;

    if (RunState.workMode == (uint16_t)WORK_MODE_DISCHARGE)
    {
        x = RampTarget.iPos;
    }
    else if (RunState.workMode == (uint16_t)WORK_MODE_CHARGE)
    {
        x = g_stDabIsrState.f32ChgLimitA;  /* ★ 0x41 和本机权重共用有效充电能力 */
    }
    else
    {
        x = 0.0f;
    }
    return (x < 0.0f) ? -x : x;
}

/**
 * 1 = 真的在 RUN 而且允许出力（这一拍可以保留均流补偿）。
 * 四个条件缺一不可：
 *   RunState.state == RUN  状态机在运行态；
 *   SysCmd.bit.shutdown    这位是反着命名的：1 = 允许运行，0 = 要求关机；
 *   !FAULT_ANY()           没有任何故障字；
 *   faultcmd == 0          没有“故障停机”命令挂着。
 * 不满足时调用者要当拍硬复位均流补偿（CurShare_ResetComp），不做斜坡。
 */
static uint16_t CurShare_IsRunOnline(void)
{
    return (uint16_t)((RunState.state == SM_STATE_RUN) &&
                      (SysCmd.bit.shutdown != 0U) &&
                      !FAULT_ANY() &&
                      (CfgParam.SysCmd.bit.faultcmd == 0U));
}

/**
 * 1 = 这一向可以参与均流控制（在 RUN 之上再判方向和封波）。
 * 放电：没被 SM_SEAL_NO_DISCHARGE 封住即可。
 * 充电：没被 SM_SEAL_NO_CHARGE 封住，并且 ISR 的 u16ChgBuckOn 迟滞锁存还是 1。
 *   为什么充电要用迟滞锁存、不用单拍的 u16ChgPwmActive：
 *   轻载跳脉冲、打嗝时，单拍标志会在“有脉冲/没脉冲”之间抖，
 *   均流一开一关就是电压阶跃；迟滞标志在最轻载时仍保持在线，
 *   和放电侧对称，退出时统一走 1ms 斜坡。
 */
static uint16_t CurShare_CanRun(void)
{
    Uint16 mode = RunState.workMode;
    Uint16 seal = RunState.curLowSealing;

    /* ★ 充电绑定迟滞能力锁存 u16ChgBuckOn（而非单拍 u16ChgPwmActive）：
     *   轻载跳脉冲/打嗝期间仍保持在线均流，与放电侧对称，避免无斜率阶跃清零。 */
    if (CurShare_IsRunOnline() == 0U)
    {
        return 0U;
    }
    if ((mode == WORK_MODE_DISCHARGE) && ((seal & SM_SEAL_NO_DISCHARGE) == 0U))
    {
        return 1U;
    }
    if ((mode == WORK_MODE_CHARGE) && ((seal & SM_SEAL_NO_CHARGE) == 0U) &&
        (g_stDabIsrState.u16ChgBuckOn != 0U))
    {
        return 1U;
    }
    return 0U;
}

/**
 * 0x41 的状态字节，只占低 3 位，其余位留给以后：
 *   bit0 = 1 这一拍本机可以参与均流（CurShare_CanRun 为真）
 *   bit1 = 1 当前是放电方向
 *   bit2 = 1 当前是充电方向
 * bit1/bit2 在待机、被封波时照样发出去——对端得知道“它还在、只是不出力”；
 * 只有 bit0 会被清 0，对端看到 bit0=0 就不把它算进均流。
 */
static uint16_t CurShare_Status41(void)
{
    uint16_t st = 0U;

    if (RunState.workMode == (uint16_t)WORK_MODE_DISCHARGE)
    {
        st |= 2U;
    }
    else if (RunState.workMode == (uint16_t)WORK_MODE_CHARGE)
    {
        st |= 4U;
    }
    if (CurShare_CanRun() != 0U)
    {
        st |= 1U;   /* 待机/禁放/禁充：保持方向位，清 bit0 */
    }
    return st;
}

/*------------------------------------------------------------------------------
 * 补偿复位
 *----------------------------------------------------------------------------*/
/**
 * 均流补偿一键清零：voltAdj、droop、trim、trimOut、台数、平均电流全归 0。
 * 什么时候调：离开 RUN、有故障、换地址、上电。属于硬复位，不走斜坡。
 */
void CurShare_ResetComp(void)
{
    CurShare.voltAdj = 0.0f;
    CurShare.droop   = 0.0f;
    CurShare.trim    = 0.0f;
    CurShare.trimOut = 0.0f;
    CurShare.workCount = 0U;   /* ★ 本机退出均流 */
    uMdlAddMes.fAverCur      = 0.0f;
}

/* 本机地址变更（串口重新报号）时调用：对端令牌表整表清 0，再清补偿。
 * 为什么连令牌一起清：换了地址就是换了一套拓扑，旧地址上的票属于另一套编号，
 * 留着会让 CurShare_AverCal 拿错样本算平均。 */
void CurShare_ResetPeers(void)
{
    memset(uMdlAddMes.MDADDRID, 0, sizeof(uMdlAddMes.MDADDRID));
    CurShare_ResetComp();
}

/*==============================================================================
 * 接收
 *============================================================================*/

/**
 * 收到对端 0x41 → 写进本机的对端表，并给对端打票。
 * 载荷 8 字节（本机 CurShare_FillTx41 组的就是这个格式）：
 *   dat[0]    固定 0x41（命令字）
 *   dat[1]    状态字：bit0 可参与均流 / bit1 放电 / bit2 充电
 *   dat[2,3]  历史系数槽，本机固定发 1，收侧不再保存
 *   dat[4,5]  设定电流，高字节在前，单位 0.01A（例 0x07D0 = 20.00A）
 *   dat[6,7]  实测电流，同上，单位 0.01A
 * 返回 1 = 已更新对端状态（含“退出均流”这一种）；0 = 拒收（地址非法，或是自己的号）。
 * 注意：只有 dat[1] 的 bit0 = 1 才打票；对端待机或禁向时不发票，本窗不计入平均。
 */
uint16_t CurShare_Rx41(uint16_t u16Adr, const uint16_t *pu16Dat)
{
    uint16_t u16Raw;

    if ((pu16Dat == 0) || (u16Adr > (uint16_t)recnum) || (u16Adr == uMdlAddMes.uIndex))
    {
        return 0U;
    }

    uMdlAddMes.uRecMdl_onoff[u16Adr] = pu16Dat[1];
    /* pu16Dat[2]/[3] 为历史系数槽，本机发送固定 1，接收侧不再存 */

    /* 高字节在前：dat[4] 是高 8 位、dat[5] 是低 8 位，拼成 0~65535 的整数，
     * 再乘 0.01 变成安培。发侧是 ×100 取整，收侧除回来，两边一一对应。 */
    u16Raw = (uint16_t)(((uint16_t)pu16Dat[4] << 8) | (pu16Dat[5] & 0xFFU));
    uMdlAddMes.uRecMdl_Curset[u16Adr] = (float)u16Raw * 0.01f;

    u16Raw = (uint16_t)(((uint16_t)pu16Dat[6] << 8) | (pu16Dat[7] & 0xFFU));
    uMdlAddMes.uRecMdl_Cur[u16Adr] = (float)u16Raw * 0.01f;

    /* ★ 令牌法打票：收帧即计；对端待机或禁向不发票。票据在 CurShare_AverCal 算完销票。
     * 所以一张票的有效期只有一个 200ms 窗口：下一窗想被算进去，就得再发一帧。
     * 好处是不用写“多久没收到就算掉线”的超时计时器，死机对端下一窗自动出局。 */
    uMdlAddMes.MDADDRID[u16Adr] = ((pu16Dat[1] & 0x01U) != 0U) ? 1U : 0U;
    return 1U;
}

/**
 * 0x42：[0]=0x42 [1]=状态 [2][3]=Vbat×100 [4]=主机 [5]=台数 [6]bit7=在跑 [7]=0
 * 主机方向明确时写 RunState.canCmd 跟机。
 * 接口保留，当前未接入 CAN 调度：本机不会主动发，收到也不参与均流计算。
 */
void CurShare_Rx42(uint16_t u16Adr, const uint16_t *pu16Dat)
{
    uint16_t u16ModeBits;

    if ((pu16Dat == 0) || (u16Adr > (uint16_t)recnum) || (u16Adr == uMdlAddMes.uIndex))
    {
        return;
    }

    /* 0x42 样本数组已从 MDADDRMES 删除；此处只解析主机跟机命令 */
    if (pu16Dat[4] == 0U)
    {
        return;
    }

    u16ModeBits = (uint16_t)(pu16Dat[1] & 0x06U);
    if ((u16ModeBits == 2U) && (RunState.workMode != (uint16_t)WORK_MODE_DISCHARGE))
    {
        RunState.canCmd = CAN_CMD_DISCHARGE;
    }
    else if ((u16ModeBits == 4U) && (RunState.workMode != (uint16_t)WORK_MODE_CHARGE))
    {
        RunState.canCmd = CAN_CMD_CHARGE;
    }
    else
    {
        RunState.canCmd = CAN_CMD_NONE;
    }
}

/*==============================================================================
 * 发送组包
 *============================================================================*/

/**
 * 组本机 0x41 载荷（8 字节），交给 CAN 发出去。
 *   dat[0]    0x41
 *   dat[1]    状态字（见 CurShare_Status41）
 *   dat[2,3]  固定 1（历史系数槽，本工程不用）
 *   dat[4,5]  本机设定电流 ×100，高字节在前
 *   dat[6,7]  本机实测电流 ×100，高字节在前；充电向取反后再限到 ≥0
 * 地址没锁定（bCalIDCmd != ADDRcmd_end）或号越界就不发，返回 0。
 * 待机、禁放、禁充时照样广播，只是把 bit0 清 0，告诉对端“别把我算进去”。
 */
uint16_t CurShare_FillTx41(uint16_t *pu16Dat)
{
    uint16_t u16Raw;
    uint16_t st;
    float    f32Val;

    /* ★ 均流地址须与接收端的表下标范围一致。 */
    if ((pu16Dat == 0) || (uMdlAddMes.bCalIDCmd != ADDRcmd_end) ||
        (uMdlAddMes.uIndex > (uint16_t)recnum))
    {
        return 0U;
    }

    st = CurShare_Status41();
    pu16Dat[0] = 0x41U;
    pu16Dat[1] = st & 0xFFU;
    pu16Dat[2] = 1U;
    pu16Dat[3] = 1U;

    f32Val = CurShare_LocalIsetPos();
    u16Raw = (uint16_t)(f32Val * 100.0f);
    pu16Dat[4] = (u16Raw >> 8) & 0xFFU;
    pu16Dat[5] = u16Raw & 0xFFU;

    f32Val = stADC.BusCurr1.Filt.f32Filt100ms + stADC.BusCurr2.Filt.f32Filt100ms;
    f32Val = __fmax(((st & 0x06U) == 4U) ? -f32Val : f32Val, 0.0f);
    u16Raw = (uint16_t)(f32Val * 100.0f);
    pu16Dat[6] = (u16Raw >> 8) & 0xFFU;
    pu16Dat[7] = u16Raw & 0xFFU;

    return 1U;
}

/**
 * 组本机 0x42 载荷（8 字节），接口保留，当前未接入 CAN 调度。
 *   dat[0]    0x42
 *   dat[1]    bit0 固定 1（帧有效），再按方向或上 bit1 放电 / bit2 充电
 *   dat[2,3]  电池电压 ×100，高字节在前
 *   dat[4]    主机标志 RunState.isMaster
 *   dat[5]    并联台数 UartProto_GetPackSum()
 *   dat[6]    bit7 = 1 表示在跑（shutdown 允许 且 处于 RUN）
 *   dat[7]    0
 */
uint16_t CurShare_FillTx42(uint16_t *pu16Dat)
{
    uint16_t u16Raw;

    if ((pu16Dat == 0) || (uMdlAddMes.bCalIDCmd != ADDRcmd_end))
    {
        return 0U;
    }

    pu16Dat[0] = 0x42U;

    u16Raw = 1U;   /* bit0 固定 1（帧有效）；方向另或 */
    if (RunState.workMode == (uint16_t)WORK_MODE_DISCHARGE)
    {
        u16Raw |= 2U;
    }
    else if (RunState.workMode == (uint16_t)WORK_MODE_CHARGE)
    {
        u16Raw |= 4U;
    }
    pu16Dat[1] = u16Raw & 0xFFU;

    u16Raw = (uint16_t)(stADC.BatVolt.Filt.f32Filt10ms * 100.0f);
    pu16Dat[2] = (u16Raw >> 8) & 0xFFU;
    pu16Dat[3] = u16Raw & 0xFFU;

    pu16Dat[4] = RunState.isMaster & 0xFFU;
    pu16Dat[5] = UartProto_GetPackSum() & 0xFFU;
    pu16Dat[6] = ((SysCmd.bit.shutdown != 0U) && (RunState.state == SM_STATE_RUN)) ? 0x80U : 0U;
    pu16Dat[7] = 0U;

    return 1U;
}

/*==============================================================================
 * 周期任务
 *============================================================================*/

/**
 * 200ms 均流平均（令牌法）：只统计本窗口内收到过帧、同向、还愿意均流的对端。
 *
 * 【要算的三个量】
 *   ΣI     本方向所有有效对端的实测电流之和（A）
 *   ΣIset  这些对端的设定电流之和（对端能力的总和）
 *   iset   本机这一向的能力
 *
 * 【应分多少】
 *   fAverCur = min( lim , iset × (ΣI + |Ibus|) / (ΣIset + iset) )
 *   括号里是“每 1A 能力实际分到多少安”，乘自己的 iset 就是本机该出多少；
 *   |Ibus| 是本机实测，加进分子才有“我家也算分母”的自洽；
 *   最后和本向限流 lim 取小：份额再大也不能超过自己真能出的。
 *
 * 【误差】err = iRef − ibus，积分进 trim（单位 V），限幅 ±4V。
 *   放电 iRef 取正，充电取负，和母线电流口径一致。
 *
 * 【死机对端怎么退出】不收帧就不打票；销票后没人补票，下一窗自然不算它。
 */
static void CurShare_AverCal(void)
{
    uint16_t i;
    uint16_t want;   /* 2=放，4=充 */
    uint16_t need;   /* 在跑|同向 */
    uint16_t peerCount = 0U;
    float    sumI = 0.0f;
    float    sumSet = 0.0f;
    float    iset = CurShare_LocalIsetPos();
    float    ibus;
    float    lim;
    float    err;

    uMdlAddMes.fAverCur = 0.0f;

    if (RunState.workMode == WORK_MODE_DISCHARGE)
    {
        want = 2U;
        lim  = Ramp.iPos;
    }
    else
    {
        want = 4U;
        lim  = iset;  /* ★ 充电目标使用同一能力快照限幅 */
    }

    /* 同向且可均流的判断：对端 onoff 低 3 位必须等于 (方向 | 1)。
     * 例：放电 want=2 → need=3，要求 bit0=1（可参与）且 bit1=1（放电）。
     * 只比低 3 位，高位是别的信息，不参与判断。 */
    need = (uint16_t)(want | 1U);
    for (i = 0U; i <= (uint16_t)recnum; i++)
    {
        if (uMdlAddMes.MDADDRID[i] == 0U)
        {
            continue;
        }
        /* ★ 见票即销：本窗数据只用一次，下一窗须重新收帧；
         *   存活对端 81ms 内必然重新打票（含本机封波/换向期间），
         *   死机对端下一窗自动出局。 */
        uMdlAddMes.MDADDRID[i] = 0U;
        if ((i == uMdlAddMes.uIndex) ||
            ((uMdlAddMes.uRecMdl_onoff[i] & 0x07U) != need) ||
            (uMdlAddMes.uRecMdl_Curset[i] <= 0.0f))
        {
            continue;
        }
        peerCount++;  /* ★ 与均流加权共用同一组有效对端 */
        sumSet += uMdlAddMes.uRecMdl_Curset[i];
        sumI   += uMdlAddMes.uRecMdl_Cur[i];
    }

    if (CurShare_CanRun() == 0U)
    {
        if (CurShare_IsRunOnline() == 0U)
        {
            CurShare_ResetComp();
        }
        else
        {
            /* 仍在 RUN（如充电 Buck 能力暂退或方向暂封）：只清目标与台数，由 1ms 斜坡平滑退零 */
            CurShare.trim       = 0.0f;
            CurShare.workCount  = 0U;
            uMdlAddMes.fAverCur = 0.0f;
        }
        return;
    }

    /* ★ 本机可运行时先计入本机，再发布有效均流台数。 */
    CurShare.workCount = 1U;
    if ((uMdlAddMes.bCalIDCmd != ADDRcmd_end) ||
        (uMdlAddMes.uIndex > (uint16_t)recnum) ||
        (peerCount == 0U) || (iset <= 0.0f) || (lim <= 0.0f))
    {
        CurShare.trim = 0.0f;
        return;
    }
    CurShare.workCount += peerCount;

    /* ibus 有符号：放为正、充为负；Σ 与 fAverCur 仍用幅值 */
    ibus = stADC.BusCurr1.Filt.f32Filt100ms + stADC.BusCurr2.Filt.f32Filt100ms;
    {
        float ibusMag = (want == 2U) ? ibus : -ibus;
        float iRef;
//        float eAbs;
//        float ki;

        if (ibusMag < 0.0f)
        {
            ibusMag = 0.0f;
        }

        /* 【核心公式：按权重分账】
         *   fAverCur = min( lim , iset × (ΣI + |Ibus|) / (ΣIset + iset) )
         *   例：本机能力 10A、实测 5A；对端能力 10A、实测 5A
         *       → (5+5)/(10+10)×10 = 5A，两人各出一半，正好。
         *   例：本机能力 20A、实测 8A；对端能力 10A、实测 3A
         *       → (3+8)/(10+20)×20 = 7.33A，能力大的多分。
         *   例：算出来 12A 但本向限流只有 10A → 取 10A，宁少不多。 */
        uMdlAddMes.fAverCur = __fmin(__divf32(sumI + ibusMag, sumSet + iset) * iset, lim);

        /* 【误差怎么变成电压修正】
         *   iRef 是有符号的应分电流：放电为正、充电为负（跟母线电流口径一致）。
         *   err = iRef − ibus：我少出了（err>0）→ 抬高电压；我多出了 → 压低电压。
         *   trim += KI × err，KI = 0.08 V/A 每 200ms，是积分不是比例：
         *   只要误差一直在，就一拍一拍往上加，直到电压环把电流拉回来。
         *   限幅 ±4V：留一半裕度给下垂，不让两个环节同时顶到极限。
         * 下面注释掉的几行是“误差大时加大增益”的旧写法，现在等效 Ki 固定 0.08。 */
        iRef = (want == 2U) ? uMdlAddMes.fAverCur : -uMdlAddMes.fAverCur;
        err  = iRef - ibus;
//        eAbs = (err >= 0.0f) ? err : -err;
//        if (eAbs > CUR_SHARE_I_MAX)
//        {
//            eAbs = CUR_SHARE_I_MAX;
//        }
//        ki = CUR_SHARE_TRIM_KI + CUR_SHARE_TRIM_KI_BOOST * eAbs;
        CurShare.trim += CUR_SHARE_TRIM_KI * err;
        CurShare.trim  = __fmin(__fmax(CurShare.trim, -CUR_SHARE_TRIM_MAX_V),
                               CUR_SHARE_TRIM_MAX_V);
    }
}

/**
 * 50ms 入口：分频到 200ms 才算一次均流。
 * 为什么不是每 50ms 算：样本来自 81ms 一帧的 0x41，50ms 算一次等于
 * 拿同一帧算两遍，对端的一次测量被当成两次，平均就偏了。
 * 200ms 一窗，一帧最多被算一次。
 */
void CurShare_Task_50ms(void)
{
    static uint16_t s_div;

    s_div++;
    if (s_div < CUR_SHARE_AVER_DIV)
    {
        return;
    }
    s_div = 0U;
    CurShare_AverCal();
}

/**
 * 分段下垂：把电流换成“该压低多少伏”。记 a = |I|：
 *   a ≤ 10A：V = 0.20 × a
 *   a > 10A：V = 0.20×10 + 0.60×(a−10) = 2.0 + 0.60×(a−10)
 * 数值：0A→0V，5A→1.0V，10A→2.0V，15A→5.0V，20A→8.0V，再大封顶 8V。
 * 符号：跟着电流方向走，放正充负。
 */
static float CurShare_DroopFromI(float ibus)
{
    float iAbs = (ibus >= 0.0f) ? ibus : -ibus;
    float vAbs;

    if (iAbs <= CUR_SHARE_DROOP_I_BREAK)
    {
        vAbs = CUR_SHARE_DROOP_RD_LO * iAbs;
    }
    else
    {
        vAbs = CUR_SHARE_DROOP_RD_LO * CUR_SHARE_DROOP_I_BREAK +
               CUR_SHARE_DROOP_RD_HI * (iAbs - CUR_SHARE_DROOP_I_BREAK);
    }
    vAbs = CS_CLAMP(vAbs, 0.0f, CUR_SHARE_DROOP_MAX_V);
    return (ibus >= 0.0f) ? vAbs : -vAbs;
}

/**
 * 1ms：分别把下垂和积分补偿向各自目标推一步，再算本拍的电压补偿。
 * 下垂读两桥电流和 100Hz 陷波（ISR tick3 更新），每拍最多走 0.5V；
 * trimOut 每拍最多走 0.04V。最终补偿是 trimOut - droop。
 */
void CurShare_Update1ms(void)
{
    float ibus;
    float droopTgt = 0.0f;

    if (CurShare_IsRunOnline() == 0U)
    {
        CurShare_ResetComp();
        return;
    }

    if (CurShare_CanRun() == 0U)
    {
        /* RUN 内暂退（如 Buck 能力 < 0.7A 或方向暂封）：目标归零，走下方斜坡平滑退零，不清 workCount */
        CurShare.trim       = 0.0f;
        uMdlAddMes.fAverCur = 0.0f;
    }
    else
    {
        /* 两桥电流和已在 ISR tick3 挖掉 100Hz；直接用，不再经 1ms 低通拖动态 */
        ibus = stADC.f32BusCurrSumNotch;
        /* ★ 只在有同向工作对端时下垂，最后一台退出后按下垂斜率回零。 */
        if (CurShare.workCount > 1U)
        {
            droopTgt = CurShare_DroopFromI(ibus);
        }
    }

    CurShare.droop = CS_SLEW(CurShare.droop, droopTgt, CUR_SHARE_DROOP_STEP_V);
    CurShare.trimOut = CS_SLEW(CurShare.trimOut, CurShare.trim, CUR_SHARE_TRIM_STEP_V);
    CurShare.voltAdj = CurShare.trimOut - CurShare.droop;
}
