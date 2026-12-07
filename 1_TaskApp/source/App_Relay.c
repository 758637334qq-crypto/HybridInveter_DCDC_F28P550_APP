/**
 * ============================================================================
 * 文件名称: App_Relay.c
 * 模块功能: 5 路母线继电器互斥驱动、统一内部自检（粘连/拒动/短路）与预充串并联
 * ============================================================================
 */
#include "Includes.h"

volatile RelayCtx_t stRelay = { 0U };

/* ==========================================================================
 * 1. 基础动作辅助：判差、切步、报错退场、互斥吸合与开环试探启停
 * ========================================================================== */

/* 两路电压绝对差是否落在 30 V 收敛门槛以内 */
static inline Uint16 Relay_VdiffOk(float v1, float v2)
{
    return (fabsf(v1 - v2) < RELAY_V_DIFF_OK) ? 1U : 0U;
}

/* 读设定拓扑：runMode=0 并联，runMode=1 串联 */
static inline Uint16 Relay_SelectMode(void)
{
    return (CfgParam.SysCmd.bit.runMode != 0U)
         ? (Uint16)RELAY_MODE_SERIES : (Uint16)RELAY_MODE_PARALLEL;
}

/* 切入下一子步骤，同时清零本步计时与防抖计数 */
static void Relay_EnterStep(Uint16 u16Step)
{
    stRelay.step     = u16Step;
    stRelay.tick     = 0U;
    stRelay.stable   = 0U;
    stRelay.shortCnt = 0U;
}

/* 停掉双桥试探发波（OST + 软封波双兜底），试探字段全清 0 */
static void Relay_StopProbePwm(void)
{
    stRelay.probeEn       = 0U;
    stRelay.probeOcHit1   = 0U;
    stRelay.probeOcHit2   = 0U;
    stRelay.probeOcCnt1   = 0U;
    stRelay.probeOcCnt2   = 0U;
    stRelay.probeOcShort1 = 0U;
    stRelay.probeOcShort2 = 0U;
    stRelay.probeTargetV1 = 0.0f;
    stRelay.probeTargetV2 = 0.0f;
    stRelay.probeDuty     = 0.0f;
    DAB_PWM_OstStop();
    DAB_PWM_Stop();
}

/* 抓到异常：当拍封波、5 路继电器全断、记诊断码并置继电器故障位 */
static void Relay_Fail(Uint16 u16Err)
{
    Relay_StopProbePwm();
    AppGpio_PowerSafeOff();
    stRelay.err  = u16Err;
    stRelay.step = (Uint16)RLY_STEP_IDLE;
    Fault_SetRelay();
}

/* 串/并联互斥输出：合串联必断并联，合并联必断串联 */
static void Relay_SetTopo(Uint16 u16Ser, Uint16 u16ParP, Uint16 u16ParN)
{
    if (u16Ser != 0U)
    {
        AppGpio_K_parP_gpio33_Set(0U);
        AppGpio_K_parN_gpio60_Set(0U);
        AppGpio_K_ser_gpio11_Set(1U);
    }
    else
    {
        AppGpio_K_ser_gpio11_Set(0U);
        AppGpio_K_parP_gpio33_Set(u16ParP);
        AppGpio_K_parN_gpio60_Set(u16ParN);
    }
}

/* 解锁双桥同步开环试探 PWM；硬件跳闸未过直接 Fail，解锁成功进 B12 */
static void Relay_StartProbePwm(float f32Target1, float f32Target2)
{
    uint16_t intm;
    Uint16   u16HwOk;

    intm = __disable_interrupts();
    DAB_PWM_SetMode((Uint16)WORK_MODE_DISCHARGE);
    stRelay.probeOcHit1   = 0U;
    stRelay.probeOcHit2   = 0U;
    stRelay.probeOcCnt1   = 0U;
    stRelay.probeOcCnt2   = 0U;
    stRelay.probeOcShort1 = 0U;
    stRelay.probeOcShort2 = 0U;
    stRelay.probeDuty     = 0.0f;
    stRelay.probeTargetV1 = f32Target1;
    stRelay.probeTargetV2 = f32Target2;
    stRelay.probeEn       = 1U;

    u16HwOk = Fault_PreStartHwOk();
    if (u16HwOk != 0U)
    {
        DAB_PWM_Start();
        u16HwOk = Fault_PreStartHwOk();
    }
    __restore_interrupts(intm);

    if (u16HwOk == 0U)
    {
        /* 真实 CMPSS 故障位已由 Fault_PreStartHwOk 写入 stFault.slow，此处不叠报 BR1_SHORT */
        Relay_StopProbePwm();
        AppGpio_PowerSafeOff();
        stRelay.step = (Uint16)RLY_STEP_IDLE;
        return;
    }
    Relay_EnterStep((Uint16)RLY_STEP_B12_DUAL_PROBE);
}

/* ==========================================================================
 * 2. 公共子步骤引擎：进 B3、B3 三步共用检查、进 B4、双桥粘连定位
 * ========================================================================== */

/* 拍下当前母线快照，停试探后按模式合第一颗串/并联继电器并进 B3 */
static void Relay_EnterB3(float f32Vmbus, float f32Vbus1, float f32Vbus2)
{
    Relay_StopProbePwm();
    stRelay.vMbusSnap = f32Vmbus;
    stRelay.vBus1Snap = f32Vbus1;
    stRelay.vBus2Snap = f32Vbus2;
    if (stRelay.mode == (Uint16)RELAY_MODE_SERIES)
    {
        Relay_SetTopo(1U, 0U, 0U);
        Relay_EnterStep((Uint16)RLY_STEP_B3_SER_CLOSE);
    }
    else
    {
        Relay_SetTopo(0U, 1U, 0U);
        Relay_EnterStep((Uint16)RLY_STEP_B3_PARP_CLOSE);
    }
}

/* 压差未达并负均压门槛：只充矮桥到高桥；已够近才进 B3（与 3c 同一门槛，避免 100/80 差 20 V 被 30 V 放行） */
static void Relay_GoB3(float f32Vmbus, float f32Vbus1, float f32Vbus2)
{
    float f32Hi  = __fmax(f32Vbus1, f32Vbus2);
    float f32Thr = __fmax(RELAY_V_PARN_EQ, 0.04f * f32Hi);

    if (fabsf(f32Vbus1 - f32Vbus2) >= f32Thr)
    {
        Relay_StartProbePwm(f32Hi, f32Hi);
    }
    else
    {
        Relay_EnterB3(f32Vmbus, f32Vbus1, f32Vbus2);
    }
}

/* B3 三步共用：可选全程塌压监测（连续 2 拍 < 20 V 报码 10）+ 50 ms 贴合确认 + 200 ms 拒动超时。
 * 第一拍已见塌压：清 stable 并直接返回，禁止同拍把贴合数加满后去合闸；第二拍再报码 10。 */
static Uint16 Relay_StepB3Close(Uint16 u16ChkShort, Uint16 u16Match,
                                Uint16 u16OpenErr, float f32Vbus1Fast, float f32Vbus2Fast)
{
    if (u16ChkShort != 0U)
    {
        if (((stRelay.vBus1Snap >= RELAY_V_DIFF_TESTABLE) && (f32Vbus1Fast < RELAY_V_SHORT_LOW)) ||
            ((stRelay.vBus2Snap >= RELAY_V_DIFF_TESTABLE) && (f32Vbus2Fast < RELAY_V_SHORT_LOW)))
        {
            if (++stRelay.shortCnt >= 2U)
            {
                Relay_Fail((Uint16)RELAY_ERR_HIDDEN_SHORT);
                return 0U;
            }
            stRelay.stable = 0U;
            return 0U;
        }
        stRelay.shortCnt = 0U;
    }

    if (u16Match != 0U)
    {
        if (++stRelay.stable >= RELAY_T_B3_STABLE_N)
        {
            return 1U;
        }
    }
    else
    {
        stRelay.stable = 0U;
    }

    if (stRelay.tick >= RELAY_T_B3_CLOSE_MAX)
    {
        Relay_Fail(u16OpenErr);
    }
    return 0U;
}

/* 合 K_pre 进 B4：拍入口快照后合预充 */
static void Relay_EnterB4(float f32Vmbus)
{
    stRelay.vMbusSnap = f32Vmbus;
    AppGpio_K_pre_gpio26_Set(1U);
    Relay_EnterStep((Uint16)RLY_STEP_B4_PRE_PROBE);
}

/* B12 期间 VMBUS 跳升：只认 SER/PARP/PARN；不用 VPBUS 报入口（中途来电会误报，入口靠步骤 0） */
static Uint16 Relay_DualProbeVmbusErr(float f32VmbusFast, float f32Vbus1, float f32Vbus2)
{
    Uint16 u16Ser  = Relay_VdiffOk(f32VmbusFast, f32Vbus1 + f32Vbus2);
    Uint16 u16ParP = Relay_VdiffOk(f32VmbusFast, f32Vbus2);
    Uint16 u16ParN = Relay_VdiffOk(f32VmbusFast, f32Vbus1);

    if ((u16Ser + u16ParP + u16ParN) != 1U)
    {
        return (Uint16)RELAY_ERR_STATIC_STUCK;
    }
    if (u16Ser != 0U)
    {
        return (Uint16)RELAY_ERR_SER_STUCK;
    }
    return (u16ParP != 0U) ? (Uint16)RELAY_ERR_PARP_STUCK : (Uint16)RELAY_ERR_PARN_STUCK;
}

/* ==========================================================================
 * 3. 对外接口实现
 * ========================================================================== */

/* 停机或回 INIT 时复位子状态机与试探状态，保留 err 供上位机查原因 */
void Relay_Reset(void)
{
    stRelay.step          = (Uint16)RLY_STEP_IDLE;
    stRelay.tick          = 0U;
    stRelay.stable        = 0U;
    stRelay.shortCnt      = 0U;
    stRelay.probeEn       = 0U;
    stRelay.probeOcHit1   = 0U;
    stRelay.probeOcHit2   = 0U;
    stRelay.probeOcCnt1   = 0U;
    stRelay.probeOcCnt2   = 0U;
    stRelay.probeOcShort1 = 0U;
    stRelay.probeOcShort2 = 0U;
    stRelay.probeTargetV1 = 0.0f;
    stRelay.probeTargetV2 = 0.0f;
    stRelay.probeDuty     = 0.0f;
    stRelay.runErrCnt     = 0U;
}

/* 主动关机复归时清掉上次记录的细分诊断码 */
void Relay_ClearErr(void)
{
    stRelay.err = (Uint16)RELAY_ERR_NONE;
}

/* 关机 INIT：把设定 runMode 写进 stRelay.mode，故障门槛跟最新设定；运行态不调 */
void Relay_SyncMode(void)
{
    stRelay.mode = Relay_SelectMode();
}

/* 进 SM_STATE_RELAY 时启动自检：再锁存本趟拓扑，5 路全断进 400 ms 静置 */
void Relay_Start(void)
{
    Relay_Reset();
    AppGpio_PowerSafeOff();
    stRelay.mode = Relay_SelectMode();
    stRelay.err  = (Uint16)RELAY_ERR_NONE;
    Relay_EnterStep((Uint16)RLY_STEP_STATIC_CHK);
}

/* 2 ms 主步进：1=全部自检与吸合过关（可进 GPIO），0=进行中或已报错回 INIT */
Uint16 Relay_Step2ms(void)
{
    float f32Vpbus     = stADC.PcsBusVolt.Filt.f32Filt10ms;
    float f32Vmbus     = stADC.VmBusVolt.Filt.f32Filt10ms;
    float f32Vbus1     = stADC.BusVolt1.Filt.f32Filt10ms;
    float f32Vbus2     = stADC.BusVolt2.Filt.f32Filt10ms;
    float f32VpbusFast = stADC.PcsBusVolt.Filt.f32Filt1ms;
    float f32VmbusFast = stADC.VmBusVolt.Filt.f32Filt1ms;
    float f32Vbus1Fast = stADC.BusVolt1.Filt.f32Filt1ms;
    float f32Vbus2Fast = stADC.BusVolt2.Filt.f32Filt1ms;

    /* 生产开环测试旁路：直接按本趟锁存拓扑互斥吸合并放行 */
    if (SysCmd.bit.openTest != 0U)
    {
        AppGpio_K_pre_gpio26_Set(1U);
        AppGpio_K_main_gpio55_Set(1U);
        Relay_SetTopo(stRelay.mode, (Uint16)(1U - stRelay.mode), (Uint16)(1U - stRelay.mode));
        stRelay.step = (Uint16)RLY_STEP_DONE;
        return 1U;
    }

    stRelay.tick++;

    switch ((RelayStep_e)stRelay.step)
    {
        /* 步骤 0：5 路全断静置 400 ms，抓静态粘连（外部有电时同步抓 K_pre/K_main） */
        case RLY_STEP_STATIC_CHK:
        {
            if (stRelay.tick < RELAY_T_STATIC_WAIT)
            {
                return 0U;
            }
            if (f32Vmbus > RELAY_V_ZERO)
            {
                if (++stRelay.stable >= RELAY_T_STABLE_N)
                {
                    Relay_Fail((Uint16)RELAY_ERR_STATIC_STUCK);
                }
                return 0U;
            }
            stRelay.stable = 0U;
            /* 内部余电 / 并联外部超限由故障模块 FAULT_BIT_MODE_OV 拦，这里不管 */
            stRelay.vMbusZeroSnap = f32Vmbus;
            AppGpio_DrvEnSet(1U);
            Relay_EnterStep((Uint16)RLY_STEP_B_DRV_WAIT);
            return 0U;
        }

        /* 步骤 1：等驱动 4 ms；已到 140/120 走 GoB3（内部会均压），否则双桥建压 */
        case RLY_STEP_B_DRV_WAIT:
        {
            if (stRelay.tick >= RELAY_T_DRV_WAIT)
            {
                float f32T1 = RELAY_V_B1_TARGET;
                float f32T2 = RELAY_V_B1_TARGET - RELAY_V_B1_B2_GAP;

                if ((f32Vbus1 > f32T1) && (f32Vbus2 > f32T2))
                {
                    Relay_GoB3(f32Vmbus, f32Vbus1, f32Vbus2);
                }
                else
                {
                    Relay_StartProbePwm(f32T1, f32T2);
                }
            }
            return 0U;
        }

        /* 步骤 2：双桥同步建压（140 V / 120 V），查桥短路与串/并粘连，到位一起停波进 B3 */
        case RLY_STEP_B12_DUAL_PROBE:
        {
            Uint16 u16Br1Done = (f32Vbus1 >= (stRelay.probeTargetV1 - 5.0f)) ? 1U : 0U;
            Uint16 u16Br2Done = (f32Vbus2 >= (stRelay.probeTargetV2 - 5.0f)) ? 1U : 0U;
            Uint16 u16VmbusUp = ((f32VmbusFast > RELAY_V_ZERO) &&
                                 ((f32VmbusFast - stRelay.vMbusZeroSnap) >= RELAY_V_SNAP_JUMP))
                              ? 1U : 0U;

            /* 2ms 原子读清锁存：电压已恢复则丢弃，避免旧顶流与后来低压跨时刻拼成一次故障 */
            {
                uint16_t intm;
                Uint16   u16Short1;
                Uint16   u16Short2;

                intm = __disable_interrupts();
                u16Short1 = stRelay.probeOcShort1;
                u16Short2 = stRelay.probeOcShort2;
                stRelay.probeOcShort1 = 0U;
                stRelay.probeOcShort2 = 0U;
                __restore_interrupts(intm);

                if ((u16Short1 != 0U) && (f32Vbus1Fast < RELAY_V_SHORT_LOW))
                {
                    Relay_Fail((Uint16)RELAY_ERR_BR1_SHORT);
                    return 0U;
                }
                if ((u16Short2 != 0U) && (f32Vbus2Fast < RELAY_V_SHORT_LOW))
                {
                    Relay_Fail((Uint16)RELAY_ERR_BR2_SHORT);
                    return 0U;
                }
            }

            if (u16VmbusUp != 0U)
            {
                if (++stRelay.stable >= RELAY_T_B12_STUCK_N)
                {
                    Relay_Fail(Relay_DualProbeVmbusErr(f32VmbusFast, f32Vbus1, f32Vbus2));
                }
                return 0U;
            }
            stRelay.stable = 0U;

            if ((u16Br1Done != 0U) && (u16Br2Done != 0U))
            {
                Relay_GoB3(f32Vmbus, f32Vbus1, f32Vbus2);
                return 0U;
            }
            if (stRelay.tick >= RELAY_T_PROBE_MAX)
            {
                Relay_Fail((u16Br1Done == 0U) ? (Uint16)RELAY_ERR_BR1_TIMEOUT
                                              : (Uint16)RELAY_ERR_BR2_TIMEOUT);
            }
            return 0U;
        }

        /* 步骤 3a：串联合 K_ser，VMBUS 贴 V1+V2 稳 50 ms 后合 K_pre 进 B4 */
        case RLY_STEP_B3_SER_CLOSE:
        {
            if (Relay_StepB3Close(1U, Relay_VdiffOk(f32Vmbus, f32Vbus1 + f32Vbus2),
                                  (Uint16)RELAY_ERR_SER_OPEN, f32Vbus1Fast, f32Vbus2Fast) != 0U)
            {
                Relay_EnterB4(f32Vmbus);
            }
            return 0U;
        }

        /* 步骤 3b：并联先合 K_parP，VMBUS 贴 V2 稳 50 ms；通过后合 K_parN */
        case RLY_STEP_B3_PARP_CLOSE:
        {
            if (Relay_StepB3Close(1U, Relay_VdiffOk(f32Vmbus, f32Vbus2),
                                  (Uint16)RELAY_ERR_PARP_OPEN, f32Vbus1Fast, f32Vbus2Fast) != 0U)
            {
                AppGpio_K_parN_gpio60_Set(1U);
                Relay_EnterStep((Uint16)RLY_STEP_B3_PARN_CLOSE);
            }
            return 0U;
        }

        /* 步骤 3c：并联再合 K_parN，两桥与 VMBUS 拉平 < max(10 V, 4%×V1) 稳 50 ms 后进 B4（不查塌压） */
        case RLY_STEP_B3_PARN_CLOSE:
        {
            float  f32EqThr = __fmax(RELAY_V_PARN_EQ, 0.04f * f32Vbus1);
            Uint16 u16Eq    = ((fabsf(f32Vbus1 - f32Vbus2) < f32EqThr) &&
                               (fabsf(f32Vmbus - f32Vbus1) < f32EqThr)) ? 1U : 0U;
            if (Relay_StepB3Close(0U, u16Eq,
                                  (Uint16)RELAY_ERR_PARN_OPEN, f32Vbus1Fast, f32Vbus2Fast) != 0U)
            {
                Relay_EnterB4(f32Vmbus);
            }
            return 0U;
        }

        /* 步骤 4：合 K_pre 双向拉平内外母线（兼容外部 0 V、400/800 V 及中途掉电） */
        case RLY_STEP_B4_PRE_PROBE:
        {
            /* 快异常（1 ms 滤波）：VMBUS 相对入口跌 >=25 V 且 VPBUS <3 V。
             * 只否决合主继、清 stable，保持 K_pre 限流；不凭累计跌落报码 14（宁漏勿误）。 */
            Uint16 u16FastBad = (((stRelay.vMbusSnap - f32VmbusFast) >= RELAY_V_EXT_DROP) &&
                                 (f32VpbusFast < RELAY_V_EXT_ALIVE)) ? 1U : 0U;

            if (u16FastBad == 0U)
            {
                /* 正常拉平过关：VPBUS >= 5 V 且内外差 < 15 V 连续 20 ms（10 ms 滤波） */
                if ((f32Vpbus >= RELAY_V_EXT_PASS) &&
                    (fabsf(f32Vpbus - f32Vmbus) < RELAY_V_EXT_EQ))
                {
                    if (++stRelay.stable >= RELAY_T_STABLE_N)
                    {
                        AppGpio_K_main_gpio55_Set(1U);
                        Relay_EnterStep((Uint16)RLY_STEP_MAIN_CLOSE);
                    }
                    return 0U;
                }
            }
            stRelay.stable = 0U;

            /* 窗满：VPBUS 已起压则续窗；仍不过统一报预充超时 2（含快异常一直否决合闸的情况） */
            if (stRelay.tick >= RELAY_T_B4_PRE_PROBE)
            {
                if ((f32Vpbus >= RELAY_V_EXT_ALIVE) &&
                    (stRelay.tick < (RELAY_T_B4_PRE_PROBE + RELAY_T_B4_EXTEND)))
                {
                    return 0U;
                }
                Relay_Fail((Uint16)RELAY_ERR_PRE_TIMEOUT);
            }
            return 0U;
        }

        /* 步骤 5：合 K_main 等 40 ms 吸稳后断 K_pre */
        case RLY_STEP_MAIN_CLOSE:
        {
            if (stRelay.tick >= RELAY_T_MAIN_ON)
            {
                AppGpio_K_pre_gpio26_Set(0U);
                Relay_EnterStep((Uint16)RLY_STEP_PRE_OPEN_CHK);
            }
            return 0U;
        }

        /* 步骤 6：断 K_pre 观察 80 ms，压差 >= 30 V 连续 20 ms 报 K_main 拒动 */
        case RLY_STEP_PRE_OPEN_CHK:
        {
            if (!Relay_VdiffOk(f32Vpbus, f32Vmbus))
            {
                if (++stRelay.stable >= RELAY_T_STABLE_N)
                {
                    Relay_Fail((Uint16)RELAY_ERR_MAIN_OPEN);
                }
                return 0U;
            }
            stRelay.stable = 0U;
            if (stRelay.tick >= RELAY_T_PRE_OPEN_CHK)
            {
                stRelay.step = (Uint16)RLY_STEP_DONE;
                return 1U;
            }
            return 0U;
        }

        case RLY_STEP_DONE:
            return 1U;

        default:
            Relay_Fail((Uint16)RELAY_ERR_PRE_TIMEOUT);
            return 0U;
    }
}

/* 运行期轻载兜底实现保留：母线电流 >= 2 A 且压差 >= 30 V 连续 50 ms 报拒动。
 * 状态机当前不调用——运行中不会出现继电器断路。 */
void Relay_RunCheck2ms(void)
{
    float  f32Ibus;
    float  f32Vpbus;
    float  f32Vmbus;
    float  f32Vbus1;
    float  f32Vbus2;
    Uint16 u16Err = (Uint16)RELAY_ERR_NONE;

    if (SysCmd.bit.openTest != 0U)
    {
        stRelay.runErrCnt = 0U;
        return;
    }

    f32Ibus = (stRelay.mode == (Uint16)RELAY_MODE_SERIES)
            ? fabsf(stADC.BusCurr1.Filt.f32Filt10ms)
            : fabsf(stADC.BusCurr1.Filt.f32Filt10ms + stADC.BusCurr2.Filt.f32Filt10ms);
    if (f32Ibus < RELAY_MAIN_CHK_CURR_A)
    {
        stRelay.runErrCnt = 0U;
        return;
    }

    f32Vpbus = stADC.PcsBusVolt.Filt.f32Filt10ms;
    f32Vmbus = stADC.VmBusVolt.Filt.f32Filt10ms;
    f32Vbus1 = stADC.BusVolt1.Filt.f32Filt10ms;
    f32Vbus2 = stADC.BusVolt2.Filt.f32Filt10ms;

    if (!Relay_VdiffOk(f32Vpbus, f32Vmbus))
    {
        u16Err = (Uint16)RELAY_ERR_MAIN_OPEN;
    }
    else if (stRelay.mode == (Uint16)RELAY_MODE_SERIES)
    {
        if (!Relay_VdiffOk(f32Vbus1 + f32Vbus2, f32Vpbus))
        {
            u16Err = (Uint16)RELAY_ERR_SER_OPEN;
        }
    }
    else if (!Relay_VdiffOk(f32Vbus2, f32Vpbus))
    {
        u16Err = (Uint16)RELAY_ERR_PARP_OPEN;
    }
    else if (!Relay_VdiffOk(f32Vbus1, f32Vpbus))
    {
        u16Err = (Uint16)RELAY_ERR_PARN_OPEN;
    }

    if (u16Err != (Uint16)RELAY_ERR_NONE)
    {
        if (++stRelay.runErrCnt >= RELAY_T_MAIN_RUN_FAIL_N)
        {
            Relay_Fail(u16Err);
        }
    }
    else
    {
        stRelay.runErrCnt = 0U;
    }
}

/* 1 ms 双桥试探：统计连续顶流毫秒数（设定>40 V 且低压<20 V）+ 占空比软爬 */
void Relay_ProbeDuty1ms(void)
{
    uint16_t intm;
    Uint16   u16Need1;
    Uint16   u16Need2;
    Uint16   u16Hit1;
    Uint16   u16Hit2;
    Uint16   u16VsetOk;

    if (stRelay.probeEn == 0U)
    {
        return;
    }

    intm = __disable_interrupts();
    u16Hit1 = stRelay.probeOcHit1;
    u16Hit2 = stRelay.probeOcHit2;
    stRelay.probeOcHit1 = 0U;
    stRelay.probeOcHit2 = 0U;
    __restore_interrupts(intm);

    u16VsetOk = ((DAB_TURNS_RATIO * stADC.BatVolt.f32IsrResult * stRelay.probeDuty)
                 > RELAY_V_PROBE_SET_STEP) ? 1U : 0U;

    if ((u16VsetOk != 0U) && (u16Hit1 != 0U) &&
        (stADC.BusVolt1.Filt.f32Filt1ms < RELAY_V_SHORT_LOW))
    {
        if (stRelay.probeOcCnt1 < 0xFFFFU)
        {
            stRelay.probeOcCnt1++;
        }
        if (stRelay.probeOcCnt1 >= RELAY_N_PROBE_SHORT_OC)
        {
            stRelay.probeOcShort1 = 1U; /* 锁存给 2ms；cnt 随后被清也不丢 */
        }
    }
    else
    {
        stRelay.probeOcCnt1 = 0U;
    }

    if ((u16VsetOk != 0U) && (u16Hit2 != 0U) &&
        (stADC.BusVolt2.Filt.f32Filt1ms < RELAY_V_SHORT_LOW))
    {
        if (stRelay.probeOcCnt2 < 0xFFFFU)
        {
            stRelay.probeOcCnt2++;
        }
        if (stRelay.probeOcCnt2 >= RELAY_N_PROBE_SHORT_OC)
        {
            stRelay.probeOcShort2 = 1U;
        }
    }
    else
    {
        stRelay.probeOcCnt2 = 0U;
    }

    u16Need1 = (stADC.BusVolt1.f32IsrResult < stRelay.probeTargetV1) ? 1U : 0U;
    u16Need2 = (stADC.BusVolt2.f32IsrResult < stRelay.probeTargetV2) ? 1U : 0U;

    if ((u16Need1 == 0U) && (u16Need2 == 0U))
    {
        return;
    }
    if (((u16Need1 != 0U) && (fabsf(stADC.BusCurr1.f32IsrResult) > RELAY_PROBE_CURR_MAX_A)) ||
        ((u16Need2 != 0U) && (fabsf(stADC.BusCurr2.f32IsrResult) > RELAY_PROBE_CURR_MAX_A)))
    {
        return;
    }

    {
        /* 100us 已预算 f32DisInvE=1/(n·Vbat)；上限 = max(两桥目标)×InvE */
        float f32DutyMax = __fmax(stRelay.probeTargetV1, stRelay.probeTargetV2)
                         * g_stDabIsrState.f32DisInvE + 0.05f;//防止公式有问题达不到设定值

        if (stRelay.probeDuty < f32DutyMax)
        {
            stRelay.probeDuty = __fmin(stRelay.probeDuty + RELAY_PROBE_DUTY_STEP,
                                       f32DutyMax);
        }
    }
}
