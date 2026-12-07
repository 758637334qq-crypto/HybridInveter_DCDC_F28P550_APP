/**
 * ============================================================================
 * 文件名称: App_Fault.h
 * 模块功能: DAB 故障统一（FaultDetect 角色：只置/清故障字）
 *
 *   §1 阈值与拍数  §2 位号与掩码  §3 故障字  §4 对外接口
 *   去抖/锁定计数组类型与 stFaultCnt 仅在 App_Fault.c（CCS 观察该 .c 符号）
 * ============================================================================
 */
#ifndef APP_FAULT_H
#define APP_FAULT_H

/* ==========================================================================
 * §1 阈值与拍数
 * ========================================================================== */

/* ---- 慢保护阈值（5ms 判据，单位 V / A / W；*_REC 为迟滞恢复阈值）---- */
#define FAULT_VBUS_OV_PAR          (500.0f)    /* 并联拓扑母线慢过压触发（单相机） [V] */
#define FAULT_VBUS_OV_SER          (850.0f)    /* 串联拓扑母线慢过压触发（三相机） [V] */
#define FAULT_VBUS_OV_HYST         (40.0f)     /* 母线慢过压迟滞（并 460 V / 串 810 V 恢复） [V] */
/* 跟 stRelay.mode：INIT 已跟 runMode 同步，进 RELAY 后锁本趟，不跟运行中串口晃。 */
#define FAULT_VBUS_OV_THR()        ((stRelay.mode == (Uint16)RELAY_MODE_SERIES) ? FAULT_VBUS_OV_SER : FAULT_VBUS_OV_PAR)
#define FAULT_VBUS_OV_REC_THR()    (FAULT_VBUS_OV_THR() - FAULT_VBUS_OV_HYST)
#define FAULT_VBUS_UV              (350.0f)    /* 母线欠压触发：VM < 阈值 */
#define FAULT_VBUS_SHORT           (35.0f)     /* 短路判据：母线电压跌落门限 */
#define FAULT_VBUS_SHORT_RAMP_MIN  (80.0f)     /* 斜坡电压给定超过此值才判母线短路 */
#define FAULT_IBUS_OV_PAR          (30.0f)     /* 并联过流：V 低电流大，比 |I1+I2| [A] */
#define FAULT_IBUS_OV_SER          (15.0f)     /* 串联过流：V 高电流小，比两桥 |I| 平均 [A] */
#define FAULT_IBUS_OV_HYST         (5.0f)      /* 母线过流恢复迟滞 [A] */
#define FAULT_IBUS_OV_THR()        ((stRelay.mode == (Uint16)RELAY_MODE_SERIES) ? FAULT_IBUS_OV_SER : FAULT_IBUS_OV_PAR)
#define FAULT_IBUS_OV_REC_THR()    (FAULT_IBUS_OV_THR() - FAULT_IBUS_OV_HYST)
#define FAULT_POWER_OV             (8800.0f)   /* 母线功率过限触发（滤波功率，W）；控制侧限 8200W，留裕量 */
#define FAULT_POWER_REC            (8000.0f)   /* 母线功率过限恢复（低于限功率，便于限流后清故障） */
#define FAULT_I_SHORT_LO           (1.0f)      /* 短路动态阈值钳位下限：lim = |Iref|-2，见 Fault_Short */
#define FAULT_I_SHORT_HI           (4.0f)      /* 短路动态阈值钳位上限 */
#define FAULT_I_STUCK              (1.0f)      /* 关断电流异常门限：停机后 100ms 滤波电流 */

/* ---- 快保护阈值（Fault_FastProtect 在 ISR 中判据，通道 0/1 共用）---- */
#define FAULT_FAST_OV_PAR          (530.0f)    /* 并联拓扑母线快过压触发 [V] */
#define FAULT_FAST_OV_SER          (880.0f)    /* 串联拓扑母线快过压触发 [V] */
#define FAULT_FAST_OV_HYST         (20.0f)     /* 快过压迟滞（并 510 V / 串 860 V 恢复） [V] */
#define FAULT_FAST_OV_THR()        ((stRelay.mode == (Uint16)RELAY_MODE_SERIES) ? FAULT_FAST_OV_SER : FAULT_FAST_OV_PAR)
#define FAULT_FAST_OV_REC_THR()    (FAULT_FAST_OV_THR() - FAULT_FAST_OV_HYST)
#define FAULT_CH_OC                (28.0f)               /* 单通道过流触发：|I| > 阈值 */
#define FAULT_CH_OC_REC            (FAULT_CH_OC - 5.0f)  /* 单通道过流恢复（迟滞 5A） */
#define FAULT_CH_IMB_A             (2.0f)                /* 不平衡判据：电流绝对下限 */
#define FAULT_CH_IMB_RATIO         (0.30f)               /* 不平衡判据：|I0-I1| 相对 |I0+I1| 的比例 */

/* ---- CMPSS 分路恢复条件（各路独立连续 FAULT_N_CMPSS_REC 拍，见 Fault_CmpssRecTick）---- */
#define FAULT_CMPSS_V_REC_PAR      (400.0f)    /* 并联拓扑 CMPSS1 过压跳闸恢复：VM < 400 V */
#define FAULT_CMPSS_V_REC_SER      (750.0f)    /* 串联拓扑 CMPSS1 过压跳闸恢复：VM < 750 V */
#define FAULT_CMPSS_V_REC_THR()    ((stRelay.mode == (Uint16)RELAY_MODE_SERIES) ? FAULT_CMPSS_V_REC_SER : FAULT_CMPSS_V_REC_PAR)
#define FAULT_CMPSS_I_REC          (20.0f)     /* 通道过流跳闸恢复：|I| < 20A */

/* ---- 慢保护去抖拍数（1 拍 = 5ms；带 _REC 的为恢复拍数）---- */
#define FAULT_N_VBUS_OV            (200U)     /* 过压触发 200 拍 = 1s */
#define FAULT_N_VBUS_OV_REC        (2000U)    /* 过压恢复 2000 拍 = 10s */
#define FAULT_N_VBUS_UV            (3000U)    /* 欠压触发 3000 拍 = 15s（须实际发波中） */
#define FAULT_N_VBUS_UV_REC        (3000U)    /* 欠压恢复 3000 拍 = 15s（无其它故障时无条件计时，无电压回差） */
#define FAULT_N_IBUS_OV            (10U)      /* 过流触发 10 拍 = 50ms */
#define FAULT_N_IBUS_REC           (2000U)    /* 过流恢复 2000 拍 = 10s */
#define FAULT_N_POWER              (20U)      /* 功率过限触发 20 拍 = 100ms */
#define FAULT_N_POWER_REC          (2000U)    /* 功率过限恢复 2000 拍 = 10s */
#define FAULT_N_SHORT              (40U)      /* 闭环短路触发 40 拍 = 200ms */
#define FAULT_N_SHORT_REC          (1000U)    /* 短路恢复 1000 拍 = 5s（与下方 30s 锁定窗口设计一致） */
#define FAULT_N_STUCK              (2000U)    /* 关断电流异常确认 2000 拍 = 10s（置位后不自动恢复） */
#define FAULT_N_CMPSS_REC          (2000U)    /* CMPSS 单路恢复 2000 拍 = 10s */
#define FAULT_SCI_TIMEOUT_N        (2000U)    /* SCI 掉线门限：有效 0x00 命令空闲 >= 10s（2000×5ms） */
#define FAULT_N_SCI                (1U)       /* SCI 故障触发 1 拍（当拍即触发） */
#define FAULT_N_SCI_REC            (2U)       /* SCI 故障恢复 2 拍 = 10ms */

#define FAULT_N_LOCK_HIT           (3U)       /* 短路锁定门限：30s 窗口内第 3 次上升沿 → alm.lock */
/* 短路重试锁定窗口：6000 拍 × 5ms = 30 秒。必须明显大于"恢复延时
 * (FAULT_FAST_REC_N=1000) + 重启时间"，否则同一窗口内凑不满 3 次上升沿，
 * 锁定永不生效；30 秒允许约 3 次"5s 恢复 + 重启"循环后锁定。 */
#define FAULT_N_SHORT_LOCK_WIN     (6000U)
#define FAULT_N_CMPSS_LOCK_HIT     (5U)       /* CMPSS 过流锁定：5min 窗口内第 5 次整组上升沿 */
#define FAULT_N_CMPSS_LOCK_WIN     (60000U)   /* CMPSS 锁定窗口：60000 拍 × 5ms = 5 分钟 */
/* 两个锁定窗口须可被 16 位窗口计数容纳（RetryLock_t.win 为 Uint16，见 App_Fault.c） */
typedef char RetryWinCheck_t[((FAULT_N_SHORT_LOCK_WIN <= 65535U) &&
                              (FAULT_N_CMPSS_LOCK_WIN <= 65535U)) ? 1 : -1];

/* ---- 软起超时门限（计时在 SM_SoftStartTick5ms；满则 Fault_SetSoftTo）---- */
#define FAULT_N_SOFT_TO            (10000U)   /* 本态连续 10000×5ms=50s（EnterState 清 tick）；armed 至首次 RUN */

#define FAULT_BAT_UV_V             (18.0f)    /* 电池欠压门槛 */
#define FAULT_BAT_UV_REC_V         (21.0f)    /* 欠压恢复：须高于门槛，留回差 */
#define FAULT_N_BAT_UV             (4U)       /* 4 拍 = 20ms */
#define FAULT_N_BAT_UV_REC         (1000U)    /* 1000 拍，约 5s */
#define FAULT_N_MODE_OV            (4U)       /* 模式电压保护触发 4 拍 = 20ms */
#define FAULT_N_MODE_OV_REC        (400U)     /* 模式电压保护恢复 400 拍 = 2s */
#define FAULT_V_PAR_VBAL           (10.0f)    /* 并联母线不平衡压差门槛（固定 10 V） [V] */
#define FAULT_N_PAR_VBAL           (4U)       /* 并联母线不平衡触发 4 拍 = 20ms */
#define FAULT_N_PAR_VBAL_REC       (4U)       /* 并联母线不平衡恢复 4 拍 = 20ms（max<140 或压差≤10 才清） */
/* 闭环查 K_main 拒动：|VPBUS − VMBUS|≥30 V 连续 50 ms；只在 RAMP_CLOSE/RUN 判。
 * 命中后置 alm.relay + stRelay.err=9，仅 clearfaultcmd 清。 */
#define FAULT_V_MAIN_OPEN          (30.0f)    /* |VPBUS − VMBUS| 超此值才够得上拒动 [V] */
#define FAULT_N_MAIN_OPEN          (10U)      /* 10 拍 × 5ms = 50ms */

/* ---- 快保护拍数（Fault_FastProtect 在 ISR 中调用，1 拍 = ISR 周期；
 *      FAST_REC_N 例外：用于 5ms 恢复任务）---- */
#define FAULT_FAST_OV_N            (3U)       /* 快过压确认 3 拍 */
#define FAULT_FAST_OC_N            (3U)       /* 通道过流确认 3 拍 */
#define FAULT_FAST_IMB_N           (300U)     /* 不平衡确认 300 拍（远宽于 OV/OC，防瞬态误锁） */
#define FAULT_FAST_REC_N           (1000U)    /* 快保护恢复延时 1000 拍 × 5ms = 5s */

/* 开环测试统一读运行侧镜像 SysCmd.bit.openTest（与状态机、ISR 同源）；
 * 运行请求 FAULT_RUN_REQ 仍与 SM_SyncSysCmd 合成的 shutdown = onoffcmd || openTest 对齐 */
#define FAULT_OPEN_TEST()          (SysCmd.bit.openTest != 0U)
#define FAULT_RUN_REQ()            ((CfgParam.SysCmd.bit.onoffcmd != 0U) || FAULT_OPEN_TEST())

/* ==========================================================================
 * §2 位号（协议位序）与掩码
 * ========================================================================== */

typedef enum
{
    FAULT_BIT_POWER_OV = 0,      /* bit0  母线功率过限（慢保护） */
    FAULT_BIT_VBUS_OV,           /* bit1  母线过压（慢保护） */
    FAULT_BIT_IBUS_OV,           /* bit2  母线过流（慢保护） */
    FAULT_BIT_VBUS_UN,           /* bit3  母线欠压 */
    FAULT_BIT_RSVD4,             /* bit4  保留（原继电器异常已迁到 alm ALM_BIT_RELAY_HARD） */
    FAULT_BIT_SCI,               /* bit5  SCI 通讯超时 */
    FAULT_BIT_SHORT,             /* bit6  母线短路（动态阈值 + 电压跌落） */
    FAULT_BIT_CMPSS_VBUS_OVP,    /* bit7  CMPSS 硬件跳闸：母线过压 */
    FAULT_BIT_CMPSS_IDD1_OCP,    /* bit8  CMPSS 硬件跳闸：通道 0 过流（正/负向共用） */
    FAULT_BIT_CMPSS_IDD2_OCP,    /* bit9  CMPSS 硬件跳闸：通道 1 过流（正/负向共用） */
    FAULT_BIT_SOFT_TO,           /* bit10 软起超时（本态连续 50s 未收敛；对齐 Anker uPre_Tim_ov） */
    FAULT_BIT_BAT_UV,            /* bit11 电池欠压 */
    FAULT_BIT_MODE_OV,           /* bit12 模式电压保护（按串/并门槛判内部余电或并联外部超限） */
    FAULT_BIT_PAR_VBAL           /* bit13 并联母线不平衡：INIT 或 RELAY.STATIC_CHK 且 max>140 且 |差|>10；max<140 或 |差|≤10 自清 */
} FaultBit_e;

typedef enum
{
    FAST_BIT_VOUT_OV = 0,        /* bit0  输出母线过压（ISR 软件快保护，与 CMPSS 互补） */
    FAST_BIT_I1_OV,              /* bit1  通道 0 过流 */
    FAST_BIT_I2_OV,              /* bit2  通道 1 过流 */
    FAST_BIT_IBALANCE,           /* bit3  两通道电流不平衡 */
    FAST_BIT_COUNT               /* 快保护位总数（恢复计数数组长度） */
} FastFaultBit_e;

typedef enum
{
    ALM_BIT_LOCK = 0,            /* bit0  重复短路锁定：30s 窗口 3 次短路保护 */
    ALM_BIT_HARDALM,             /* bit1  CMPSS 重复过流锁定：5min 窗口 5 次 */
    ALM_BIT_OFF_CURR,            /* bit2  关断电流异常：停机请求后仍有电流（不自动恢复） */
    ALM_BIT_CMPSS_REC_FAIL,      /* bit3  满 10s 后 CMPSS 恢复复核未通过，锁存停机 */
    ALM_BIT_RELAY_HARD,          /* bit4  继电器硬件故障：粘连/拒动（仅主动 clearfaultcmd 清） */
    ALM_BIT_PROBE_TO             /* bit5  开环建压超时：B12 窗内未建满（虚接/驱动/源；仅 clearfaultcmd 清） */
} FaultAlmBit_e;

#define FAULT_MASK(bit)            ((Uint32)1UL << (bit))
#define FAULT_MASK16(bit)          ((Uint16)(1U << (bit)))

#define FAST_MASK_VOUT_OV          FAULT_MASK16(FAST_BIT_VOUT_OV)
#define FAST_MASK_I1_OV            FAULT_MASK16(FAST_BIT_I1_OV)
#define FAST_MASK_I2_OV            FAULT_MASK16(FAST_BIT_I2_OV)
#define FAST_MASK_IBALANCE         FAULT_MASK16(FAST_BIT_IBALANCE)

#define ALM_MASK_LOCK              FAULT_MASK16(ALM_BIT_LOCK)
#define ALM_MASK_HARDALM           FAULT_MASK16(ALM_BIT_HARDALM)
#define ALM_MASK_OFF_CURR          FAULT_MASK16(ALM_BIT_OFF_CURR)
#define ALM_MASK_CMPSS_REC_FAIL    FAULT_MASK16(ALM_BIT_CMPSS_REC_FAIL)
#define ALM_MASK_RELAY_HARD        FAULT_MASK16(ALM_BIT_RELAY_HARD)
#define ALM_MASK_PROBE_TO          FAULT_MASK16(ALM_BIT_PROBE_TO)

#define CMPSS_OCP_MASK             (FAULT_MASK(FAULT_BIT_CMPSS_IDD1_OCP) | \
                                    FAULT_MASK(FAULT_BIT_CMPSS_IDD2_OCP))

/* ==========================================================================
 * §3 故障数据（仅整数字）
 * ========================================================================== */

typedef struct
{
    Uint32 slow;   /* 慢保护 32 位 */
    Uint16 fast;   /* 快保护 16 位 */
    Uint16 alm;    /* 任一锁定告警置位都禁止起机 */
} FaultData_t;

extern volatile FaultData_t stFault;

#define FAULT_ANY()   ((stFault.slow != 0UL) || (stFault.fast != 0U) || \
                       (stFault.alm != 0U))

/* ==========================================================================
 * §4 对外接口
 * ========================================================================== */

void Fault_Init(void);
void Fault_Detect5ms(void);
void Fault_SetShort(void);       /* 置 FAULT_BIT_SHORT（slow） */
void Fault_SetSoftTo(void);      /* 置 FAULT_BIT_SOFT_TO（slow） */
void Fault_ClearSoftTo(void);
void Alarm_SetRelay(void);       /* 置 ALM_BIT_RELAY_HARD */
void Alarm_ClearRelay(void);
void Alarm_SetProbeTo(void);     /* 置 ALM_BIT_PROBE_TO */
Uint16 Fault_PreStartHwOk(void);
void Fault_FastProtect(float f32BusCurr0, float f32BusCurr1, float f32Vbus);

#endif /* APP_FAULT_H */
