/**
 * ============================================================================
 * 文件名称: App_Relay.h
 * 模块功能: 5 路母线继电器互斥控制、开机统一内部自检（粘连/拒动/短路）与预充串并联
 * 任务周期: 主步进 2 ms（Handle_Relay），油门爬坡 1 ms（Task1ms），轻载兜底 2 ms
 * ============================================================================
 *
 * 5 路继电器分工：
 *   K_pre_gpio26  — 预充继电器（DR_SOFT_RLY，串预充电阻 R_pre）
 *   K_main_gpio55 — 主继电器（DR_BUS+_RLY，旁路 K_pre + R_pre）
 *   K_ser_gpio11  — 串联继电器（DR_BUS2-_RLY，连 BUS1- <-> BUS2+）
 *   K_parP_gpio33 — 并联正继电器（DR_BUS2+_RLY，连总正 <-> BUS2+）
 *   K_parN_gpio60 — 并联负继电器（DR_BUS1-_RLY，连 BUS1- <-> 总负）
 *
 * 统一流程（不分外部有电/无电，免疫外部中途掉电/来电，2 ms 一拍）：
 *   1. STATIC_CHK：5 路全断静置 400 ms 等 VMBUS 归零；若 > 30 V 报静态粘连（外部
 *      有电时直接抓出 K_pre / K_main 粘连）。模式电压保护在故障模块跑，不耦合本流程。
 *   2. B_DRV_WAIT：开驱动等 4 ms；两桥已有 V1 > 140 V 且 V2 > 120 V 直接进 B3，
 *      否则进 B12 双桥同步开环建压（桥 1 到 140 V、桥 2 到 120 V 后一起停波）。
 *   3. B3：保持 K_pre / K_main 断开，按 runMode 合串联或分步合并联（并负按 10 V
 *      判拉平；进 B3 前 GoB3 已按同一门槛均压），查拒动与隐藏短路。
 *   4. B4：合 K_pre 经 R_pre 双向拉平；快异常（跌>=25 V 且 VPBUS<3 V）否决合主继，
 *      证据不足统一超时报 2（不凭慢泄放报 14）-> 合 K_main -> 断 K_pre 观察 80 ms。
 *   5. Relay_RunCheck2ms：运行期轻载拒动兜底实现保留，但状态机不再调用
 *      （运行中不会出现继电器断路工况）。
 * ============================================================================
 */
#ifndef APP_RELAY_H_
#define APP_RELAY_H_

#include "Includes.h"

/* ==========================================================================
 * 1. 拓扑模式、诊断码与子步骤枚举
 * ========================================================================== */

typedef enum
{
    RELAY_MODE_PARALLEL = 0U,   /* 并联模式：吸合 K_parP + K_parN，断开 K_ser */
    RELAY_MODE_SERIES   = 1U    /* 串联模式：吸合 K_ser，断开 K_parP + K_parN */
} RelayMode_e;

/** 继电器细分诊断码（stRelay.err，0 = 正常；非 0 时同步置 Fault_SetRelay） */
typedef enum
{
    RELAY_ERR_NONE          = 0U,   /* 0:  无故障 */
    RELAY_ERR_STATIC_STUCK  = 1U,   /* 1:  静态粘连（静置 400 ms 后 VMBUS 仍 > 30 V） */
    RELAY_ERR_PRE_TIMEOUT   = 2U,   /* 2:  预充超时（B4 未拉平；含 |VMBUS| 几乎不动，无电流不实锤开路） */
    RELAY_ERR_SER_STUCK     = 3U,   /* 3:  K_ser_gpio11 粘连 */
    RELAY_ERR_PARP_STUCK    = 4U,   /* 4:  K_parP_gpio33 粘连 */
    RELAY_ERR_PARN_STUCK    = 5U,   /* 5:  K_parN_gpio60 粘连 */
    RELAY_ERR_RESIDUAL_HIGH = 6U,   /* 6:  保留；大压差改由进 B3 前 Relay_GoB3 开环均压 */
    RELAY_ERR_SER_OPEN      = 7U,   /* 7:  K_ser_gpio11 拒动 */
    RELAY_ERR_PARP_OPEN     = 8U,   /* 8:  K_parP_gpio33 拒动 */
    RELAY_ERR_PARN_OPEN     = 9U,   /* 9:  K_parN_gpio60 拒动 */
    RELAY_ERR_HIDDEN_SHORT  = 10U,  /* 10: 隐藏串并联短路（合目标继电器后电压塌陷） */
    RELAY_ERR_BR1_SHORT     = 11U,  /* 11: 桥 1 短路或双粘连短路（设定 > 40 V 连续顶流且 < 20 V） */
    RELAY_ERR_BR2_SHORT     = 12U,  /* 12: 桥 2 短路或双粘连短路（设定 > 40 V 连续顶流且 < 20 V） */
    RELAY_ERR_ENTRY_STUCK   = 13U,  /* 13: 保留码；B 不用 VPBUS 报入口，步骤 0 用码 1 抓 */
    RELAY_ERR_EXT_SHORT     = 14U,  /* 14: 保留码；B4 仅凭电压跌落不实锤死短路，并入预充超时 2 */
    RELAY_ERR_PRE_OPEN      = 15U,  /* 15: 保留码；B4 不再单独报，并入预充超时 2 */
    RELAY_ERR_MAIN_OPEN     = 16U,  /* 16: K_main_gpio55 拒动（断 K_pre 或带载压差拉开） */
    RELAY_ERR_BR1_TIMEOUT   = 17U,  /* 17: 桥 1 开环建压超时（未顶流短路，窗口内未建满） */
    RELAY_ERR_BR2_TIMEOUT   = 18U   /* 18: 桥 2 开环建压超时（未顶流短路，窗口内未建满） */
} RelayErr_e;

typedef enum
{
    RLY_STEP_IDLE = 0U,         /* 空闲（停在 INIT） */
    RLY_STEP_STATIC_CHK,        /* 步骤 0：5 路全断静置 400 ms、查静态粘连与并联超压 */
    RLY_STEP_B_DRV_WAIT,        /* 步骤 1：开驱动等 4 ms；已有余电直进 B3，否则开环建压 */
    RLY_STEP_B12_DUAL_PROBE,    /* 步骤 2：双桥同步开环软爬（桥 1 到 140 V，桥 2 到 120 V） */
    RLY_STEP_B3_SER_CLOSE,      /* 步骤 3a：合 K_ser，VMBUS 贴 V1+V2，查塌压 */
    RLY_STEP_B3_PARP_CLOSE,     /* 步骤 3b：先合 K_parP，VMBUS 贴 V2，查塌压 */
    RLY_STEP_B3_PARN_CLOSE,     /* 步骤 3c：再合 K_parN，两桥拉平 < max(10 V, 4%×V1) */
    RLY_STEP_B4_PRE_PROBE,      /* 步骤 4：合 K_pre 双向拉平；快异常否决合闸，超时报 2 */
    RLY_STEP_MAIN_CLOSE,        /* 步骤 5：合 K_main 等 40 ms 机械吸稳 */
    RLY_STEP_PRE_OPEN_CHK,      /* 步骤 6：断 K_pre 观察 80 ms 压差防抖 */
    RLY_STEP_DONE               /* 自检与吸合全部完成 */
} RelayStep_e;

/* ==========================================================================
 * 2. 电压、电流与节拍门槛（台架标定与生产调整集中改这里）
 * ========================================================================== */
#define RELAY_V_ZERO                (30.0f)     /* 静置归零与 VMBUS 跳升底限 [V] */
#define RELAY_V_DIFF_OK             (30.0f)     /* 通用压差收敛与拒动门槛 [V] */
#define RELAY_V_PARN_PRE_CLOSE      (30.0f)     /* 合 K_parN 前 |V1−V2| 上限；须盖住 B12 的 20 V 错开 [V] */
#define RELAY_V_PARN_EQ             (10.0f)     /* 合 K_parN 后拉平底限；实际 max(10 V, 4%×V1)；进 B3 前 GoB3 同门槛均压 [V] */
#define RELAY_V_SNAP_JUMP           (20.0f)     /* B12 相对静置快照的 VMBUS 跳升门槛 [V] */
#define RELAY_V_DIFF_TESTABLE       (50.0f)     /* B3 入口允许判隐藏短路的最小桥电压 [V] */
/* B12 桥 1 目标 140 V（桥 2 = 140−20 = 120 V）。
 * 单桥约 240 µF、泄放 τ≈374 s：停波后 50 ms（B3 吸稳窗）掉电
 * ΔV≈V×t/τ = 140×0.05/374 ≈ 0.019 V，相对 140 V 可忽略，目标不再另加裕量。 */
#define RELAY_V_B1_TARGET           (140.0f)    /* B12 双桥试探：桥 1 目标电压 [V] */
#define RELAY_V_B1_B2_GAP           (20.0f)     /* 桥 1 与桥 2 错开压差（桥 2 目标 = 120 V） [V] */
#define RELAY_V_SHORT_LOW           (20.0f)     /* 顶流短路或隐藏短路的电压塌陷门槛 [V] */
#define RELAY_V_EXT_DROP            (25.0f)     /* B4 快异常：VMBUS 相对入口跌落门槛，配合否决合主继 [V] */
#define RELAY_V_EXT_ALIVE           (3.0f)      /* B4 外部 VPBUS 已起压／快异常门槛 [V] */
#define RELAY_V_EXT_PASS            (5.0f)      /* B4 外部 VPBUS 有效充入门槛 [V]；单桥 240 µF：并 Ceq=480 µF@90 V≈8.2 mF，串 Ceq=120 µF@180 V≈4.2 mF */
#define RELAY_V_EXT_EQ              (15.0f)     /* B4 内外电压拉平门槛 [V] */
/* B12 双桥同步开环试探：1 ms 每拍 +0.5% 从 0 软爬；
 * 占空比上限 = 还在建压的桥目标 / (n×Vbat)，不用固定最大值，避免电池偏高时过充。
 * ISR 两桥各自判 > 2 A 封波、<= 2 A 正常发波、到压自封；
 * 顶流计数要求电压设定 14×Vbat×duty 先超 40 V 且该桥 < 20 V，断一拍清 0。 */
#define RELAY_PROBE_DUTY_STEP       (0.005f)    /* 每 1 ms 油门递增步长（0.5%） */
#define RELAY_PROBE_CURR_MAX_A      (2.0f)      /* 试探电流 > 2.0 A 当拍封波 [A] */
#define RELAY_V_PROBE_SET_STEP      (40.0f)     /* 开环设定 14×Vbat×duty 超 40 V 才准累计顶流 [V] */
#define RELAY_N_PROBE_SHORT_OC      (5U)        /* 1ms 任务连续顶流满 5 ms 判桥短路（不是 60kHz 拍数） */
#define RELAY_MAIN_CHK_CURR_A       (2.0f)      /* 运行期轻载兜底最小母线电流 [A] */

/* 2 ms 节拍计数门槛（拍数 = 时间 ms ÷ 2） */
#define RELAY_T_STATIC_WAIT         (200U)      /* 400 ms：静态静置等 VMBUS 归零 */
#define RELAY_T_DRV_WAIT            (2U)        /* 4 ms：开驱动电源等待 */
#define RELAY_T_PROBE_MAX           (250U)      /* 500 ms：B12 双桥开环建压超时 */
#define RELAY_T_B12_STUCK_N         (5U)        /* 10 ms：B12 期间 VMBUS 跳升粘连连续确认拍数 */
#define RELAY_T_B3_CLOSE_MAX        (100U)      /* 200 ms：B3 单颗吸合超时 */
#define RELAY_T_B3_STABLE_N         (25U)       /* 50 ms：B3 贴合/拉平连续确认 */
#define RELAY_T_B4_PRE_PROBE        (200U)      /* 400 ms：B4 合 K_pre 基础探测窗口 */
#define RELAY_T_B4_EXTEND           (200U)      /* 400 ms：VPBUS 已起压时续窗；失败上限共 800 ms（贴平成功可软拖到约 818 ms） */
#define RELAY_T_MAIN_ON             (20U)       /* 40 ms：合 K_main 机械吸合等待 */
#define RELAY_T_PRE_OPEN_CHK        (40U)       /* 80 ms：断 K_pre 后压差观察窗口 */
#define RELAY_T_STABLE_N            (10U)       /* 20 ms：B4 收敛或断预充压差防抖 */
#define RELAY_T_MAIN_RUN_FAIL_N     (25U)       /* 50 ms：运行期轻载兜底连续防抖 */

/* ==========================================================================
 * 3. 全局运行上下文（状态机、1ms、ISR 与调试观察共用）
 * ========================================================================== */
typedef struct
{
    Uint16 step;            /* 当前子步骤（RelayStep_e） */
    Uint16 mode;            /* 拓扑模式：INIT 由 Relay_SyncMode 跟 runMode；进 RELAY 再锁本趟 */
    Uint16 err;             /* 最近一次诊断码（RelayErr_e，0=正常） */
    Uint16 tick;            /* 当前子步骤停留拍数（2 ms 加一，切步清 0） */
    Uint16 stable;          /* 当前子步骤收敛或超差防抖计数（切步清 0） */
    Uint16 shortCnt;        /* B3 隐藏短路连续计数（切步清 0） */

    Uint16 probeEn;         /* ISR/1ms 读：0=停，1=双桥同步开环试探 */
    Uint16 probeOcHit1;     /* ISR 置 1 / 1ms 清 0：桥 1 本 1 ms 窗内是否顶过 2 A */
    Uint16 probeOcHit2;     /* ISR 置 1 / 1ms 清 0：桥 2 本 1 ms 窗内是否顶过 2 A */
    Uint16 probeOcCnt1;     /* 1ms：桥 1 设定>40 V 且低压<20 V 时连续顶流毫秒数 */
    Uint16 probeOcCnt2;     /* 1ms：桥 2 设定>40 V 且低压<20 V 时连续顶流毫秒数 */
    Uint16 probeOcShort1;   /* 1ms 数满门槛后锁存；2ms 原子读清，电压已恢复则丢弃 */
    Uint16 probeOcShort2;   /* 同上，桥 2 */
    float  probeTargetV1;   /* ISR/1ms 读：桥 1 目标电压（默认 140 V） [V] */
    float  probeTargetV2;   /* ISR/1ms 读：桥 2 目标电压（默认 120 V） [V] */
    float  probeDuty;       /* 1ms 软爬、ISR 直接使用的开环占空比 */

    float  vMbusZeroSnap;   /* 步骤 0 静置末的 VMBUS 残压快照 [V] */
    float  vBus1Snap;       /* B3 入口桥 1 电压快照 [V] */
    float  vBus2Snap;       /* B3 入口桥 2 电压快照 [V] */
    float  vMbusSnap;       /* B3/B4 入口 VMBUS 快照 [V] */
    Uint16 runErrCnt;       /* 运行期轻载兜底连续异常计数 */
} RelayCtx_t;

extern volatile RelayCtx_t stRelay;

/* ==========================================================================
 * 4. 对外接口（保持签名不变）
 * ========================================================================== */
void   Relay_Reset(void);
void   Relay_ClearErr(void);
void   Relay_SyncMode(void);   /* 仅关机 INIT 调：mode 跟当前 runMode */
void   Relay_Start(void);
Uint16 Relay_Step2ms(void);
void   Relay_RunCheck2ms(void);
void   Relay_ProbeDuty1ms(void);

#endif /* APP_RELAY_H_ */
