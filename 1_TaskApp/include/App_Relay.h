/**
 * ============================================================================
 * 文件名称: App_Relay.h
 * 模块功能: 5 路母线继电器互斥控制、开机统一内部自检（粘连/拒动/短路）与预充串并联
 * 任务周期: 主步进 2 ms（Handle_Relay），油门爬坡 1 ms（Task1ms）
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
 *   2. B_DRV_WAIT：开驱动等 4 ms；两桥都 > 140 V → 进 B3；否则 B12 建到 140 V 再进 B3。
 *      并联母线不平衡由故障 bit13（PAR_VBAL）拦：INIT/RELAY 且 max>140 且 |差|>10；开环测试不判。
 *   3. B3：保持 K_pre / K_main 断开，按 runMode 合串联或分步合并联（并负拉平
 *      门槛 max(10 V, 4%×V1)），查拒动与隐藏短路。
 *   4. B4：合 K_pre 经 R_pre 双向拉平，内外差 <15 V 过关后合 K_main、断 K_pre 即放行。
 *      预充窗不凭电压单证置 SHORT；拉不平走预充超时。
 *      K_main 拒动不在这里查；闭环由故障模块按内外压差判。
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

/** 继电器细分诊断码（stRelay.err，连续编号）
 *  粘连/拒动/预充超时 → Alarm_SetRelay；建压超时 → Alarm_SetProbeTo；短路不写 err。 */
typedef enum
{
    RELAY_ERR_NONE = 0U,     /* 0: 无故障 */
    RELAY_ERR_STATIC_STUCK,  /* 1: 静态粘连；B12 VMBUS 跳升多解／无解也报此码 */
    RELAY_ERR_PRE_TIMEOUT,   /* 2: 预充超时（B4 未拉平） */
    RELAY_ERR_SER_STUCK,     /* 3: K_ser 粘连 */
    RELAY_ERR_PARP_STUCK,    /* 4: K_parP 粘连 */
    RELAY_ERR_PARN_STUCK,    /* 5: K_parN 粘连 */
    RELAY_ERR_SER_OPEN,      /* 6: K_ser 拒动 */
    RELAY_ERR_PARP_OPEN,     /* 7: K_parP 拒动 */
    RELAY_ERR_PARN_OPEN,     /* 8: K_parN 拒动 */
    RELAY_ERR_MAIN_OPEN,     /* 9: K_main 拒动（闭环压差由故障模块置；起机预充窗不判） */
    RELAY_ERR_BR1_TIMEOUT,   /* 10: 桥 1 开环建压超时（配合 alm PROBE_TO） */
    RELAY_ERR_BR2_TIMEOUT    /* 11: 桥 2 开环建压超时（配合 alm PROBE_TO） */
} RelayErr_e;

/* 子步骤只保留顺序可达态：STATIC→…→DONE。串/并在 B3 按 mode 走各自一支，无 IDLE 停车场。 */
typedef enum
{
    RLY_STEP_STATIC_CHK = 0U,   /* 步骤 0：5 路全断静置 400 ms、查静态粘连 */
    RLY_STEP_B_DRV_WAIT,        /* 步骤 1：开驱动等 4 ms；已有余电直进 B3，否则开环建压 */
    RLY_STEP_B12_DUAL_PROBE,    /* 步骤 2：双桥同步开环软爬（两桥同一目标 140 V） */
    RLY_STEP_B3_SER_CLOSE,      /* 步骤 3a：串联合 K_ser（并联本趟不会进） */
    RLY_STEP_B3_PARP_CLOSE,     /* 步骤 3b：并联先合 K_parP（串联本趟不会进） */
    RLY_STEP_B3_PARN_CLOSE,     /* 步骤 3c：并联再合 K_parN */
    RLY_STEP_B4_PRE_PROBE,      /* 步骤 4：合 K_pre 拉平；内外差 <15 V 过关，拉不平预充超时 */
    RLY_STEP_MAIN_CLOSE,        /* 步骤 5：合 K_main 等 40 ms，断 K_pre，直接 DONE */
    RLY_STEP_PRE_OPEN_CHK,      /* 保留兼容旧 step；正常流程不再进入 */
    RLY_STEP_DONE               /* 自检与吸合全部完成，可进 GPIO */
} RelayStep_e;

/* ==========================================================================
 * 2. 电压、电流与节拍门槛（台架标定与生产调整集中改这里）
 * ========================================================================== */
#define RELAY_V_ZERO                (30.0f)     /* 静置归零与 VMBUS 跳升底限 [V] */
#define RELAY_V_DIFF_OK             (30.0f)     /* 通用压差收敛与拒动门槛 [V] */
#define RELAY_V_PARN_EQ             (10.0f)     /* 合 K_parN 后拉平底限；实际门槛 max(10 V, 4%×V1) [V] */
#define RELAY_V_SNAP_JUMP           (20.0f)     /* B12 相对静置快照的 VMBUS 跳升门槛 [V] */
#define RELAY_V_DIFF_TESTABLE       (50.0f)     /* B3 入口允许判隐藏短路的最小桥电压 [V] */
/* B12 两桥同一目标 140 V。单桥约 240 µF、泄放 τ≈374 s：停波后 50 ms（B3 吸稳窗）
 * 掉电 ΔV≈V×t/τ = 140×0.05/374 ≈ 0.019 V，相对 140 V 可忽略，目标不再另加裕量。 */
#define RELAY_V_B1_TARGET           (140.0f)    /* B12 双桥试探目标；有电直通门槛也用它 [V] */
#define RELAY_V_SHORT_LOW           (20.0f)     /* 顶流短路或隐藏短路的电压塌陷门槛 [V] */
#define RELAY_V_EXT_ALIVE           (3.0f)      /* B4 外部 VPBUS 已起压：基础窗满后续窗用 [V] */
#define RELAY_V_EXT_EQ              (15.0f)     /* B4 内外电压拉平门槛 [V] */
/* B12 双桥同步开环试探：1 ms 每拍 +0.5% 从 0 软爬；
 * 占空比上限 = max(probeTargetV1, probeTargetV2) / (n×Vbat) + 0.05，
 * 不用固定最大值，避免电池偏高时过充。
 * 0.05 是 5 个百分点余量：公式偏紧时还够爬到目标。
 * 只要还有一桥没到目标，就按两桥目标里较大的那路算上限。
 * ISR 两桥各自判 > 2 A 封波、<= 2 A 正常发波、到压自封；
 * 顶流计数要求电压设定 14×Vbat×duty 先超 40 V 且该桥 < 20 V，断一拍清 0。 */
#define RELAY_PROBE_DUTY_STEP       (0.005f)    /* 每 1 ms 油门递增步长（0.5%） */
#define RELAY_PROBE_CURR_MAX_A      (2.0f)      /* 试探电流 > 2.0 A 当拍封波 [A] */
#define RELAY_V_PROBE_SET_STEP      (40.0f)     /* 开环设定 14×Vbat×duty 超 40 V 才准累计顶流 [V] */
#define RELAY_N_PROBE_SHORT_OC      (5U)        /* 1ms 任务连续顶流满 5 ms 判桥短路（不是 60kHz 拍数） */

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
#define RELAY_T_STABLE_N            (10U)       /* 20 ms：B4 内外差收敛防抖 */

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
    float  probeTargetV1;   /* ISR/1ms 读：桥 1 目标电压（B12 默认 140 V） [V] */
    float  probeTargetV2;   /* ISR/1ms 读：桥 2 目标电压（B12 默认 140 V） [V] */
    float  probeDuty;       /* 1ms 软爬、ISR 直接使用的开环占空比 */

    float  vMbusZeroSnap;   /* 步骤 0 静置末的 VMBUS 残压快照 [V] */
    float  vBus1Snap;       /* B3 入口桥 1 电压快照 [V] */
    float  vBus2Snap;       /* B3 入口桥 2 电压快照 [V] */
    float  vMbusSnap;       /* B3/B4 入口 VMBUS 快照 [V] */
    Uint16 probeDidB12;     /* 本趟成功进过 B12；StopProbe 不清，供 B4 并联拒动确认 */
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
void   Relay_ProbeDuty1ms(void);

#endif /* APP_RELAY_H_ */
