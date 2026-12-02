#ifndef APP_DAB_MODEL_H
#define APP_DAB_MODEL_H

#include "ConfigChip_EpwmInit.h"   /* 仅作频率背景参考；下面常量已写死，不依赖它参与运算 */

/* 充/放电环路共用常量（ISR 内联侧引用）。
 * 充电：电流域增量 PI 出 i_cmd，再经开方逆模型 d = sqrt(KFL·i_cmd/ΔV) 得 d_low。
 * 放电：固定 PI 出归一化 u，再 Dab_Ctrl_DisDutyMap。 */

/* 快断阈值 */
#define DAB_BAT_OVP_VOLT         (30.0f)     /* 电池过压：够到就禁充 */
#define DAB_DISCHARGE_BUS_OVP_VOLT           (530.0f)

#define DAB_BAT_VOLT_MIN     (18.0f)         /* 低于此：1/Vbat、充电能力、放电前馈归零；与欠压门槛对齐 */

/* v105_charge_close_v103_pff充电内环；母线外环及采样接口保持工程原实现。
 * 功率和电池电流限值为整机值，两路各分一半；峰值限值为单路原边值。
 *
 * Lk=25µH：变压器漏感折到高压侧 + 谐振电感相加的总值（旧机 35µH）。
 * 开方逆模型 d=sqrt(KFL·i/ΔV) 里的 KFL 必须跟这个总感走：KFL 算小，同一电流和压差下占空比也会算小。 */
#define DAB_CHARGE_KFL          (1.25f)       /* 50 kHz × 25 µH；旧值 1.75=50k×35µH */
#define DAB_CHARGE_INV_KFL      (1.0f / DAB_CHARGE_KFL)
/* 峰值电流限幅按 0.8 倍总感计算。同样的占空比下，感越小，峰值电流越大。
 * 充电电流指令上限按标称总感折算。 */
#define DAB_CHARGE_KFL_MIN      (DAB_CHARGE_KFL * 0.80f)
/* 电流域 PI：开方逆模型线性化后对象增益为 1，系数固定。 */
#define DAB_CHARGE_ALPHA_I      (0.31415927f) /* 2*pi*2500Hz*20us */
#define DAB_CHARGE_WZ_I_TS      (0.08f)       /* 4000rad/s*20us */
#define DAB_CHARGE_K1           (DAB_CHARGE_ALPHA_I * (1.0f + DAB_CHARGE_WZ_I_TS))
#define DAB_CHARGE_K2           (DAB_CHARGE_ALPHA_I)
/* Buck 发波判据：能力域回差（ΔV 与占空比上限共同折算的两路合计可达电流）。
 * 不用固定电压回差：ΔV = Vbus − n·Vbat，两路 ADC 各半个码折到压差大约只有 ±0.20 V
 * （VM≈0.14 V，电池×14≈0.06 V）。板上噪声或采样链总误差若到十几伏，要按实测条件写，
 * 不能当成理想量化。能力域把门限跟压差/ZCS/峰值/总感一起收放，且与下发限流同源。 */
#define DAB_CHARGE_CAP_OFF_MILLI (700U)       /* 整数源(×1000)，供 C 层静态断言用 */
#define DAB_CHARGE_CAP_ON_MILLI  (1500U)
#define DAB_CHARGE_CAP_ON_A     ((float)DAB_CHARGE_CAP_ON_MILLI / 1000.0f)  /* A：整机限流 ≥ 此值允许开通 */
#define DAB_CHARGE_CAP_OFF_A    ((float)DAB_CHARGE_CAP_OFF_MILLI / 1000.0f) /* A：整机限流 < 此值退出发波 */
#define DAB_CHARGE_CAP_RISE_A       (0.05f)  /* 能力缓放：上升每拍最多放开 0.05A（50kHz 下 2.5A/ms） */
#define DAB_CHARGE_REF_HOLD_A       (1.0f)   /* 能力下降时，PI 旧请求可超出有效限流的最大幅值差 (A) */
#define DAB_CHARGE_ZCS_MAX      (0.44f)
#define DAB_CHARGE_IPK_MAX      (28.0f)
#define DAB_POWER_LIMIT         (8200.0f)   /* 整机限功率(W)：充放电给定按 P/Vbus 收口；故障阈 8800W */
#define DAB_CHARGE_POWER_MAX    (DAB_POWER_LIMIT) /* 充电功率上限，跟整机限功率同一口径 */
#define DAB_CHARGE_BAT_CUR_MAX  (300.0f)      /* 整机电池侧充电电流上限(A)；与 8200W 取严后再 /Vbus */
#define DAB_CHARGE_I_KEEP_MIN   (0.02f)       /* 充电单桥给定地板(A)，只保证 Iref>0；最小脉宽由充电内环夹占空比管 */

/* 母线电压外环：专家控制。看滤波后的电压误差绝对值，误差多大就换哪组 Kp/Ki。
 * 一句话：误差小，Kp 小、Ki 大；误差大，Kp 大、Ki 小。
 *
 * 误差小的时候按约 20 Hz 的设计起点调。这里用 V200 仿真对照后的低档 Kp。
 * 误差往上走，Kp 按 3、6、12 V 插值，普通 Ki 在 3 到 9 V 之间往下收。
 * 外环每 100 µs 算一次。Ki 已经按每拍定好，积分时直接乘误差。
 */
#define DAB_BUS_KP_E0           (3.0f)      /* 压差够到 3 V：开始从低档往上抬 Kp */
#define DAB_BUS_KP_E1           (6.0f)      /* 压差 6 V：中间档 */
#define DAB_BUS_KP_E2           (12.0f)     /* 压差 12 V：Kp 抬到顶 */
#define DAB_BUS_KP_0            (0.033f)  /* 压差不超过 3 V 时用低档 */
#define DAB_BUS_KP_1            (0.080f)  /* 压差到 6 V 时用这个值 */
#define DAB_BUS_KP_2            (0.180f)  /* 压差到 12 V 后保持这个值 */
#define DAB_BUS_KP_INV_SPAN01   (1.0f / (DAB_BUS_KP_E1 - DAB_BUS_KP_E0))
#define DAB_BUS_KP_INV_SPAN12   (1.0f / (DAB_BUS_KP_E2 - DAB_BUS_KP_E1))

#define DAB_BUS_GAIN_E_LO (3.0f)   /* 压差够到 3 V：Ki 开始往下收 */
#define DAB_BUS_GAIN_E_HI (9.0f)   /* 压差够到 9 V：Ki 收到最小 */
#define DAB_BUS_GAIN_INV_SPAN   (1.0f / (DAB_BUS_GAIN_E_HI - DAB_BUS_GAIN_E_LO))
#define DAB_BUS_KI_SPAN         (DAB_BUS_KI_HI - DAB_BUS_KI_LO)  /* 负数：误差越大 Ki 越小 */

#define BUS_CHG_OUT_MAX         ( 1.0f)     /* 充电时外环输出上限 +1 A */
#define BUS_DISCH_OUT_MIN       (-1.0f)     /* 放电时外环输出下限 −1 A */

/* 压差一下子拉大时：Ki 助推 + 预测退坡 + 加载方向限步（没有电压环电流前馈）。
 * 预测误差在 6～10 V 之间时，慢慢把 Ki 往助推值靠；到 10 V 就满助推。
 * 积分单独存。限流或封波时，不把比例项塞回积分里。
 * 往加载方向走时，I+Kp·e 这一拍最多加 DAB_BUS_OUT_SLEW_A；退流方向不限。 */
#define DAB_BUS_LS_ENABLE       (1U)        /* 1 = 打开大信号 Ki 助推 */
#define DAB_BUS_TS_OUTER        (100.0e-6f) /* 外环一拍 100 µs：充电 5 个载波、放电 6 个载波 */
#define DAB_BUS_FS              (1.0f / DAB_BUS_TS_OUTER) /* 外环频率 10 kHz */
#define DAB_BUS_LS_ON_V         (10.0f)     /* 预测误差够到 10 V：助推加满 */
#define DAB_BUS_LS_OFF_V        (6.0f)      /* 预测误差不到 6 V：不助推 */
#define DAB_BUS_LS_INV_SPAN     (1.0f / (DAB_BUS_LS_ON_V - DAB_BUS_LS_OFF_V))
#define DAB_BUS_TI_FAST         (6.0e-3f)  /* 助推加满时按 6 ms 算积分 */
#define DAB_BUS_KI_FAST         (DAB_BUS_KP_HI * DAB_BUS_TS_OUTER / DAB_BUS_TI_FAST)
#define DAB_BUS_T_LEAD          (0.001f)    /* 往前看 1 ms，约等于误差滤波加内环滞后 */
#define DAB_BUS_OUT_SLEW_A      (1.5f)      /* 加载方向每一拍最多加 1.5 A；退流不限，也不回写积分 */

#define DAB_BUS_KP_HI     (DAB_BUS_KP_2)   /* 最大 Kp：大信号 Ki 助推用它 */

#define DAB_BUS_KI_LO     (0.00024f)  /* 压差不超过 3 V 时用这个值 */
#define DAB_BUS_KI_HI     (0.00012f)  /* 压差到 9 V 后用这个值 */
/* 轻载打嗝唤醒门槛（整机 A）：充放电共用，方向随工况反过来看，见 Interrupt_CtrlDab.c。
 * 整机需求超过 0.10 A（单桥 0.05 A，刚好对齐放电前馈起点）才唤醒发波；改小后上板留意轻载打嗝频率与听感。 */
#define DAB_BURST_HYST_A            (0.10f)

#define DAB_DISCHARGE_HV_SLOPE   (0.45f)            /* 放电高压桥占空比后段斜率 */

/* 放电电流环（电池 22~26V / 匝比 14 / Lk=25µH 改机）：
 * 对象增益大致跟 n·Vbat/(fs·L) 走。旧标称（50V、匝比8、35µH）≈190；
 * 新工况 22/24/26V ≈205/224/243，大约高 8%~28%。
 * 要是还用旧 Kp=0.002、Ki·Ts=0.00333333，电流容易跟着抖。
 * 所以 Kp、Ki·Ts 一起乘 0.8（零点位置不变，整体收一档），先按约 1.25 倍增益留裕量。
 * 板上要是跟得偏慢，再两个一起往回加；只改一个会把零点拧歪。 */
#define DAB_DIS_U_MAX              (1.0f)            /* 放电虚拟油门 u 上限；DisCurrLoop/DisDutyMap 共用，不进 ST_DAB_PI */
#define DAB_DISCHARGE_KP           (0.0016f)         /* 放电内环 Kp：0.002 × 0.8 */
#define DAB_DISCHARGE_KI_TS        (0.00266666f)     /* Ki*Ts：0.00333333 × 0.8；放电内环 60kHz */
#define DAB_DISCHARGE_K1           (DAB_DISCHARGE_KP + DAB_DISCHARGE_KI_TS) /* 放电增量 PI 系数 K1 = Kp + Ki·Ts */
#define DAB_DISCHARGE_K2           (DAB_DISCHARGE_KP)                       /* 放电增量 PI 系数 K2 = Kp */

#define DAB_DUTY_MAX_STEPS         (5.0f)            /* PI增量限步系数：剩余调制行程/5 */
#define DAB_DUTY_MAX_STEPS_INV     (1.0f / DAB_DUTY_MAX_STEPS)  /* =0.2，热路径用乘逆代替每拍除法 */
/* STEP_MIN 必须 > 0：DisCurrLoop 里 DAB_SAT(Δu, −STEP_DOWN, stepMax) 要求 lo≤hi；
 * stepMax≥STEP_MIN，若 STEP_MIN≤0 且低于 −STEP_DOWN，SAT 会退化成恒返回下轨。
 * 浮点不能 #if，整数源供 Interrupt_CtrlDab.c 编译期断言。 */
#define DAB_DUTY_STEP_MIN_MILLI    (100U)            /* 0.100，整数源(×1000) */
#define DAB_DUTY_STEP_MIN          ((float)DAB_DUTY_STEP_MIN_MILLI / 1000.0f) /* PI单拍步长最小上限 */
#define DAB_DUTY_STEP_DOWN         (0.2f)            /* PI允许单拍下降步长的固定上限, 限制电流冲击 */

/* 误差低通每载波拍执行，Alpha 固定不随工况切换。
 * 外环由ISR共享相位充5拍/放6拍执行一次(10kHz)。
 * Alpha=Ts/tau：50kHz 载波约 200Hz，60kHz 载波约 240Hz。
 * 电压斜坡由1ms任务推进，ISR不再维护VoltStep。 */
#define DAB_BUS_CLK_HZ       (150.0e6f)      /* ePWM 时钟 150MHz = F28P550 主频，见 ConfigChip_EpwmInit.h */
#define DAB_BUS_TS_CHG       (20.0e-6f)      /* up-down: Ts=2*TBPRD/CLK=2*1500/150e6=20us (50kHz) */
#define DAB_BUS_TS_DIS       (16.6667e-6f)   /* up-down: Ts=2*TBPRD/CLK=2*1250/150e6=16.6667us (60kHz) */
    
#define DAB_BUS_TAU          (0.7958e-3f)    /* 误差低通 tau=1/(2*pi*200Hz)=0.7958ms */
#define DAB_BUS_ALPHA        (0.025133f)     /* 充放电共用: alpha=Ts/tau=20us/0.7958ms */

/* SR 使能判据（单路）：只看实测瞬时功率；关断单拍即撤，开通需连续 N 拍确认。
 * 失效代价不对称，所以两侧时序不同：
 *   关断必须快——滤波功率滞后几拍就是倒流，且倒流会让外环给定为负、实测为正，
 *   控制器直接失去控制权；所以任一拍跌破下限立即撤，不加任何确认。
 *   开通可以慢——晚开只是多走几拍体二极管，不影响安全；而单点采样带纹波相位偏差
 *   和开关噪声，直接拿它开通会让 SR 反复开关，所以要求连续 N 拍都过开通门限。 */
#define DAB_SR_ON_INST_W        (500.0f)      /* W：瞬时功率 ≥ 此值才计入开通确认 */
#define DAB_SR_OFF_INST_W       (425.0f)      /* W：单桥判据低于此值时当拍撤 SR，等于此值时保持原状态。 */
#define DAB_SR_ON_CNT           (8U)          /* 拍：连续N拍过开通门限才使能(50kHz≈160us) */
/* 极短软起：使能后的前 N 拍，SR 窗口按 1/N 线性放宽到目标值。
 * 目的不是平滑功率（功率由 d 决定，与 SR 无关），而是万一判据漏判，
 * 第一拍的窗口只有目标的 1/20，把误开的冲击摊到几拍里。
 * 不做长软起：DAB 半开区间电流走体二极管，反向恢复会削弱 ZCS，且轻载打嗝
 * 会反复归零，长软起反而长期停在半开、效率更差。 */
#define DAB_SR_SOFT_CNT         (20U)          /* 拍：窗口从 1/N 爬到 1 (50kHz≈400us) */
#define DAB_SR_SOFT_INV         (1.0f / (float)DAB_SR_SOFT_CNT)  /* 软起系数倒数，编译期常量 */
#define DAB_SR_DUTY_MARGIN      (0.01f)
#define DAB_SR_DUTY_MAX         (0.44f)

#endif
