/*************************************************************************************************
 * Interrupt_CtrlDab.h — DAB EPWM10_ISR 对外接口与整定参数
 *
 * 本头只放三类东西：整定宏、ISR 状态类型、对外函数声明。
 * 算法与实现说明见 Interrupt_CtrlDab.c；使用本头的 .c 须先包含 Includes.h。
 *************************************************************************************************/
#ifndef ISR_CTRL_DAB_H_
#define ISR_CTRL_DAB_H_

/* 限幅：先取上限再取下限（lo > hi 时 lo 优先，与原实现一致）。
 * x 在宏内求值两次，只可传纯表达式。 */
#define DAB_SAT(x, lo, hi)   __fmax(__fmin((x), (hi)), (lo))

/*==============================================================================
 * 一、并联桥分流
 *============================================================================*/
#define DAB_BRIDGE_NUM          (2U)                            /* 并联桥数 */
#define DAB_CURR_PER_BRIDGE     (1.0f / (float)DAB_BRIDGE_NUM)  /* 每桥给定 = 总给定 × 0.5 */
/* ▲ 已移除旧版 DAB_FF_SOFTSTART_A/K（模型前馈按单桥给定反解，不再乘 Iref/5） */

/*==============================================================================
 * 二、充电发波边界
 *============================================================================*/
#define DAB_CHG_DUTY_LV_MAX     DAB_CHG_D_LOW_MAX  /* 低压桥上限，单一事实源在 ConfigChip_EpwmInit.h */
#define DAB_CHG_DUTY_SR_MAX     (0.45f)            /* SR 独立限幅，不与 DutyMax 联动 */

/* DAB_CHG_D_TOP / DAB_CHG_D_LOW_MAX 必须 < 0.5：CMP = 2·d·TBPRD，d ≥ 0.5 时
 * 比较沿越过周期沿，桥臂恒通并与互补臂重叠直通。浮点常量不能 #if，
 * 断言在 Interrupt_CtrlDab.c 用整数源（_MILLI）做编译期检查。 */
#define DAB_LV_DUTY_HARD_MAX    (0.5f)
#define DAB_HV_DUTY_HARD_MAX    (1.0f)

/*==============================================================================
 * 三、放电开环分段映射（u ∈ [0,1] → HV / LV 占空比）
 *
 *   u = 0            两侧封波
 *   0 < u ≤ 0.50     高压侧给 45%，低压侧给 0.88 × u（从 0% 连续加）
 *   0.50 < u ≤ 1.00  LV 固定 44%，HV = 45% + 0.45·(u-0.50)
 *
 * 先加宽 LV 脉冲，LV 到顶后再调 HV。两段在 u=0.50 接到同一组 PWM 指令。
 *
 * 改机说明：旧映射低压侧从 10% 起，电池 22~26V、匝比 14、Lk=25µH 时，
 * 母线还没起来那一拍电感电流会冲很大（峰值 ≈ 压差×duty/(fs·L)）。
 * 所以 DAB_DUTY_LV_MIN 改成 0，映射从 0% 算；真正发不发波由下面的
 * DAB_DIS_LV_CMP_MIN 按驱动最短脉宽卡，不是再用 10% 当控制门槛。
 *============================================================================*/
#define DAB_DUTY_LV_MIN     (0.0f)    /* 放电低压侧从 0% 起调；旧值 0.10 */
#define DAB_DUTY_LV_MAX     (0.44f)   /* 接近 50% 就直通 */
#define DAB_DUTY_HV_BASE    (0.45f)   /* 略小于 50%，留死区 */
#define DAB_U_MID2          (0.50f)
#define DAB_LV_SLOPE        ((DAB_DUTY_LV_MAX - DAB_DUTY_LV_MIN) / DAB_U_MID2)
#define DAB_HV_SLOPE        (DAB_DISCHARGE_HV_SLOPE)
/* 放电低压侧最短脉宽（试验值）：CMP < 此值时这一桥高低压一起封波。
 * 60 kHz、TBPRD=1250 → 一周期 2500 个计数；0.5%×2500=12.5，四舍五入门槛取 13。
 * 13/150MHz ≈ 86.7 ns，实际占空比 13/(2×1250)=0.52%。
 * 映射仍从 0% 起算；够不上这道门槛的这一拍不发。
 * 能否定为实板门槛，要看低压侧驱动规格和门极波形。 */
#define DAB_DIS_LV_CMP_MIN  (13U)

/* 增益调度：沿用 0.70 的 PI 斜率基准，按两段各自的 PWM 映射斜率换算倍率。 */
#define DAB_SCHED_REF_SLOPE (0.70f)
#define DAB_SCHED_S5_SCALE  (DAB_SCHED_REF_SLOPE / DAB_LV_SLOPE)
#define DAB_SCHED_S4_SCALE  (DAB_SCHED_REF_SLOPE / DAB_HV_SLOPE)

/*==============================================================================
 * ▲ 四、放电模型前馈参数（按单桥电流反解归一化占空比 u）
 *   Lk=25µH = 漏感折到高压侧 + 谐振电感（与充电 DAB_CHARGE_KFL 同一口径）。
 *   K = 0.8 × fs(60kHz) × Lk(25µH) = 1.20（按标称总感 -20% 留裕量；旧值 1.68=0.8×60k×35µH）：
 *   标称稳态下前馈约承担 80% 给定电流（-20% 总感下约 100%），实际受压差/死区影响，余量由 PI 修平。
 *============================================================================*/
#define DAB_DIS_FF_K            (1.20f)                           /* 0.8 × 60 kHz × 25 µH */
#define DAB_DIS_FF_B            (DAB_DUTY_LV_MAX)                 /* 低压最大脉宽 0.44 */
#define DAB_DIS_FF_B2           (DAB_DIS_FF_B * DAB_DIS_FF_B)     /* B^2，编译期常量 */
#define DAB_DIS_FF_INV_2B       (1.0f / (2.0f * DAB_DIS_FF_B))    /* 1/(2B)，避免 ISR 除法 */
#define DAB_DIS_FF_IREF_MIN     (0.05f)                           /* 单桥给定低于此值关前馈(A) */
#define DAB_DIS_FF_START_SPAN_A (0.20f)                           /* 单桥越过门槛后，前馈上限在这段电流内从 0 升到 1 */
#define DAB_DIS_FF_START_SPAN_INV (1.0f / DAB_DIS_FF_START_SPAN_A) /* =5，热路径用乘逆代替每拍除法 */
#define DAB_DIS_FF_BLEND_WIDTH  (0.20f)                           /* 降压过渡的常规宽度，占分界电流的比例 */
#define DAB_DIS_FF_HI_MIN_A     (0.40f)                           /* 高负载按额定电流余量缩短过渡时的最小宽度(A/桥) */
#define DAB_LV_INV_SLOPE        (1.0f / DAB_LV_SLOPE)             /* LV 映射斜率倒数 */
#define DAB_HV_INV_SLOPE        (1.0f / DAB_HV_SLOPE)             /* HV 映射斜率倒数 */
#define DAB_DIS_FF_U_Q0         (DAB_U_MID2 + (0.50f - DAB_DUTY_HV_BASE) * DAB_HV_INV_SLOPE) /* 高压刚好 50%(q=0) 对应的 u */

/*==============================================================================
 * 五、封波：强制 4 路 ePWM 全部输出低电平（灭弧）
 *
 * AQCSFRC = 0x0005 → A 路、B 路都强制低；RLDCSF = 3 → CPU 写直达活动寄存器，
 * 下一个 TBCLK 生效（不等装载事件）。发波函数反其道：先切 RLDCSF=0 解除强制，
 * 最后才武装 OSHTLD，保证装载事件看到的是完整一套新影子值。
 * 本宏依赖 DabEpwm*Regs，只可在包含 Includes.h 的 .c 中使用。
 *============================================================================*/
#define DAB_PWM_FORCE_LOW()                         \
    do {                                            \
        DabEpwm1Regs.AQSFRC.bit.RLDCSF = 3U;        \
        DabEpwm1Regs.AQCSFRC.all = 0x0005U;         \
        DabEpwm2Regs.AQSFRC.bit.RLDCSF = 3U;        \
        DabEpwm2Regs.AQCSFRC.all = 0x0005U;         \
        DabEpwm3Regs.AQSFRC.bit.RLDCSF = 3U;        \
        DabEpwm3Regs.AQCSFRC.all = 0x0005U;         \
        DabEpwm4Regs.AQSFRC.bit.RLDCSF = 3U;        \
        DabEpwm4Regs.AQCSFRC.all = 0x0005U;         \
        DabEpwm1bRegs.AQSFRC.bit.RLDCSF = 3U;       \
        DabEpwm1bRegs.AQCSFRC.all = 0x0005U;        \
        DabEpwm2bRegs.AQSFRC.bit.RLDCSF = 3U;       \
        DabEpwm2bRegs.AQCSFRC.all = 0x0005U;        \
        DabEpwm3bRegs.AQSFRC.bit.RLDCSF = 3U;       \
        DabEpwm3bRegs.AQCSFRC.all = 0x0005U;        \
        DabEpwm4bRegs.AQSFRC.bit.RLDCSF = 3U;       \
        DabEpwm4bRegs.AQCSFRC.all = 0x0005U;        \
    } while (0)

/*==============================================================================
 * 六、发波状态：每桥一个 Uint16，同时记录“上次写入的 AQ 动作值”和“当前相位”
 *
 *   bit[1:0] 充电 S1~S4 / 放电 Hv 上次写入的动作值（0=NO_ACTION，2=SET，3=作废）
 *   bit[3:2] 充电 S5~S8 / 放电 Lv 上次写入的动作值
 *   bit[5:4] 放电内部比较点（CLEAR / NO_ACTION）上次写入的动作值
 *   bit[8]   相位：0 = 已封波（下拍重写常量），1 = 发波中（跳过常量写）
 *
 * 充电与放电复用同一份字段：换向必先封波，封波时整字复位成 DAB_PWM_STATE_RESET。
 * 契约（改动前必读）：
 *   1. 只由 ISR 读写；任务侧最多重复写“强制低”，同值属安全方向；
 *   2. 释放（写发波值）只允许 Dab_Pwm_ChgUpdate / Dab_Pwm_DisUpdate 做；
 *   3. 不能读回 AQCTL：影子寄存器读回的是当前有效值，可能滞后一拍，
 *      必须用软件变量记上次写进去的值；
 *   4. 两态够用的前提是“换向必先封波”。若将来支持运行中直接换向，
 *      必须恢复三态，否则放电会沿用充电的 AQCSFRC=0，S1/S3 不常闭；
 *   5. 任何新增的 AQCSFRC 写入口都必须同步把相位置 OFF。
 *============================================================================*/
#define DAB_PWM_STATE_RESET     (0x003FU)

typedef union
{
    Uint16 all;                 /* 整字复位 / 整组比较 */
    struct
    {
        Uint16 u16S1S4Act : 2;  /* 充电 S1~S4 / 放电 Hv */
        Uint16 u16S5S8Act : 2;  /* 充电 S5~S8 / 放电 Lv */
        Uint16 u16InnerAct : 2; /* 放电内部比较点 */
        Uint16 u16Rsvd0   : 2;
        Uint16 u16Phase   : 1;  /* 0 = 已封波，1 = 发波中 */
        Uint16 u16Rsvd1   : 7;
    } bit;
} DabAqLast_t;

/*==============================================================================
 * 七、DAB ISR 运行状态（全文件唯一可变状态块，定义在 Interrupt_CtrlDab.c）
 *
 *   ① 跨节拍预算：任务侧写、ISR 只读；
 *   ② 两桥发波动作值缓存：ISR 私有；
 *   ③ 充/放电发波状态：ISR 写、任务侧只读；打嗝锁存两工况互斥，换向自动重判。
 * u16ChgBuckOn / u16BurstOff 是 ISR 内部迟滞锁存，
 * 任务侧只允许在关中断窗内通过 Dab_Ctrl_SessionReset() 复位，不要直接写。
 *============================================================================*/
typedef struct
{
    /* ① 跨节拍预算 */
    float  f32InvBatVolt;   /* 1/Vbat；1ms 预算，供 BatCurr；0 = 不可用 */
    float  f32DisInvE;      /* ▲ 放电前馈：1/(n·Vbat)，100us 预算；0 = 欠压关前馈 */
    float  f32DisRatio;     /* ▲ 放电前馈：电压比 Vset/(n·Vbat)，100us 预算 */

    /* ② 两桥 AQ 动作值缓存 */
    DabAqLast_t stChgAqBr1;
    DabAqLast_t stChgAqBr2;

    /* ③ 充/放电发波状态（两工况互斥，打嗝锁存共用） */
    Uint16 u16ChgBuckOn;    /* 充电：1 = Buck 压差足够，允许发波（迟滞） */
    Uint16 u16BurstOff;     /* 充放电共用：1 = 轻载休眠（迟滞，判决方向随工况镜像） */
    Uint16 u16ChgPwmActive; /* 充电：1 = PWM 实际在发波 */
    float  f32ChgLimitA;    /* 充电：整机有效充电电流幅值 [A] */
    float  f32CapFilt;      /* 充电：能力缓放值 [A]，下降当拍跟随，上升每拍限步 */
} ST_DAB_ISR_STATE;

extern volatile ST_DAB_ISR_STATE g_stDabIsrState;

/* EPWM10 零点中断（DAB 控制 ISR，定义在 Interrupt_CtrlDab.c，RAM 运行）
 * 向量注册：ConfigChip_DspInit.c → PieVectTable.EPWM10_INT + PIEIER3.INTx10 */
extern __interrupt void EPWM10_ISR(void);

/*==============================================================================
 * 七A、充电内环拍级参数包（Interrupt_CtrlDab.c 内部使用）
 *
 *   两路共用的本拍快照：Main 算一次填一包，两路传同一指针，
 *   收敛内环形参（9→4）。栈上聚合，不新增全局变量。
 *============================================================================*/
typedef struct
{
    float f32Vslow;     /* 陷波滤波后的母线电压(V) */
    float f32Iref;      /* 单路给定幅值(A)，恒为正 */
    float f32InvDv;     /* 1/压差，逆模型系数 */
    float f32DutyMax;   /* 本拍占空比上限 */
    float f32IcmdMax;   /* 本拍电流指令上限(A)，恒为正 */
} ST_DAB_CHG_CTX;

/*==============================================================================
 * 八、对外接口（任务侧调用）
 *============================================================================*/

/**
 * @brief  1ms 任务：刷新 BatCurr 用的 1/Vbat
 * @details 分母取 stADC.BatVolt 的 10ms 滤波值；低于 DAB_BAT_VOLT_MIN 写 0，
 *          ISR 侧据此直接输出 BatCurr = 0。须在 AdcDabFilt1ms() 之后调用。
 */
void Dab_Ctrl_InvBatVoltUpdate(void);

/**
 * @brief  ▲ 100us 任务：预算放电前馈慢变量 1/(n·Vbat) 与电压比 Vset/(n·Vbat)
 * @details 电压给定与 10ms 滤波电池电压都是慢变量，100us 预算一次给 ISR 复用；
 *          电池低于 DAB_BAT_VOLT_MIN 时 f32DisInvE 写 0，ISR 自动归零前馈。
 */
void Dab_Ctrl_DisFfUpdate100us(void);

/**
 * @brief  控制会话复位：清充/放电迟滞锁存与 AQ 动作值缓存
 * @details 由 SM_StartClosedLoop 在关中断窗内、Ctrl_SetMode 之后调用。
 *          调用时 PWM 必须已封波；本函数只清软件状态，不操作 PWM 硬件。
 */
void Dab_Ctrl_SessionReset(void);

#endif /* ISR_CTRL_DAB_H_ */
