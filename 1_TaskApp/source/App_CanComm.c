/*************************************************************************************************
 * App_CanComm.c — 本机和外界用 CAN 聊天的全部内容（收话、传话都只在这一个文件里）
 *
 * 【这份注释怎么读】
 *   主体逻辑沿用基线，仅新增 NO_BMS 单机调试开关，并把每一行用大白话讲清楚。
 *   建议顺序：先看下面的词表和地图，再从上往下读函数。
 *   行上面或行尾的注释，就是“这一行在干什么”。
 *
 * 【先认几个词，后面反复用】
 *   CAN        所有机器共用的一根“对讲线”。大家轮流喊，一次一句。
 *   一句话     也叫一帧。前面贴个门牌号（ID），后面最多跟 8 个字节的内容。
 *   字节       一个 0~255 的小整数。8 个字节 = 这句话能装下的全部内容。
 *   门牌号     别人靠它知道“这句是谁喊的、说的哪类事”。
 *   上位机     管这些机器的那台电脑。
 *   报号       上电后用串口告诉本机“你是几号”。号存在 uIndex 里。
 *   发货位     芯片里的发送格子。8 字节放进去、按下发送，硬件负责寄出。
 *   签收       硬件在结果里打勾，软件必须自己去翻，才知道真发出去没有。
 *   收件筐     芯片里的接收队列。先到的先取，取空为止。
 *   均流       几台机器互相报电流，把输出电流拉平。暗号是 0x41。
 *   录波       像行车记录仪：先把波形点存下来，再一包包上传。
 *   汇报       暗号 0x11。一次只能报一个内部变量，所以轮着报。
 *   中断       芯片正干着活，更急的事插队进来写同一个数。两边同时改会写乱。
 *   Uint16     16 位无符号整数，只能是 0~65535。本文件最常见的整数类型。
 *   uint32_t   32 位无符号整数，0 到大约 42 亿。
 *   高字节在前 大的那半边先放。例如 0x1234 先放 0x12，再放 0x34。
 *
 * 【这台机器在 CAN 上聊什么】
 *   听到的：
 *     0x20 —— 上位机让我们改某个设置值，里面还可能捎带“录一次波形”
 *     0x41 —— 别的机器报自己的输出电流，用来均流
 *   说出的：
 *     0x11 —— 每 20 毫秒汇报一个内部变量，轮着来，一次报一个
 *     录波 —— 存好的 900 个波形点，一包一个点，约 2.7 秒发完
 *     0x41 —— 每 81 毫秒喊一次自己的电流，给均流用
 *
 * 【谁、什么时候来调这里】（定时器在别的文件里，本文件只提供这几个函数）
 *   上电一次：CanComm_Init
 *   串口报完号：CanComm_SetLocalAddr
 *   每 1 毫秒：先收话 CanComm_Task_Rx，再传话 CanComm_Task_Tx_1ms
 *   每 5 毫秒：体检 CanComm_Task_5ms，坏了就等 100 毫秒重新初始化
 *
 * 【最要紧的一条规矩：先报号，再说话】
 *   没报号之前禁止往 CAN 上喊。不然几台机器用同一个门牌号喊不同内容，
 *   两股信号叠在一起，错多了会被总线罚下场，谁都发不出去。
 *   注意：这条规矩管的是“往外说”。别人喊来改参数，没报号也会照改。
 *
 * 【门牌号怎么拼】
 *   CAN_ID_MAKE(门牌底号, 本机编号, 喊所有人还是点名, 命令标志)
 *   芯片硬件按门牌号自动挑话：只放 WATCHID、AVERID 两类进门，别的直接扔。
 *
 * 【3 个发货位】（编号在别的文件里，本文件按名字用）
 *   CAN_TX_BUF_CMD   发均流话
 *   CAN_TX_BUF_WATCH 发 0x11 汇报
 *   CAN_TX_BUF_SCOPE 发录波数据
 *
 * 底层收发和出错恢复在 ConfigChip_McanInit.c，这里只管“说什么、什么时候说”。
 *************************************************************************************************/
#include "Includes.h"     /* 工程总头文件：本文件用到的类型、门牌号、芯片函数，大多从这里来 */
#include <stddef.h>       /* 只用里面的 offsetof：算某个字段在大结构体里排第几个字节 */

/* ★ NO_BMS：整机形态开关。#if 像安装开关——填 1 就把“独立机”那段装进程序，
 *   填 0 就装“多机”那段。没被装进去的那段等于不存在，不占程序空间。
 *   1 = 独立机：没接 BMS、也没人报号 → 上电直接当“已报号”（号靠上电清零，就是 0）
 *   0 = 多台一起用：上电先等串口报号，报完号才许说话
 *   下面现在填的是 1，所以编出来的程序是“独立机”。 */
#define NO_BMS     (1U)

#define CAN_SHARE_PERIOD_MS     (81U)  /* 每 81 毫秒发一次均流话。200 毫秒的均流周期里能塞进 2 次多，保底 2 次 */
#define CAN_SHARE_TX_MAX_MS     (40U)  /* 均流话交出后，数到 40 毫秒就叫硬件撤回，别堵到下一次 */
#define CAN_TELEMETRY_PERIOD_MS (20U)  /* 每 20 毫秒发一条 0x11 汇报（一秒 50 条） */
#define CAN_INIT_RETRY_TICKS    (20U)  /* 体检每 5 毫秒数一次，数到 20 次 = 100 毫秒，就重新初始化芯片 */
#define CAN_SCOPE_TX_MAX_TICKS  (100U) /* 录波发送连着失败/干等 100 次就放弃。发送函数大约 3 毫秒来一次，所以约 300 毫秒 */

/* ============================================================================
 * 汇报用的两张“轮播名单”（3 快 : 1 慢）
 * 0x11 一句话只能装一个数，所以像电台点歌一样轮着报。
 *   快名单 = 电压电流、误差、故障，变化快、要盯紧。下面实际 16 个。
 *   慢名单 = 给定值、限幅、版本号，基本不动。下面实际 29 个（旧注释写过 30，以这张表为准）。
 * 怎么轮：连着 3 条报快名单，第 4 条报慢名单，如此反复（见 CanComm_Cmd_0x11）。
 * 粗算节奏（汇报每 20 毫秒一条，4 条一轮 = 80 毫秒）：
 *   每个快通道大约 0.43 秒轮到一次；每个慢通道大约 2.3 秒轮到一次。
 * 名单里的数字是通道号，和编码表 c_TeleCh 的行号是同一套，不是改参数用的格子号。
 * ============================================================================ */
static const Uint16 c_FastChList[] =    /* static=只有本文件能看见；const=运行中不许改这张表 */
{
    0x00, 0x03, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C,   /* 电压、电流、两个环的误差和前馈 */
    0x2B, 0x2C, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F, 0x20    /* 环给定、前馈电流、实时/保存的故障字 */
};
/* 名单有几个数：总字节数 ÷ 一个数的字节数。以后加减名单，这行不用手改。现在结果是 16。 */
#define FAST_CH_NUM    (sizeof(c_FastChList) / sizeof(c_FastChList[0]))

static const Uint16 c_SlowChList[] =    /* 慢名单，实际 29 个，和快名单合起来覆盖 0x00~0x2C，不重复 */
{
    0x01, 0x02, 0x04, 0x05, 0x06, 0x0D, 0x0E, 0x0F,   /* 几路电压、功率、温度、电压给定 */
    0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,   /* 电压基准/命令、电流给定、功率限值 */
    0x18, 0x19, 0x1A, 0x21, 0x22,                     /* 电流限值、运行状态、收条数、编译时间、版本 */
    0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A    /* 8 个调试用的临时变量 */
};
/* 同上，自动数个数。现在结果是 29。 */
#define SLOW_CH_NUM    (sizeof(c_SlowChList) / sizeof(c_SlowChList[0]))

/* ★ 这个文件自己用的几个计数小账，全装在一个结构体里。
 * 上电时这块内存会自动清成全 0，Init 里再用 memset 兜底清一次。 */
typedef struct
{
    Uint16 txPendMask;      /* 发货记账本：某一位是 1，表示那个发货位的货还没翻到签收。1左移“发货位编号”就是那一位 */
    Uint16 ratioCnt;        /* 汇报条数。用二进制最后两位看：是 3 就报慢名单，否则报快名单。每 4 条一轮 */
    Uint16 fastIdx;         /* 快名单下次该报第几个（从 0 数） */
    Uint16 slowIdx;         /* 慢名单下次该报第几个（从 0 数） */
    Uint16 unum;            /* 汇报用的毫秒计数：1 毫秒加 1，数到 20 发一条然后清零 */
    Uint16 shareTicks;      /* 均流用的毫秒计数：数到 81 发一条；数到 40 先撤回上一句 */
    Uint16 scopeTicks;      /* 录波限速：存满之后每毫秒加 1，数到 3 才发一包 */
    Uint16 scopeWait;       /* 录波这一包干等/被拒绝的次数。SendScope 大约 3 毫秒来一次，100 次约 300 毫秒 */
    Uint16 initRetryTicks;  /* 芯片出错后的重试计数：5 毫秒加 1，数到 20（100 毫秒）重新初始化 */
} CanCommState_t;

static CanCommState_t s_st;             /* 账本本体。没写初始值，C 语言会把这种静态变量上电清成 0 */
volatile uint32_t g_u32CanShareTxOk;    /* 均流真发出去多少次。volatile=别让编译器自作主张把这个数优化掉，外面可能随时来读 */
volatile uint32_t g_u32CanShareTxMiss;  /* 均流没发出去多少次。失败多，多半是总线挤或者掉线 */

/* ============================================================================
 * 查一下某个发货位上的货寄到没有（均流、录波两处共用；汇报不走这里）
 * 打个比方：8 字节放进硬件快递柜、按下发送键之后，要等硬件在签收本上打勾才算真寄出去。
 * 这个函数就是去翻签收本。
 * 返回值：0 = 还没消息（没放过货，或硬件还在忙）
 *         1 = 寄到了
 *         2 = 有结果了，但是没寄到（被撤回或被打断）
 * buf  : 问几号发货位
 * ok   : 成功次数加到这个数里；传 0 表示“不用计数”
 * miss : 失败次数加到这个数里；传 0 表示“不用计数”
 * ============================================================================ */
static Uint16 CanComm_TxSettle(Uint16 buf,
                               volatile uint32_t *ok,
                               volatile uint32_t *miss)
{
    /* 算出这个发货位在记账本上占哪一位。
     * buf=0 → 1（二进制 0001），buf=1 → 2（0010），buf=2 → 4（0100）。 */
    Uint16 bit = (Uint16)(1U << buf);

    /* 这一位本来就是 0：没往这个发货位放过货，没什么可查。 */
    if ((s_st.txPendMask & bit) == 0U)
    {
        return 0U;                    /* 0 = 还没消息 */
    }
    /* 硬件还没忙完（发送键还按着，或 CAN 不在能查询的状态）→ 记账先留着，下次再来。 */
    if (DabCan_TxReady(buf) == 0U)
    {
        return 0U;                    /* 0 = 还没消息 */
    }
    /* 有结果了。先把这一位划掉，避免下一拍把同一笔又算一次。
     * ~bit 是“除了这一位，其他位全是 1”，与一下就只清这一位。 */
    s_st.txPendMask = (Uint16)(s_st.txPendMask & (Uint16)(~bit));
    /* 翻签收本：非 0 表示有勾，这句真的上了总线。 */
    if (DabCan_TxSucceeded(buf) != 0U)
    {
        if (ok != 0)                  /* 调用者传了计数器才加；传 0 就跳过，免得写到地址 0 */
        {
            (*ok)++;                  /* 成功次数 +1 */
        }
        return 1U;                    /* 1 = 寄到了 */
    }
    if (miss != 0)                    /* 没勾，又确实有了结果：这句没出去 */
    {
        (*miss)++;                    /* 失败次数 +1 */
    }
    return 2U;                        /* 2 = 寄丢了 */
}

/* 上电只调一次。把本文件的计数清零，并按 NO_BMS 决定“现在能不能说话”。 */
void CanComm_Init(void)
{
    /* DataScope / uMdlAddMes / sCanMes 已由 init_global_data 清零；此处只置本模块态。 */
    memset(&s_st, 0, sizeof(s_st));   /* &s_st 是账本的地址。整块写成 0，一句顶上九个 =0 */
    g_u32CanShareTxOk = 0U;           /* 均流成功次数从 0 开始 */
    g_u32CanShareTxMiss = 0U;         /* 均流失败次数从 0 开始 */

#if NO_BMS
    /* 开关现在是 1，编译器只保留下一行。独立机：直接标“报号完成”，CAN 开机就能说话。
     * 号本身这里不填，上电清零后 uIndex 就是 0。 */
    uMdlAddMes.bCalIDCmd = ADDRcmd_end;
#else
    /* 只有把上面的 NO_BMS 改成 0，才会编译这一行：多机先标“等人报号”，报完才许说话。 */
    uMdlAddMes.bCalIDCmd = ADDRcmd_on;
#endif
}

/* 串口那边报完号，把号从这儿送进来。u16Addr = 给本机编的号。 */
void CanComm_SetLocalAddr(uint16_t u16Addr)
{
    /* 合法逻辑地址 0~recnum（协议允许首次地址 0）。
     * 旧注释举例“9~255 拒绝”，是按当时 recnum=8 来说的。
     * 代码真正比的是 recnum，这个常数改了，拒绝界限会跟着变。超出就保持原来的号。 */
    if (u16Addr > (uint16_t)recnum)
    {
        return;                       /* 号不合法，本函数什么都不改 */
    }

    /* 两种情况需要真正换号：号跟上次不一样，或者之前还处在“等人报号”。 */
    if ((uMdlAddMes.uIndex != u16Addr) ||
        (uMdlAddMes.bCalIDCmd != ADDRcmd_end))
    {
        /* 旧号可能还有一句均流话卡在发货位里，先撤掉，免得用旧门牌号喊出去。 */
        DabCan_CancelTx(CAN_TX_BUF_CMD);
        uMdlAddMes.uIndex = u16Addr;             /* 记下新号。之后拼门牌号都用它 */
        uMdlAddMes.bCalIDCmd = ADDRcmd_end;      /* 标“报号完成”，从这一拍起允许往外说 */
        CurShare_ResetPeers();                   /* 换号后，以前记的其他机器名单作废，重新收集 */
    }
}

/* 录波状态一键清零（= 收工，重新等下一次“开始录”的口令）
 * 【为什么要先关中断】录波的几个记数是 EPWM10 中断在写、这里要清。
 * 两边同时改一个数，可能清到一半被中断写回旧值。所以先关中断，一口气清完再打开。 */
static void CanComm_ScopeRearm(void)
{
    /* 关中断，并把“刚才是开还是关”存进 intm，一会儿原样恢复。 */
    uint16_t intm = __disable_interrupts();
    DataScope.uCurrent_Tran_subscript = 0U;   /* 上传进度：下一个要发的点，回到 0 */
    DataScope.uCurrent_Save_subscript = 0U;   /* 存储进度：下一个要存的点，回到 0 */
    DataScope.uPreTriggerIdx          = 0U;   /* “事发之前”那个转圈格子，写指针回到 0 */
    DataScope.uTran_CMD               = 0U;   /* 0 = 没在录波，回到待命 */
    __restore_interrupts(intm);               /* 中断恢复成关之前的样子，不要误开或误关 */
}

/* ============================================================================
 * 录波数据一包包往上传（数据都在 DataScope 里，存满 900 点就锁住不再写，安心读）
 * 【录波是什么】EPWM10 中断每个开关周期记 4 路采样的一个点。
 *   触发前的最后 64 个点留在“事发之前”的小转圈格里。
 *   存满 900 点后停笔，这里再一包包发出去。
 * 【怎么发】一句话 8 字节 = 同一时刻的 4 路波形，每路 1 个 16 位数。
 *   发完一条要等硬件签收才发下一条；大约 300 毫秒还发不出去就整轮放弃，绝不卡死。
 * 【点号藏门牌号里】包的序号放进门牌号的高位（低 8 位固定是 SCOPEID）。
 *   上位机按门牌号排序就是波形顺序，先到后到都不怕。
 * 本函数大约每 3 毫秒被叫一次，不是每 1 毫秒。所以里面的“100 次”约等于 300 毫秒。
 * ============================================================================ */
static void CanComm_SendScope(void)
{
    Uint16 u16Point;                  /* 这次要发第几个点，0~899 */
    Uint16 u16Slot;                   /* 这个点存在数组的第几格。前 64 点不是按点号直接存的 */
    Uint16 u0, u1, u2, u3;            /* 同一时刻 4 路波形各自的值 */
    Uint16 settle;                    /* 查签收的结果：0 没消息，1 寄到，2 寄丢 */
    Uint16 tx[8];                     /* 要发的 8 个字节。每个元素这里只用低 8 位 */

    /* 没报号（或号非法）就一个字都不发：不然几台机器同号说话，信号打架全下线。 */
    if ((uMdlAddMes.bCalIDCmd != ADDRcmd_end) ||      /* 还没报到“可以说话” */
        (uMdlAddMes.uIndex > (Uint16)recnum))          /* 或号比最大机号还大 */
    {
        return;                       /* 离开。不发，也不改录波进度 */
    }

    /* 记账本上录波这一位还是 1：上一包放进发货位了，还没翻到签收。 */
    if ((s_st.txPendMask & (Uint16)(1U << CAN_TX_BUF_SCOPE)) != 0U)
    {
        /* 去翻上一包的签收。这里传 0,0：录波的成败不记进那两个均流计数器。 */
        settle = CanComm_TxSettle(CAN_TX_BUF_SCOPE, 0, 0);
        if (settle == 0U)                             /* 硬件还在寄，这拍不能发新的 */
        {
            if (++s_st.scopeWait >= CAN_SCOPE_TX_MAX_TICKS)   /* 干等次数先加 1，再看够不够 100 */
            {
                DabCan_CancelTx(CAN_TX_BUF_SCOPE);    /* 让硬件把卡着的那包撤了 */
                /* 撤完自己把记账划掉。TxSettle 没划，因为刚才它看到的是“还没结果”。 */
                s_st.txPendMask = (Uint16)(s_st.txPendMask &
                                           (Uint16)(~(1U << CAN_TX_BUF_SCOPE)));
                s_st.scopeWait = 0U;                  /* 等待计数归零，给下一轮用 */
                CanComm_ScopeRearm();                 /* 整轮录波作废重来。宁可重来，也不在这一包上卡死 */
            }
            return;                                   /* 不管放没放弃，这拍都不再发新包 */
        }
        s_st.scopeWait = 0U;                          /* 有结果了（成功或失败），干等计数清掉 */
        if (settle == 1U)                             /* 上一包真寄出去了，进度才能往前走 */
        {
            DataScope.uCurrent_Tran_subscript++;      /* 点号 +1，下一次发下一个点 */
            if (DataScope.uCurrent_Tran_subscript >= (Uint16)SCOPENUM)   /* SCOPENUM 一般就是 900 */
            {
                CanComm_ScopeRearm();                 /* 900 个点全发完，收工，等下次录波口令 */
                return;
            }
        }
        /* 走到这里说明上一包寄丢了（结果=2）。点号不动，落到下面把同一包再发一遍。 */
    }

    u16Point = DataScope.uCurrent_Tran_subscript;     /* 读出当前要发的点号 */
    u16Slot  = u16Point;                              /* 先假设格子号就等于点号（触发之后的点是按顺序存的） */
    if (u16Point < (Uint16)PRE_TRIGGER_NUM)           /* 前 64 个点是“事发之前”的点，存在一个 64 格的转圈数组里 */
    {
        /* 转圈格：写满 64 格就回头覆盖，永远留着最新的 64 个。
         * 真实格子 = 触发那一刻写到哪 + 点号，再和 63 做按位与，结果永远落在 0~63。
         * 和 63 按位与，效果等于除以 64 取余数，但不用做除法。 */
        u16Slot = (Uint16)((DataScope.uPreTriggerIdx + u16Point) & PRE_TRIGGER_MASK);
    }

    u0 = (Uint16)DataScope.uDataScope0[u16Slot];      /* 第 1 路，这个时刻的采样 */
    u1 = (Uint16)DataScope.uDataScope1[u16Slot];      /* 第 2 路 */
    u2 = (Uint16)DataScope.uDataScope2[u16Slot];      /* 第 3 路 */
    u3 = (Uint16)DataScope.uDataScope3[u16Slot];      /* 第 4 路 */

    /* 装 8 字节信封。每个 16 位数拆成 2 个字节，高字节在前，4 路依次放在 0/2/4/6。 */
    CAN_DAT_PUT_BE16(tx, 0, u0);
    CAN_DAT_PUT_BE16(tx, 2, u1);
    CAN_DAT_PUT_BE16(tx, 4, u2);
    CAN_DAT_PUT_BE16(tx, 6, u3);

    /* 请求发送。发货位被占、或硬件不收，DabCan_Send 返回 0。
     * 门牌号 = SCOPEID 占低 8 位，点号左移 8 位后并进去。
     * BORAD_TO = 点名，只发给上位机，不喊给所有机器。名字拼写是工程里原有的，不是 BOARD。 */
    if (DabCan_Send(CAN_TX_BUF_SCOPE,
                    CAN_ID_MAKE(SCOPEID | ((uint32_t)u16Point << 8),
                                uMdlAddMes.uIndex, BORAD_TO, ADDRcmd_end),
                    tx) == 0U)
    {
        /* 硬件没受理。不是“发出去又失败”，而是根本没放进发货位，所以也不记账。 */
        if (++s_st.scopeWait >= CAN_SCOPE_TX_MAX_TICKS)
        {
            s_st.scopeWait = 0U;
            CanComm_ScopeRearm();             /* 连着约 300 毫秒都塞不进去，放弃这轮，防卡死 */
        }
        return;                               /* 这拍结束。点号不变，下次还发这个点 */
    }
    s_st.scopeWait = 0U;                      /* 受理成功，干等计数清零 */
    /* 记一笔“货已放进录波发货位”。下一次进来要先查签收，查完才许发下一包。 */
    s_st.txPendMask = (Uint16)(s_st.txPendMask | (Uint16)(1U << CAN_TX_BUF_SCOPE));
}

/* ============================================================================
 * 0x20 在线改参数
 * 【信封里装什么】8 个字节：
 *   [0]     = 0x20，暗号，说明这是改参数（分拣函数已经看过，这里不再看）
 *   [1..2]  = 改参数表的第几格，高字节在前
 *   [3..5]  = 这里不用
 *   [6..7]  = 改成什么值，高字节在前
 * 【干嘛用】上位机不用重新烧程序，运行中直接改 CfgParam 里的任何一个 16 位参数。
 * 【不要和汇报通道号搞混】这里的格子号是参数表下标；0x11 的通道号是另一套编号。
 * ============================================================================ */
static void CanComm_Cmd_0x20(const Uint16 *dat)   /* dat 指向收到的 8 个字节，本函数只读不改这 8 个 */
{
    /* 把参数表当成一排 16 位格子。指针指向第 0 格。
     * 两层 volatile：告诉编译器这些格子可能被别的地方同时看，写了就要真的写进内存。 */
    volatile Uint16 *pDevCfgParam = (volatile Uint16 *)(volatile void *)&CfgParam;
    /* 参数表一共多少格。超出这个数的下标绝对不能写，否则会把旁边的内存写坏。 */
    Uint16 DevParamSize  = (Uint16)(sizeof(CfgParam) / sizeof(Uint16));
    Uint16 uiRevindex    = CAN_DAT_BE16(dat, 1);    /* 从第 1、第 2 字节读出“改第几格” */
    Uint16 uiRevvalue;                              /* 等边界检查通过后再读新值 */
    uint16_t intm;                                  /* 等下关中断时，用来记住原来的中断开关 */

    if (uiRevindex >= DevParamSize)                 /* 号码超出格数 → 整句丢弃 */
    {
        return;
    }
    uiRevvalue = CAN_DAT_BE16(dat, 6);              /* 从第 6、第 7 字节读出新值 */
    pDevCfgParam[uiRevindex] = uiRevvalue;          /* 写进那一格。这一句就是改参数本身 */

    if (uiRevindex == 0U)                           /* 第 0 格是系统命令：开机、停机、切模式都靠它 */
    {
        SM_SyncSysCmd();                            /* 写完马上通知状态机，让它这一拍就看到新命令 */
    }

    /* 录波口令：这一格非 0 就表示“请录一次”。
     * 这里没有核对“刚才改的下标是不是录波那一格”，而是看这一格现在是不是非 0。
     * 正常使用时，只有上位机把 ScopeTrigCmd 写成非 0，这里才会进来。
     * 写 0 不会进这个 if，所以写 0 没有动作。 */
    if (CfgParam.ScopeTrigCmd != 0U)
    {
        CfgParam.ScopeTrigCmd = 0U;                 /* 先把口令清掉。写一次只该录一次，清掉才不会反复触发 */
        intm = __disable_interrupts();              /* 关中断：下面两个记数中断也在写 */
        if (DataScope.uTran_CMD == 0U)              /* 现在没在录，才接这单。正录着就把这句口令丢掉，不排队 */
        {
            /* 前 64 点（事发之前）视为已经备好，存储进度从 64 接着往后写，直到 900。 */
            DataScope.uCurrent_Save_subscript = PRE_TRIGGER_NUM;
            DataScope.uTran_CMD               = 1U; /* 1 = 正在录。中断看到它才开始存点 */
        }
        __restore_interrupts(intm);                 /* 无论接没接这单，都要把中断恢复 */
    }
}

/* ============================================================================
 * 0x11 汇报 —— 每个通道收成一个 16 位小编码，省程序空间；报出去的数跟老版本一样
 * 【一个编码怎么拆】
 *   高 4 位 = 这个数怎么拼（6 种拼法）
 *   低 12 位 = 它在 g_CanMon（要汇报的变量大合集）里排第几格；软件信息则是小表下标
 * 【六种拼法】
 *   PAIR  = 从这一格起连拿两格，拼成 32 位。名字只是起点，紧挨着的下一格也会一起发出去
 *   PAIR0 = 只拿一格，高 16 位补 0
 *   U32   = 这一格本身就是 32 位整数，连 4 个字节整块拿
 *   U16Z  = 只拿 16 位，前面补 0，放大成 32 位
 *   F32   = 小数（float）原样搬比特，不做单位换算
 *   SOFT  = 不从 g_CanMon 拿，改查编译时间、版本号那张小表
 * 【变量名后缀就是单位】数字 100 在不同后缀下意思不同：
 *   _dV       = 0.1 伏，100 表示 10.0 伏（例 4000 = 400.0 伏）
 *   _cV       = 0.01 伏，100 表示 1.00 伏
 *   _cA       = 0.01 安，100 表示 1.00 安
 *   _W        = 1 瓦
 *   _dC       = 0.1 摄氏度，100 表示 10.0 度
 * 【通道个数】表里是 0x00 到 0x2C，共 45 个。旧注释写过 46，以这张表和 sizeof 为准。
 * ============================================================================ */
#define TELE_PAIR   (0U)      /* 拼法 0：两格拼 32 位 */
#define TELE_PAIR0  (1U)      /* 拼法 1：一格，高 16 位补 0 */
#define TELE_U32    (2U)      /* 拼法 2：32 位整数整块拿 */
#define TELE_U16Z   (3U)      /* 拼法 3：16 位零扩展成 32 位 */
#define TELE_F32    (4U)      /* 拼法 4：小数原样搬 */
#define TELE_SOFT   (5U)      /* 拼法 5：软件信息小表 */

/* 这个字段在大合集里排第几格：字段起始字节 ÷ 2。2 是因为一格 Uint16 占 2 个字节。 */
#define TELE_WOFF(field) \
    ((Uint16)(offsetof(CanMonitorData_t, field) / sizeof(Uint16)))
/* 拼法放高 4 位，格数放低 12 位，合成一个 16 位编码。0x0FFF 挡住格数，防止挤进高 4 位。 */
#define TE(kind, field) \
    ((Uint16)(((Uint16)(kind) << 12) | (TELE_WOFF(field) & 0x0FFFU)))
/* 软件信息没有字段偏移，低 12 位直接写小表下标。 */
#define TES(idx) \
    ((Uint16)(((Uint16)TELE_SOFT << 12) | ((Uint16)(idx) & 0x0FFFU)))

static const uint32_t c_TeleSoft[2] =   /* 通道 0x21、0x22 要报的两个固定数，不随运行变化 */
{
    (uint32_t)SOFTER_TIME,              /* 下标 0：编译时间戳 */
    (uint32_t)SOFTER_VER                /* 下标 1：软件版本号 */
};

/* 【编译期的保险丝】PAIR 会读“这一格和紧挨着的下一格”。
 * 下面三行在编译时检查：该挨着的字段如果被人挪开了，数组长度会变成 -1，编译直接失败。
 * 它们不占运行空间，程序跑起来时不存在。 */
typedef char tele_adj_00[(TELE_WOFF(ADC.vbusPcs_dV) == TELE_WOFF(ADC.vbat_dV) + 1U) ? 1 : -1];
typedef char tele_adj_1d[(TELE_WOFF(RealAlarm.alarm) == TELE_WOFF(RealAlarm.fastfault) + 1U) ? 1 : -1];
typedef char tele_adj_20[(TELE_WOFF(SaveAlarm.savealarm) == TELE_WOFF(SaveAlarm.savefastfault) + 1U) ? 1 : -1];

/* 通道总表：第 N 行就是通道号 N。快慢名单里的数字，就是来这里查的行号。 */
static const Uint16 c_TeleCh[] =
{
    TE(TELE_PAIR,  ADC.vbat_dV),                 /* 0x00 电池电压。低 16 位是 vbat_dV，高 16 位是紧挨着的下一格 */
    TE(TELE_PAIR,  ADC.vbus1_dV),                /* 0x01 母线 1 电压，同样是相邻两格拼成 32 位 */
    TE(TELE_PAIR,  ADC.vmBus_dV),                /* 0x02 低半字是母线电压，高半字是低压侧电流（有符号，0.1 A/码） */
    TE(TELE_PAIR,  ADC.iout1_cA),                /* 0x03 输出 1 电流 */
    TE(TELE_PAIR,  ADC.pout1_W),                 /* 0x04 输出 1 功率 */
    TE(TELE_PAIR,  ADC.tempInductor_dC),         /* 0x05 电感温度 */
    TE(TELE_PAIR,  ADC.tempHeatsink_dC),         /* 0x06 散热器温度 */
    TE(TELE_PAIR,  LoopCtrl.vLoop1_Err_cV),      /* 0x07 电压环 1 误差 */
    TE(TELE_PAIR,  LoopCtrl.vLoop2_Err_cV),      /* 0x08 电压环 2 误差 */
    TE(TELE_PAIR,  LoopCtrl.vLoop1_DutyFf),      /* 0x09 电压环 1 前馈占空比 */
    TE(TELE_PAIR,  LoopCtrl.iLoop1_Err_cA),      /* 0x0A 电流环 1 误差 */
    TE(TELE_PAIR,  LoopCtrl.iLoop2_Err_cA),      /* 0x0B 电流环 2 误差 */
    TE(TELE_PAIR,  LoopCtrl.iLoop1_DutyFf),      /* 0x0C 电流环 1 前馈占空比 */
    TE(TELE_PAIR,  Setpoint.voutSet_dV),         /* 0x0D 输出电压给定 */
    TE(TELE_PAIR,  Setpoint.vbus1Ref_dV),        /* 0x0E 母线 1 电压基准 */
    TE(TELE_PAIR0, Setpoint.vbus1Cmd_dV),        /* 0x0F 母线 1 命令值。只要一格，高 16 位恒为 0 */
    TE(TELE_PAIR,  Setpoint.vbus2Ref_dV),        /* 0x10 母线 2 电压基准 */
    TE(TELE_PAIR0, Setpoint.vbus2Cmd_dV),        /* 0x11 母线 2 命令值。高 16 位恒为 0 */
    TE(TELE_PAIR,  Setpoint.iCharSet_cA),        /* 0x12 充电电流给定 */
    TE(TELE_PAIR,  Setpoint.iReCharSet_cA),      /* 0x13 回馈电流给定 */
    TE(TELE_PAIR,  Setpoint.droopCur_dv),        /* 0x14 下垂（均流）调节量 */
    TE(TELE_PAIR,  PowerLimit.bmsCharPowSet_W),  /* 0x15 BMS 下发的充电功率限值 */
    TE(TELE_PAIR,  PowerLimit.sysMaxChgPow_W),   /* 0x16 系统最大充电功率 */
    TE(TELE_PAIR,  PowerLimit.tempLimChar_W),    /* 0x17 温度限制下的充电功率 */
    TE(TELE_PAIR,  PowerLimit.ibatLimChar_cA),   /* 0x18 充电电流限值 */
    TE(TELE_PAIR,  Status.runFlag.all),          /* 0x19 运行状态字 */
    TE(TELE_PAIR,  Status.canRecCnt),            /* 0x1A CAN 收条数 */
    TE(TELE_U32,   RealAlarm.slowfault1),        /* 0x1B 实时慢故障字。字段本身是 32 位，整块拿 */
    TE(TELE_U16Z,  RealAlarm.alarm),             /* 0x1C 实时报警字。只拿 16 位，高位补 0 */
    TE(TELE_PAIR,  RealAlarm.fastfault),         /* 0x1D 实时快故障字。低 16 位是它，高 16 位是紧挨着的 alarm */
    TE(TELE_U32,   SaveAlarm.saveslowfault1),    /* 0x1E 掉电保存的慢故障字，32 位整块拿 */
    TE(TELE_U16Z,  SaveAlarm.savealarm),         /* 0x1F 掉电保存的报警字，16 位补 0 */
    TE(TELE_PAIR,  SaveAlarm.savefastfault),     /* 0x20 掉电保存的快故障字。高 16 位是紧挨着的 savealarm */
    TES(0),                                      /* 0x21 编译时间戳，查 c_TeleSoft[0] */
    TES(1),                                      /* 0x22 软件版本号，查 c_TeleSoft[1] */
    TE(TELE_F32,   utest1),                      /* 0x23 调试看数的变量 1，小数原样搬 */
    TE(TELE_F32,   utest2),                      /* 0x24 调试看数的变量 2 */
    TE(TELE_F32,   utest3),                      /* 0x25 调试看数的变量 3 */
    TE(TELE_F32,   utest4),                      /* 0x26 调试看数的变量 4 */
    TE(TELE_F32,   utest5),                      /* 0x27 调试看数的变量 5 */
    TE(TELE_F32,   utest6),                      /* 0x28 调试看数的变量 6 */
    TE(TELE_F32,   utest7),                      /* 0x29 调试看数的变量 7 */
    TE(TELE_F32,   utest8),                      /* 0x2A 调试看数的变量 8 */
    TE(TELE_PAIR,  LoopCtrl.vLoop_Ref_dV),       /* 0x2B 电压环给定值 */
    TE(TELE_PAIR,  LoopCtrl.iLoop1_Ff_cA)        /* 0x2C 电流环 1 前馈电流。最后一行没有逗号 */
};

/* 一共多少通道，自动数。按上面的表是 45。以后加减行，这行不用手改。 */
#define TELE_CH_NUM  (sizeof(c_TeleCh) / sizeof(c_TeleCh[0]))

/* 报一个通道号，按编码表把对应的数挖出来，拼成 32 位交出去。
 * 整数就是数值；小数交出去的是它的原始比特，上位机按约定再还原成小数。 */
static uint32_t CanComm_PackTele(Uint16 ch)     /* ch = 通道号，也就是 c_TeleCh 的行号 */
{
    /* 把大合集 g_CanMon 当成一排 16 位格子，base 指向第 0 格。只读。 */
    const Uint16 *base = (const Uint16 *)(const void *)&g_CanMon;
    Uint16 enc;       /* 这一行的 16 位编码 */
    Uint16 kind;      /* 编码高 4 位：用哪种拼法 */
    Uint16 off;       /* 编码低 12 位：从第几格开始拿 */
    CHANGTO_FLOAT cf; /* 同一个 32 位抽屉的三种看法：整个整数 / 高低两个 16 位 / 一个小数 */

    cf.f_32 = 0U;     /* 先整抽屉清零。查不到、或 PAIR0 的高 16 位，就保持 0 */
    if (ch >= (Uint16)TELE_CH_NUM)     /* 通道号超出表 → 没法查 */
    {
        return 0U;                     /* 报 0。上位机看到不明通道是 0，就知道没有这个数 */
    }

    enc  = c_TeleCh[ch];              /* 按通道号查编码 */
    kind = (Uint16)(enc >> 12);       /* 右移 12 位，高 4 位落到最低，得到拼法 0~5 */
    off  = (Uint16)(enc & 0x0FFFU);   /* 只留下低 12 位，得到格子号或软件小表下标 */

    switch (kind)                     /* 按拼法把数挖出来。对不上任何一种就保持刚才的 0 */
    {
        case TELE_PAIR:               /* 两格拼一个 32 位：这一格当低 16 位，下一格当高 16 位 */
            cf.u16.lo = base[off];
            cf.u16.hi = base[off + 1U];
            break;                    /* 跳出 switch，不要再掉进下一种拼法 */
        case TELE_PAIR0:              /* 只要一格。高 16 位刚才清过，仍然是 0 */
            cf.u16.lo = base[off];
            break;
        case TELE_U32:                /* 从这一格的地址起，按 32 位整数读 4 个字节 */
            cf.f_32 = *(const uint32_t *)(const void *)&base[off];
            break;
        case TELE_U16Z:               /* 16 位格子零扩展：高 16 位是 0，低 16 位是原值 */
            cf.f_32 = (uint32_t)base[off];
            break;
        case TELE_F32:                /* 从这一格起按小数读。写进 all，比特叠在同一个抽屉里 */
            cf.all = *(const float *)(const void *)&base[off];
            break;
        case TELE_SOFT:               /* 软件信息：低 12 位是小表下标，不是 g_CanMon 的格子 */
            if (off < 2U)             /* 小表只有 2 项，下标 0 和 1 才合法 */
            {
                cf.f_32 = c_TeleSoft[off];
            }
            break;                    /* 下标越界就保持 0 */
        default:                      /* 拼法只有 0~5，正常走不到。留着是为了开关写全 */
            break;
    }
    return cf.f_32;                   /* 交出抽屉里的 32 位。小数通道交出的是小数的原始比特 */
}

/* 每 20 毫秒来一次，发一条 0x11 汇报。这条不记账、不等签收：塞不进就丢掉，20 毫秒后还有下一条。 */
static void CanComm_Cmd_0x11(void)
{
    Uint16 uiRevValueTYP;             /* 这条要报的通道号 */
    uint32_t u32Payload;              /* 按编码表挖出来的 32 位数 */
    Uint16 tx[8];                     /* 要发的 8 个字节 */

    /* 没报号不发：不然几台机器用同一个号报不同的数，信号打架。 */
    if ((uMdlAddMes.bCalIDCmd != ADDRcmd_end) ||
        (uMdlAddMes.uIndex > (Uint16)recnum))
    {
        return;
    }

    /* 汇报发货位还忙着 → 这条算了。不排队，因为 20 毫秒后还会再来一条新的。 */
    if (DabCan_TxReady(CAN_TX_BUF_WATCH) == 0U)
    {
        return;
    }

    /* 3:1 穿插挑通道。ratioCnt 的最后两位是 0、1、2 时报快名单，是 3 时报慢名单。
     * 也就是第 1、2、3 条快，第 4 条慢，然后重复。两张名单各自到头就回第 0 个。 */
    if ((s_st.ratioCnt & 0x03U) != 0x03U)
    {
        uiRevValueTYP = c_FastChList[s_st.fastIdx++];   /* 先取出当前这个，再把下标 +1 */
        if (s_st.fastIdx >= FAST_CH_NUM)                 /* 下标已经走到表外面 */
        {
            s_st.fastIdx = 0U;                          /* 回到第 0 个，开始下一圈 */
        }
    }
    else
    {
        uiRevValueTYP = c_SlowChList[s_st.slowIdx++];   /* 这一条轮到慢名单 */
        if (s_st.slowIdx >= SLOW_CH_NUM)
        {
            s_st.slowIdx = 0U;                          /* 慢名单也是到头就转圈 */
        }
    }
    s_st.ratioCnt++;                  /* 条数 +1。它是 16 位数，加满后从 0 再来，最后两位的 4 拍规律不变 */

    u32Payload = CanComm_PackTele(uiRevValueTYP);   /* 把这个通道的数挖出来 */

    tx[0] = CAN_TELEMETRY_CMD;                        /* [0] = 暗号。宏的值按协议就是 0x11 */
    tx[1] = (Uint16)((uiRevValueTYP >> 8) & 0xFFU);   /* [1] = 通道号的高字节。通道号现在都小于 256，所以这里通常是 0 */
    tx[2] = (Uint16)(uiRevValueTYP & 0xFFU);          /* [2] = 通道号的低字节 */
    tx[3] = 0x00U;                                    /* [3] 空着，协议约定填 0 */
    tx[4] = (Uint16)((u32Payload >> 24) & 0xFFU);     /* [4] 32 位数的最高字节 */
    tx[5] = (Uint16)((u32Payload >> 16) & 0xFFU);     /* [5] 次高字节 */
    tx[6] = (Uint16)((u32Payload >> 8)  & 0xFFU);     /* [6] 次低字节 */
    tx[7] = (Uint16)(u32Payload & 0xFFU);             /* [7] 最低字节。四个字节合起来仍是那个 32 位数 */

    /* 发出去。返回值用 (void) 明确丢掉：忙就丢了这条，不记账。
     * 门牌底号是 WATCHID，点名发给上位机。 */
    (void)DabCan_Send(CAN_TX_BUF_WATCH,
                      CAN_ID_MAKE(WATCHID, uMdlAddMes.uIndex, BORAD_TO, ADDRcmd_end),
                      tx);
}

/* ============================================================================
 * 收到一条消息后的分拣。
 * 能到这儿的，只有硬件放行的 WATCHID / AVERID 两类门牌号，别的在芯片里就被扔掉了。
 * 这里不检查“报没报号”：没报号只是不许往外说，别人喊来的话仍然处理。
 * ============================================================================ */
static void CanComm_ParseFrame(const DATACanType *pMsg)   /* pMsg 指向一整条消息：门牌号 + 8 字节 */
{
    if (pMsg->CanId.bit.ADDR == WATCHID)              /* 门牌底号是 WATCH：这是上位机那边的话 */
    {
        /* 三个条件都要满足才改参数：
         *   1. 要么喊给所有人，要么点名点的正好是我
         *   2. 点名时，门牌号里的逻辑地址等于我的 uIndex
         *   3. 第 0 字节是暗号 0x20
         * 没报号时 uIndex 通常是 0，所以“点名给 0 号”在报号前也会被当成给我的。 */
        if (((pMsg->CanId.bit.PTP == BORAD_ALL) ||
             ((pMsg->CanId.bit.PTP == BORAD_TO) &&
              (pMsg->CanId.bit.LogADDR == uMdlAddMes.uIndex))) &&
            (pMsg->CanData.Dat[0] == 0x20U))
        {
            CanComm_Cmd_0x20(pMsg->CanData.Dat);      /* 执行改参数。Dat 就是那 8 个字节 */
        }
    }
    /* 不是 WATCH，再看是不是别人的均流话：底号 AVER，而且第 0 字节是 0x41。 */
    else if ((pMsg->CanId.bit.ADDR == AVERID) && (pMsg->CanData.Dat[0] == 0x41U))
    {
        /* 交给均流模块。LogADDR 是“谁发的”。返回值是这句算不算有效，累进收条统计。 */
        sCanMes.uCanRec_count += CurShare_Rx41((Uint16)pMsg->CanId.bit.LogADDR,
                                               pMsg->CanData.Dat);
    }
    /* 既不是给本机的 0x20，也不是 0x41：静默丢掉。没有 else，函数直接结束。 */
}

/* 每 1 毫秒来一次。这一拍最多做三件事：到点汇报、到点发一包录波、到点发均流。
 * 顺序不能随便换：先处理汇报和录波，再结算上一句均流，最后才决定要不要发新的均流。 */
void CanComm_Task_Tx_1ms(void)
{
    uint32_t u32ShareId;              /* 等下拼出来的均流门牌号 */
    Uint16   tx[8];                   /* 均流话的 8 字节，真正内容由均流模块填 */

    /* 先加 1 再比较。数到 20 就清零并发一条汇报。
     * 不用“除以 20 取余数”，因为这颗芯片做除法慢；数到点清零也不会把节拍数乱。 */
    if (++s_st.unum >= CAN_TELEMETRY_PERIOD_MS)
    {
        s_st.unum = 0U;               /* 清零重数。下一拍从 1 开始，所以周期正好 20 毫秒 */
        CanComm_Cmd_0x11();           /* 发一条汇报。里面若发现没报号或发货位忙，会自己返回 */
    }

    /* 两个条件都成立才上传：已经在录，而且 900 点已经存满。没存满就只录不发。 */
    if ((DataScope.uTran_CMD != 0U) &&
        (DataScope.uCurrent_Save_subscript >= (Uint16)SCOPENUM))
    {
        if (++s_st.scopeTicks >= 3U)  /* 限速：存满之后每 3 毫秒才发一包。900 包大约 2.7 秒 */
        {
            s_st.scopeTicks = 0U;     /* 清零，再数 3 毫秒 */
            CanComm_SendScope();      /* 发下一包，或去查上一包的签收 */
        }
    }

    /* 每毫秒都翻一次均流签收本。寄到了 ok+1，寄丢了 miss+1，还没结果就什么都不加。 */
    (void)CanComm_TxSettle(CAN_TX_BUF_CMD,
                           &g_u32CanShareTxOk, &g_u32CanShareTxMiss);

    ++s_st.shareTicks;                /* 均流毫秒计数 +1。它在上面的签收查询之后才加 */
    if (s_st.shareTicks == CAN_SHARE_TX_MAX_MS)   /* 正好数到 40，不是大于 40。一拍只会进来一次 */
    {
        /* 叫硬件把均流发货位里的货撤掉。这里不改记账本。
         * 如果句子已经签收，上一步已经把账划掉了，再撤一个空位通常无事。
         * 如果还没结果，账先留着，等以后某一拍 TxSettle 看到结果，再记成功或失败。 */
        DabCan_CancelTx(CAN_TX_BUF_CMD);
    }
    if (s_st.shareTicks >= CAN_SHARE_PERIOD_MS)   /* 数到 81。正常情况下这一拍它正好等于 81 */
    {
        s_st.shareTicks = 0U;                     /* 先清零。40 毫秒超时就是从这一拍之后再数 40 下 */
        if (CurShare_FillTx41(tx) != 0U)          /* 让均流模块装 8 字节。返回 0 表示现在没东西可发 */
        {
            /* 广播门牌号：底号 AVERID，带本机号，BORAD_ALL = 喊给所有人。 */
            u32ShareId = CAN_ID_MAKE(AVERID, uMdlAddMes.uIndex, BORAD_ALL, ADDRcmd_end);
            /* 两个条件都要真：上一句已经查完（记账位是 0），而且硬件受理了这句。 */
            if (((s_st.txPendMask & (Uint16)(1U << CAN_TX_BUF_CMD)) == 0U) &&
                (DabCan_Send(CAN_TX_BUF_CMD, u32ShareId, tx) != 0U))
            {
                /* 记一笔。下一毫秒开始，TxSettle 会来翻这句的签收。 */
                s_st.txPendMask = (Uint16)(s_st.txPendMask | (Uint16)(1U << CAN_TX_BUF_CMD));
            }
            else
            {
                /* 没发成：要么上一句还占着发货位，要么硬件这次不收。失败 +1，81 毫秒后再试。 */
                g_u32CanShareTxMiss++;
            }
        }
        /* FillTx41 返回 0：这一轮本来就没话要说，不加失败次数。 */
    }
}

/* 把一个收件筐里的消息尽量取空。先来的先取。fifo 是筐的编号，不是消息本身。 */
static void CanComm_PollRxFifo(uint32_t fifo)
{
    Uint16 i;                         /* 循环计数。一次最多取“筐的深度”那么多条，防止死循环 */
    DATACanType frame;                /* 取出的一条消息，临时放这里 */
    DAB_CAN_RX_RESULT result;         /* 取的结果：空了、是好消息、或是别的结果 */

    for (i = 0U; i < CAN_RX_FIFO_DEPTH; i++)   /* 筐最多这么深，所以最多循环这么多次 */
    {
        result = DabCan_Recv(fifo, &frame);    /* 取一条，放进 frame。&frame 是“放结果的地址” */
        if (result == DAB_CAN_RX_EMPTY)
        {
            break;                             /* 取空了。break 只跳出 for，不是 return 到更外层 */
        }
        if (result == DAB_CAN_RX_VALID)
        {
            CanComm_ParseFrame(&frame);        /* 好消息送去分拣。坏消息不进这个 if，循环继续取下一条 */
        }
    }
}

/* 每 1 毫秒来一次，在发送任务之前。两个筐都取一遍：先命令，后均流。 */
void CanComm_Task_Rx(void)
{
    CanComm_PollRxFifo(CAN_RX_FIFO_WATCH);  /* 筐 0：上位机的话，里面我们只认 0x20 */
    CanComm_PollRxFifo(CAN_RX_FIFO_AVER);   /* 筐 1：其他机器的均流话，里面我们只认 0x41 */
}

/* 每 5 毫秒来一次：给 CAN 芯片做体检。出错且没在初始化时，满 100 毫秒重新初始化一次。 */
void CanComm_Task_5ms(void)
{
    DabCan_CheckState();              /* 体检。总线掉线后芯片自己能做的恢复，在这个函数里做 */

    if (g_u16DabCanInitError == 0U)   /* 错误码是 0：这一拍是好的 */
    {
        s_st.initRetryTicks = 0U;     /* 重试计数清零。以后再出错，要从头数满 100 毫秒 */
        return;                       /* 好的时候不做别的 */
    }
    if (DabCan_InitBusy() != 0U)      /* 上一次重新初始化还没走完。它是分几步做的，不能叠着再来一次 */
    {
        s_st.initRetryTicks = 0U;     /* 正在初始化就算“已经在处理”，计数不清着攒 */
        return;
    }
    if (++s_st.initRetryTicks >= CAN_INIT_RETRY_TICKS)   /* 出错、又闲着：先加 1，数满 20 次 */
    {
        s_st.initRetryTicks = 0U;     /* 清零，好让下一次失败再等一个 100 毫秒 */
        DabCan_Reinit();              /* 重新初始化一次。这一步不会堵死 1 毫秒任务，剩下的步以后再走 */
    }
}
