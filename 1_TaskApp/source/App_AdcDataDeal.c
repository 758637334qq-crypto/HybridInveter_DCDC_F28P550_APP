/*************************************************************************************************
 * App_AdcDataDeal.c — ADC 采样池 + DAB 直流四档慢滤波
 *
 * 硬件 SOC/双触发/均分在 ConfigChip_AdcInit；RESULT 别名在 App_AdcDataDeal.h（ADRESULT_*）
 * 本文件：池清零 + Task_1ms（慢通道换算 + 四档低通 τ=1/10/100/400ms）；陷波见 Interrupt_Notch2f
 *************************************************************************************************/
#include "Includes.h"
#include "App_DabModel.h"   /* DAB_BAT_VOLT_MIN：电池电压合法区间 */

/* 零点平均的倒数(编译期常量) */
#define ADC_CURR_ZERO_INV   (1.0f / (float)ADC_CURR_ZERO_N)

/* 全局采样池：全工程只在这一处定义（含采样数据 + 校准参数） */
volatile ST_ADC_POOL stADC;

static Uint16 s_u16BatVoltSeeded;

/* 用瞬时值并行推进四档一阶低通：y += NEW * (x - y)，保证直流增益严格为 1 */
static inline void AdcLpf3Update(volatile ST_ADC_LPF3 *pFilt, float32 fIn)
{
    float32 y;

    y = pFilt->f32Filt1ms;
    pFilt->f32Filt1ms   = y + ADC_DAB_FILT_1MS_NEW   * (fIn - y);
    y = pFilt->f32Filt10ms;
    pFilt->f32Filt10ms  = y + ADC_DAB_FILT_10MS_NEW  * (fIn - y);
    y = pFilt->f32Filt100ms;
    pFilt->f32Filt100ms = y + ADC_DAB_FILT_100MS_NEW * (fIn - y);
    y = pFilt->f32Filt400ms;
    pFilt->f32Filt400ms = y + ADC_DAB_FILT_400MS_NEW * (fIn - y);
}

void AdcCtrlInit(void)
{
    /* 整池清零，避免上电垃圾值进控制/滤波状态；电流零点回到中点 */
    memset((void *)&stADC, 0, sizeof(stADC));
    s_u16BatVoltSeeded = 0U;
    stADC.CurrOffset.f32Idd1 = BUS_CURR_MID_ADC;
    stADC.CurrOffset.f32Idd2 = BUS_CURR_MID_ADC;
}

/**
 * 电流过零点校准（中点偏置采样）
 *
 * 前提：EPWM 时基已跑（SOCA 在刷新），功率级封波 / 零电流。
 * 做法：IDD1、IDD2 各累加 ADC_CURR_ZERO_N 次 raw，平均写入 offset；
 *       ISR：I = (RESULT − offset) × BUS_CURR_RATIO。
 * 若均值偏离中点过大（硬件异常），保留 BUS_CURR_MID_ADC 不覆盖。
 */
void Adc_CalibCurrZero(void)
{
    Uint16 i;
    float sum1 = 0.0f;
    float sum2 = 0.0f;
    float avg1;
    float avg2;

    for (i = 0U; i < ADC_CURR_ZERO_N; i++)
    {
        /* >1 个开关周期，保证双 SOCA 至少各刷新一次（50 kHz→20 µs） */
        DEVICE_DELAY_US(30U);
        sum1 += (float)ADRESULT_IDD1_ADC;
        sum2 += (float)ADRESULT_IDD2_ADC;
    }

    avg1 = sum1 * ADC_CURR_ZERO_INV;
    avg2 = sum2 * ADC_CURR_ZERO_INV;

    /* 合理窗：中点 ±180 码（约 ±3 A @ 0.01665 A/码），防止带残流/运放异常被吸收为零点 */
    if ((avg1 > (BUS_CURR_MID_ADC - 180.0f)) && (avg1 < (BUS_CURR_MID_ADC + 180.0f)))
    {
        stADC.CurrOffset.f32Idd1 = avg1;
    }
    if ((avg2 > (BUS_CURR_MID_ADC - 180.0f)) && (avg2 < (BUS_CURR_MID_ADC + 180.0f)))
    {
        stADC.CurrOffset.f32Idd2 = avg2;
    }
}

/**
 * 1ms：慢通道换算（BusVolt1/2、Pcs、BatVolt、BatCurr）+ 四档低通
 */
void AdcDabFilt1ms(void)
{
    float iAbs;

    /* 慢观测量：码×RATIO 放 1ms，不进 ISR（RATIO=ADC_V_PER_CODE/K） */
    stADC.BusVolt1.f32IsrResult   = (float)ADRESULT_VBUS1_ADC * VBUS12_VOLT_RATIO; /* C1：gain/K_vbus12 */
    stADC.BusVolt2.f32IsrResult   = (float)ADRESULT_VBUS2_ADC * VBUS12_VOLT_RATIO; /* B11 */
    stADC.PcsBusVolt.f32IsrResult = (float)ADRESULT_PCS_VBUS * VMBUS_VOLT_RATIO;  /* B4：同 VMBUS 的 K */
    stADC.BatVolt.f32IsrResult    = (float)ADRESULT_VDC_ADC * BAT_VOLT_RATIO;     /* C10：gain/K_bat */

    AdcLpf3Update(&stADC.BusVolt1.Filt, stADC.BusVolt1.f32IsrResult);
    AdcLpf3Update(&stADC.BusVolt2.Filt, stADC.BusVolt2.f32IsrResult);
    AdcLpf3Update(&stADC.VmBusVolt.Filt, stADC.VmBusVolt.f32IsrResult);

    AdcLpf3Update(&stADC.PcsBusVolt.Filt, stADC.PcsBusVolt.f32IsrResult);
    if (stADC.PcsBusVolt.Filt.f32Filt10ms < 0.0f)
    {
        stADC.PcsBusVolt.Filt.f32Filt10ms = 0.0f;
    }

    AdcLpf3Update(&stADC.BusCurr1.Filt, stADC.BusCurr1.f32IsrResult);
    AdcLpf3Update(&stADC.BusCurr2.Filt, stADC.BusCurr2.f32IsrResult);

    {
        const float32 f32BatVolt = (stADC.BatVolt.f32IsrResult > 0.0f) ? stADC.BatVolt.f32IsrResult : 0.0f;

        /* 电池电压四档滤波首拍直接用实测值播种，消除上电从 0V 爬升；
         * 不做欠压门槛钳位，保留真实欠压/断线值供下游 10ms 快拦截与 100ms 慢保护判定。 */
        if (s_u16BatVoltSeeded == 0U)
        {
            stADC.BatVolt.Filt.f32Filt1ms   = f32BatVolt;
            stADC.BatVolt.Filt.f32Filt10ms  = f32BatVolt;
            stADC.BatVolt.Filt.f32Filt100ms = f32BatVolt;
            stADC.BatVolt.Filt.f32Filt400ms = f32BatVolt;
            s_u16BatVoltSeeded = 1U;
        }
        else
        {
            AdcLpf3Update(&stADC.BatVolt.Filt, f32BatVolt);
        }
    }

    /* BatCurr：1/Vbat 用 10ms Vbat；端口电流并=和、串=平均，再 ×VM×1/Vbat */
    Dab_Ctrl_InvBatVoltUpdate();
    {
        float iPort = stADC.BusCurr1.Filt.f32Filt1ms + stADC.BusCurr2.Filt.f32Filt1ms;

        if (stRelay.mode == (Uint16)RELAY_MODE_SERIES)
        {
            iPort *= 0.5f;
        }
        stADC.BatCurr.f32IsrResult =
            iPort * stADC.VmBusVolt.Filt.f32Filt1ms * g_stDabIsrState.f32InvBatVolt;
    }
    AdcLpf3Update(&stADC.BatCurr.Filt, stADC.BatCurr.f32IsrResult);

    /* 功率粗估：并 VM×|I1+I2|；串 VM×(|I1|+|I2|)/2（幅值平均，防极性反了冲掉） */
    if (stRelay.mode == (Uint16)RELAY_MODE_SERIES)
    {
        float i1 = stADC.BusCurr1.Filt.f32Filt400ms;
        float i2 = stADC.BusCurr2.Filt.f32Filt400ms;

        if (i1 < 0.0f) { i1 = -i1; }
        if (i2 < 0.0f) { i2 = -i2; }
        iAbs = 0.5f * (i1 + i2);
    }
    else
    {
        iAbs = stADC.BusCurr1.Filt.f32Filt400ms + stADC.BusCurr2.Filt.f32Filt400ms;
        if (iAbs < 0.0f)
        {
            iAbs = -iAbs;
        }
    }
    stADC.f32BusPowerFilt = stADC.VmBusVolt.Filt.f32Filt400ms * iAbs;
}
