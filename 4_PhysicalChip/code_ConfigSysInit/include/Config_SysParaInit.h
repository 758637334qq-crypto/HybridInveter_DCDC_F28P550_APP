/*************************************************************************************************
Copyright 2022, CELink Corporation.									                                    	*
VERSION:										                                            			*
File name:		Config_SysParaInit.h								                                       	*
Description:		System Parameters Initial.							                                				*
Update Date:			2026-12-01 按《1023采样计算_明文.xlsx》Sheet2；VREFHI=3.0 V									                                    			*
Writer:			zy									                                            	*
*************************************************************************************************/
/*------------------------------------------------------------------------------------------------
 * 2026-11-20 移植清理：删除 280039 旧平台遗留的未引用宏。
 * 2026-12-01 采样比例按《1023采样计算_明文.xlsx》Sheet2；管脚表 VREFHI=3VA（3.0 V）。
 *------------------------------------------------------------------------------------------------*/
#ifndef INCLUDE_CONFIG_SYSPARAINIT_H
#define INCLUDE_CONFIG_SYSPARAINIT_H

//--------------------------------------------
//     Generic define
//--------------------------------------------
#define NULL				0
#define FALSE				0
#define TRUE				1

#define ON    		1
#define OFF   		0

/*==== ADC 码 → 物理量：表里的 K + DSP 的 gain =================================
 * 表：《1023采样计算_明文.xlsx》Sheet2；VREFHI=管脚表 3VA=3.0 V。
 *
 * 两层含义别混：
 *   1) 实际比例 K（表「比例系数 E」×「转换系数 F」，电压 F=1 时 K=E）
 *      单位：电压是 Vadc/Vphys（无量纲增益）；电流是 Vadc/A，即 V/A。
 *      硬件调理只决定 K：Vadc = Vphys × K    或   Vadc = I × K + Vmid
 *   2) DSP ADC gain（每码多少伏）
 *      ADC_V_PER_CODE = VREFHI / 4096 = 3.0/4096
 *      码 → 口电压：Vadc = 码 × ADC_V_PER_CODE
 *
 * ISR 用的 RATIO（每码多少物理量）= ADC_V_PER_CODE / K
 *   电压：V = 码 × VOLT_RATIO
 *   电流：I = (码 − 中点码) × BUS_CURR_RATIO
 *
 * 表「采样范围」绿格（电流 ±34.09 A）不是 RATIO，是中点到满幅能表示的最大电流：
 *   范围 = (VREFHI − Vmid) / K = 2048 × BUS_CURR_RATIO
 *============================================================================*/

#define ADC_VREF_V              (3.0f)              /* 外基准 VREFHI = 3VA */
#define ADC_FULL_SCALE_CODE     (4096.0f)
#define ADC_V_PER_CODE          (ADC_VREF_V / ADC_FULL_SCALE_CODE)
/* DSP gain：3.0/4096 = 0.000732421875 V/码 */

/* --------------------------------------------------------------------------
 * 桥1/桥2 母线 VBUS1_ADC / VBUS2_ADC
 * 表：输入电阻 2059 k（499×3+240×2+82），反馈 10 k
 *   E = 10/2059 = 0.00485672656629432，F = 1 → K = E
 *   Vadc = Vbus × K
 *   VOLT_RATIO = ADC_V_PER_CODE / K ≈ 0.15080566 V/码
 *   满幅约 3.0/K ≈ 617.7 V（表采样范围）
 * -------------------------------------------------------------------------- */
#define VBUS12_SENSE_K          (0.00485672656629432f)   /* 实际比例 K = E×F */
#define VBUS12_SENSE_GAIN       (VBUS12_SENSE_K)         /* 同义，旧名保留 */
#define VBUS12_VOLT_RATIO       (ADC_V_PER_CODE / VBUS12_SENSE_K) /* ADC gain/K */

/* --------------------------------------------------------------------------
 * 中点 VMBUS、PCS 端 VPBUS、OVP（同网分压）
 * 表：输入电阻 3094 k（499×6+100），反馈 8.2 k
 *   E = 8.2/3094 = 0.002650290885585，F = 1 → K = E
 *   Vadc = Vbus × K
 *   VOLT_RATIO = ADC_V_PER_CODE / K ≈ 0.27635528 V/码
 *   满幅约 3.0/K ≈ 1131.95 V；CMPSS OVP 530 V 按 VDDA=3.3 V 算，DAC码 ≈ 1744（见 ConfigChip_CmpssInit.h）
 * -------------------------------------------------------------------------- */
#define VMBUS_SENSE_K           (0.002650290885585f)     /* 实际比例 K = E×F */
#define VMBUS_SENSE_GAIN        (VMBUS_SENSE_K)
#define VMBUS_VOLT_RATIO        (ADC_V_PER_CODE / VMBUS_SENSE_K) /* ADC gain/K */

/* --------------------------------------------------------------------------
 * 电池 BAT_ADC / VDC
 * 表：E = 1.5，F = 0.0574712643678161 → K = E×F = 0.08620689655
 *   Vadc = Vbat × K
 *   VOLT_RATIO = ADC_V_PER_CODE / K ≈ 0.00849609 V/码
 *   例：35 V → Vadc ≈ 3.017 V；满幅约 3.0/K ≈ 34.8 V
 * -------------------------------------------------------------------------- */
#define BAT_SENSE_K             (1.5f * 0.0574712643678161f) /* K = E×F */
#define BAT_SENSE_GAIN          (BAT_SENSE_K)
#define BAT_VOLT_RATIO          (ADC_V_PER_CODE / BAT_SENSE_K) /* ADC gain/K */

/* --------------------------------------------------------------------------
 * 桥电流 IDD1_ADC / IDD2_ADC（及 OCP 同增益链路）
 * 表：E = 1.1（22/10），F = 0.04，偏置 Vmid = 1.5 V
 *   K = E×F = 0.044 V/A
 *   Vadc = I × K + Vmid
 *     例：I=30 A → Vadc = 1.5 + 1.32 = 2.82 V（表「AD口电压」）
 *   BUS_CURR_RATIO = ADC_V_PER_CODE / K ≈ 0.01664595 A/码
 *   中点码 = 1.5/3.0×4096 = 2048
 *   表绿格采样范围 ±34.09090909 A = (3.0−1.5)/K = 2048×BUS_CURR_RATIO
 *   ISR：I = (码 − BUS_CURR_MID_ADC) × BUS_CURR_RATIO
 * -------------------------------------------------------------------------- */
#define BUS_CURR_SENSE_K        (1.1f * 0.04f)           /* K = 0.044 V/A */
#define BUS_CURR_SENSE_GAIN     (BUS_CURR_SENSE_K)
#define BUS_CURR_RATIO          (ADC_V_PER_CODE / BUS_CURR_SENSE_K) /* ADC gain/K，A/码 */
#define BUS_CURR_MID_V          (1.5f)                   /* 表偏置电压 */
#define BUS_CURR_MID_ADC        (BUS_CURR_MID_V / ADC_VREF_V * ADC_FULL_SCALE_CODE) /* 2048 */
#define BUS_CURR_RANGE_A        ((ADC_VREF_V - BUS_CURR_MID_V) / BUS_CURR_SENSE_K)
/* BUS_CURR_RANGE_A ≈ 34.090909 A，与表「采样范围」绿格同一数 */

/* 旧名兼容：BUS_VOLT_RATIO 现仅指中点/PCS；LOAD=电池 */
#define BUS_VOLT_RATIO          (VMBUS_VOLT_RATIO)
#define LOAD_VOLT_RATIO         (BAT_VOLT_RATIO)

#endif /* INCLUDE_CONFIG_SYSPARAINIT_H */
