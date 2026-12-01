/*************************************************************************************************
 * ConfigChip_BoardCfg.c  —  板级初始化（F28P550SG，双桥 DAB）
 * 资源表：6.2~10KWH_DSP资源配置表_F28P550SG.xlsx
 *************************************************************************************************/
#include "Includes.h"
#include "ConfigChip_DabPwmMap.h"

static void Board_InitPeripheralClocks(void)
{
    EALLOW;
    CpuSysRegs.PCLKCR0.bit.CPUTIMER2 = 1U;
    /* TBCLKSYNC 留给 EPWMStartTimer() 在全部软件初始化完成后唯一开启 */

    /* 桥1 */
    CpuSysRegs.PCLKCR2.bit.EPWM3  = 1U;
    CpuSysRegs.PCLKCR2.bit.EPWM10 = 1U;
    CpuSysRegs.PCLKCR2.bit.EPWM11 = 1U;
    CpuSysRegs.PCLKCR2.bit.EPWM12 = 1U;
    /* 桥2 */
    CpuSysRegs.PCLKCR2.bit.EPWM2  = 1U;
    CpuSysRegs.PCLKCR2.bit.EPWM4  = 1U;
    CpuSysRegs.PCLKCR2.bit.EPWM7  = 1U;
    CpuSysRegs.PCLKCR2.bit.EPWM9  = 1U;

    CpuSysRegs.PCLKCR10.bit.MCAN_A = 1U;
    CpuSysRegs.PCLKCR7.bit.SCI_A = 1U;   /* IPMOS 通讯 SCIA */
    CpuSysRegs.PCLKCR7.bit.SCI_B = 1U;   /* ARM 通讯 SCIB */
    CpuSysRegs.PCLKCR9.bit.I2C_B = 1U;   /* I2C_EEPROM I2CB */

    CpuSysRegs.PCLKCR13.bit.ADC_A = 1U;
    CpuSysRegs.PCLKCR13.bit.ADC_B = 1U;
    CpuSysRegs.PCLKCR13.bit.ADC_C = 1U;

    /* CMPSS：VMBUS_OVP / IDD1_OCP / IDD2_OCP */
    CpuSysRegs.PCLKCR14.bit.CMPSS1 = 1U;
    CpuSysRegs.PCLKCR14.bit.CMPSS2 = 1U;
    CpuSysRegs.PCLKCR14.bit.CMPSS4 = 1U;
    EDIS;
}

static void Board_InitAnalogReference(void)
{
    ASysCtl_setAnalogReferenceExternal(ASYSCTL_ANAREF_VREFHI_ADCA |
                                       ASYSCTL_ANAREF_VREFHI_ADCB |
                                       ASYSCTL_ANAREF_VREFHI_ADCC);
}

static void Board_CfgEpwmPin(uint32_t pinConfig, uint16_t gpio)
{
    GPIO_setPinConfig(pinConfig);
    GPIO_setPadConfig(gpio, GPIO_PIN_TYPE_STD);
    GPIO_setDirectionMode(gpio, GPIO_DIR_MODE_OUT);
}

static void Board_InitEpwmGpio(void)
{
    EALLOW;
    /* 桥1 BUS */
    Board_CfgEpwmPin(GPIO_62_EPWM10_A, DAB_GPIO_DH1_LH);
    Board_CfgEpwmPin(GPIO_63_EPWM10_B, DAB_GPIO_DH1_LL);
    Board_CfgEpwmPin(GPIO_20_EPWM12_A, DAB_GPIO_DH1_RH);
    Board_CfgEpwmPin(GPIO_21_EPWM12_B, DAB_GPIO_DH1_RL);
    /* 桥1 BAT */
    Board_CfgEpwmPin(GPIO_8_EPWM11_A,  DAB_GPIO_DL1_LH);
    Board_CfgEpwmPin(GPIO_4_EPWM11_B,  DAB_GPIO_DL1_LL);
    Board_CfgEpwmPin(GPIO_0_EPWM3_A,   DAB_GPIO_DL1_RH);
    Board_CfgEpwmPin(GPIO_1_EPWM3_B,   DAB_GPIO_DL1_RL);
    /* 桥2 BUS */
    Board_CfgEpwmPin(GPIO_12_EPWM7_A,  DAB_GPIO_DH2_LH);
    Board_CfgEpwmPin(GPIO_13_EPWM7_B,  DAB_GPIO_DH2_LL);
    Board_CfgEpwmPin(GPIO_16_EPWM9_A,  DAB_GPIO_DH2_RH);
    Board_CfgEpwmPin(GPIO_17_EPWM9_B,  DAB_GPIO_DH2_RL);
    /* 桥2 BAT */
    Board_CfgEpwmPin(GPIO_41_EPWM2_A,  DAB_GPIO_DL2_LH);
    Board_CfgEpwmPin(GPIO_40_EPWM2_B,  DAB_GPIO_DL2_LL);
    Board_CfgEpwmPin(GPIO_22_EPWM4_A,  DAB_GPIO_DL2_RH);
    Board_CfgEpwmPin(GPIO_7_EPWM4_B,   DAB_GPIO_DL2_RL);
    EDIS;
}

static void Board_InitMcanGpio(void)
{
    EALLOW;
    GPIO_setPinConfig(GPIO_31_MCANA_TX);
    GPIO_setPadConfig(BOARD_GPIO_MCAN_TX, GPIO_PIN_TYPE_STD);
    GPIO_setQualificationMode(BOARD_GPIO_MCAN_TX, GPIO_QUAL_ASYNC);
    GPIO_setDirectionMode(BOARD_GPIO_MCAN_TX, GPIO_DIR_MODE_OUT);

    GPIO_setPinConfig(GPIO_30_MCANA_RX);
    GPIO_setPadConfig(BOARD_GPIO_MCAN_RX, GPIO_PIN_TYPE_PULLUP);
    GPIO_setQualificationMode(BOARD_GPIO_MCAN_RX, GPIO_QUAL_ASYNC);
    GPIO_setDirectionMode(BOARD_GPIO_MCAN_RX, GPIO_DIR_MODE_IN);
    EDIS;
}

/* 管脚配置表：GPIO48/49=SCIA（IPMOS 通讯），GPIO14/15=SCIB（ARM 通讯） */
static void Board_InitSciGpio(void)
{
    EALLOW;
    /* SCIA：Pin7 TX / Pin8 RX */
    GPIO_setPinConfig(GPIO_48_SCIA_TX);
    GPIO_setPadConfig(BOARD_GPIO_SCIA_TX, GPIO_PIN_TYPE_STD);
    GPIO_setDirectionMode(BOARD_GPIO_SCIA_TX, GPIO_DIR_MODE_OUT);

    GPIO_setPinConfig(GPIO_49_SCIA_RX);
    GPIO_setPadConfig(BOARD_GPIO_SCIA_RX, GPIO_PIN_TYPE_PULLUP);
    GPIO_setQualificationMode(BOARD_GPIO_SCIA_RX, GPIO_QUAL_ASYNC);
    GPIO_setDirectionMode(BOARD_GPIO_SCIA_RX, GPIO_DIR_MODE_IN);

    /* SCIB：Pin96 TX / Pin95 RX */
    GPIO_setPinConfig(GPIO_14_SCIB_TX);
    GPIO_setPadConfig(BOARD_GPIO_SCIB_TX, GPIO_PIN_TYPE_STD);
    GPIO_setDirectionMode(BOARD_GPIO_SCIB_TX, GPIO_DIR_MODE_OUT);

    GPIO_setPinConfig(GPIO_15_SCIB_RX);
    GPIO_setPadConfig(BOARD_GPIO_SCIB_RX, GPIO_PIN_TYPE_PULLUP);
    GPIO_setQualificationMode(BOARD_GPIO_SCIB_RX, GPIO_QUAL_ASYNC);
    GPIO_setDirectionMode(BOARD_GPIO_SCIB_RX, GPIO_DIR_MODE_IN);
    EDIS;
}

/*------------------------------------------------------------------------------
 * 函数：Board_InitI2cGpio
 * 说明：把 GPIO50/GPIO51 复用成 I2CB 的 SDA/SCL，开漏加上拉给 EEPROM 用。
 * 参数：无
 * 返回：无
 *----------------------------------------------------------------------------*/
static void Board_InitI2cGpio(void)
{
    EALLOW;
    GPIO_setPinConfig(GPIO_50_I2CB_SDA);
    GPIO_setPadConfig(BOARD_GPIO_I2CB_SDA, GPIO_PIN_TYPE_PULLUP | GPIO_PIN_TYPE_OD);
    GPIO_setQualificationMode(BOARD_GPIO_I2CB_SDA, GPIO_QUAL_ASYNC);

    GPIO_setPinConfig(GPIO_51_I2CB_SCL);
    GPIO_setPadConfig(BOARD_GPIO_I2CB_SCL, GPIO_PIN_TYPE_PULLUP | GPIO_PIN_TYPE_OD);
    GPIO_setQualificationMode(BOARD_GPIO_I2CB_SCL, GPIO_QUAL_ASYNC);
    EDIS;
}

static void Board_CfgOutLow(uint32_t pinCfg, uint16_t gpio)
{
    GPIO_setPinConfig(pinCfg);
    GPIO_setPadConfig(gpio, GPIO_PIN_TYPE_STD);
    GPIO_writePin(gpio, 0U);
    GPIO_setDirectionMode(gpio, GPIO_DIR_MODE_OUT);
}

/* 全部数字 DO：复用/方向/初值；App 层只负责 writePin */
static void Board_InitDigitalOut(void)
{
    EALLOW;
    Board_CfgOutLow(GPIO_55_GPIO55, BOARD_GPIO_RELAY_BUS1P);
    Board_CfgOutLow(GPIO_60_GPIO60, BOARD_GPIO_RELAY_BUS1N);
    Board_CfgOutLow(GPIO_33_GPIO33, BOARD_GPIO_RELAY_BUS2P);
    Board_CfgOutLow(GPIO_11_GPIO11, BOARD_GPIO_RELAY_BUS2N);
    Board_CfgOutLow(GPIO_25_GPIO25, BOARD_GPIO_DRV_EN);
    Board_CfgOutLow(GPIO_26_GPIO26, BOARD_GPIO_SOFT_RLY);
    Board_CfgOutLow(GPIO_27_GPIO27, BOARD_GPIO_HEAT_PWM);
    Board_CfgOutLow(GPIO_56_GPIO56, BOARD_GPIO_HEAT_EN);
    Board_CfgOutLow(GPIO_52_GPIO52, BOARD_GPIO_I2C_WP);
    Board_CfgOutLow(GPIO_5_GPIO5,   BOARD_GPIO_FAN_CTRL);
    EDIS;
}

/*------------------------------------------------------------------------------
 * 函数：Board_InitDigitalIn
 * 说明：把数字输入脚配成普通输入，板子上已有外部下拉，这里不开内部上拉。
 * 参数：无
 * 返回：无
 *----------------------------------------------------------------------------*/
static void Board_InitDigitalIn(void)
{
    EALLOW;
    /* Pin90 FAN_FAULT：开 6 拍滤波防毛刺误报 */
    GPIO_setPinConfig(GPIO_9_GPIO9);
    GPIO_setPadConfig(BOARD_GPIO_FAN_FAULT, GPIO_PIN_TYPE_STD);
    GPIO_setQualificationMode(BOARD_GPIO_FAN_FAULT, GPIO_QUAL_6SAMPLE);
    GPIO_setDirectionMode(BOARD_GPIO_FAN_FAULT, GPIO_DIR_MODE_IN);
    EDIS;
}

/**
 * AGPIO/AIO → 模拟：先复用成 GPIO、关内部上拉并设成输入，再开模拟模式把数字输入缓冲关掉。
 * InitGpio() 会把 GPxAMSEL 写成 0 且跳过 GPxPUD；这里全部兜底，防软跳残留上拉或缓冲漏电。
 */
static void Board_CfgAdcPin(uint32_t pinCfg, uint16_t gpio)
{
    GPIO_setPinConfig(pinCfg);
    GPIO_setPadConfig(gpio, GPIO_PIN_TYPE_STD);
    GPIO_setDirectionMode(gpio, GPIO_DIR_MODE_IN);
    GPIO_setAnalogMode(gpio, GPIO_ANALOG_ENABLED);
}

/* 资源表里带 GPIO/AIO 号的模拟脚全部在此关掉数字缓冲 */
static void Board_InitAnalogGpio(void)
{
    EALLOW;
    /*
     * ADC/CMPSS 模拟脚：与 ConfigChip_AdcInit 三模块均分一致。
     * AIO 脚（A4/A5/A7/A8/B5/B11 等）也要开模拟 —— InitGpio() 已把缓冲打开。
     * 同网并联脚（如 A10/C10）只配一次即可。
     */
    Board_CfgAdcPin(GPIO_238_GPIO238, 238U); /* A12 / AIO238 → ADCA VMBUS_ADC（继电器 VM） */
    Board_CfgAdcPin(GPIO_248_GPIO248, 248U); /* C1  / AIO248 → ADCC VBUS1_ADC */
    Board_CfgAdcPin(GPIO_245_GPIO245, 245U); /* A7  / AIO245 → ADCA IDD1_ADC 首采 */
    Board_CfgAdcPin(GPIO_225_GPIO225, 225U); /* A4/B8 / AIO225 → ADCB IDD2_ADC 首采（采 B8） */
    Board_CfgAdcPin(GPIO_249_GPIO249, 249U); /* A5  / AIO249 → ADCA IDD1_OCP / CMPSS2 */
    Board_CfgAdcPin(GPIO_240_GPIO240, 240U); /* A8  / AIO240 → ADCA IDD2_OCP / CMPSS4 */
    Board_CfgAdcPin(GPIO_251_GPIO251, 251U); /* B11 / AIO251 → ADCB VBUS2_ADC */
    Board_CfgAdcPin(GPIO_230_GPIO230, 230U); /* A10/C10 → ADCC VDC_ADC（采 C10） */
    Board_CfgAdcPin(GPIO_236_GPIO236, 236U); /* B4/C8   → ADCB VPBUS_ADC（PCS端电压） */
    Board_CfgAdcPin(GPIO_252_GPIO252, 252U); /* B5  / AIO252 → ADCB VMBUS_OVP / CMPSS1 */

    Board_CfgAdcPin(GPIO_228_GPIO228, 228U); /* A6      → ADCA PACK_NTC */
    Board_CfgAdcPin(GPIO_226_GPIO226, 226U); /* B2/C6   → ADCC HV_NTC（采 C6） */
    Board_CfgAdcPin(GPIO_28_GPIO28,    28U); /* A16/C16 → ADCC BATT_NTC（采 C16） */
    Board_CfgAdcPin(GPIO_224_GPIO224, 224U); /* A2/C9   → ADCC MODEL2（采 C9） */
    Board_CfgAdcPin(GPIO_242_GPIO242, 242U); /* B3      → ADCB MODEL1（AGPIO，须开模拟） */
    Board_CfgAdcPin(GPIO_229_GPIO229, 229U); /* B9/C7 / AIO229 → ADCC MODEL3（采 C7） */
    Board_CfgAdcPin(GPIO_239_GPIO239, 239U); /* A14/B14 / AIO239 → ADCB MODEL4（采 B14） */

    /* 基准脚：只关数字缓冲，仍当 VREFHI/VREFLO 用，不要改成普通 GPIO 输出 */
    Board_CfgAdcPin(GPIO_234_GPIO234, 234U); /* VREFHI / AIO234 */
    Board_CfgAdcPin(GPIO_235_GPIO235, 235U); /* VREFLO / AIO235 */

    /* 表里「下拉、不用」的 AIO/AGPIO：InitGpio 打开了数字缓冲，这里关掉并关上拉 */
    Board_CfgAdcPin(GPIO_237_GPIO237, 237U); /* Pin20 A11/B10/C0 / AIO237 */
    Board_CfgAdcPin(GPIO_244_GPIO244, 244U); /* Pin21 B12/C2     / AIO244 */
    Board_CfgAdcPin(GPIO_232_GPIO232, 232U); /* Pin22 A1/B7      / AIO232 */
    Board_CfgAdcPin(GPIO_231_GPIO231, 231U); /* Pin23 A0/B15     / AIO231 */
    Board_CfgAdcPin(GPIO_227_GPIO227, 227U); /* Pin38 A9/GPIO227 */
    Board_CfgAdcPin(GPIO_253_GPIO253, 253U); /* Pin41 B0/C11/GPIO253 */
    Board_CfgAdcPin(GPIO_247_GPIO247, 247U); /* Pin42 C14/GPIO247 */
    EDIS;
}

/**
 * AGPIO 数字脚先关模拟：TI 的 Device_initGPIO() 每次启动都会清 AGPIOCTRLA/B，
 * 本工程改用 InitGpio() 后少了这一步。软跳（Boot → App 不复位）时若残留模拟位，
 * PWM/继电器脚会停在模拟侧（片上波形照跑、引脚不动）。这里按本板用途兜底一次。
 * GPIO28 是 BATT_NTC 模拟输入，不能清。
 */
static void Board_CfgAnalogPinsDigital(void)
{
    GPIO_setAnalogMode(11U, GPIO_ANALOG_DISABLED);  /* RELAY_BUS2N */
    GPIO_setAnalogMode(12U, GPIO_ANALOG_DISABLED);  /* EPWM7_A：桥2 BUS 左臂 */
    GPIO_setAnalogMode(13U, GPIO_ANALOG_DISABLED);  /* EPWM7_B：桥2 BUS 左臂 */
    GPIO_setAnalogMode(16U, GPIO_ANALOG_DISABLED);  /* EPWM9_A：桥2 BUS 右臂 */
    GPIO_setAnalogMode(17U, GPIO_ANALOG_DISABLED);  /* EPWM9_B：桥2 BUS 右臂 */
    GPIO_setAnalogMode(20U, GPIO_ANALOG_DISABLED);  /* EPWM12_A：桥1 BUS 右臂 */
    GPIO_setAnalogMode(21U, GPIO_ANALOG_DISABLED);  /* EPWM12_B：桥1 BUS 右臂 */
    GPIO_setAnalogMode(33U, GPIO_ANALOG_DISABLED);  /* RELAY_BUS2P */
    GPIO_setAnalogMode(41U, GPIO_ANALOG_DISABLED);  /* EPWM2_A：桥2 BAT 左臂（防软跳残留模拟位） */
}

void Board_Init(void)
{
    Board_CfgAnalogPinsDigital();   /* 先关残留模拟位，后面再按需打开 ADC 脚 */
    Board_InitPeripheralClocks();
    Board_InitAnalogReference();
    Board_InitDigitalOut();  /* 继电器 / DRV / 软启 / 加热膜 / 风扇 / I2C_WP：先拉低安全态，早于 PWM 复用 */
    Board_InitDigitalIn();   /* 风扇故障等数字输入 */
    Board_InitEpwmGpio();
    Board_InitMcanGpio();
    Board_InitSciGpio();
    Board_InitI2cGpio();
    Board_InitAnalogGpio();
    AppGpio_Init();          /* App：功率侧安全态 */
    HeatFilm_Init();         /* App：加热膜软件状态 */
}

void Board_LedToggle(void)
{
}

static void Board_PwmPinToGpioIn(uint32_t pinCfg, uint16_t gpio)
{
    GPIO_setPinConfig(pinCfg);
    GPIO_setPadConfig(gpio, GPIO_PIN_TYPE_STD);
    GPIO_setDirectionMode(gpio, GPIO_DIR_MODE_IN);
}

void Board_PrepareForBoot(void)
{
    uint16_t u16Wait = 0U;

    DAB_PWM_OstStop();
    DAB_PWM_Stop();

    AppGpio_SafeOff();

    /* 停掉周期中断源与时基、MCAN 退回 SW_INIT、清空 PIE/IER/IFR，
     * 防止软跳 Boot 后在 Boot 开 EINT 时冲回 APP 旧中断（软跳不复位外设） */
    EALLOW;
    CpuSysRegs.PCLKCR0.bit.TBCLKSYNC = 0U;
    EDIS;
    DAB_EPWM_MASTER_REGS.ETSEL.bit.INTEN   = 0U;
    DAB_EPWM_MASTER_REGS.ETSEL.bit.SOCAEN  = 0U;
    DAB_EPWM_MASTER_REGS.ETCLR.bit.INT     = 1U;
    DAB_EPWM_MASTER2_REGS.ETSEL.bit.SOCAEN = 0U;
    CpuTimer2Regs.TCR.all = 0x8010U;    /* 清 TIF + 关 TIE + TSS=1 停 100us 节拍 */
    MCAN_setOpMode(MCANA_DRIVER_BASE, MCAN_OPERATION_MODE_SW_INIT);
    InitPieCtrl();
    IER = 0x0000U;
    IFR = 0x0000U;

    /* 带超时等 SCIB 在途字节发完（上限 3ms 防死等），复位 FIFO 供 Boot 干净握手 */
    while ((ScibRegs.SCICTL2.bit.TXEMPTY == 0U) && (u16Wait < 30U))
    {
        DEVICE_DELAY_US(100U);
        u16Wait++;
    }
    ScibRegs.SCIFFTX.bit.TXFIFORESET = 0U;
    ScibRegs.SCIFFTX.bit.TXFIFORESET = 1U;
    ScibRegs.SCIFFRX.bit.RXFIFORESET = 0U;
    ScibRegs.SCIFFRX.bit.RXFIFORESET = 1U;

    EALLOW;
    /* PWM 脚改回普通输入，避免复位窗口误驱动；SCIB(GPIO14/15) 保留 ARM 通讯 */
    Board_PwmPinToGpioIn(GPIO_62_GPIO62, DAB_GPIO_DH1_LH);
    Board_PwmPinToGpioIn(GPIO_63_GPIO63, DAB_GPIO_DH1_LL);
    Board_PwmPinToGpioIn(GPIO_20_GPIO20, DAB_GPIO_DH1_RH);
    Board_PwmPinToGpioIn(GPIO_21_GPIO21, DAB_GPIO_DH1_RL);
    Board_PwmPinToGpioIn(GPIO_8_GPIO8,   DAB_GPIO_DL1_LH);
    Board_PwmPinToGpioIn(GPIO_4_GPIO4,   DAB_GPIO_DL1_LL);
    Board_PwmPinToGpioIn(GPIO_0_GPIO0,   DAB_GPIO_DL1_RH);
    Board_PwmPinToGpioIn(GPIO_1_GPIO1,   DAB_GPIO_DL1_RL);
    Board_PwmPinToGpioIn(GPIO_12_GPIO12, DAB_GPIO_DH2_LH);
    Board_PwmPinToGpioIn(GPIO_13_GPIO13, DAB_GPIO_DH2_LL);
    Board_PwmPinToGpioIn(GPIO_16_GPIO16, DAB_GPIO_DH2_RH);
    Board_PwmPinToGpioIn(GPIO_17_GPIO17, DAB_GPIO_DH2_RL);
    Board_PwmPinToGpioIn(GPIO_41_GPIO41, DAB_GPIO_DL2_LH);
    Board_PwmPinToGpioIn(GPIO_40_GPIO40, DAB_GPIO_DL2_LL);
    Board_PwmPinToGpioIn(GPIO_22_GPIO22, DAB_GPIO_DL2_RH);
    Board_PwmPinToGpioIn(GPIO_7_GPIO7,   DAB_GPIO_DL2_RL);
    EDIS;
}
