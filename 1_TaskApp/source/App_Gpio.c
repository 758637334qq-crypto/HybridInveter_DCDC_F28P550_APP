/*************************************************************************************************
 * App_Gpio.c  —  数字输出调用层（只写电平，不配脚）
 *************************************************************************************************/
#include "Includes.h"

void AppGpio_Init(void)
{
    AppGpio_PowerSafeOff();
}

void AppGpio_PowerSafeOff(void)
{
    GPIO_writePin(K_pre_gpio26, 0U);
    GPIO_writePin(K_main_gpio55, 0U);
    GPIO_writePin(K_ser_gpio11, 0U);
    GPIO_writePin(K_parP_gpio33, 0U);
    GPIO_writePin(K_parN_gpio60, 0U);
    GPIO_writePin(BOARD_GPIO_DRV_EN, 0U);
}

void AppGpio_SafeOff(void)
{
    AppGpio_PowerSafeOff();
    HeatFilm_Off();
    GPIO_writePin(BOARD_GPIO_FAN_CTRL, 0U);
}

/*------------------------------------------------------------------------------
 * 函数：AppGpio_K_pre_gpio26_Set
 * 说明：控制预充继电器脚（K_pre_gpio26，DR_SOFT_RLY，串预充电阻 R_pre）。
 * 参数：on — 0=断开，非 0=吸合
 * 返回：无
 *----------------------------------------------------------------------------*/
void AppGpio_K_pre_gpio26_Set(Uint16 on)
{
    GPIO_writePin(K_pre_gpio26, (on != 0U) ? 1U : 0U);
}

/*------------------------------------------------------------------------------
 * 函数：AppGpio_K_main_gpio55_Set
 * 说明：控制主继电器脚（K_main_gpio55，DR_BUS+_RLY，旁路 K_pre + R_pre）。
 * 参数：on — 0=断开，非 0=吸合
 * 返回：无
 *----------------------------------------------------------------------------*/
void AppGpio_K_main_gpio55_Set(Uint16 on)
{
    GPIO_writePin(K_main_gpio55, (on != 0U) ? 1U : 0U);
}

/*------------------------------------------------------------------------------
 * 函数：AppGpio_K_ser_gpio11_Set
 * 说明：控制串联继电器脚（K_ser_gpio11，DR_BUS2-_RLY，连 BUS1- <-> BUS2+）。
 * 参数：on — 0=断开，非 0=吸合
 * 返回：无
 *----------------------------------------------------------------------------*/
void AppGpio_K_ser_gpio11_Set(Uint16 on)
{
    GPIO_writePin(K_ser_gpio11, (on != 0U) ? 1U : 0U);
}

/*------------------------------------------------------------------------------
 * 函数：AppGpio_K_parP_gpio33_Set
 * 说明：控制并联正继电器脚（K_parP_gpio33，DR_BUS2+_RLY，连总正 <-> BUS2+）。
 * 参数：on — 0=断开，非 0=吸合
 * 返回：无
 *----------------------------------------------------------------------------*/
void AppGpio_K_parP_gpio33_Set(Uint16 on)
{
    GPIO_writePin(K_parP_gpio33, (on != 0U) ? 1U : 0U);
}

/*------------------------------------------------------------------------------
 * 函数：AppGpio_K_parN_gpio60_Set
 * 说明：控制并联负继电器脚（K_parN_gpio60，DR_BUS1-_RLY，连 BUS1- <-> 总负）。
 * 参数：on — 0=断开，非 0=吸合
 * 返回：无
 *----------------------------------------------------------------------------*/
void AppGpio_K_parN_gpio60_Set(Uint16 on)
{
    GPIO_writePin(K_parN_gpio60, (on != 0U) ? 1U : 0U);
}

void AppGpio_DrvEnSet(Uint16 on)
{
    GPIO_writePin(BOARD_GPIO_DRV_EN, (on != 0U) ? 1U : 0U);
}

/*------------------------------------------------------------------------------
 * 函数：AppGpio_FanSet
 * 说明：控制风扇开关脚（GPIO5，FAN_ON/OFF）。非 0 拉高，0 拉低。
 * 参数：on — 0=关风扇，非 0=开风扇
 * 返回：无
 *----------------------------------------------------------------------------*/
void AppGpio_FanSet(Uint16 on)
{
    GPIO_writePin(BOARD_GPIO_FAN_CTRL, (on != 0U) ? 1U : 0U);
}

/*------------------------------------------------------------------------------
 * 函数：AppGpio_FanFaultRead
 * 说明：读风扇故障脚（GPIO9，FAN_FAULT）当前电平。
 * 参数：无
 * 返回：0=低电平，1=高电平
 *----------------------------------------------------------------------------*/
Uint16 AppGpio_FanFaultRead(void)
{
    return (GPIO_readPin(BOARD_GPIO_FAN_FAULT) != 0UL) ? 1U : 0U;
}

/*------------------------------------------------------------------------------
 * 函数：AppGpio_I2cWpSet
 * 说明：控制 EEPROM 写保护脚（GPIO52，I2C_WP）。非 0 拉高，0 拉低。
 * 参数：on — 0=拉低，非 0=拉高
 * 返回：无
 *----------------------------------------------------------------------------*/
void AppGpio_I2cWpSet(Uint16 on)
{
    GPIO_writePin(BOARD_GPIO_I2C_WP, (on != 0U) ? 1U : 0U);
}
