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
    GPIO_writePin(BOARD_GPIO_RELAY_BUS1P, 0U);
    GPIO_writePin(BOARD_GPIO_RELAY_BUS1N, 0U);
    GPIO_writePin(BOARD_GPIO_RELAY_BUS2P, 0U);
    GPIO_writePin(BOARD_GPIO_RELAY_BUS2N, 0U);
    GPIO_writePin(BOARD_GPIO_DRV_EN, 0U);
    GPIO_writePin(BOARD_GPIO_SOFT_RLY, 0U);
}

void AppGpio_SafeOff(void)
{
    AppGpio_PowerSafeOff();
    HeatFilm_Off();
    GPIO_writePin(BOARD_GPIO_FAN_CTRL, 0U);
}

void AppGpio_RelayBusSet(Uint16 on)
{
    Uint16 v = (on != 0U) ? 1U : 0U;
    GPIO_writePin(BOARD_GPIO_RELAY_BUS1P, v);
    GPIO_writePin(BOARD_GPIO_RELAY_BUS1N, v);
    GPIO_writePin(BOARD_GPIO_RELAY_BUS2P, v);
    GPIO_writePin(BOARD_GPIO_RELAY_BUS2N, v);
}

void AppGpio_SoftRlySet(Uint16 on)
{
    GPIO_writePin(BOARD_GPIO_SOFT_RLY, (on != 0U) ? 1U : 0U);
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
