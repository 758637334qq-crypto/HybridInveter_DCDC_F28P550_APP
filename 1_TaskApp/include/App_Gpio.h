/*************************************************************************************************
 * App_Gpio.h  —  数字输出调用层（继电器 / 驱动使能 / 软启）
 * 脚号与复用配置在 ConfigChip_BoardCfg；本模块只 writePin。
 *************************************************************************************************/
#ifndef APP_GPIO_H_
#define APP_GPIO_H_

#include "f28x_project.h"
#include "ConfigChip_BoardCfg.h"

void AppGpio_Init(void);              /* 上电后拉低功率侧 */
void AppGpio_PowerSafeOff(void);
void AppGpio_SafeOff(void);           /* 功率侧 + 加热膜全关 */

void AppGpio_K_pre_gpio26_Set(Uint16 on);   /* 预充继电器（DR_SOFT_RLY，串预充电阻 R_pre） */
void AppGpio_K_main_gpio55_Set(Uint16 on);  /* 主继电器（DR_BUS+_RLY，旁路 K_pre + R_pre） */
void AppGpio_K_ser_gpio11_Set(Uint16 on);   /* 串联继电器（DR_BUS2-_RLY，连 BUS1- <-> BUS2+） */
void AppGpio_K_parP_gpio33_Set(Uint16 on);  /* 并联正继电器（DR_BUS2+_RLY，连总正 <-> BUS2+） */
void AppGpio_K_parN_gpio60_Set(Uint16 on);  /* 并联负继电器（DR_BUS1-_RLY，连 BUS1- <-> 总负） */
void AppGpio_DrvEnSet(Uint16 on);
void AppGpio_FanSet(Uint16 on);
Uint16 AppGpio_FanFaultRead(void);
void AppGpio_I2cWpSet(Uint16 on);

#endif /* APP_GPIO_H_ */
