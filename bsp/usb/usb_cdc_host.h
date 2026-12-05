/** @file usb_cdc_host.h
 * @brief 自瞄版查询CDC主机是否打开串口；只控制上行发送，不控制执行器许可。
 */
#ifndef MC02_USB_CDC_HOST_H
#define MC02_USB_CDC_HOST_H
#include <stdint.h>
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
/** @brief 主机置位DTR后返回1，断开或重新枚举后返回0。 */
uint8_t MC02CdcHostPortOpen(void);
#endif
#endif
