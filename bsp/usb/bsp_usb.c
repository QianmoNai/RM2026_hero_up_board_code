/**
 * @file bsp_usb.c
 * @author your name (you@domain.com)
 * @brief usb是单例bsp,因此不保存实例
 * @version 0.1
 * @date 2023-02-09
 *
 * @copyright Copyright (c) 2023
 *
 */

#include "bsp_usb.h"
#include "bsp_log.h"
#include "bsp_dwt.h"

// 全局变量存储回调函数指针和缓冲区指针
static USBCallback g_tx_callback = NULL;
static USBCallback g_rx_callback = NULL;
static uint8_t *g_usb_rx_buffer = NULL; // 指向USB接收缓冲区

uint8_t *USBInit(USB_Init_Config_s usb_conf)
{
    // 保存回调函数指针
    g_tx_callback = usb_conf.tx_cbk;
    g_rx_callback = usb_conf.rx_cbk;
    
    // 初始化USB并获取接收缓冲区指针
    g_usb_rx_buffer = CDCInitRxbufferNcallback(usb_conf.tx_cbk, usb_conf.rx_cbk);
    
    if (g_usb_rx_buffer != NULL) {
        LOGINFO("[USB] Initialization successful, rx_buffer: 0x%p", g_usb_rx_buffer);
    } else {
        LOGERROR("[USB] Initialization failed!");
    }
    
    return g_usb_rx_buffer;
}

void USBTransmit(uint8_t *buffer, uint16_t len)
{
    if (buffer != NULL && len > 0) {
        CDC_Transmit_HS(buffer, len);
    }
}

// 提供给外部访问USB接收缓冲区的接口
uint8_t *USBGetRxBuffer(void)
{
    return g_usb_rx_buffer;
}

// 提供给外部调用接收回调的接口
void USBInvokeRxCbk(uint16_t len)
{
    if (g_rx_callback != NULL) {
        g_rx_callback(len);
    }
}