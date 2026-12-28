/** @file usb_descriptors.c
 * @brief 单个 CDC-ACM 功能。开发板沿用 TinyUSB CDC 示例的实验 VID/PID，非量产分配。
 */
#include "board.h"
#include "tusb.h"

// IAD 把通信和数据两个接口组成一个虚拟串口；不要求专用上位机驱动。
static const tusb_desc_device_t device = {
    .bLength = sizeof(tusb_desc_device_t), .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200, .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON, .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE, .idVendor = 0xcafe, .idProduct = 0x4001,
    .bcdDevice = 0x0100, .iManufacturer = 1, .iProduct = 2, .iSerialNumber = 3,
    .bNumConfigurations = 1
};

static const uint8_t config[] = {
    TUD_CONFIG_DESCRIPTOR(1, 2, 0, TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN, 0, 100),
    TUD_CDC_DESCRIPTOR(0, 4, 0x81, 8, 0x02, 0x82, 64)
};

const uint8_t *tud_descriptor_device_cb(void) { return (const uint8_t *)&device; }

const uint8_t *tud_descriptor_configuration_cb(uint8_t index)
{
    return index == 0 ? config : NULL;
}

// TinyUSB 在控制传输完成前借用这段存储。USB 字符串描述符使用 UTF-16LE，长度按字节算。
const uint16_t *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
    static uint16_t data[32];
    static const char *const labels[] = {"", "MC-02", "Mecanum Infantry CDC", "", "SP Vision"};
    unsigned n = 0;
    if (index >= sizeof labels / sizeof labels[0]) return NULL;
    if (index == 0) {
        data[++n] = 0x0409;
    } else if (index == 3) {
        const char *hex = "0123456789ABCDEF";
        for (unsigned i = 0; i < 12; ++i) {
            unsigned octet = BoardUid(i);
            data[++n] = (uint16_t)hex[octet >> 4];
            data[++n] = (uint16_t)hex[octet & 15];
        }
    } else {
        const char *s = labels[index];
        while (*s && n < 31) data[++n] = (uint16_t)*s++;
    }
    data[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2u * n + 2u));
    return data;
}
