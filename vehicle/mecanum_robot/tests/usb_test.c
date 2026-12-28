/** @file usb_test.c
 * @brief 在普通主机上跑一次 CDC 枚举、握手、接管和故障回放。
 */
#include "usb_peer.h"

int main(void)
{
    PeerTest();
    return 0;
}
