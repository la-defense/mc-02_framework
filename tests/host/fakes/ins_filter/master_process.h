/** @file master_process.h
 * @brief INS主机硬件替身入口，声明集中在ins_hardware.h；仅测试目标包含。
 */
#include "ins_hardware.h"
#include "../../../../framework/modules/communication/vision/vision_imu_sample.h"
VisionIMUSampleUpdateStatus_t VisionUpdateIMUSample(const VisionIMUSample_t *sample);
