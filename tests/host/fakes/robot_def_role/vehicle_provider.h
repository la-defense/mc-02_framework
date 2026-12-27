/** @file vehicle_provider.h
 * @brief 主机隔离测试替身。声明与正式车型提供方相同，数据由测试场景设置。
 */
#ifndef TEST_VEHICLE_PROVIDER_H
#define TEST_VEHICLE_PROVIDER_H

uint8_t VehicleConfigId(void);
const Robot_Config_s *VehicleConfigLoad(void);

#endif /* TEST_VEHICLE_PROVIDER_H */
