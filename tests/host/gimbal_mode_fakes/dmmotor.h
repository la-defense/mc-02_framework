#ifndef MC02_DMMOTOR_H
#define MC02_DMMOTOR_H

#include <stdint.h>
#include "motor_def.h"

typedef struct DMMotorInstance DMMotorInstance;

typedef enum
{
    DMMOTOR_STATUS_OK = 0,
    DMMOTOR_STATUS_QUEUED,
    DMMOTOR_STATUS_CANCELLED,
    DMMOTOR_STATUS_INVALID_PARAMETER,
    DMMOTOR_STATUS_INVALID_CONFIG,
    DMMOTOR_STATUS_NOT_REGISTERED,
    DMMOTOR_STATUS_NOT_READY,
    DMMOTOR_STATUS_BUSY,
    DMMOTOR_STATUS_RESOURCE_ERROR,
    DMMOTOR_STATUS_INVALID_VALUE,
} DMMotorStatus_t;

DMMotorInstance *DMMotorInit(const Motor_Init_Config_s *config);
DMMotorStatus_t DMMotorEnable(DMMotorInstance *motor);
DMMotorStatus_t DMMotorStop(DMMotorInstance *motor);
DMMotorStatus_t DMMotorSetRef(DMMotorInstance *motor, float ref);
DMMotorStatus_t DMMotorControlInit(void);

#endif
