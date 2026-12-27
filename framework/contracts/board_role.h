/** @file board_role.h
 * @brief 传统源文件的角色互斥约束。角色只决定板间分工，不推断硬件型号。
 */
#ifndef ROBOT_BOARD_ROLE_H
#define ROBOT_BOARD_ROLE_H

/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义! */
#if !defined(MC02_PROFILE_BENCH_SAFE) && !defined(ONE_BOARD) && !defined(CHASSIS_BOARD) && !defined(GIMBAL_BOARD)
#define ONE_BOARD
#endif


// 检查是否出现主控板定义冲突,只允许一个开发板定义存在,否则编译会自动报错
#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

#endif /* ROBOT_BOARD_ROLE_H */
