#pragma once
#ifndef ROBOT_SENTRY_CONFIG_H
#define ROBOT_SENTRY_CONFIG_H

/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义! */
#define ONE_BOARD // 单板控制整车
// #define CHASSIS_BOARD //底盘板
// #define GIMBAL_BOARD  //云台板

#define VISION_USE_VCP  // 使用虚拟串口发送视觉数据
// #define VISION_USE_UART // 使用串口发送视觉数据

#define REMOTE_CONTROL_UART_HANDLE huart1 // VT03/VT13 图传遥控
// #define REMOTE_CONTROL_UART_HANDLE huart3 // DBUS 遥控

#define CHASSIS_TYPE_SWERVE

/* 机器人重要参数定义,注意根据不同机器人进行修改,浮点数需要以.0或f结尾,无符号以u结尾 */
// 云台参数
#define YAW_CHASSIS_ALIGN_ECD 2711  // 云台和底盘对齐指向相同方向时的电机编码器值,若对云台有机械改动需要修改
#define YAW_ECD_GREATER_THAN_4096 0 // ALIGN_ECD值是否大于4096,是为1,否为0;用于计算云台偏转角度
#define PITCH_HORIZON_ECD 3412      // 云台处于水平位置时编码器值,若对云台有机械改动需要修改
#define PITCH_MAX_ANGLE 0           // 云台竖直方向最大角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
#define PITCH_MIN_ANGLE 0           // 云台竖直方向最小角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
// 供弹参数
#define ONE_PIECE_DELTA_ANGLE 36    // 供弹一枚拨盘转动的距离,由机械设计图纸给出
#define REDUCTION_RATIO_INDEXER 36.0f // sentry 拨盘使用 M2006, 减速比为 36.0f
#define FEED_INDEXER_MOTOR_TYPE M2006
#define NUM_PER_CIRCLE 10            // 拨盘一圈的装载量
// 机器人底盘修改的参数,单位为mm(毫米)
#define WHEEL_BASE 350              // 纵向轴距(前进后退方向)
#define TRACK_WIDTH 300             // 横向轮距(左右平移方向)
#define CENTER_GIMBAL_OFFSET_X 0    // 云台旋转中心距底盘几何中心的距离,前后方向,云台位于正中心时默认设为0
#define CENTER_GIMBAL_OFFSET_Y 0    // 云台旋转中心距底盘几何中心的距离,左右方向,云台位于正中心时默认设为0
#define RADIUS_WHEEL 60             // 轮子半径
#define REDUCTION_RATIO_WHEEL 19.0f // 电机减速比,因为编码器量测的是转子的速度而不是输出轴的速度故需进行转换

#define GYRO2GIMBAL_DIR_YAW 1   // 陀螺仪数据相较于云台的yaw的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_PITCH 1 // 陀螺仪数据相较于云台的pitch的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_ROLL 1  // 陀螺仪数据相较于云台的roll的方向,1为相同,-1为相反
// 人机输入方向配置,只影响操作器输入映射,不影响IMU/电机/视觉方向
#define GIMBAL_RC_YAW_INPUT_SIGN 1
#define GIMBAL_RC_PITCH_INPUT_SIGN 1
#define GIMBAL_MOUSE_YAW_INPUT_SIGN 1
#define GIMBAL_MOUSE_PITCH_INPUT_SIGN -1

// 底盘电机CAN配置
#define CHASSIS_CAN_BUS hfdcan1
#define CHASSIS_MOTOR_LF_ID 1  // 左前
#define CHASSIS_MOTOR_RF_ID 2  // 右前
#define CHASSIS_MOTOR_LB_ID 4  // 左后
#define CHASSIS_MOTOR_RB_ID 3  // 右后

// 云台电机CAN配置
#define GIMBAL_YAW_CAN_BUS hfdcan1
#define GIMBAL_YAW_MOTOR_ID 6
#define GIMBAL_PITCH_CAN_BUS hfdcan2
#define GIMBAL_PITCH_MOTOR_ID 7

// 供弹机构电机CAN配置
#define FEED_CAN_BUS hfdcan2
#define FEED_ROLLER_L_ID 1  // 左滚轮
#define FEED_ROLLER_R_ID 2  // 右滚轮
#define FEED_INDEXER_ID 3      // 拨盘

// 电机正反转配置 (MOTOR_DIRECTION_NORMAL=0, MOTOR_DIRECTION_REVERSE=1)
#define GIMBAL_YAW_MOTOR_REVERSE MOTOR_DIRECTION_NORMAL
#define GIMBAL_PITCH_MOTOR_REVERSE MOTOR_DIRECTION_NORMAL
#define CHASSIS_MOTOR_LF_REVERSE MOTOR_DIRECTION_NORMAL
#define CHASSIS_MOTOR_RF_REVERSE MOTOR_DIRECTION_NORMAL
#define CHASSIS_MOTOR_LB_REVERSE MOTOR_DIRECTION_NORMAL
#define CHASSIS_MOTOR_RB_REVERSE MOTOR_DIRECTION_NORMAL
#define FEED_ROLLER_L_REVERSE MOTOR_DIRECTION_NORMAL
#define FEED_ROLLER_R_REVERSE MOTOR_DIRECTION_NORMAL  // 与左滚轮同向
#define FEED_INDEXER_REVERSE MOTOR_DIRECTION_NORMAL

// 底盘运动参数
#define CHASSIS_ROTATE_SPEED 4000.0f  // 小陀螺模式旋转速度
#define CHASSIS_RC_MOVE_RATIO_X 10.0f // 遥控器模式底盘前后移动速度系数
#define CHASSIS_RC_MOVE_RATIO_Y 10.0f // 遥控器模式底盘左右移动速度系数
#define CHASSIS_KB_MOVE_SPEED_X 300.0f // 键鼠模式底盘前后移动速度
#define CHASSIS_KB_MOVE_SPEED_Y 300.0f // 键鼠模式底盘左右移动速度

// PID参数 - 底盘
#define CHASSIS_SPEED_PID_KP 10.0f
#define CHASSIS_SPEED_PID_KI 0.0f
#define CHASSIS_SPEED_PID_KD 0.0f
#define CHASSIS_SPEED_PID_INT_LIMIT 3000.0f
#define CHASSIS_SPEED_PID_MAX_OUT 12000.0f

#define CHASSIS_CURRENT_PID_KP 0.5f
#define CHASSIS_CURRENT_PID_KI 0.0f
#define CHASSIS_CURRENT_PID_KD 0.0f
#define CHASSIS_CURRENT_PID_INT_LIMIT 3000.0f
#define CHASSIS_CURRENT_PID_MAX_OUT 15000.0f

// PID参数 - 云台
#define GIMBAL_YAW_ANGLE_PID_KP 8.0f
#define GIMBAL_YAW_ANGLE_PID_KI 0.0f
#define GIMBAL_YAW_ANGLE_PID_KD 0.0f
#define GIMBAL_YAW_ANGLE_PID_DEADBAND 0.1f
#define GIMBAL_YAW_ANGLE_PID_INT_LIMIT 100.0f
#define GIMBAL_YAW_ANGLE_PID_MAX_OUT 500.0f

#define GIMBAL_YAW_SPEED_PID_KP 50.0f
#define GIMBAL_YAW_SPEED_PID_KI 200.0f
#define GIMBAL_YAW_SPEED_PID_KD 0.0f
#define GIMBAL_YAW_SPEED_PID_INT_LIMIT 3000.0f
#define GIMBAL_YAW_SPEED_PID_MAX_OUT 20000.0f

#define GIMBAL_PITCH_ANGLE_PID_KP 10.0f
#define GIMBAL_PITCH_ANGLE_PID_KI 0.0f
#define GIMBAL_PITCH_ANGLE_PID_KD 0.0f
#define GIMBAL_PITCH_ANGLE_PID_INT_LIMIT 100.0f
#define GIMBAL_PITCH_ANGLE_PID_MAX_OUT 500.0f

#define GIMBAL_PITCH_SPEED_PID_KP 50.0f
#define GIMBAL_PITCH_SPEED_PID_KI 350.0f
#define GIMBAL_PITCH_SPEED_PID_KD 0.0f
#define GIMBAL_PITCH_SPEED_PID_INT_LIMIT 2500.0f
#define GIMBAL_PITCH_SPEED_PID_MAX_OUT 20000.0f

// PID参数 - 供弹
#define FEED_ROLLER_SPEED_PID_KP 0.0f
#define FEED_ROLLER_SPEED_PID_KI 0.0f
#define FEED_ROLLER_SPEED_PID_KD 0.0f
#define FEED_ROLLER_SPEED_PID_INT_LIMIT 10000.0f
#define FEED_ROLLER_SPEED_PID_MAX_OUT 15000.0f

#define FEED_ROLLER_CURRENT_PID_KP 0.0f
#define FEED_ROLLER_CURRENT_PID_KI 0.0f
#define FEED_ROLLER_CURRENT_PID_KD 0.0f
#define FEED_ROLLER_CURRENT_PID_INT_LIMIT 10000.0f
#define FEED_ROLLER_CURRENT_PID_MAX_OUT 15000.0f

#define FEED_INDEXER_ANGLE_PID_KP 0.0f
#define FEED_INDEXER_ANGLE_PID_KI 0.0f
#define FEED_INDEXER_ANGLE_PID_KD 0.0f
#define FEED_INDEXER_ANGLE_PID_MAX_OUT 200.0f

#define FEED_INDEXER_SPEED_PID_KP 0.0f
#define FEED_INDEXER_SPEED_PID_KI 0.0f
#define FEED_INDEXER_SPEED_PID_KD 0.0f
#define FEED_INDEXER_SPEED_PID_INT_LIMIT 5000.0f
#define FEED_INDEXER_SPEED_PID_MAX_OUT 5000.0f

#define FEED_INDEXER_CURRENT_PID_KP 0.0f
#define FEED_INDEXER_CURRENT_PID_KI 0.0f
#define FEED_INDEXER_CURRENT_PID_KD 0.0f
#define FEED_INDEXER_CURRENT_PID_INT_LIMIT 5000.0f
#define FEED_INDEXER_CURRENT_PID_MAX_OUT 5000.0f

#endif // ROBOT_SENTRY_CONFIG_H
