/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <math.h>
#include <stdbool.h>
#include "rtt_printf.h"  // RTT调试打印
#include "../../component/devices/BMI088driver.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/**
 * @brief PID控制器结构体
 */
typedef struct {
    float kp;             ///< 比例系数
    float ki;             ///< 积分系数
    float kd;             ///< 微分系数
    float target;         ///< 目标值
    float error;          ///< 当前误差
    float last_error;     ///< 上次误差
    float integral;       ///< 积分累积
    float output;         ///< 输出值
    float output_limit;   ///< 输出限幅
} PID_Controller_t;

/**
 * @brief 电机状态结构体
 */
typedef struct {
    uint16_t angle;       ///< 电机角度 (0-8191)
    int16_t speed;        ///< 电机速度 (RPM)
    int16_t torque;       ///< 电机转矩
    uint8_t temperature;  ///< 电机温度 (°C)
    PID_Controller_t pid; ///< PID控制器
} Motor_Status_t;

/**
 * @brief 速度平滑控制结构体
 */
typedef struct {
    float target_vx;      ///< 目标x方向速度 (m/s)
    float target_vy;      ///< 目标y方向速度 (m/s)
    float target_vw;      ///< 目标角速度 (rad/s)
    float current_vx;     ///< 当前平滑后的x方向速度 (m/s)
    float current_vy;     ///< 当前平滑后的y方向速度 (m/s)
    float current_vw;     ///< 当前平滑后的角速度 (rad/s)
    uint32_t last_update_time; ///< 上次更新时间(ms)
} Velocity_Smoother_t;

/**
 * @brief 里程计数据结构体
 */
typedef struct {
    float x;              ///< 位置x (m)
    float y;              ///< 位置y (m)
    float theta;          ///< 姿态角 (rad)
    float vel_x;          ///< 速度x (m/s)
    float vel_y;          ///< 速度y (m/s)
    float vel_angular;    ///< 角速度 (rad/s)
    uint32_t last_update_time; ///< 上次更新时间(ms)
} Odometry_t;

/**
 * @brief UART控制帧结构体
 * 帧格式: [帧头1B][最大线加速度4B][最大角加速度4B][最大线速度4B][最大角速度4B]
 *        [vx4B][vy4B][vw4B][feed_rpm4B][crc16 2B]
 */
typedef struct {
    uint8_t header;       ///< 帧头 (0xAA)
    float max_linear_accel;   ///< 最大线加速度 (m/s²)
    float max_angular_accel;  ///< 最大角加速度 (rad/s²)
    float max_linear_vel;     ///< 最大线速度 (m/s)
    float max_angular_vel;    ///< 最大角速度 (rad/s)
    float vel_x;          ///< x方向线速度 (m/s)
    float vel_y;          ///< y方向线速度 (m/s)
    float vel_angular;    ///< 角速度 (rad/s) 逆时针为正
    float feed_motor_rpm; ///< 供弹电机转速 (RPM)
    uint16_t crc;         ///< CRC16校验
} __attribute__((packed)) Control_Frame_t;

/**
 * @brief 反馈帧结构体
 * 帧格式: [帧头1B][x4B][y4B][theta4B][vx4B][vy4B][vw4B][wheel1_v4B][wheel2_v4B]
 *        [wheel3_v4B][wheel4_v4B][feed_rpm4B][gyro_z4B][crc16 2B][帧尾1B]
 */
typedef struct {
    uint8_t header;       ///< 帧头 (0x55)
    float x;              ///< 位置x (m)
    float y;              ///< 位置y (m)
    float theta;          ///< 姿态角 (rad)
    float vel_x;          ///< 实际速度x (m/s)
    float vel_y;          ///< 实际速度y (m/s)
    float vel_angular;    ///< 实际角速度 (rad/s)
    float wheel_vel_1;    ///< 1号轮实际线速度 (m/s)
    float wheel_vel_2;    ///< 2号轮实际线速度 (m/s)
    float wheel_vel_3;    ///< 3号轮实际线速度 (m/s)
    float wheel_vel_4;    ///< 4号轮实际线速度 (m/s)
    float feed_rpm;       ///< 供弹电机实际转速 (RPM)
    float gyro_z;         ///< BMI088 z轴角速度 (rad/s)
    uint16_t crc;         ///< CRC16校验
    uint8_t tail;         ///< 帧尾 (0xAA)
} __attribute__((packed)) Feedback_Frame_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;

SPI_HandleTypeDef hspi1;
DMA_HandleTypeDef hdma_spi1_rx;
DMA_HandleTypeDef hdma_spi1_tx;

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart1_tx;

/* USER CODE BEGIN PV */

// 全局变量
static Motor_Status_t motors[MOTOR_COUNT] = {0};           ///< 电机状态数组
static Velocity_Smoother_t velocity_smoother = {0};        ///< 速度平滑器
static Odometry_t odometry = {0};                          ///< 里程计数据
static uint8_t uart_rx_buffer[UART_RX_BUFFER_SIZE];        ///< UART接收缓冲区
static Control_Frame_t control_frame = {0};                ///< 控制帧
static uint32_t last_control_time = 0;                     ///< 上次接收控制帧时间
static bool control_timeout = false;                       ///< 控制超时标志
static float max_linear_acceleration = MAX_LINEAR_ACCELERATION;   ///< 当前最大线加速度限制 (m/s²)
static float max_angular_acceleration = MAX_ANGULAR_ACCELERATION; ///< 当前最大角加速度限制 (rad/s²)
static float max_linear_velocity = MAX_LINEAR_VELOCITY;           ///< 当前最大线速度限制 (m/s)
static float max_angular_velocity = MAX_ANGULAR_VELOCITY;         ///< 当前最大角速度限制 (rad/s)

// CAN相关变量
static CAN_TxHeaderTypeDef can_tx_header;                  ///< CAN发送报文头
static CAN_RxHeaderTypeDef can_rx_header;                  ///< CAN接收报文头
static uint8_t can_tx_data[8];                             ///< CAN发送数据
static uint8_t can_rx_data[8];                             ///< CAN接收数据
static uint32_t can_tx_mailbox;                            ///< CAN发送邮箱

// CAN2相关变量（供弹电机控制）
static Motor_Status_t feed_motor = {0};                    ///< 供弹电机状态
static CAN_TxHeaderTypeDef can2_tx_header;                 ///< CAN2发送报文头
static CAN_RxHeaderTypeDef can2_rx_header;                 ///< CAN2接收报文头
static uint8_t can2_tx_data[8];                            ///< CAN2发送数据
static uint8_t can2_rx_data[8];                            ///< CAN2接收数据
static uint32_t can2_tx_mailbox;                           ///< CAN2发送邮箱
static fp32 bmi088_gyro[3] = {0.0f, 0.0f, 0.0f};           ///< BMI088角速度(rad/s)
static fp32 bmi088_accel[3] = {0.0f, 0.0f, 0.0f};          ///< BMI088加速度(m/s^2)
static fp32 bmi088_temp = 0.0f;                            ///< BMI088温度(摄氏度)
static uint8_t bmi088_init_error = BMI088_NO_ERROR;        ///< BMI088初始化错误码
static volatile bool control_frame_pending = false;
static Control_Frame_t control_frame_isr = {0};
static volatile bool feedback_pending = false;
static volatile bool uart_feedback_tx_busy = false;
static volatile uint32_t last_control_rx_tick = 0;
static uint32_t uart_error_count = 0;
static uint8_t control_stream_buffer[256] = {0};
static uint16_t control_stream_length = 0;
static uint32_t control_crc_error_count = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_CAN1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_CAN2_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */

// PID控制函数
static void PID_Init(PID_Controller_t *pid, float kp, float ki, float kd, float output_limit);
static float PID_Compute(PID_Controller_t *pid, float current_value);

// 运动学函数
static void Omni_Wheel_Inverse_Kinematics(float vx, float vy, float vw, float wheel_speeds[4]);
static void Omni_Wheel_Forward_Kinematics(float wheel_speeds[4], float *vx, float *vy, float *vw);

// 速度平滑控制函数
static void Set_Target_Velocity(float target_vx, float target_vy, float target_vw);
static void Update_Velocity_Smoother(void);
static float Velocity_Limit(float velocity, float max_velocity);
static float Acceleration_Limit(float target_velocity, float current_velocity, float max_acceleration, float dt);
static float Resolve_Limit_Value(float received_value, float current_value, float default_value);

// 里程计函数
static void Update_Odometry(void);

// CAN通信函数
static void CAN_Filter_Config(void);
static void Send_Motor_Control_Commands(void);
static void Process_CAN_Feedback(void);
static void CAN2_Filter_Config(void);
static void Send_Feed_Motor_Control(void);
static void Process_CAN2_Feedback(void);

// UART通信函数
static void Process_Control_Frame(void);
static bool Send_Feedback_Frame(void);
static uint16_t CRC16_CCITT(const uint8_t *data, uint16_t length);
static void Parse_Control_Stream(const uint8_t *data, uint16_t length);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ==================== PID控制器实现 ==================== */

static uint16_t CRC16_CCITT(const uint8_t *data, uint16_t length) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < length; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0; bit < 8; bit++) {
            if (crc & 0x8000) {
                crc = (uint16_t)((crc << 1) ^ 0x1021);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

static void Parse_Control_Stream(const uint8_t *data, uint16_t length) {
    if ((data == NULL) || (length == 0U)) {
        return;
    }

    if ((uint16_t)(control_stream_length + length) > (uint16_t)sizeof(control_stream_buffer)) {
        control_stream_length = 0;
    }

    memcpy(&control_stream_buffer[control_stream_length], data, length);
    control_stream_length = (uint16_t)(control_stream_length + length);

    while (control_stream_length >= CONTROL_FRAME_SIZE) {
        uint16_t header_index = 0;
        bool header_found = false;

        for (header_index = 0; header_index < control_stream_length; header_index++) {
            if (control_stream_buffer[header_index] == CONTROL_FRAME_HEADER) {
                header_found = true;
                break;
            }
        }

        if (!header_found) {
            control_stream_length = 0;
            break;
        }

        if (header_index > 0U) {
            memmove(control_stream_buffer, &control_stream_buffer[header_index], (size_t)(control_stream_length - header_index));
            control_stream_length = (uint16_t)(control_stream_length - header_index);
        }

        if (control_stream_length < CONTROL_FRAME_SIZE) {
            break;
        }

        uint16_t received_crc = (uint16_t)control_stream_buffer[CONTROL_FRAME_SIZE - 2U] |
                                ((uint16_t)control_stream_buffer[CONTROL_FRAME_SIZE - 1U] << 8);
        uint16_t calculated_crc = CRC16_CCITT(control_stream_buffer, (uint16_t)(CONTROL_FRAME_SIZE - 2U));

        if (received_crc == calculated_crc) {
            memcpy(&control_frame_isr, control_stream_buffer, sizeof(Control_Frame_t));
            control_frame_pending = true;
            last_control_rx_tick = HAL_GetTick();

            memmove(control_stream_buffer, &control_stream_buffer[CONTROL_FRAME_SIZE], (size_t)(control_stream_length - CONTROL_FRAME_SIZE));
            control_stream_length = (uint16_t)(control_stream_length - CONTROL_FRAME_SIZE);
        } else {
            control_crc_error_count++;
            memmove(control_stream_buffer, &control_stream_buffer[1], (size_t)(control_stream_length - 1U));
            control_stream_length--;
        }
    }
}

/**
 * @brief 初始化PID控制器
 * @param pid PID控制器指针
 * @param kp 比例系数
 * @param ki 积分系数
 * @param kd 微分系数
 * @param output_limit 输出限幅
 */
static void PID_Init(PID_Controller_t *pid, float kp, float ki, float kd, float output_limit) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->target = 0;
    pid->error = 0;
    pid->last_error = 0;
    pid->integral = 0;
    pid->output = 0;
    pid->output_limit = output_limit;
}

/**
 * @brief PID计算
 * @param pid PID控制器指针
 * @param current_value 当前值
 * @return PID输出值
 */
static float PID_Compute(PID_Controller_t *pid, float current_value) {
    // 计算误差
    pid->error = pid->target - current_value;
    
    // 积分项
    pid->integral += pid->error;
    
    // 防止积分饱和
    if (pid->integral > pid->output_limit) {
        pid->integral = pid->output_limit;
    } else if (pid->integral < -pid->output_limit) {
        pid->integral = -pid->output_limit;
    }
    
    // 计算PID输出
    pid->output = pid->kp * pid->error + 
                 pid->ki * pid->integral + 
                 pid->kd * (pid->error - pid->last_error);
    
    // 输出限幅
    if (pid->output > pid->output_limit) {
        pid->output = pid->output_limit;
    } else if (pid->output < -pid->output_limit) {
        pid->output = -pid->output_limit;
    }
    
    // 保存上次误差
    pid->last_error = pid->error;
    
    return pid->output;
}

/* ==================== 四轮全向移动平台运动学 ==================== */

/**
 * @brief 四轮全向移动平台运动学逆解
 * @details 轮子分布：轮1(前方,0°), 轮2(左侧,90°), 轮3(后方,180°), 轮4(右侧,270°)
 * @param vx x方向线速度 (m/s)
 * @param vy y方向线速度 (m/s)
 * @param vw 角速度 (rad/s)
 * @param wheel_speeds 输出：四个轮子的速度 (m/s)
 */
static void Omni_Wheel_Inverse_Kinematics(float vx, float vy, float vw, float wheel_speeds[4]) {
    wheel_speeds[0] = vx + vw * ROBOT_RADIUS;   // 前方轮 (0°)
    wheel_speeds[1] = vy + vw * ROBOT_RADIUS;   // 左侧轮 (90°)
    wheel_speeds[2] = -vx + vw * ROBOT_RADIUS;  // 后方轮 (180°)
    wheel_speeds[3] = -vy + vw * ROBOT_RADIUS;  // 右侧轮 (270°)
}

/**
 * @brief 四轮全向移动平台运动学正解
 * @details 从各轮速度反算整体运动速度
 * @param wheel_speeds 四个轮子的速度 (m/s)
 * @param vx 输出：x方向线速度 (m/s)
 * @param vy 输出：y方向线速度 (m/s)
 * @param vw 输出：角速度 (rad/s)
 */
static void Omni_Wheel_Forward_Kinematics(float wheel_speeds[4], float *vx, float *vy, float *vw) {
    *vx = (wheel_speeds[0] - wheel_speeds[2]) / 2.0f;  // 前方-后方
    *vy = (wheel_speeds[1] - wheel_speeds[3]) / 2.0f;  // 左侧-右侧
    *vw = (wheel_speeds[0] + wheel_speeds[1] + wheel_speeds[2] + wheel_speeds[3]) / (4.0f * ROBOT_RADIUS);
}

/* ==================== 速度平滑控制 ==================== */

/**
 * @brief 速度限制
 * @param velocity 输入速度
 * @param max_velocity 最大速度
 * @return 限制后的速度
 */
static float Velocity_Limit(float velocity, float max_velocity) {
    if (velocity > max_velocity) {
        return max_velocity;
    } else if (velocity < -max_velocity) {
        return -max_velocity;
    }
    return velocity;
}

/**
 * @brief 加速度限制
 * @param target_velocity 目标速度
 * @param current_velocity 当前速度
 * @param max_acceleration 最大加速度
 * @param dt 时间步长(秒)
 * @return 限制后的速度
 */
static float Acceleration_Limit(float target_velocity, float current_velocity, float max_acceleration, float dt) {
    float velocity_diff = target_velocity - current_velocity;
    float max_velocity_change = max_acceleration * dt;
    
    if (velocity_diff > max_velocity_change) {
        return current_velocity + max_velocity_change;
    } else if (velocity_diff < -max_velocity_change) {
        return current_velocity - max_velocity_change;
    }
    return target_velocity;
}

/**
 * @brief 解析并更新动态限制值
 * @param received_value 接收到的限制值
 * @param current_value 当前使用的限制值
 * @param default_value 默认限制值
 * @retval 可用的限制值
 */
static float Resolve_Limit_Value(float received_value, float current_value, float default_value) {
    if (isfinite(received_value) && received_value > 0.0f) {
        return received_value;
    }
    if (current_value > 0.0f) {
        return current_value;
    }
    return default_value;
}

/**
 * @brief 设置目标速度
 * @param target_vx 目标x方向速度 (m/s)
 * @param target_vy 目标y方向速度 (m/s)
 * @param target_vw 目标角速度 (rad/s)
 */
static void Set_Target_Velocity(float target_vx, float target_vy, float target_vw) {
    velocity_smoother.target_vx = Velocity_Limit(target_vx, max_linear_velocity);
    velocity_smoother.target_vy = Velocity_Limit(target_vy, max_linear_velocity);
    velocity_smoother.target_vw = Velocity_Limit(target_vw, max_angular_velocity);
}

/**
 * @brief 更新速度平滑器
 */
static void Update_Velocity_Smoother(void) {
    uint32_t current_time = HAL_GetTick();
    
    // 计算时间差
    float dt = (current_time - velocity_smoother.last_update_time) / 1000.0f; // 秒
    if (dt <= 0 || velocity_smoother.last_update_time == 0) {
        // 初次运行或时间异常
        velocity_smoother.current_vx = 0;
        velocity_smoother.current_vy = 0;
        velocity_smoother.current_vw = 0;
        velocity_smoother.last_update_time = current_time;
        return;
    }
    
    // 限制最大时间步长，防止大的跳跃
    if (dt > 0.1f) {
        dt = 0.1f;
    }
    
    // 应用加速度限制进行平滑
    velocity_smoother.current_vx = Acceleration_Limit(
        velocity_smoother.target_vx, velocity_smoother.current_vx, max_linear_acceleration, dt);
    velocity_smoother.current_vy = Acceleration_Limit(
        velocity_smoother.target_vy, velocity_smoother.current_vy, max_linear_acceleration, dt);
    velocity_smoother.current_vw = Acceleration_Limit(
        velocity_smoother.target_vw, velocity_smoother.current_vw, max_angular_acceleration, dt);
    
    // 更新时间戳
    velocity_smoother.last_update_time = current_time;
}

/* ==================== 里程计计算 ==================== */

/**
 * @brief 更新里程计数据
 */
static void Update_Odometry(void) {
    uint32_t current_time = HAL_GetTick();
    
    // 计算时间差
    float dt = (current_time - odometry.last_update_time) / 1000.0f; // 秒
    if (dt <= 0 || odometry.last_update_time == 0) {
        // 初次运行或时间异常，只更新时间戳
        odometry.last_update_time = current_time;
        return;
    }
    
    // 将电机RPM转换为轮子线速度 (m/s)
    float wheel_velocities[4];
    for (int i = 0; i < MOTOR_COUNT; i++) {
        float motor_angular_velocity = motors[i].speed * (2.0f * 3.14159f / 60.0f); // RPM转rad/s
        wheel_velocities[i] = motor_angular_velocity * WHEEL_RADIUS / GEAR_RATIO; // 考虑减速比
    }
    
    // 运动学正解: 从轮子速度计算机器人速度
    Omni_Wheel_Forward_Kinematics(wheel_velocities, &odometry.vel_x, &odometry.vel_y, &odometry.vel_angular);
    
    // 数值积分更新位置和姿态
    float cos_theta = cosf(odometry.theta);
    float sin_theta = sinf(odometry.theta);
    
    // 更新位置 (全局坐标系)
    odometry.x += (odometry.vel_x * cos_theta - odometry.vel_y * sin_theta) * dt;
    odometry.y += (odometry.vel_x * sin_theta + odometry.vel_y * cos_theta) * dt;
    
    // 更新姿态
    odometry.theta += odometry.vel_angular * dt;
    
    // 限制角度范围 [-π, π]
    if (odometry.theta > 3.14159f) {
        odometry.theta -= 2.0f * 3.14159f;
    } else if (odometry.theta < -3.14159f) {
        odometry.theta += 2.0f * 3.14159f;
    }
    
    // 更新时间戳
    odometry.last_update_time = current_time;
}

/* ==================== CAN通信处理 ==================== */

/**
 * @brief 配置CAN过滤器
 */
static void CAN_Filter_Config(void) {
    CAN_FilterTypeDef can_filter;
    
    can_filter.FilterBank = 0;
    can_filter.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter.FilterIdHigh = 0x0000;
    can_filter.FilterIdLow = 0x0000;
    can_filter.FilterMaskIdHigh = 0x0000;
    can_filter.FilterMaskIdLow = 0x0000;
    can_filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    can_filter.FilterActivation = ENABLE;
    can_filter.SlaveStartFilterBank = 14;
    
    if (HAL_CAN_ConfigFilter(&hcan1, &can_filter) != HAL_OK) {
        Error_Handler();
    }
}

/**
 * @brief 配置CAN2过滤器
 */
static void CAN2_Filter_Config(void) {
    CAN_FilterTypeDef can_filter;
    
    // CAN2使用FilterBank 14-27（CAN1使用0-13）
    can_filter.FilterBank = 14;
    can_filter.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter.FilterIdHigh = 0x0000;
    can_filter.FilterIdLow = 0x0000;
    can_filter.FilterMaskIdHigh = 0x0000;
    can_filter.FilterMaskIdLow = 0x0000;
    can_filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    can_filter.FilterActivation = ENABLE;
    can_filter.SlaveStartFilterBank = 14;
    
    if (HAL_CAN_ConfigFilter(&hcan2, &can_filter) != HAL_OK) {
        Error_Handler();
    }
}

/**
 * @brief 发送电机控制指令
 */
static void Send_Motor_Control_Commands(void) {
    can_tx_header.StdId = C620_CONTROL_ID_1_4;
    can_tx_header.ExtId = 0;
    can_tx_header.IDE = CAN_ID_STD;
    can_tx_header.RTR = CAN_RTR_DATA;
    can_tx_header.DLC = 8;
    can_tx_header.TransmitGlobalTime = DISABLE;
    
    // 每个电机的控制值，16位有符号整数(-16384~16384)
    for (int i = 0; i < MOTOR_COUNT; i++) {
        int16_t ctrl_value = (int16_t)motors[i].pid.output;
        
        // 每个电机占用两个字节
        can_tx_data[i*2] = (ctrl_value >> 8) & 0xFF;
        can_tx_data[i*2+1] = ctrl_value & 0xFF;
    }
    
    // 发送控制命令
    if (HAL_CAN_AddTxMessage(&hcan1, &can_tx_header, can_tx_data, &can_tx_mailbox) != HAL_OK) {
        // 发送失败处理
    }
}

/**
 * @brief 通过CAN2发送供弹电机控制命令（使用PID输出）
 */
static void Send_Feed_Motor_Control(void) {
    // C620电调控制ID：0x200（控制电机1-4）
    // 供弹电机使用ID为1，对应电机1的位置
    can2_tx_header.StdId = C620_CONTROL_ID_1_4;
    can2_tx_header.ExtId = 0;
    can2_tx_header.IDE = CAN_ID_STD;
    can2_tx_header.RTR = CAN_RTR_DATA;
    can2_tx_header.DLC = 8;
    can2_tx_header.TransmitGlobalTime = DISABLE;
    
    // 使用PID输出作为控制值（16位有符号整数，范围-16384~16384）
    int16_t ctrl_value = (int16_t)feed_motor.pid.output;
    
    // 填充数据：电机1的控制值（前2字节），其余电机为0
    can2_tx_data[0] = (ctrl_value >> 8) & 0xFF;
    can2_tx_data[1] = ctrl_value & 0xFF;
    can2_tx_data[2] = 0x00;  // 电机2
    can2_tx_data[3] = 0x00;
    can2_tx_data[4] = 0x00;  // 电机3
    can2_tx_data[5] = 0x00;
    can2_tx_data[6] = 0x00;  // 电机4
    can2_tx_data[7] = 0x00;
    
    // 通过CAN2发送控制命令
    if (HAL_CAN_AddTxMessage(&hcan2, &can2_tx_header, can2_tx_data, &can2_tx_mailbox) != HAL_OK) {
        // 发送失败处理（可选：添加错误日志）
    }
}

/**
 * @brief 处理CAN反馈数据
 */
static void Process_CAN_Feedback(void) {
    if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &can_rx_header, can_rx_data) == HAL_OK) {
        // 处理C620电调反馈数据
        if (can_rx_header.StdId >= C620_FEEDBACK_ID_BASE && 
            can_rx_header.StdId < C620_FEEDBACK_ID_BASE + MOTOR_COUNT) {
            
            uint8_t motor_id = can_rx_header.StdId - C620_FEEDBACK_ID_BASE;
            
            // 解析电机反馈数据
            motors[motor_id].angle = (can_rx_data[0] << 8) | can_rx_data[1];
            motors[motor_id].speed = (int16_t)((can_rx_data[2] << 8) | can_rx_data[3]);
            motors[motor_id].torque = (int16_t)((can_rx_data[4] << 8) | can_rx_data[5]);
            motors[motor_id].temperature = can_rx_data[6];
            
            // 立即进行PID计算
            PID_Compute(&motors[motor_id].pid, motors[motor_id].speed);
            
            // 每当收到最后一个电机的反馈后发送控制命令和更新里程计
            if (motor_id == MOTOR_COUNT - 1) {
                Send_Motor_Control_Commands();
                Update_Odometry();
            }
        }
    }
}

/**
 * @brief 处理CAN2反馈数据（供弹电机）
 */
static void Process_CAN2_Feedback(void) {
    if (HAL_CAN_GetRxMessage(&hcan2, CAN_RX_FIFO0, &can2_rx_header, can2_rx_data) == HAL_OK) {
        // 处理C620电调反馈数据（供弹电机ID为1，反馈ID为0x201）
        if (can2_rx_header.StdId == C620_FEEDBACK_ID_BASE) {
            // 解析供弹电机反馈数据
            feed_motor.angle = (can2_rx_data[0] << 8) | can2_rx_data[1];
            feed_motor.speed = (int16_t)((can2_rx_data[2] << 8) | can2_rx_data[3]);
            feed_motor.torque = (int16_t)((can2_rx_data[4] << 8) | can2_rx_data[5]);
            feed_motor.temperature = can2_rx_data[6];
            
            // 进行PID计算
            PID_Compute(&feed_motor.pid, feed_motor.speed);
            
            // 发送控制命令
            Send_Feed_Motor_Control();
        }
    }
}

/* ==================== UART通信处理 ==================== */

/**
 * @brief 发送反馈帧
 */
static bool Send_Feedback_Frame(void) {
    static Feedback_Frame_t feedback;
    float wheel_velocities[MOTOR_COUNT] = {0};
    
    // 填充反馈数据
    feedback.header = 0x55;
    feedback.x = odometry.x;
    feedback.y = odometry.y;
    feedback.theta = odometry.theta;
    feedback.vel_x = odometry.vel_x;         // 实际解算速度
    feedback.vel_y = odometry.vel_y;
    feedback.vel_angular = odometry.vel_angular;

    // 计算四个轮子的实际线速度 (m/s)
    for (int i = 0; i < MOTOR_COUNT; i++) {
        wheel_velocities[i] = motors[i].speed * (RPM_TO_MS / GEAR_RATIO);
    }
    feedback.wheel_vel_1 = wheel_velocities[0];
    feedback.wheel_vel_2 = wheel_velocities[1];
    feedback.wheel_vel_3 = wheel_velocities[2];
    feedback.wheel_vel_4 = wheel_velocities[3];

    feedback.feed_rpm = (float)feed_motor.speed; // 供弹电机实际转速
    feedback.gyro_z = bmi088_gyro[2];
    feedback.crc = CRC16_CCITT((const uint8_t *)&feedback, (uint16_t)(sizeof(Feedback_Frame_t) - sizeof(feedback.crc) - sizeof(feedback.tail)));
    feedback.tail = 0xAA;
    
    if (uart_feedback_tx_busy) {
        return false;
    }

    RS485_TX_MODE();

    if (HAL_UART_Transmit_IT(&huart1, (uint8_t *)&feedback, sizeof(Feedback_Frame_t)) == HAL_OK) {
        uart_feedback_tx_busy = true;
        return true;
    } else {
        RS485_RX_MODE();
        return false;
    }
}

/**
 * @brief 处理接收到的控制帧
 */
static void Process_Control_Frame(void) {
    uint16_t received_crc = control_frame.crc;
    uint16_t calculated_crc = CRC16_CCITT((const uint8_t *)&control_frame, (uint16_t)(sizeof(Control_Frame_t) - sizeof(control_frame.crc)));

    if (calculated_crc != received_crc) {
        static uint32_t crc_error_count = 0;
        crc_error_count++;
        if (crc_error_count % 50 == 1) {
            rtt_printf("⚠ 控制帧CRC错误 recv=0x%04X calc=0x%04X, 已忽略 %lu 次\r\n",
                       received_crc, calculated_crc, crc_error_count);
        }
        return;
    }

    // 检查帧头
    if (control_frame.header == CONTROL_FRAME_HEADER) {
        // 更新最后控制时间
        last_control_time = HAL_GetTick();
        
        // 如果之前超时，现在恢复了
        if (control_timeout) {
            control_timeout = false;
            rtt_printf("✓ 控制信号恢复\r\n");
        }

        // 更新动态限速参数
        max_linear_acceleration = Resolve_Limit_Value(
            control_frame.max_linear_accel, max_linear_acceleration, MAX_LINEAR_ACCELERATION);
        max_angular_acceleration = Resolve_Limit_Value(
            control_frame.max_angular_accel, max_angular_acceleration, MAX_ANGULAR_ACCELERATION);
        max_linear_velocity = Resolve_Limit_Value(
            control_frame.max_linear_vel, max_linear_velocity, MAX_LINEAR_VELOCITY);
        max_angular_velocity = Resolve_Limit_Value(
            control_frame.max_angular_vel, max_angular_velocity, MAX_ANGULAR_VELOCITY);
        
        // 设置目标速度
        Set_Target_Velocity(control_frame.vel_x, control_frame.vel_y, control_frame.vel_angular);
        
        // 设置供弹电机PID目标转速
        feed_motor.pid.target = control_frame.feed_motor_rpm;

        feedback_pending = true;
        
    } else {
        // 帧头错误（只打印一次，避免刷屏）
        static uint32_t error_count = 0;
        error_count++;
        if (error_count % 50 == 1) {
            rtt_printf("⚠ 控制帧头错误 (0x%02X), 已忽略 %lu 次\r\n", 
                      control_frame.header, error_count);
        }
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN1_Init();
  MX_USART1_UART_Init();
  MX_CAN2_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */

  // 初始化RTT
  SEGGER_RTT_Init();
  HAL_Delay(100);
  
  // 打印启动信息
  SEGGER_RTT_WriteString(0, "\r\n=================================\r\n");
  rtt_printf("四轮全向移动平台控制系统\r\n");
  rtt_printf("MCU: STM32F407IGH6\r\n");
  rtt_printf("系统时钟: %lu MHz\r\n", HAL_RCC_GetSysClockFreq() / 1000000);
  rtt_printf("电机数量: %d\r\n", MOTOR_COUNT);
  rtt_printf("=================================\r\n\r\n");

  bmi088_init_error = BMI088_init();
  if (bmi088_init_error == BMI088_NO_ERROR) {
      rtt_printf("BMI088 初始化成功 (SPI)\r\n");
  } else {
      rtt_printf("BMI088 初始化失败, error=0x%02X\r\n", bmi088_init_error);
  }

  // 分别初始化四个底盘电机PID参数（便于独立调参）
  PID_Init(&motors[0].pid, 2.2f, 0.12f, 0.0f, 10000.0f);
  PID_Init(&motors[1].pid, 2.0f, 0.08f, 0.0f, 10000.0f);
  PID_Init(&motors[2].pid, 1.9f, 0.1f, 0.0f, 10000.0f);
  PID_Init(&motors[3].pid, 2.1f, 0.10f, 0.0f, 10000.0f);
  rtt_printf("电机1 PID: Kp=%.1f, Ki=%.1f, Kd=%.1f\r\n", 1.0f, 0.1f, 0.0f);
  rtt_printf("电机2 PID: Kp=%.1f, Ki=%.1f, Kd=%.1f\r\n", 1.0f, 0.1f, 0.0f);
  rtt_printf("电机3 PID: Kp=%.1f, Ki=%.1f, Kd=%.1f\r\n", 1.0f, 0.1f, 0.0f);
  rtt_printf("电机4 PID: Kp=%.1f, Ki=%.1f, Kd=%.1f\r\n", 1.0f, 0.1f, 0.0f);
  
  // 初始化供弹电机PID参数
  PID_Init(&feed_motor.pid, 1.2f, 0.15f, 0.0f, 6000.0f);
  rtt_printf("供弹电机PID参数初始化完成: Kp=%.1f, Ki=%.1f, Kd=%.1f\r\n", 1.0f, 0.1f, 0.0f);
  
  // 配置CAN过滤器
  CAN_Filter_Config();
  rtt_printf("CAN过滤器配置完成\r\n");
  
  // 启动CAN
  if (HAL_CAN_Start(&hcan1) != HAL_OK) {
      rtt_printf("错误: CAN启动失败\r\n");
      Error_Handler();
  }
  rtt_printf("CAN总线启动成功 (1Mbps)\r\n");
  
  // 使能CAN接收中断
  if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
      rtt_printf("错误: CAN中断使能失败\r\n");
      Error_Handler();
  }
  rtt_printf("CAN接收中断已使能\r\n");
  
  // 配置CAN2过滤器
  CAN2_Filter_Config();
  rtt_printf("CAN2过滤器配置完成\r\n");
  
  // 启动CAN2（供弹电机控制）
  if (HAL_CAN_Start(&hcan2) != HAL_OK) {
      rtt_printf("错误: CAN2启动失败\r\n");
      Error_Handler();
  }
  rtt_printf("CAN2总线启动成功 (1Mbps)\r\n");
  
  // 使能CAN2接收中断
  if (HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
      rtt_printf("错误: CAN2中断使能失败\r\n");
      Error_Handler();
  }
  rtt_printf("CAN2接收中断已使能\r\n");
  
  // 设置RS485为接收模式
  RS485_RX_MODE();
  rtt_printf("RS485设置为接收模式\r\n");
  
  // 启动UART接收空闲中断DMA，支持流式重同步解析
  if (HAL_UARTEx_ReceiveToIdle_DMA(&huart1, uart_rx_buffer, UART_RX_BUFFER_SIZE) == HAL_OK) {
      __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
      rtt_printf("✓ UART1 DMA接收已启动 (IDLE模式, 921600bps)\r\n");
  } else {
      rtt_printf("✗ UART1 DMA启动失败\r\n");
  }
  
  // 初始化时间戳
  velocity_smoother.last_update_time = HAL_GetTick();
  odometry.last_update_time = HAL_GetTick();
  last_control_time = HAL_GetTick();
  
  rtt_printf("\r\n系统初始化完成，等待控制指令...\r\n\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    
    // 检查控制超时 (超过500ms没有收到数据)
    if (HAL_GetTick() - last_control_time > 500 && !control_timeout) {
        control_timeout = true;
        // 设置目标速度为0，让平滑器处理减速
        Set_Target_Velocity(0, 0, 0);
        rtt_printf("警告: 控制信号超时，机器人停止\r\n");
    }
    
    // 更新速度平滑器状态（每2ms执行一次）
    static uint32_t last_smoother_time = 0;
    if (HAL_GetTick() - last_smoother_time >= 2) {
        last_smoother_time = HAL_GetTick();
        
        Update_Velocity_Smoother();
        
        // 使用运动学逆解计算轮速
        float wheel_speeds[4];
        Omni_Wheel_Inverse_Kinematics(velocity_smoother.current_vx, 
                                     velocity_smoother.current_vy, 
                                     velocity_smoother.current_vw, 
                                     wheel_speeds);
        
        // 设置各电机目标速度 (转换为RPM)
        for (int i = 0; i < MOTOR_COUNT; i++) {
            float target_rpm = wheel_speeds[i] * MS_TO_RPM;
            motors[i].pid.target = target_rpm;
        }
    }

    static uint32_t last_bmi088_time = 0;
    if ((bmi088_init_error == BMI088_NO_ERROR) && (HAL_GetTick() - last_bmi088_time >= 5)) {
        last_bmi088_time = HAL_GetTick();
        BMI088_read(bmi088_gyro, bmi088_accel, &bmi088_temp);
    }

    if (control_frame_pending) {
        __disable_irq();
        memcpy(&control_frame, &control_frame_isr, sizeof(Control_Frame_t));
        control_frame_pending = false;
        __enable_irq();
        Process_Control_Frame();
    }

    if (feedback_pending && (HAL_GetTick() - last_control_rx_tick >= 1U)) {
        if (Send_Feedback_Frame()) {
            feedback_pending = false;
        }
    }
    
    // 定期打印状态信息（每1秒）
    static uint32_t last_print_time = 0;
    if (HAL_GetTick() - last_print_time >= 1000) {
        last_print_time = HAL_GetTick();
        
        rtt_printf("\r\n[T=%lu s] 状态: ", HAL_GetTick() / 1000);
        
        // 简化的电机状态（只显示平均速度）
        float avg_speed = 0;
        for (int i = 0; i < MOTOR_COUNT; i++) {
            avg_speed += fabsf(motors[i].speed);
        }
        avg_speed /= MOTOR_COUNT;
        rtt_printf("电机=%.0f RPM, ", avg_speed);
        
        // 当前速度
        rtt_printf("速度(%.2f,%.2f,%.2f), ", 
                  velocity_smoother.current_vx, 
                  velocity_smoother.current_vy, 
                  velocity_smoother.current_vw);
        
        // 里程计位置
        rtt_printf("位置(%.2f,%.2f), ", odometry.x, odometry.y);
        
        // 通信状态
        if (control_timeout) {
            rtt_printf("⚠超时");
        } else {
            rtt_printf("✓正常");
        }

        if (bmi088_init_error == BMI088_NO_ERROR) {
            rtt_printf(", BMI088 A(%.3f,%.3f,%.3f) G(%.3f,%.3f,%.3f) T=%.2fC",
                       bmi088_accel[0], bmi088_accel[1], bmi088_accel[2],
                       bmi088_gyro[0], bmi088_gyro[1], bmi088_gyro[2], bmi088_temp);
        } else {
            rtt_printf(", BMI088未就绪(0x%02X)", bmi088_init_error);
        }

        if (uart_error_count > 0) {
            rtt_printf(", UART错误=%lu", uart_error_count);
        }

        rtt_printf("\r\n");
    }
    
    // 主循环延时
    HAL_Delay(1);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 3;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_10TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_3TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief CAN2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN2_Init(void)
{

  /* USER CODE BEGIN CAN2_Init 0 */

  /* USER CODE END CAN2_Init 0 */

  /* USER CODE BEGIN CAN2_Init 1 */

  /* USER CODE END CAN2_Init 1 */
  hcan2.Instance = CAN2;
  hcan2.Init.Prescaler = 3;
  hcan2.Init.Mode = CAN_MODE_NORMAL;
  hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan2.Init.TimeSeg1 = CAN_BS1_10TQ;
  hcan2.Init.TimeSeg2 = CAN_BS2_3TQ;
  hcan2.Init.TimeTriggeredMode = DISABLE;
  hcan2.Init.AutoBusOff = DISABLE;
  hcan2.Init.AutoWakeUp = DISABLE;
  hcan2.Init.AutoRetransmission = DISABLE;
  hcan2.Init.ReceiveFifoLocked = DISABLE;
  hcan2.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN2_Init 2 */

  /* USER CODE END CAN2_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 460800;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
  /* DMA2_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);
  /* DMA2_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream3_IRQn);
  /* DMA2_Stream7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(RS485_CR_GPIO_Port, RS485_CR_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CS1_GYRO_GPIO_Port, CS1_GYRO_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : CS1_ACCEL_Pin */
  GPIO_InitStruct.Pin = CS1_ACCEL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(CS1_ACCEL_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : INT1_ACCEL_Pin INT1_GRYO_Pin */
  GPIO_InitStruct.Pin = INT1_ACCEL_Pin|INT1_GRYO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : RS485_CR_Pin */
  GPIO_InitStruct.Pin = RS485_CR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RS485_CR_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : CS1_GYRO_Pin */
  GPIO_InitStruct.Pin = CS1_GYRO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(CS1_GYRO_GPIO_Port, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/**
 * @brief CAN接收FIFO0消息挂起回调
 * @param hcan CAN句柄指针
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    if (hcan->Instance == CAN1) {
        Process_CAN_Feedback();
    } else if (hcan->Instance == CAN2) {
        Process_CAN2_Feedback();
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    if (huart->Instance == USART1) {
        Parse_Control_Stream(uart_rx_buffer, Size);
        (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart1, uart_rx_buffer, UART_RX_BUFFER_SIZE);
        __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
    }
}

/**
 * @brief UART错误回调
 * @param huart UART句柄指针
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        uart_error_count++;
        volatile uint32_t temp;
        temp = huart->Instance->SR;
        temp = huart->Instance->DR;
        (void)temp;

        (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart1, uart_rx_buffer, UART_RX_BUFFER_SIZE);
        __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
        RS485_RX_MODE();
        uart_feedback_tx_busy = false;
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        RS485_RX_MODE();
        uart_feedback_tx_busy = false;
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
