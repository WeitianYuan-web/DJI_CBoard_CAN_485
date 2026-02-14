/*
 * 实现C620电调CAN控制 + 四轮全向移动平台控制
 * C610电调 ,无温度参数
 * 基于ESP32 TWAI(CAN)驱动
 * 支持基于CAN反馈的PID控制
 * 支持ESP-NOW无线控制
 * 支持BMI160 IMU传感器
 * 支持里程计计算
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_now.h"
#include "nvs_flash.h"
#include "esp_timer.h"
#include "driver/twai.h"
#include "driver/i2c.h"
#include "KalmanFilter.h"

/* --------------------- 配置参数 --------------------- */
/* 
 * 坐标系说明：
 * 为了统一控制端和机器人之间的坐标系，进行了以下处理：
 * 
 * 1. 控制指令处理：交换接收到的vx和vy，确保控制端发送的X轴指令能让机器人沿期望的X轴运动
 * 2. 里程计反馈：交换里程计的vx/vy和px/py，确保反馈给控制端的数据与控制指令坐标系一致
 * 3. IMU数据：保持原始机器人坐标系，不做交换（IMU数据已验证为正确）
 * 
 * 数据流：
 * 控制端坐标系 -> [交换] -> 机器人坐标系 -> 运动控制
 * 机器人坐标系 -> [交换] -> 控制端坐标系 -> 里程计反馈
 */
#define C620_TAG                 "C620_Control"
#define ESPNOW_TAG               "ESP_NOW"
#define BMI160_TAG               "BMI160"
#define ODOM_TAG                 "ODOMETRY"
#define TX_GPIO_NUM              38
#define RX_GPIO_NUM              39
#define MOTOR_COUNT              4    // 四个电机控制四轮全向移动平台

// I2C配置 (BMI160)
#define I2C_MASTER_SCL_IO        36      // SCL引脚
#define I2C_MASTER_SDA_IO        37      // SDA引脚
#define I2C_MASTER_NUM           I2C_NUM_0
#define I2C_MASTER_FREQ_HZ       400000  // 400kHz
#define BMI160_I2C_ADDR          0x68    // BMI160 I2C地址

// ESP-NOW配置
#define ESPNOW_WIFI_MODE         WIFI_MODE_STA
#define ESPNOW_WIFI_IF           ESP_IF_WIFI_STA
#define ESPNOW_QUEUE_SIZE        20   // 增加队列大小从6到20
#define ESPNOW_BROADCAST_INTERVAL 50 // 广播间隔时间 (ms)

// 四轮全向移动平台参数
#define ROBOT_RADIUS             0.3f  // 机器人中心到轮子的距离 (米)
#define WHEEL_RADIUS             0.0635f  // 轮子半径 (米)
#define GEAR_RATIO               36.0f   // 电机减速比 36:1
#define RPM_TO_MS                (2 * M_PI * WHEEL_RADIUS / 60.0f) // RPM转换为m/s
#define MS_TO_RPM                ((60.0f / (2 * M_PI * WHEEL_RADIUS)) * GEAR_RATIO) // m/s转换为电机RPM

// 速度平滑控制参数
#define MAX_LINEAR_ACCELERATION  6.0f    // 最大线加速度 (m/s²)
#define MAX_ANGULAR_ACCELERATION 6.0f    // 最大角加速度 (rad/s²)
#define MAX_LINEAR_VELOCITY      4.0f    // 最大线速度 (m/s)
#define MAX_ANGULAR_VELOCITY     3.14f   // 最大角速度 (rad/s)

// 里程计速度低通滤波参数
#define ODOM_VEL_FILTER_ALPHA    0.1f    // 线速度滤波系数 (0-1, 越小滤波越强)
#define ODOM_ANGULAR_VEL_FILTER_ALPHA 0.2f // 角速度滤波系数 (0-1, 越小滤波越强)

// C620电调CAN通信相关ID定义
#define C620_FEEDBACK_ID_BASE    0x201 // 反馈报文基础ID (0x201-0x204)
#define C620_CONTROL_ID_1_4      0x200 // 控制报文ID (电机1-4)
#define C620_CONTROL_ID_5_8      0x1FF // 控制报文ID (电机5-8)

// ESP-NOW控制数据结构 (设备1控制数据)
typedef struct {
    float vel_x;           // x方向线速度 (m/s)
    float vel_y;           // y方向线速度 (m/s)  
    float vel_angular;     // 角速度 (rad/s)
    uint8_t emergency_stop; // 急停标志
    uint32_t timestamp;    // 时间戳，用于检测超时
} device1_control_t;

// 移动平台反馈数据结构 (设备1反馈数据)
typedef struct {
    float vel_x;            // 里程计速度x (m/s)
    float vel_y;            // 里程计速度y (m/s)
    float vel_angular;      // 里程计角速度 (rad/s)
    float voltage;          // 电池电压 (V)
    float odom_quat_w;      // 里程计四元数w
    float odom_quat_x;      // 里程计四元数x
    float odom_quat_y;      // 里程计四元数y
    float odom_quat_z;      // 里程计四元数z
    float p_x;              // 里程计位置x (m)
    float p_y;              // 里程计位置y (m)
    float imu_quat_w;       // IMU姿态四元数w
    float imu_quat_x;       // IMU姿态四元数x
    float imu_quat_y;       // IMU姿态四元数y
    float imu_quat_z;       // IMU姿态四元数z
    float wx;               // IMU角速度x (弧度/秒)
    float wy;               // IMU角速度y (弧度/秒)
    float wz;               // IMU角速度z (弧度/秒)
    float ax;               // IMU线加速度x (米/秒²)
    float ay;               // IMU线加速度y (米/秒²)
    float az;               // IMU线加速度z (米/秒²)
    uint32_t timestamp;     // 时间戳
} device1_feedback_t;

// 机器人运动控制结构
typedef struct {
    float vx;        // x方向线速度 (m/s)
    float vy;        // y方向线速度 (m/s)  
    float vw;        // 角速度 (rad/s)
    float wheel_speeds[4]; // 四个轮子的目标速度 (m/s)
} robot_motion_t;

// 速度平滑控制结构
typedef struct {
    float target_vx;     // 目标x方向速度 (m/s)
    float target_vy;     // 目标y方向速度 (m/s)
    float target_vw;     // 目标角速度 (rad/s)
    float current_vx;    // 当前平滑后的x方向速度 (m/s)
    float current_vy;    // 当前平滑后的y方向速度 (m/s)
    float current_vw;    // 当前平滑后的角速度 (rad/s)
    uint32_t last_update_time_us; // 上次更新时间(微秒)
} velocity_smoother_t;

// 里程计数据结构
typedef struct {
    float x;              // 位置x (m)
    float y;              // 位置y (m)
    float theta;          // 姿态角 (rad)
    float vel_x_raw;      // 原始速度x (m/s)
    float vel_y_raw;      // 原始速度y (m/s)
    float vel_angular_raw; // 原始角速度 (rad/s)
    float vel_x;          // 滤波后速度x (m/s)
    float vel_y;          // 滤波后速度y (m/s)
    float vel_angular;    // 滤波后角速度 (rad/s)
    float quat_w;         // 四元数w
    float quat_x;         // 四元数x
    float quat_y;         // 四元数y
    float quat_z;         // 四元数z
    uint32_t last_update_time_us; // 上次更新时间(微秒)
} odometry_t;

// BMI160传感器数据结构
typedef struct {
    float ax, ay, az;     // 加速度 (m/s²)
    float gx, gy, gz;     // 角速度 (rad/s)
    float roll, pitch, yaw; // 姿态角度 (度)
    float quat_w, quat_x, quat_y, quat_z; // 姿态四元数
    uint32_t last_update_time_us; // 上次更新时间(微秒)
} bmi160_data_t;

// PID控制参数
typedef struct {
    float kp;
    float ki;
    float kd;
    float target;
    float error;
    float last_error;
    float integral;
    float output;
    float output_limit;
} pid_controller_t;

// 电机状态
typedef struct {
    uint16_t angle;       // 电机角度 (0-8191)
    int16_t speed;        // 电机速度 (RPM)
    int16_t torque;      // 电机转矩
    uint8_t temperature;  // 电机温度 (°C)
    pid_controller_t pid;  // PID控制器
} motor_status_t;

/* --------------------- 全局变量 --------------------- */
static motor_status_t motors[MOTOR_COUNT] = {0};
static robot_motion_t robot_motion = {0};
static velocity_smoother_t velocity_smoother = {0}; // 速度平滑器
static device1_feedback_t platform_feedback = {0}; // 平台反馈数据
static odometry_t odometry = {0}; // 里程计数据
static bmi160_data_t bmi160_data = {0}; // BMI160数据
static kalman_filter_t* kalman_roll = NULL;   // Roll轴卡尔曼滤波器
static kalman_filter_t* kalman_pitch = NULL;  // Pitch轴卡尔曼滤波器
static kalman_filter_t* kalman_yaw = NULL;    // Yaw轴卡尔曼滤波器
static SemaphoreHandle_t motor_mutex = NULL;
static SemaphoreHandle_t odom_mutex = NULL;
static SemaphoreHandle_t imu_mutex = NULL;
static QueueHandle_t espnow_queue = NULL;
static uint32_t last_control_time = 0;
static bool control_timeout = false;
static uint8_t broadcast_addr[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}; // 广播地址

/* --------------------- BMI160 I2C读写函数 --------------------- */
// BMI160 I2C读取函数
esp_err_t bmi160_i2c_read(uint8_t reg_addr, uint8_t *data, uint16_t len) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (BMI160_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg_addr, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (BMI160_I2C_ADDR << 1) | I2C_MASTER_READ, true);
    if (len > 1) {
        i2c_master_read(cmd, data, len - 1, I2C_MASTER_ACK);
    }
    i2c_master_read_byte(cmd, data + len - 1, I2C_MASTER_NACK);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, 1000 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);
    return ret;
}

// BMI160 I2C写入函数
esp_err_t bmi160_i2c_write(uint8_t reg_addr, uint8_t *data, uint16_t len) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (BMI160_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg_addr, true);
    for (int i = 0; i < len; i++) {
        i2c_master_write_byte(cmd, data[i], true);
    }
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, 1000 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);
    return ret;
}

/* --------------------- BMI160初始化和读取 --------------------- */
// 初始化卡尔曼滤波器
esp_err_t kalman_filters_init() {
    // 创建三个卡尔曼滤波器实例
    kalman_roll = kalman_filter_create();
    kalman_pitch = kalman_filter_create();
    kalman_yaw = kalman_filter_create();
    
    if (!kalman_roll || !kalman_pitch || !kalman_yaw) {
        ESP_LOGE(BMI160_TAG, "创建卡尔曼滤波器失败");
        return ESP_FAIL;
    }
    
    // 可以根据需要调整滤波器参数
    // 对于yaw轴，我们可能需要不同的参数
    kalman_filter_set_q_angle(kalman_yaw, 0.01f);  // yaw轴更依赖陀螺仪
    kalman_filter_set_q_bias(kalman_yaw, 0.01f);
    kalman_filter_set_r_measure(kalman_yaw, 0.1f);  // 降低对加速度计的信任
    
    ESP_LOGI(BMI160_TAG, "卡尔曼滤波器初始化成功");
    return ESP_OK;
}

// 销毁卡尔曼滤波器
void kalman_filters_deinit() {
    if (kalman_roll) {
        kalman_filter_destroy(kalman_roll);
        kalman_roll = NULL;
    }
    if (kalman_pitch) {
        kalman_filter_destroy(kalman_pitch);
        kalman_pitch = NULL;
    }
    if (kalman_yaw) {
        kalman_filter_destroy(kalman_yaw);
        kalman_yaw = NULL;
    }
}

// 初始化I2C
esp_err_t i2c_master_init() {
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    esp_err_t err = i2c_param_config(I2C_MASTER_NUM, &conf);
    if (err != ESP_OK) {
        return err;
    }
    return i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
}

// 初始化BMI160传感器
esp_err_t bmi160_init() {
    esp_err_t ret;
    uint8_t chip_id;
    
    // 读取芯片ID验证连接
    ret = bmi160_i2c_read(0x00, &chip_id, 1);
    if (ret != ESP_OK) {
        ESP_LOGE(BMI160_TAG, "无法读取BMI160芯片ID");
        return ret;
    }
    
    if (chip_id != 0xD1) {
        ESP_LOGE(BMI160_TAG, "BMI160芯片ID错误: 0x%02X", chip_id);
        return ESP_FAIL;
    }
    
    ESP_LOGI(BMI160_TAG, "BMI160芯片ID验证成功: 0x%02X", chip_id);
    
    // 软复位
    uint8_t cmd = 0xB6;
    ret = bmi160_i2c_write(0x7E, &cmd, 1);
    if (ret != ESP_OK) {
        ESP_LOGE(BMI160_TAG, "BMI160软复位失败");
        return ret;
    }
    
    vTaskDelay(pdMS_TO_TICKS(150)); // 等待复位完成
    
    // 配置加速度计: ±4g, 800Hz ODR
    uint8_t accel_conf = 0x2B; // 800Hz ODR
    ret = bmi160_i2c_write(0x40, &accel_conf, 1);
    if (ret != ESP_OK) {
        ESP_LOGE(BMI160_TAG, "配置加速度计失败");
        return ret;
    }
    
    uint8_t accel_range = 0x05; // ±4g
    ret = bmi160_i2c_write(0x41, &accel_range, 1);
    if (ret != ESP_OK) {
        ESP_LOGE(BMI160_TAG, "设置加速度计量程失败");
        return ret;
    }
    
    // 配置陀螺仪: ±250°/s, 800Hz ODR  
    uint8_t gyro_conf = 0x2B; // 800Hz ODR
    ret = bmi160_i2c_write(0x42, &gyro_conf, 1);
    if (ret != ESP_OK) {
        ESP_LOGE(BMI160_TAG, "配置陀螺仪失败");
        return ret;
    }
    
    uint8_t gyro_range = 0x03; // ±250°/s
    ret = bmi160_i2c_write(0x43, &gyro_range, 1);
    if (ret != ESP_OK) {
        ESP_LOGE(BMI160_TAG, "设置陀螺仪量程失败");
        return ret;
    }
    
    // 启用加速度计
    cmd = 0x11; // Normal mode
    ret = bmi160_i2c_write(0x7E, &cmd, 1);
    if (ret != ESP_OK) {
        ESP_LOGE(BMI160_TAG, "启用加速度计失败");
        return ret;
    }
    
    vTaskDelay(pdMS_TO_TICKS(4)); // 等待启动
    
    // 启用陀螺仪
    cmd = 0x15; // Normal mode
    ret = bmi160_i2c_write(0x7E, &cmd, 1);
    if (ret != ESP_OK) {
        ESP_LOGE(BMI160_TAG, "启用陀螺仪失败");
        return ret;
    }
    
    vTaskDelay(pdMS_TO_TICKS(80)); // 等待启动
    
    ESP_LOGI(BMI160_TAG, "BMI160初始化成功");
    return ESP_OK;
}

// 读取BMI160数据
esp_err_t bmi160_read_data() {
    esp_err_t ret;
    uint8_t data[12];
    
    // 从0x0C地址开始读取12字节数据 (陀螺仪6字节 + 加速度6字节)
    ret = bmi160_i2c_read(0x0C, data, 12);
    if (ret != ESP_OK) {
        return ret;
    }
    
    xSemaphoreTake(imu_mutex, portMAX_DELAY);
    
    // 解析陀螺仪数据 (±250°/s量程)
    int16_t gx_raw = (int16_t)((data[1] << 8) | data[0]);
    int16_t gy_raw = (int16_t)((data[3] << 8) | data[2]);
    int16_t gz_raw = (int16_t)((data[5] << 8) | data[4]);
    
    // 转换为rad/s (±250°/s -> ±4.36 rad/s, 量化因子: 32768/4.36 = 7511)
    bmi160_data.gx = gx_raw * (M_PI / 180.0f) * (250.0f / 32768.0f);
    bmi160_data.gy = gy_raw * (M_PI / 180.0f) * (250.0f / 32768.0f);
    bmi160_data.gz = gz_raw * (M_PI / 180.0f) * (250.0f / 32768.0f);
    
    // 解析加速度数据 (±4g量程)
    int16_t ax_raw = (int16_t)((data[7] << 8) | data[6]);
    int16_t ay_raw = (int16_t)((data[9] << 8) | data[8]);
    int16_t az_raw = (int16_t)((data[11] << 8) | data[10]);
    
    // 转换为m/s² (±4g -> ±39.24 m/s², 量化因子: 32768/39.24 = 835)
    bmi160_data.ax = ax_raw * 9.81f * (4.0f / 32768.0f);
    bmi160_data.ay = ay_raw * 9.81f * (4.0f / 32768.0f);
    bmi160_data.az = az_raw * 9.81f * (4.0f / 32768.0f);
    
    // 更新时间戳
    bmi160_data.last_update_time_us = esp_timer_get_time();
    
    xSemaphoreGive(imu_mutex);
    
    return ESP_OK;
}

/* --------------------- 四轮全向移动平台运动学正解 --------------------- */
void omni_wheel_forward_kinematics(float wheel_speeds[4], float *vx, float *vy, float *vw) {
    // 四轮全向移动平台运动学正解
    // 从各轮速度反算整体运动速度
    // 轮子分布：轮1(前方,0°), 轮2(左侧,90°), 轮3(后方,180°), 轮4(右侧,270°)
    
    // 四轮全向轮正解公式
    *vx = (wheel_speeds[0] - wheel_speeds[2]) / 2.0f;  // 前方-后方
    *vy = (wheel_speeds[1] - wheel_speeds[3]) / 2.0f;  // 左侧-右侧
    *vw = (wheel_speeds[0] + wheel_speeds[1] + wheel_speeds[2] + wheel_speeds[3]) / (4.0f * ROBOT_RADIUS);
}

/* --------------------- 里程计计算 --------------------- */
// 四元数从欧拉角转换
void euler_to_quaternion(float roll, float pitch, float yaw, float *qw, float *qx, float *qy, float *qz) {
    float cr = cosf(roll * 0.5f);
    float sr = sinf(roll * 0.5f);
    float cp = cosf(pitch * 0.5f);
    float sp = sinf(pitch * 0.5f);
    float cy = cosf(yaw * 0.5f);
    float sy = sinf(yaw * 0.5f);

    *qw = cr * cp * cy + sr * sp * sy;
    *qx = sr * cp * cy - cr * sp * sy;
    *qy = cr * sp * cy + sr * cp * sy;
    *qz = cr * cp * sy - sr * sp * cy;
}

// 更新里程计数据
void update_odometry() {
    uint32_t current_time_us = esp_timer_get_time();
    
    xSemaphoreTake(motor_mutex, portMAX_DELAY);
    xSemaphoreTake(odom_mutex, portMAX_DELAY);
    
    // 计算时间差
    float dt = (current_time_us - odometry.last_update_time_us) / 1000000.0f; // 秒
    if (dt <= 0 || odometry.last_update_time_us == 0) {
        // 初次运行或时间异常，只更新时间戳
        odometry.last_update_time_us = current_time_us;
        xSemaphoreGive(odom_mutex);
        xSemaphoreGive(motor_mutex);
        return;
    }
    
    // 直接使用电机RPM反馈计算轮子速度 (更准确)
    float wheel_velocities[4];
    
    for (int i = 0; i < MOTOR_COUNT; i++) {
        // 将电机RPM转换为轮子线速度 (m/s)
        // motors[i].speed 是RPM，需要转换：RPM -> rad/s -> 轮子线速度
        float motor_angular_velocity = motors[i].speed * (2 * M_PI / 60.0f); // RPM转rad/s
        wheel_velocities[i] = motor_angular_velocity * WHEEL_RADIUS / GEAR_RATIO; // 考虑减速比
    }
    
    // 运动学正解: 从轮子速度计算机器人原始速度
    omni_wheel_forward_kinematics(wheel_velocities, &odometry.vel_x_raw, &odometry.vel_y_raw, &odometry.vel_angular_raw);
    
    // 对速度进行低通滤波处理
    // 低通滤波公式: filtered = alpha * new_value + (1 - alpha) * previous_value
    odometry.vel_x = ODOM_VEL_FILTER_ALPHA * odometry.vel_x_raw + (1.0f - ODOM_VEL_FILTER_ALPHA) * odometry.vel_x;
    odometry.vel_y = ODOM_VEL_FILTER_ALPHA * odometry.vel_y_raw + (1.0f - ODOM_VEL_FILTER_ALPHA) * odometry.vel_y;
    odometry.vel_angular = ODOM_ANGULAR_VEL_FILTER_ALPHA * odometry.vel_angular_raw + (1.0f - ODOM_ANGULAR_VEL_FILTER_ALPHA) * odometry.vel_angular;
    
    // 数值积分更新位置和姿态 (使用滤波后的速度)
    float cos_theta = cosf(odometry.theta);
    float sin_theta = sinf(odometry.theta);
    
    // 更新位置 (全局坐标系)
    odometry.x += (odometry.vel_x * cos_theta - odometry.vel_y * sin_theta) * dt;
    odometry.y += (odometry.vel_x * sin_theta + odometry.vel_y * cos_theta) * dt;
    
    // 更新姿态
    odometry.theta += odometry.vel_angular * dt;
    
    // 限制角度范围 [-π, π]
    if (odometry.theta > M_PI) {
        odometry.theta -= 2 * M_PI;
    } else if (odometry.theta < -M_PI) {
        odometry.theta += 2 * M_PI;
    }
    
    // 转换为四元数
    euler_to_quaternion(0, 0, odometry.theta, &odometry.quat_w, &odometry.quat_x, &odometry.quat_y, &odometry.quat_z);
    
    // 更新时间戳
    odometry.last_update_time_us = current_time_us;
    
    xSemaphoreGive(odom_mutex);
    xSemaphoreGive(motor_mutex);
}

/* --------------------- 速度平滑控制函数 --------------------- */
// 速度限制函数
float velocity_limit(float velocity, float max_velocity) {
    if (velocity > max_velocity) {
        return max_velocity;
    } else if (velocity < -max_velocity) {
        return -max_velocity;
    }
    return velocity;
}

// 加速度限制函数
float acceleration_limit(float target_velocity, float current_velocity, float max_acceleration, float dt) {
    float velocity_diff = target_velocity - current_velocity;
    float max_velocity_change = max_acceleration * dt;
    
    if (velocity_diff > max_velocity_change) {
        return current_velocity + max_velocity_change;
    } else if (velocity_diff < -max_velocity_change) {
        return current_velocity - max_velocity_change;
    }
    return target_velocity;
}

// 设置目标速度
void set_target_velocity(float target_vx, float target_vy, float target_vw) {
    velocity_smoother.target_vx = velocity_limit(target_vx, MAX_LINEAR_VELOCITY);
    velocity_smoother.target_vy = velocity_limit(target_vy, MAX_LINEAR_VELOCITY);
    velocity_smoother.target_vw = velocity_limit(target_vw, MAX_ANGULAR_VELOCITY);
}

// 速度平滑更新函数
void update_velocity_smoother() {
    uint32_t current_time_us = esp_timer_get_time();
    
    // 计算时间差
    float dt = (current_time_us - velocity_smoother.last_update_time_us) / 1000000.0f;
    if (dt <= 0 || velocity_smoother.last_update_time_us == 0) {
        // 初次运行或时间异常
        velocity_smoother.current_vx = 0;
        velocity_smoother.current_vy = 0;
        velocity_smoother.current_vw = 0;
        velocity_smoother.last_update_time_us = current_time_us;
        return;
    }
    
    // 限制最大时间步长，防止大的跳跃
    if (dt > 0.1f) {
        dt = 0.1f;
    }
    
    // 应用加速度限制进行平滑
    velocity_smoother.current_vx = acceleration_limit(
        velocity_smoother.target_vx, velocity_smoother.current_vx, MAX_LINEAR_ACCELERATION, dt);
    velocity_smoother.current_vy = acceleration_limit(
        velocity_smoother.target_vy, velocity_smoother.current_vy, MAX_LINEAR_ACCELERATION, dt);
    velocity_smoother.current_vw = acceleration_limit(
        velocity_smoother.target_vw, velocity_smoother.current_vw, MAX_ANGULAR_ACCELERATION, dt);
    
    // 更新时间戳
    velocity_smoother.last_update_time_us = current_time_us;
}

/* --------------------- 四轮全向移动平台运动学逆解 --------------------- */
void omni_wheel_inverse_kinematics(float vx, float vy, float vw, float wheel_speeds[4]) {
    // 四轮全向移动平台运动学逆解
    // 轮子分布：轮1(前方,0°), 轮2(左侧,90°), 轮3(后方,180°), 轮4(右侧,270°)
    
    // 四轮全向轮逆解公式
    wheel_speeds[0] = vx + vw * ROBOT_RADIUS;   // 前方轮 (0°)
    wheel_speeds[1] = vy + vw * ROBOT_RADIUS;   // 左侧轮 (90°)
    wheel_speeds[2] = -vx + vw * ROBOT_RADIUS;  // 后方轮 (180°)
    wheel_speeds[3] = -vy + vw * ROBOT_RADIUS;  // 右侧轮 (270°)
}


// 更新机器人运动状态（用于记录当前状态）
void update_robot_motion_status() {
    xSemaphoreTake(motor_mutex, portMAX_DELAY);
    
    // 记录当前平滑后的速度状态
    robot_motion.vx = velocity_smoother.current_vx;
    robot_motion.vy = velocity_smoother.current_vy; 
    robot_motion.vw = velocity_smoother.current_vw;
    
    // 使用运动学逆解计算当前轮速
    omni_wheel_inverse_kinematics(robot_motion.vx, robot_motion.vy, robot_motion.vw, robot_motion.wheel_speeds);
    
    xSemaphoreGive(motor_mutex);
}

/* --------------------- PID控制器 --------------------- */
void pid_init(pid_controller_t *pid, float kp, float ki, float kd, float output_limit) {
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

float pid_compute(pid_controller_t *pid, float current_value) {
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

/* --------------------- CAN通信处理 --------------------- */
// 发送电机控制指令
void send_motor_control_commands() {
    twai_message_t tx_msg = {
        .extd = 0,
        .rtr = 0,
        .ss = 0,
        .self = 0,
        .dlc_non_comp = 0,
        .identifier = C620_CONTROL_ID_1_4,
        .data_length_code = 8,
        .data = {0}
    };
    
    xSemaphoreTake(motor_mutex, portMAX_DELAY);
    
    // 每个电机的控制值，16位有符号整数(-16384~16384)
    for (int i = 0; i < MOTOR_COUNT; i++) {
        int16_t ctrl_value = (int16_t)motors[i].pid.output;
        
        // 每个电机占用两个字节
        tx_msg.data[i*2] = (ctrl_value >> 8) & 0xFF;
        tx_msg.data[i*2+1] = ctrl_value & 0xFF;
    }
    
    xSemaphoreGive(motor_mutex);
    
    // 发送控制命令
    if (twai_transmit(&tx_msg, pdMS_TO_TICKS(10)) != ESP_OK) {
        ESP_LOGE(C620_TAG, "发送控制命令失败");
    }
}

/* --------------------- 任务--------------------- */
// CAN接收任务
void can_rx_task(void *arg) {
    while (1) {
        twai_message_t rx_msg;
        if (twai_receive(&rx_msg, pdMS_TO_TICKS(10)) == ESP_OK) {
            // 处理C620电调反馈数据
            if (rx_msg.identifier >= C620_FEEDBACK_ID_BASE && 
                rx_msg.identifier < C620_FEEDBACK_ID_BASE + MOTOR_COUNT) {
                
                uint8_t motor_id = rx_msg.identifier - C620_FEEDBACK_ID_BASE;
                
                xSemaphoreTake(motor_mutex, portMAX_DELAY);
                
                // 解析电机反馈数据
                motors[motor_id].angle = (rx_msg.data[0] << 8) | rx_msg.data[1];
                motors[motor_id].speed = (rx_msg.data[2] << 8) | rx_msg.data[3];
                motors[motor_id].torque = (rx_msg.data[4] << 8) | rx_msg.data[5];
                motors[motor_id].temperature = rx_msg.data[6];
                
                // 立即进行PID计算
                pid_compute(&motors[motor_id].pid, motors[motor_id].speed);
                
                xSemaphoreGive(motor_mutex);
                
                // 每当收到最后一个电机的反馈后发送控制命令和更新里程计
                if (motor_id == MOTOR_COUNT - 1) {
                    send_motor_control_commands();
                    update_odometry(); // 实时更新里程计
                }
            }
        }
    }
}

// BMI160数据读取任务
void bmi160_task(void *arg) {
    static uint32_t last_time = 0;
    static float gyro_threshold = 0.5f; // 陀螺仪死区阈值(度/秒)
    
    while (1) {
        if (bmi160_read_data() == ESP_OK) {
            uint32_t current_time = esp_timer_get_time();
            float dt = (current_time - last_time) / 1000000.0f;
            
            // 检查时间间隔有效性
            if (dt > 0 && dt < 0.1f) {
                xSemaphoreTake(imu_mutex, portMAX_DELAY);
                
                // 转换角速度为度/秒 (BMI160数据已经是rad/s，需要转换为度/秒)
                float gx_deg = bmi160_data.gx * 180.0f / M_PI;
                float gy_deg = bmi160_data.gy * 180.0f / M_PI;
                float gz_deg = bmi160_data.gz * 180.0f / M_PI;
                
                // 应用陀螺仪死区
                if (fabsf(gx_deg) < gyro_threshold) gx_deg = 0;
                if (fabsf(gy_deg) < gyro_threshold) gy_deg = 0;
                if (fabsf(gz_deg) < gyro_threshold) gz_deg = 0;
                
                // 从加速度计计算倾斜角 (度)
                float accel_roll = atan2f(bmi160_data.ay, bmi160_data.az) * 180.0f / M_PI;
                float accel_pitch = atan2f(-bmi160_data.ax, sqrtf(bmi160_data.ay * bmi160_data.ay + bmi160_data.az * bmi160_data.az)) * 180.0f / M_PI;
                
                // 使用卡尔曼滤波器更新Roll和Pitch
                if (kalman_roll && kalman_pitch) {
                    bmi160_data.roll = kalman_filter_update(kalman_roll, accel_roll, gx_deg, dt);
                    bmi160_data.pitch = kalman_filter_update(kalman_pitch, accel_pitch, gy_deg, dt);
                }
                
                // Yaw轴只使用陀螺仪积分 (加速度计无法提供yaw角度)
                bmi160_data.yaw += gz_deg * dt;
                
                // 保持yaw角度在-180到+180度范围内
                if (bmi160_data.yaw > 180.0f) {
                    bmi160_data.yaw -= 360.0f;
                } else if (bmi160_data.yaw < -180.0f) {
                    bmi160_data.yaw += 360.0f;
                }
                
                // 转换角度为弧度并生成四元数
                float roll_rad = bmi160_data.roll * M_PI / 180.0f;
                float pitch_rad = bmi160_data.pitch * M_PI / 180.0f;
                float yaw_rad = bmi160_data.yaw * M_PI / 180.0f;
                
                euler_to_quaternion(roll_rad, pitch_rad, yaw_rad, 
                                   &bmi160_data.quat_w, &bmi160_data.quat_x, 
                                   &bmi160_data.quat_y, &bmi160_data.quat_z);
                
                xSemaphoreGive(imu_mutex);
            } else if (last_time == 0) {
                // 首次运行，只更新时间戳
                last_time = current_time;
            }
            
            if (last_time != 0) {
                last_time = current_time;
            }
        }
        
        vTaskDelay(pdMS_TO_TICKS(5)); // 200Hz更新频率
    }
}

/* --------------------- ESP-NOW通信处理 --------------------- */
// ESP-NOW接收回调函数
static void espnow_recv_cb(const uint8_t *mac_addr, const uint8_t *data, int len) {
    if (len == sizeof(device1_control_t)) {
        device1_control_t *recv_data = (device1_control_t *)data;
        
        // 发送到队列进行处理
        if (xQueueSend(espnow_queue, recv_data, pdMS_TO_TICKS(10)) != pdPASS) {
            ESP_LOGW(ESPNOW_TAG, "ESP-NOW队列满，丢弃数据");
        }
    }
}

// ESP-NOW发送回调函数
static void espnow_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status) {
    // 接收端通常不需要处理发送回调
}

// 速度平滑控制任务
void velocity_control_task(void *arg) {
    while (1) {
        // 更新速度平滑器状态（这会根据时间和加速度限制更新current值）
        update_velocity_smoother();
        
        xSemaphoreTake(motor_mutex, portMAX_DELAY);
        
        // 使用平滑后的速度进行运动控制
        omni_wheel_inverse_kinematics(velocity_smoother.current_vx, 
                                     velocity_smoother.current_vy, 
                                     velocity_smoother.current_vw, 
                                     robot_motion.wheel_speeds);
        
        // 设置各电机目标速度 (转换为RPM)
        for (int i = 0; i < MOTOR_COUNT; i++) {
            float target_rpm = robot_motion.wheel_speeds[i] * MS_TO_RPM;
            motors[i].pid.target = target_rpm;
        }
        
        xSemaphoreGive(motor_mutex);
        
        // 50Hz频率运行速度控制
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// ESP-NOW数据处理任务
static void espnow_task(void *pvParameter) {
    device1_control_t recv_data;
    uint32_t log_counter = 0; // 日志计数器
    
    while (1) {
        if (xQueueReceive(espnow_queue, &recv_data, pdMS_TO_TICKS(100)) == pdPASS) {
            // 更新最后控制时间
            last_control_time = esp_timer_get_time() / 1000; // 转换为毫秒
            control_timeout = false;
            
            // 检查急停标志
            if (recv_data.emergency_stop) {
                ESP_LOGW(ESPNOW_TAG, "收到急停指令");
                // 直接设置目标速度为0，让平滑器处理减速
                set_target_velocity(0, 0, 0);
                continue;
            }
            
            // 更新目标速度到平滑器，交换vx和vy以修正坐标系
            // 注意：交换vx和vy来匹配实际的机器人运动方向
            set_target_velocity(recv_data.vel_y, recv_data.vel_x, recv_data.vel_angular);
            
            // 减少日志输出频率，每20次输出一次
            log_counter++;
            if (log_counter % 20 == 0) {
                ESP_LOGI(ESPNOW_TAG, "收到控制数据: vx=%.2f, vy=%.2f, vw=%.2f (坐标系已修正)", 
                        recv_data.vel_x, recv_data.vel_y, recv_data.vel_angular);
                ESP_LOGI(ESPNOW_TAG, "实际控制目标: vx=%.2f, vy=%.2f, vw=%.2f", 
                        recv_data.vel_y, recv_data.vel_x, recv_data.vel_angular);
            }
        } else {
            // 检查控制超时 (超过500ms没有收到数据)
            uint32_t current_time = esp_timer_get_time() / 1000;
            if (current_time - last_control_time > 500 && !control_timeout) {
                control_timeout = true;
                ESP_LOGW(ESPNOW_TAG, "控制信号超时，停止机器人");
                // 设置目标速度为0，让平滑器处理减速
                set_target_velocity(0, 0, 0);
            }
        }
    }
}

static void espnow_broadcast_task(void *pvParameter);

// 初始化ESP-NOW
esp_err_t espnow_init(void) {
    // 创建接收队列
    espnow_queue = xQueueCreate(ESPNOW_QUEUE_SIZE, sizeof(device1_control_t));
    if (espnow_queue == NULL) {
        ESP_LOGE(ESPNOW_TAG, "创建ESP-NOW队列失败");
        return ESP_FAIL;
    }
    
    // 初始化WiFi
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(ESPNOW_WIFI_MODE));
    ESP_ERROR_CHECK(esp_wifi_start());
    
    // 初始化ESP-NOW
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(espnow_recv_cb));
    ESP_ERROR_CHECK(esp_now_register_send_cb(espnow_send_cb));
    
    // 创建ESP-NOW处理任务
    if (xTaskCreatePinnedToCore(espnow_task, "espnow_task", 4096, NULL, 12, NULL, 1) != pdPASS) {
        ESP_LOGE(ESPNOW_TAG, "创建ESP-NOW任务失败");
        return ESP_FAIL;
    }
    
    // 创建速度平滑控制任务
    if (xTaskCreatePinnedToCore(velocity_control_task, "velocity_control", 4096, NULL, 13, NULL, 1) != pdPASS) {
        ESP_LOGE(C620_TAG, "创建速度控制任务失败");
        return ESP_FAIL;
    }
    
    // 创建ESP-NOW状态广播任务
    if (xTaskCreatePinnedToCore(espnow_broadcast_task, "espnow_broadcast", 4096, NULL, 8, NULL, 0) != pdPASS) {
        ESP_LOGE(ESPNOW_TAG, "创建ESP-NOW广播任务失败");
        return ESP_FAIL;
    }
    
    ESP_LOGI(ESPNOW_TAG, "ESP-NOW初始化成功");
    return ESP_OK;
}

/* --------------------- 状态更新和广播 --------------------- */
void update_platform_feedback() {
    // 更新反馈数据从里程计和IMU
    xSemaphoreTake(odom_mutex, portMAX_DELAY);
    xSemaphoreTake(imu_mutex, portMAX_DELAY);
    
    // 里程计数据 (交换vx/vy和px/py以匹配控制指令坐标系)
    platform_feedback.vel_x = odometry.vel_y;  // 交换坐标轴
    platform_feedback.vel_y = odometry.vel_x;  // 交换坐标轴
    platform_feedback.vel_angular = odometry.vel_angular;
    platform_feedback.odom_quat_w = odometry.quat_w;
    platform_feedback.odom_quat_x = odometry.quat_x;
    platform_feedback.odom_quat_y = odometry.quat_y;
    platform_feedback.odom_quat_z = odometry.quat_z;
    platform_feedback.p_x = odometry.y;        // 交换坐标轴
    platform_feedback.p_y = odometry.x;        // 交换坐标轴
    
    // IMU数据
    platform_feedback.imu_quat_w = bmi160_data.quat_w;
    platform_feedback.imu_quat_x = bmi160_data.quat_x;
    platform_feedback.imu_quat_y = bmi160_data.quat_y;
    platform_feedback.imu_quat_z = bmi160_data.quat_z;
    platform_feedback.wx = bmi160_data.gx;
    platform_feedback.wy = bmi160_data.gy;
    platform_feedback.wz = bmi160_data.gz;
    platform_feedback.ax = bmi160_data.ax;
    platform_feedback.ay = bmi160_data.ay;
    platform_feedback.az = bmi160_data.az;
    
    xSemaphoreGive(imu_mutex);
    xSemaphoreGive(odom_mutex);
    
    // 更新其他状态信息
    platform_feedback.voltage = 24.0f; // 暂时固定为24V
    platform_feedback.timestamp = esp_timer_get_time() / 1000; // 毫秒时间戳
}

// ESP-NOW状态广播任务
static void espnow_broadcast_task(void *pvParameter) {
    esp_now_peer_info_t peer_info = {0};
    memcpy(peer_info.peer_addr, broadcast_addr, 6);
    peer_info.channel = 0;
    peer_info.ifidx = ESPNOW_WIFI_IF;
    peer_info.encrypt = false;
    
    // 添加广播地址为对等端
    if (esp_now_add_peer(&peer_info) != ESP_OK) {
        ESP_LOGE(ESPNOW_TAG, "添加广播对等端失败");
        vTaskDelete(NULL);
        return;
    }
    
    uint32_t broadcast_counter = 0;
    
    while (1) {
        // 更新平台反馈数据
        update_platform_feedback();
        
        // 广播反馈数据
        esp_err_t result = esp_now_send(broadcast_addr, (uint8_t*)&platform_feedback, sizeof(device1_feedback_t));
        if (result != ESP_OK) {
            ESP_LOGW(ESPNOW_TAG, "状态广播发送失败: %s", esp_err_to_name(result));
        }
        
        // 减少日志输出频率，每50次输出一次
        broadcast_counter++;
        if (broadcast_counter % 50 == 0) {
            ESP_LOGI(ESPNOW_TAG, "状态广播: vx=%.2f, vy=%.2f, vw=%.2f, 电压=%.1fV", 
                    platform_feedback.vel_x, platform_feedback.vel_y, platform_feedback.vel_angular,
                    platform_feedback.voltage);
        }
        
        vTaskDelay(pdMS_TO_TICKS(ESPNOW_BROADCAST_INTERVAL));
    }
}

/* --------------------- 应用初始化和主函数 --------------------- */
// 初始化C620电调控制
esp_err_t c620_control_init() {
    // 初始化电机PID参数
    for (int i = 0; i < MOTOR_COUNT; i++) {
        pid_init(&motors[i].pid, 0.5f, 0.1f, 0.0f, 10000.0f);
    }
    
    // 创建互斥锁
    motor_mutex = xSemaphoreCreateMutex();
    if (motor_mutex == NULL) {
        ESP_LOGE(C620_TAG, "创建电机互斥锁失败");
        return ESP_FAIL;
    }
    
    odom_mutex = xSemaphoreCreateMutex();
    if (odom_mutex == NULL) {
        ESP_LOGE(C620_TAG, "创建里程计互斥锁失败");
        return ESP_FAIL;
    }
    
    imu_mutex = xSemaphoreCreateMutex();
    if (imu_mutex == NULL) {
        ESP_LOGE(C620_TAG, "创建IMU互斥锁失败");
        return ESP_FAIL;
    }
    
    // 配置TWAI
    const twai_timing_config_t t_config = TWAI_TIMING_CONFIG_1MBITS();
    const twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    const twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(TX_GPIO_NUM, RX_GPIO_NUM, TWAI_MODE_NORMAL);
    
    // 安装TWAI驱动
    if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
        ESP_LOGE(C620_TAG, "TWAI驱动安装失败");
        return ESP_FAIL;
    }
    
    // 启动TWAI
    if (twai_start() != ESP_OK) {
        ESP_LOGE(C620_TAG, "TWAI启动失败");
        return ESP_FAIL;
    }
    
    // 创建CAN接收任务，提高任务优先级确保及时处理
    if (xTaskCreatePinnedToCore(can_rx_task, "can_rx", 4096, NULL, 10, NULL, 1) != pdPASS) {
        ESP_LOGE(C620_TAG, "创建CAN接收任务失败");
        return ESP_FAIL;
    }
    
    ESP_LOGI(C620_TAG, "C620电调控制初始化成功");
    return ESP_OK;
}

// 设置电机目标速度
void c620_set_motor_speed(uint8_t motor_id, float target_speed) {
    if (motor_id >= MOTOR_COUNT) {
        return;
    }
    
    xSemaphoreTake(motor_mutex, portMAX_DELAY);
    motors[motor_id].pid.target = target_speed;
    xSemaphoreGive(motor_mutex);
}

void app_main(void)
{   
    // 初始化NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    vTaskDelay(pdMS_TO_TICKS(1000));
    
    // 初始化I2C
    if (i2c_master_init() != ESP_OK) {
        ESP_LOGE(BMI160_TAG, "I2C初始化失败");
        return;
    }
    
    // 初始化BMI160
    if (bmi160_init() != ESP_OK) {
        ESP_LOGE(BMI160_TAG, "BMI160初始化失败");
        return;
    }
    
    // 初始化卡尔曼滤波器
    if (kalman_filters_init() != ESP_OK) {
        ESP_LOGE(BMI160_TAG, "卡尔曼滤波器初始化失败");
        return;
    }
    
    // 初始化C620电调控制
    if (c620_control_init() != ESP_OK) {
        ESP_LOGE(C620_TAG, "C620控制初始化失败");
        return;
    }
    
    // 创建BMI160读取任务
    if (xTaskCreatePinnedToCore(bmi160_task, "bmi160_task", 4096, NULL, 11, NULL, 0) != pdPASS) {
        ESP_LOGE(BMI160_TAG, "创建BMI160任务失败");
        return;
    }
    
    ESP_LOGI(C620_TAG, "四轮全向移动平台控制系统已启动");
    
    // 初始化ESP-NOW
    if (espnow_init() != ESP_OK) {
        ESP_LOGE(ESPNOW_TAG, "ESP-NOW初始化失败");
        return;
    }
    
    ESP_LOGI(ESPNOW_TAG, "等待控制端连接...");
    
    // 主程序循环
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        
        // 打印电机状态
        for (int i = 0; i < MOTOR_COUNT; i++) {
            // 计算对应的轮子速度用于验证
            float motor_angular_velocity = motors[i].speed * (2 * M_PI / 60.0f); // RPM转rad/s
            float wheel_velocity = motor_angular_velocity * WHEEL_RADIUS / GEAR_RATIO; // 轮子线速度 m/s
            ESP_LOGI(C620_TAG, "电机%d: 角度=%d, 速度=%d RPM (%.2f m/s), 转矩=%d, 温度=%d°C", 
                    i+1, motors[i].angle, motors[i].speed, wheel_velocity, motors[i].torque, motors[i].temperature);
        }
        
                // 更新运动状态记录
        update_robot_motion_status();
        
        // 打印速度平滑控制状态
        ESP_LOGI(C620_TAG, "目标速度: vx=%.2f, vy=%.2f, vw=%.2f", 
                velocity_smoother.target_vx, velocity_smoother.target_vy, velocity_smoother.target_vw);
        ESP_LOGI(C620_TAG, "平滑速度: vx=%.2f, vy=%.2f, vw=%.2f", 
                velocity_smoother.current_vx, velocity_smoother.current_vy, velocity_smoother.current_vw);
        ESP_LOGI(C620_TAG, "轮速: [%.0f, %.0f, %.0f, %.0f] RPM", 
                 robot_motion.wheel_speeds[0] * MS_TO_RPM,
                 robot_motion.wheel_speeds[1] * MS_TO_RPM, 
                 robot_motion.wheel_speeds[2] * MS_TO_RPM,
                 robot_motion.wheel_speeds[3] * MS_TO_RPM);
        
        // 打印当前实际速度状态 (里程计，已修正坐标系)
        ESP_LOGI(C620_TAG, "实际速度(控制端坐标系): vx=%.2f m/s, vy=%.2f m/s, vw=%.2f rad/s", 
                platform_feedback.vel_x, platform_feedback.vel_y, platform_feedback.vel_angular);
        ESP_LOGI(C620_TAG, "机器人原始速度: vx=%.2f m/s, vy=%.2f m/s, vw=%.2f rad/s", 
                odometry.vel_x_raw, odometry.vel_y_raw, odometry.vel_angular_raw);
        ESP_LOGI(C620_TAG, "机器人滤波速度: vx=%.2f m/s, vy=%.2f m/s, vw=%.2f rad/s", 
                odometry.vel_x, odometry.vel_y, odometry.vel_angular);
        
        // 打印里程计位置信息
        ESP_LOGI(ODOM_TAG, "位置(控制端坐标系): x=%.2f m, y=%.2f m, theta=%.2f rad (%.1f°)", 
                platform_feedback.p_x, platform_feedback.p_y, 
                odometry.theta, odometry.theta * 180.0f / M_PI);
        ESP_LOGI(ODOM_TAG, "位置(机器人坐标系): x=%.2f m, y=%.2f m", 
                odometry.x, odometry.y);

        ESP_LOGI(C620_TAG, "IMU数据: ax=%.2f m/s², ay=%.2f m/s², az=%.2f m/s², gx=%.2f rad/s, gy=%.2f rad/s, gz=%.2f rad/s", 
                platform_feedback.ax, platform_feedback.ay, platform_feedback.az, 
                platform_feedback.wx, platform_feedback.wy, platform_feedback.wz);
        ESP_LOGI(C620_TAG, "姿态角度: roll=%.2f°, pitch=%.2f°, yaw=%.2f°", 
                bmi160_data.roll, bmi160_data.pitch, bmi160_data.yaw);
        ESP_LOGI(C620_TAG, "姿态四元数: qw=%.3f, qx=%.3f, qy=%.3f, qz=%.3f",
                platform_feedback.imu_quat_w, platform_feedback.imu_quat_x, platform_feedback.imu_quat_y, platform_feedback.imu_quat_z);
                
        // 打印连接状态
        if (control_timeout) {
            ESP_LOGW(ESPNOW_TAG, "控制信号超时");
        }
    }
}