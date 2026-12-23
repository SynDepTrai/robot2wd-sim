// Cấu hình linorobot2_hardware (nhánh jazzy) cho robot2wd: Raspberry Pi Pico + L298N + 2 x GA25-370 130 rpm + MPU6050.
// Dựa trên config/custom/pico_config.h của linorobot2_hardware:
//   Copyright (c) 2021 Juan Miguel Jimeno, Apache License 2.0 (http://www.apache.org/licenses/LICENSE-2.0)
// Chép file này đè lên linorobot2_hardware/config/custom/pico_config.h rồi build: xem firmware/README.md.
// Chân nối và chiều encoder theo bảng phần cứng chuẩn 22/12/2026 (mạch thật đã chạy 15/15 lượt); src/robot2wd_description/test/test_firmware_config.py
// kiểm tra các giá trị và chân nối.

#ifndef PICO_CONFIG_H
#define PICO_CONFIG_H

#define LED_PIN LED_BUILTIN // dùng để báo lỗi

#define LINO_BASE DIFFERENTIAL_DRIVE

// L298N: mỗi motor có 2 chân hướng (IN1/IN2) + 1 chân PWM nối vào ENA/ENB.
// PHẢI tháo 2 jumper nhựa ENA/ENB trên L298N (đúng như checklist trong BOM).
#define USE_GENERIC_2_IN_MOTOR_DRIVER

// MPU6050 không có từ kế: firmware tự bật USE_FAKE_MAG và phát thẳng /imu/data (khớp EKF của robot2wd).
#define USE_MPU6050_IMU

#define ACCEL_COV { 0.01, 0.01, 0.01 }
#define GYRO_COV { 0.001, 0.001, 0.001 }
#define ORI_COV { 0.01, 0.01, 0.01 }
#define MAG_COV { 1e-12, 1e-12, 1e-12 }
#define POSE_COV { 0.001, 0.001, 0.001, 0.001, 0.001, 0.001 }
#define TWIST_COV { 0.001, 0.001, 0.001, 0.003, 0.003, 0.003 }

#define K_P 0.6 // PID tốc độ bánh: chỉnh lại khi chạy thử trên sàn thật
#define K_I 0.8
#define K_D 0.5

/*
ROBOT ORIENTATION
         FRONT
    MOTOR1  MOTOR2  (2WD: MOTOR1 = bánh TRÁI, MOTOR2 = bánh PHẢI)
         BACK
*/

#define MOTOR_MAX_RPM 130                   // GA25-370 12V 130 rpm
#define MAX_RPM_RATIO 0.85                  // 130 x 0,85 = 110,5 rpm -> 0,376 m/s với bánh 65 mm (Nav2 giới hạn 0,25 m/s)
#define MOTOR_OPERATING_VOLTAGE 12          // điện áp danh định của motor
#define MOTOR_POWER_MAX_VOLTAGE 12.6        // pin LiPo 3S sạc đầy
#define MOTOR_POWER_MEASURED_VOLTAGE 11.1   // ĐO LẠI bằng đồng hồ vạn năng trước khi calibration (3S danh định 11,1 V)

// Số xung encoder trên 1 vòng BÁNH, đếm 4x: 1980 (đo trên xe thật; 495 ở chế độ 1x). Chốt lại TỪNG bánh bằng thư mục calibration của linorobot2_hardware (lệnh 'sample'), điền kết quả,
// rồi đặt COUNTS_PER_REV_CALIBRATED thành 1 để tắt cảnh báo.
#define COUNTS_PER_REV_CALIBRATED 0
#define COUNTS_PER_REV1 1980
#define COUNTS_PER_REV2 1980
#define COUNTS_PER_REV3 1980                // motor 3/4 không dùng với robot 2 bánh
#define COUNTS_PER_REV4 1980
#if !COUNTS_PER_REV_CALIBRATED
#warning "robot2wd: COUNTS_PER_REV (1980) chưa chốt bằng calibration cho từng bánh. Xem firmware/README.md"
#endif

#define WHEEL_DIAMETER 0.065                // m, = wheel_diameter trong robot_params.yaml
#define LR_WHEELS_DISTANCE 0.23             // m, tâm-tâm = track trong robot_params.yaml
#define PWM_BITS 10
#define PWM_FREQUENCY 20000

// Kiểm chứng thực tế trên linorobot2_hardware (rp2040-encoder-library): khi tiến, encoder trái đếm DƯƠNG, phải đếm ÂM.
#define MOTOR1_ENCODER_INV false
#define MOTOR2_ENCODER_INV true
#define MOTOR3_ENCODER_INV false
#define MOTOR4_ENCODER_INV false
#define MOTOR1_INV false
#define MOTOR2_INV false
#define MOTOR3_INV false
#define MOTOR4_INV false

// ENCODER: mỗi encoder 2 chân GPIO liền nhau. Encoder cấp 3,3 V từ chân 36 của Pico nên nối thẳng;
// KHÔNG cấp 5 V cho encoder khi không có mạch chuyển mức (chân Pico chỉ chịu 3,3 V).
#define MOTOR1_ENCODER_A 2                  // GP2 <- encoder trái A (vàng)
#define MOTOR1_ENCODER_B 3                  // GP3 <- encoder trái B (xanh lá)
#define MOTOR2_ENCODER_A 4                  // GP4 <- encoder phải A (vàng)
#define MOTOR2_ENCODER_B 5                  // GP5 <- encoder phải B (xanh lá)
#define MOTOR3_ENCODER_A 6                  // không nối (firmware vẫn khởi tạo 4 encoder)
#define MOTOR3_ENCODER_B 7
#define MOTOR4_ENCODER_A 26                 // không nối
#define MOTOR4_ENCODER_B 27

// MOTOR (L298N nhận được mức logic 3,3 V của Pico)
#define MOTOR1_PWM 10                       // GP10 -> ENA
#define MOTOR1_IN_A 11                      // GP11 -> IN1
#define MOTOR1_IN_B 12                      // GP12 -> IN2
#define MOTOR2_PWM 15                       // GP15 -> ENB (không phải GP13)
#define MOTOR2_IN_A 13                      // GP13 -> IN3
#define MOTOR2_IN_B 14                      // GP14 -> IN4
#define MOTOR3_PWM 16                       // không nối (firmware vẫn khởi tạo 4 motor)
#define MOTOR3_IN_A 17
#define MOTOR3_IN_B 18
#define MOTOR4_PWM 19                       // không nối
#define MOTOR4_IN_A 20
#define MOTOR4_IN_B 21
#define PWM_MAX pow(2, PWM_BITS) - 1
#define PWM_MIN -PWM_MAX

// WiFi (không dùng: robot2wd nối Pico với Pi bằng cáp USB). Giữ nguyên như bản gốc để firmware build được.
#if __has_include("wifi_config.h")
  #include "wifi_config.h"
#else
  #define AGENT_IP { 192, 168, 1, 100 }
  #define SYSLOG_SERVER { 192, 168, 1, 100 }
  #define LIDAR_SERVER { 192, 168, 1, 100 }
#endif
#ifdef USE_WIFI
  #ifndef USE_ARDUINO_OTA
    #define USE_ARDUINO_OTA
  #endif
  #ifndef USE_SYSLOG
    #define USE_SYSLOG
  #endif
#endif
#define WIFI_MONITOR 2
#define AGENT_PORT 8888
#define SYSLOG_PORT 514
#define DEVICE_HOSTNAME "pico"
#define APP_NAME "hardware"
#define LIDAR_RXD 1                         // chỉ dùng khi bật USE_LIDAR_UDP (robot2wd không bật)
#define LIDAR_SERIAL 1
#define LIDAR_BAUDRATE 230400
#define LIDAR_PORT 8889

#define BAUDRATE 921600                     // = micro_ros_baudrate trong real.launch.py
#define SDA_PIN 0                           // GP0 -> MPU6050 SDA (MPU6050 cấp 3,3 V từ Pico)
#define SCL_PIN 1                           // GP1 -> MPU6050 SCL
#define NODE_NAME "pico"

// Đo áp pin: mạch không có cầu chia áp. Chân GP28 để trống thì topic /battery chỉ là nhiễu.
#define BATTERY_PIN 28
#define BATTERY_ADJUST(v) ((v) * (3.3 / 4096 * (10 + 1) / 1))

#define USE_SHORT_BRAKE

#define BOARD_INIT { \
    Wire.setSDA(SDA_PIN); \
    Wire.setSCL(SCL_PIN); \
    Wire.begin(); \
    Wire.setClock(400000); \
}

#ifdef USE_SYSLOG
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){ \
    syslog(LOG_ERR, "%s RCCHECK failed %d", __FUNCTION__, temp_rc); \
    }}
#else
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){ \
    flashLED(3); \
    }}
#endif

#endif
