/*
 * StairBot 5F+ — Unified firmware: AUTONOMOUS (micro-ROS /cmd_vel + /imu) + MANUAL (Bluetooth)
 * Mode over BT: 'a' = autonomous (Nav2 drives), 'm' = manual (BT drives). Boots MANUAL.
 * BT manual: f/b/l/r/s drive, u/d front arms, v/e rear arms.
 *
 * BUILD NOTES:
 *  - Arduino IDE: Board = "ESP32 Dev Module", Partition Scheme = "Huge APP (3MB No OTA/1MB SPIFFS)".
 *    Libraries: MPU6050_light, Adafruit PWM Servo Driver Library (+Adafruit BusIO), micro_ros_arduino (humble).
 *  - arduino-cli: --fqbn esp32:esp32:esp32:PartitionScheme=huge_app
 *  - micro-ROS owns UART0 — NEVER use Serial.print(); debug goes to Bluetooth.
 *  - Include order matters: all non-micro-ROS libs BEFORE micro_ros_arduino.h.
 *
 * VERIFIED WIRING: RIGHT FWD=16 REV=17 EN={23,5}; LEFT FWD=13 REV=19 EN={2,0}; fwd = GPIO16+GPIO13
 */
#include <Wire.h>
#include <MPU6050_light.h>
#include <Adafruit_PWMServoDriver.h>
#include <BluetoothSerial.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/u_int32.h>
#include <std_msgs/msg/u_int8.h>
#include <geometry_msgs/msg/twist.h>
#include <sensor_msgs/msg/imu.h>

#define ENABLE_ULTRASONIC_SAFETY 0
#define ENABLE_BUMP_SAFETY 0

static const uint8_t R_FWD_PWM = 16, R_REV_PWM = 17, R_EN_A = 23, R_EN_B = 5;
static const uint8_t L_FWD_PWM = 13, L_REV_PWM = 19, L_EN_A = 2, L_EN_B = 0;
#define FRONT_LEFT_CH 0
#define FRONT_RIGHT_CH 1
#define REAR_LEFT_CH 2
#define REAR_RIGHT_CH 3
#define DS3218_USMIN 500
#define DS3218_USMAX 2500
#define TD8120_MIN 150
#define TD8120_MAX 600
static const uint8_t FRONT_TRIG = 32, FRONT_ECHO = 33, REAR_TRIG = 15, REAR_ECHO = 4;
static const uint8_t BUMP_L = 34, BUMP_R = 35;
static const uint8_t I2C_SDA = 21, I2C_SCL = 22, PCA9685_ADDR = 0x40, MPU_I2C_ADDR = 0x68;

static const float WHEEL_SEPARATION = 0.29467f, MAX_LINEAR = 0.20f, MAX_ANGULAR = 0.80f;
static const uint8_t MIN_MOVE_DUTY = 180, MAX_DUTY = 230;
static const float MANUAL_LIN = 0.15f, MANUAL_ANG = 0.6f;
static const unsigned long AUTO_TIMEOUT_MS = 500, MANUAL_TIMEOUT_MS = 10000;
static const int OBSTACLE_STOP_CM = 20;
static const unsigned long SAFETY_PERIOD_MS = 80, IMU_PERIOD_MS = 33, SWEEP_INTERVAL_MS = 30;

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();
BluetoothSerial SerialBT;
MPU6050 mpu(Wire);
bool mpu_ok = false;
enum DriveMode { MODE_MANUAL = 0,
                 MODE_AUTONOMOUS = 1 };
DriveMode drive_mode = MODE_MANUAL;

enum AgentState { WAITING_AGENT = 0,
                  AGENT_AVAILABLE = 1,
                  AGENT_CONNECTED = 2,
                  AGENT_DISCONNECTED = 3 };
AgentState agent_state = WAITING_AGENT;
rcl_publisher_t heartbeat_pub, boot_safe_pub, i2c_status_pub, imu_pub;
rcl_subscription_t cmd_vel_sub;
rcl_timer_t publish_timer;
std_msgs__msg__UInt32 heartbeat_msg;
std_msgs__msg__Bool boot_safe_msg;
std_msgs__msg__UInt8 i2c_status_msg;
sensor_msgs__msg__Imu imu_msg;
geometry_msgs__msg__Twist cmd_vel_msg;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
bool entities_created = false;
uint8_t i2c_status_value = 0;
uint32_t heartbeat_counter = 0;
uint8_t spin_fail_count = 0;

float target_left = 0, target_right = 0;
unsigned long last_cmd_ms = 0, last_safety_ms = 0, last_imu_ms = 0;
int front_cm = -1, rear_cm = -1;
bool bump_active = false;
uint8_t safety_toggle = 0;
bool sweepingFront = false;
int frontSweepPos = 0, frontSweepEnd = 0;
unsigned long lastFrontUpdate = 0;
bool sweepingRear = false;
int rearSweepPos = 0, rearSweepEnd = 0;
unsigned long lastRearUpdate = 0;
unsigned long last_ping_ms = 0, last_retry_ms = 0, last_i2c_ms = 0;
const unsigned long PING_INTERVAL_MS = 1000, RETRY_DELAY_MS = 2000, CONNECTED_PING_INTERVAL_MS = 5000, I2C_RESCAN_MS = 1000;
const uint8_t SPIN_FAIL_THRESHOLD = 5;

#define RCCHECK(fn) \
  { \
    rcl_ret_t rc = fn; \
    if (rc != RCL_RET_OK) { return false; } \
  }
#define RCSOFTCHECK(fn) \
  { \
    rcl_ret_t rc = fn; \
    (void)rc; \
  }
static inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
bool i2c_present(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}
uint8_t scanI2C() {
  bool m = i2c_present(MPU_I2C_ADDR), p = i2c_present(PCA9685_ADDR);
  if (m && p) return 3;
  if (m) return 1;
  if (p) return 2;
  return 0;
}

void setDS3218Angle(uint8_t ch, int a) {
  a = constrain(a, 0, 180);
  pwm.writeMicroseconds(ch, map(a, 0, 180, DS3218_USMIN, DS3218_USMAX));
}
void setTD8120Angle(uint8_t ch, int a) {
  a = constrain(a, 0, 180);
  pwm.setPWM(ch, 0, map(a, 0, 180, TD8120_MIN, TD8120_MAX));
}
void updateSweeps() {
  unsigned long now = millis();
  if (sweepingFront && now - lastFrontUpdate >= SWEEP_INTERVAL_MS) {
    setDS3218Angle(FRONT_LEFT_CH, frontSweepPos);
    setDS3218Angle(FRONT_RIGHT_CH, 180 - frontSweepPos);
    if (frontSweepPos < frontSweepEnd) frontSweepPos++;
    else if (frontSweepPos > frontSweepEnd) frontSweepPos--;
    else sweepingFront = false;
    lastFrontUpdate = now;
  }
  if (sweepingRear && now - lastRearUpdate >= SWEEP_INTERVAL_MS) {
    setDS3218Angle(REAR_LEFT_CH, rearSweepPos);
    setTD8120Angle(REAR_RIGHT_CH, 180 - rearSweepPos);
    if (rearSweepPos < rearSweepEnd) rearSweepPos++;
    else if (rearSweepPos > rearSweepEnd) rearSweepPos--;
    else sweepingRear = false;
    lastRearUpdate = now;
  }
}

void stopMotors() {
  analogWrite(R_FWD_PWM, 0);
  analogWrite(R_REV_PWM, 0);
  analogWrite(L_FWD_PWM, 0);
  analogWrite(L_REV_PWM, 0);
  digitalWrite(R_EN_A, LOW);
  digitalWrite(R_EN_B, LOW);
  digitalWrite(L_EN_A, LOW);
  digitalWrite(L_EN_B, LOW);
}
void driveSide(uint8_t fwd, uint8_t rev, uint8_t enA, uint8_t enB, float speed) {
  float mag = fabs(speed);
  if (mag < 0.005f) {
    analogWrite(fwd, 0);
    analogWrite(rev, 0);
    digitalWrite(enA, LOW);
    digitalWrite(enB, LOW);
    return;
  }
  float ratio = clampf(mag / (MAX_LINEAR + MAX_ANGULAR * WHEEL_SEPARATION * 0.5f), 0.0f, 1.0f);
  uint8_t duty = (uint8_t)(MIN_MOVE_DUTY + ratio * (MAX_DUTY - MIN_MOVE_DUTY));
  digitalWrite(enA, HIGH);
  digitalWrite(enB, HIGH);
  if (speed > 0) {
    analogWrite(fwd, duty);
    analogWrite(rev, 0);
  } else {
    analogWrite(rev, duty);
    analogWrite(fwd, 0);
  }
}
void setTwist(float v, float w) {
  v = clampf(v, -MAX_LINEAR, MAX_LINEAR);
  w = clampf(w, -MAX_ANGULAR, MAX_ANGULAR);
  target_left = v - w * WHEEL_SEPARATION * 0.5f;
  target_right = v + w * WHEEL_SEPARATION * 0.5f;
  last_cmd_ms = millis();
}
void applySafetyFilter() {
  float net = target_left + target_right;
#if ENABLE_BUMP_SAFETY
  if (bump_active) {
    target_left = 0;
    target_right = 0;
    return;
  }
#endif
#if ENABLE_ULTRASONIC_SAFETY
  if (front_cm > 0 && front_cm < OBSTACLE_STOP_CM && net > 0) {
    target_left = 0;
    target_right = 0;
  }
  if (rear_cm > 0 && rear_cm < OBSTACLE_STOP_CM && net < 0) {
    target_left = 0;
    target_right = 0;
  }
#endif
}
void applyDrive() {
  driveSide(R_FWD_PWM, R_REV_PWM, R_EN_A, R_EN_B, target_right);
  driveSide(L_FWD_PWM, L_REV_PWM, L_EN_A, L_EN_B, target_left);
}
long readUltrasonicCm(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  long dur = pulseIn(echo, HIGH, 25000UL);
  if (dur == 0) return -1;
  return (long)(dur * 0.0343f / 2.0f);
}
void updateSafetySensors() {
  unsigned long now = millis();
  if (now - last_safety_ms < SAFETY_PERIOD_MS) return;
  last_safety_ms = now;
#if ENABLE_BUMP_SAFETY
  bump_active = (digitalRead(BUMP_L) == LOW || digitalRead(BUMP_R) == LOW);
#endif
#if ENABLE_ULTRASONIC_SAFETY
  if (safety_toggle == 0) {
    front_cm = readUltrasonicCm(FRONT_TRIG, FRONT_ECHO);
    safety_toggle = 1;
  } else {
    rear_cm = readUltrasonicCm(REAR_TRIG, REAR_ECHO);
    safety_toggle = 0;
  }
#endif
}
void handleBT() {
  if (!SerialBT.available()) return;
  char c = SerialBT.read();
  last_cmd_ms = millis();
  switch (c) {
    case 'a':
      drive_mode = MODE_AUTONOMOUS;
      setTwist(0, 0);
      SerialBT.println("AUTONOMOUS");
      break;
    case 'm':
      drive_mode = MODE_MANUAL;
      setTwist(0, 0);
      SerialBT.println("MANUAL");
      break;
    case 'u':
      sweepingFront = true;
      frontSweepPos = 90;
      frontSweepEnd = 135;
      break;
    case 'd':
      sweepingFront = true;
      frontSweepPos = 135;
      frontSweepEnd = 90;
      break;
    case 'v':
      sweepingRear = true;
      rearSweepPos = 90;
      rearSweepEnd = 45;
      break;
    case 'e':
      sweepingRear = true;
      rearSweepPos = 45;
      rearSweepEnd = 90;
      break;
    default:
      if (drive_mode == MODE_MANUAL) {
        if (c == 'f') setTwist(MANUAL_LIN, 0);
        else if (c == 'b') setTwist(-MANUAL_LIN, 0);
        else if (c == 'l') setTwist(0, MANUAL_ANG);
        else if (c == 'r') setTwist(0, -MANUAL_ANG);
        else if (c == 's') setTwist(0, 0);
      }
      break;
  }
}
void publishImu() {
  if (!mpu_ok) return;
  mpu.update();
  float yaw = mpu.getAngleZ() * DEG_TO_RAD;
  imu_msg.orientation.x = 0;
  imu_msg.orientation.y = 0;
  imu_msg.orientation.z = sin(yaw * 0.5f);
  imu_msg.orientation.w = cos(yaw * 0.5f);
  imu_msg.angular_velocity.x = mpu.getGyroX() * DEG_TO_RAD;
  imu_msg.angular_velocity.y = mpu.getGyroY() * DEG_TO_RAD;
  imu_msg.angular_velocity.z = mpu.getGyroZ() * DEG_TO_RAD;
  imu_msg.linear_acceleration.x = mpu.getAccX() * 9.81f;
  imu_msg.linear_acceleration.y = mpu.getAccY() * 9.81f;
  imu_msg.linear_acceleration.z = mpu.getAccZ() * 9.81f;
  imu_msg.orientation_covariance[0] = 0.01;
  imu_msg.orientation_covariance[4] = 0.01;
  imu_msg.orientation_covariance[8] = 0.05;
  imu_msg.angular_velocity_covariance[0] = 0.01;
  imu_msg.angular_velocity_covariance[4] = 0.01;
  imu_msg.angular_velocity_covariance[8] = 0.01;
  imu_msg.linear_acceleration_covariance[0] = 0.1;
  imu_msg.linear_acceleration_covariance[4] = 0.1;
  imu_msg.linear_acceleration_covariance[8] = 0.1;
  RCSOFTCHECK(rcl_publish(&imu_pub, &imu_msg, NULL));
}
void cmdVelCallback(const void* msgin) {
  if (drive_mode != MODE_AUTONOMOUS) return;
  const geometry_msgs__msg__Twist* m = (const geometry_msgs__msg__Twist*)msgin;
  setTwist((float)m->linear.x, (float)m->angular.z);
}
void initPins() {
  uint8_t outs[] = { R_FWD_PWM, R_REV_PWM, L_FWD_PWM, L_REV_PWM, R_EN_A, R_EN_B, L_EN_A, L_EN_B };
  for (uint8_t i = 0; i < 8; i++) pinMode(outs[i], OUTPUT);
  pinMode(FRONT_TRIG, OUTPUT);
  pinMode(REAR_TRIG, OUTPUT);
  digitalWrite(FRONT_TRIG, LOW);
  digitalWrite(REAR_TRIG, LOW);
  pinMode(FRONT_ECHO, INPUT);
  pinMode(REAR_ECHO, INPUT);
  pinMode(BUMP_L, INPUT);
  pinMode(BUMP_R, INPUT);
  stopMotors();
}
void timerCallback(rcl_timer_t* timer, int64_t) {
  if (timer == NULL) return;
  heartbeat_counter++;
  heartbeat_msg.data = heartbeat_counter;
  boot_safe_msg.data = true;
  i2c_status_msg.data = i2c_status_value;
  RCSOFTCHECK(rcl_publish(&heartbeat_pub, &heartbeat_msg, NULL));
  RCSOFTCHECK(rcl_publish(&boot_safe_pub, &boot_safe_msg, NULL));
  RCSOFTCHECK(rcl_publish(&i2c_status_pub, &i2c_status_msg, NULL));
}
bool createEntities() {
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "stairbot_esp32", "", &support));
  RCCHECK(rclc_publisher_init_default(&heartbeat_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32), "/stairbot/heartbeat"));
  RCCHECK(rclc_publisher_init_default(&boot_safe_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "/stairbot/boot_safe"));
  RCCHECK(rclc_publisher_init_default(&i2c_status_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8), "/stairbot/i2c_status"));
  RCCHECK(rclc_publisher_init_default(&imu_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "/imu"));
  RCCHECK(rclc_subscription_init_default(&cmd_vel_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel"));
  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_timer_init_default(&publish_timer, &support, RCL_MS_TO_NS(1000), timerCallback));
  RCCHECK(rclc_executor_add_timer(&executor, &publish_timer));
  RCCHECK(rclc_executor_add_subscription(&executor, &cmd_vel_sub, &cmd_vel_msg, &cmdVelCallback, ON_NEW_DATA));
  heartbeat_msg.data = 0;
  boot_safe_msg.data = true;
  i2c_status_msg.data = i2c_status_value;
  return true;
}
void destroyEntities() {
  if (!entities_created) return;
  stopMotors();
  rcl_subscription_fini(&cmd_vel_sub, &node);
  rcl_timer_fini(&publish_timer);
  rcl_publisher_fini(&heartbeat_pub, &node);
  rcl_publisher_fini(&boot_safe_pub, &node);
  rcl_publisher_fini(&i2c_status_pub, &node);
  rcl_publisher_fini(&imu_pub, &node);
  rclc_executor_fini(&executor);
  rcl_node_fini(&node);
  rclc_support_fini(&support);
  entities_created = false;
}
void setup() {
  initPins();
  stopMotors();
  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  delay(50);
  pwm.begin();
  pwm.setPWMFreq(50);
  setDS3218Angle(FRONT_LEFT_CH, 90);
  setDS3218Angle(FRONT_RIGHT_CH, 90);
  setDS3218Angle(REAR_LEFT_CH, 90);
  setTD8120Angle(REAR_RIGHT_CH, 90);
  i2c_status_value = scanI2C();
  if (mpu.begin() == 0) {
    mpu.calcOffsets();
    mpu_ok = true;
  }
  SerialBT.begin("Robot | StairDoc");
  set_microros_transports();
  delay(2000);
  agent_state = WAITING_AGENT;
  last_ping_ms = 0;
  last_retry_ms = 0;
  spin_fail_count = 0;
  drive_mode = MODE_MANUAL;
  setTwist(0, 0);
  stopMotors();
}
void loop() {
  const unsigned long now = millis();
  if (now - last_i2c_ms >= I2C_RESCAN_MS) {
    last_i2c_ms = now;
    i2c_status_value = scanI2C();
  }
  handleBT();
  updateSweeps();
  updateSafetySensors();
  unsigned long to = (drive_mode == MODE_AUTONOMOUS) ? AUTO_TIMEOUT_MS : MANUAL_TIMEOUT_MS;
  if (now - last_cmd_ms > to) {
    target_left = 0;
    target_right = 0;
  }
  applySafetyFilter();
  applyDrive();
  switch (agent_state) {
    case WAITING_AGENT:
      if (now - last_ping_ms >= PING_INTERVAL_MS) {
        last_ping_ms = now;
        if (RMW_RET_OK == rmw_uros_ping_agent(1000, 1)) agent_state = AGENT_AVAILABLE;
      }
      break;
    case AGENT_AVAILABLE:
      if (createEntities()) {
        entities_created = true;
        agent_state = AGENT_CONNECTED;
        spin_fail_count = 0;
        last_ping_ms = now;
      } else {
        destroyEntities();
        agent_state = WAITING_AGENT;
        last_retry_ms = now;
        delay(RETRY_DELAY_MS);
      }
      break;
    case AGENT_CONNECTED:
      if (now - last_imu_ms >= IMU_PERIOD_MS) {
        last_imu_ms = now;
        publishImu();
      }
      if (rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)) != RCL_RET_OK) spin_fail_count++;
      else spin_fail_count = 0;
      if (now - last_ping_ms >= CONNECTED_PING_INTERVAL_MS) {
        last_ping_ms = now;
        if (RMW_RET_OK != rmw_uros_ping_agent(1000, 1)) spin_fail_count = SPIN_FAIL_THRESHOLD;
      }
      if (spin_fail_count >= SPIN_FAIL_THRESHOLD) {
        destroyEntities();
        agent_state = AGENT_DISCONNECTED;
        last_retry_ms = now;
      }
      break;
    case AGENT_DISCONNECTED:
      if (now - last_retry_ms >= RETRY_DELAY_MS) {
        agent_state = WAITING_AGENT;
        last_ping_ms = 0;
      }
      break;
  }
}
