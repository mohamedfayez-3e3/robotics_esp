#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <std_msgs/msg/int16_multi_array.h>
#include <std_msgs/msg/string.h>

// ============================================
// 1. WiFi Configuration
// ============================================

char ssid[] = "asu";
char password[] = "asu12345";

// Ubuntu Laptop IP Address
IPAddress agent_ip(10, 121, 73, 46);

const size_t agent_port = 8888;

// ============================================
// 2. micro-ROS Objects
// ============================================

rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;

rcl_subscription_t subscriber;
rcl_publisher_t publisher;

rclc_executor_t executor;

// ============================================
// 3. ROS Messages
// ============================================

std_msgs__msg__Int16MultiArray servo_msg;
std_msgs__msg__String status_msg;

const size_t NUM_SERVOS = 6;

// PCA9685: ROS commands are JOINT angles in degrees (URDF zero = 0).
// Initial calibration from the arm reference firmware; verify on hardware.
const uint8_t SDA_PIN = 21;
const uint8_t SCL_PIN = 22;
const uint16_t SERVO_FREQ = 50;
const uint16_t SERVO_MIN_US = 1000;
const uint16_t SERVO_MAX_US = 2000;
Adafruit_PWMServoDriver pwm(0x40);

struct JointConfig
{
    uint8_t channel;
    int16_t minDeg;
    int16_t maxDeg;
    int16_t centerDeg;
    int8_t direction;
};

const JointConfig joints[NUM_SERVOS] = {
    {0, -90, 90, 90, +1}, // Base
    {1, -90, 90, 90, +1}, // Shoulder
    {2, -90, 90, 90, +1}, // Elbow
    {3, -90, 90, 90, +1}, // Wrist pitch
    {4, -90, 90, 90, +1}, // Wrist roll
    {5, -45, 45, 90, +1}  // Gripper
};

bool pwm_ready = false;
bool have_command = false;
int32_t current_cdeg[NUM_SERVOS] = {};
int32_t target_cdeg[NUM_SERVOS] = {};
uint16_t last_pulse_us[NUM_SERVOS] = {};
uint32_t last_servo_update = 0;
const uint32_t CONTROL_PERIOD_MS = 20;
const int32_t MAX_SPEED_DEG_S = 120;

int16_t servo_buffer[NUM_SERVOS];

char status_buffer[] = "ESP32 CONNECTED";

// ============================================
// 4. Connection Variables
// ============================================

unsigned long last_ping = 0;
unsigned long last_status = 0;

bool agent_connected = false;

// ============================================
// 5. Error Handling
// ============================================

void checkError(rcl_ret_t result, const char *operation)
{
    if (result != RCL_RET_OK)
    {
        Serial.print("[ERROR] ");
        Serial.println(operation);

        delay(2000);
        ESP.restart();
    }
}

// ============================================
// PCA9685 helpers
// ============================================

bool setupServos()
{
    Wire.begin(SDA_PIN, SCL_PIN);
    if (!pwm.begin())
    {
        Serial.println("[ERROR] PCA9685 not found at 0x40");
        return false;
    }
    Wire.setClock(100000);
    pwm.setPWMFreq(SERVO_FREQ);
    delay(10);
    // Do not command a home position on boot. Wait for a valid ROS message.
    Serial.println("[OK] PCA9685 initialized");
    return true;
}

int16_t clampJoint(size_t i, int16_t angle)
{
    if (angle < joints[i].minDeg) return joints[i].minDeg;
    if (angle > joints[i].maxDeg) return joints[i].maxDeg;
    return angle;
}

void writeJoint(size_t i, int32_t joint_cdeg)
{
    int32_t servo_cdeg = joints[i].centerDeg * 100L +
                         joints[i].direction * joint_cdeg;
    if (servo_cdeg < 0) servo_cdeg = 0;
    if (servo_cdeg > 18000) servo_cdeg = 18000;

    uint16_t pulse_us = SERVO_MIN_US +
        (servo_cdeg * (SERVO_MAX_US - SERVO_MIN_US) + 9000) / 18000;

    if (pulse_us != last_pulse_us[i])
    {
        pwm.writeMicroseconds(joints[i].channel, pulse_us);
        last_pulse_us[i] = pulse_us;
    }
}

void updateServos()
{
    if (!pwm_ready || !have_command || !agent_connected) return;
    uint32_t now = millis();
    uint32_t dt = now - last_servo_update;
    if (dt < CONTROL_PERIOD_MS) return;
    last_servo_update = now;
    if (dt > 100) dt = 100;

    const int32_t max_step = MAX_SPEED_DEG_S * (int32_t)dt / 10;
    for (size_t i = 0; i < NUM_SERVOS; i++)
    {
        int32_t step = target_cdeg[i] - current_cdeg[i];
        if (step > max_step) step = max_step;
        if (step < -max_step) step = -max_step;
        current_cdeg[i] += step;
        writeJoint(i, current_cdeg[i]);
    }
}

// ============================================
// 6. Subscriber Callback
// ============================================

void servoCallback(const void *msgin)
{
    const std_msgs__msg__Int16MultiArray *msg =
        (const std_msgs__msg__Int16MultiArray *)msgin;

    // Check number of received angles
    if (msg == nullptr || msg->data.data == nullptr ||
        msg->data.size != NUM_SERVOS || msg->layout.data_offset != 0)
    {
        Serial.println("[ERROR] Expected 6 servo angles");
        return;
    }

    if (!pwm_ready)
    {
        Serial.println("[ERROR] Command ignored: PCA9685 unavailable");
        return;
    }

    Serial.println();
    Serial.println("============================");
    Serial.println("New message received");
    Serial.println("============================");

    for (size_t i = 0; i < NUM_SERVOS; i++)
    {
        Serial.print("Servo ");
        Serial.print(i + 1);
        Serial.print(": ");
        Serial.print(msg->data.data[i]);
        const int16_t applied = clampJoint(i, msg->data.data[i]);
        target_cdeg[i] = (int32_t)applied * 100;
        Serial.print(" deg -> target ");
        Serial.print(applied);
        Serial.println(" deg");
    }

    if (!have_command)
    {
        // Physical positions are unknown without feedback. The first command
        // establishes the initial setpoints; use a safe pose when commissioning.
        for (size_t i = 0; i < NUM_SERVOS; i++)
        {
            current_cdeg[i] = target_cdeg[i];
            writeJoint(i, current_cdeg[i]);
        }
        last_servo_update = millis();
        have_command = true;
    }

    Serial.println("============================");
}

// ============================================
// 7. Publish Connection Status
// ============================================

void publishStatus()
{
    rcl_ret_t result = rcl_publish(
        &publisher,
        &status_msg,
        NULL
    );

    if (result != RCL_RET_OK)
    {
        Serial.println("[ERROR] Status publish failed");
    }
}

// ============================================
// 8. Initialize Messages
// ============================================

void initMessages()
{
    // Subscriber message memory
    servo_msg.data.data = servo_buffer;
    servo_msg.data.size = 0;
    servo_msg.data.capacity = NUM_SERVOS;

    servo_msg.layout.dim.data = NULL;
    servo_msg.layout.dim.size = 0;
    servo_msg.layout.dim.capacity = 0;
    servo_msg.layout.data_offset = 0;

    // Publisher message memory
    status_msg.data.data = status_buffer;
    status_msg.data.size = strlen(status_buffer);
    status_msg.data.capacity = sizeof(status_buffer);
}

// ============================================
// 9. Initialize micro-ROS
// ============================================

void initMicroROS()
{
    allocator = rcl_get_default_allocator();

    // Initialize support
    checkError(
        rclc_support_init(
            &support,
            0,
            NULL,
            &allocator
        ),
        "Support initialization"
    );

    // Create node
    checkError(
        rclc_node_init_default(
            &node,
            "esp32_arm",
            "",
            &support
        ),
        "Node initialization"
    );

    // Create subscriber
    checkError(
        rclc_subscription_init_default(
            &subscriber,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Int16MultiArray
            ),
            "/arm/servo_cmd"
        ),
        "Subscriber initialization"
    );

    // Create publisher
    checkError(
        rclc_publisher_init_default(
            &publisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                String
            ),
            "/arm/esp_status"
        ),
        "Publisher initialization"
    );

    // Create executor
    executor = rclc_executor_get_zero_initialized_executor();

    checkError(
        rclc_executor_init(
            &executor,
            &support.context,
            1,
            &allocator
        ),
        "Executor initialization"
    );

    // Add subscriber to executor
    checkError(
        rclc_executor_add_subscription(
            &executor,
            &subscriber,
            &servo_msg,
            &servoCallback,
            ON_NEW_DATA
        ),
        "Executor subscription"
    );

    agent_connected = true;

    Serial.println("[OK] micro-ROS initialized");
    Serial.println("[OK] Publisher created");
    Serial.println("[OK] Subscriber created");

    // Notify ROS2 immediately
    publishStatus();
}

// ============================================
// 10. Setup
// ============================================

void setup()
{
    Serial.begin(115200);

    delay(2000);

    Serial.println();
    Serial.println("================================");
    Serial.println("ESP32 micro-ROS WiFi Servo Controller");
    Serial.println("================================");

    pwm_ready = setupServos();

    Serial.println("Connecting to WiFi...");

    // Configure WiFi UDP transport
    set_microros_wifi_transports(
        ssid,
        password,
        agent_ip,
        agent_port
    );

    Serial.println("[OK] WiFi connected");

    Serial.print("ESP32 IP: ");
    Serial.println(WiFi.localIP());

    Serial.print("Agent IP: ");
    Serial.println(agent_ip);

    Serial.print("Agent Port: ");
    Serial.println(agent_port);

    // Wait for micro-ROS agent
    Serial.println("Waiting for micro-ROS Agent...");

    while (rmw_uros_ping_agent(1000, 1) != RMW_RET_OK)
    {
        Serial.println("Agent not available...");
        delay(1000);
    }

    Serial.println("[OK] Agent detected");

    initMessages();
    initMicroROS();

    Serial.println("[OK] ESP32 CONNECTED TO ROS2");
    Serial.println("Waiting for servo commands...");
}

// ============================================
// 11. Main Loop
// ============================================

void loop()
{
    if (!agent_connected)
    {
        return;
    }

    // Receive ROS2 messages
    rclc_executor_spin_some(
        &executor,
        RCL_MS_TO_NS(10)
    );

    // Check connection every 1000 ms
    if (millis() - last_ping >= 1000)
    {
        last_ping = millis();

        if (WiFi.status() != WL_CONNECTED ||
            rmw_uros_ping_agent(200, 2) != RMW_RET_OK)
        {
            agent_connected = false;

            Serial.println("[ERROR] Connection lost");
            Serial.println("Reconnecting...");

            delay(1000);
            ESP.restart();
        }
    }

    // Apply the latest targets at 50 Hz via I2C.
    // On connection loss the existing reconnect path restarts the ESP32.
    updateServos();

    // Publish connection status every 2 seconds
    if (millis() - last_status >= 2000)
    {
        last_status = millis();

        publishStatus();
    }

    delay(5);
}