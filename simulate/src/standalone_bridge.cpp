#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <crb_ros_msg/msg/joystick_cmd_report.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <mujoco/mujoco.h>
#include "joystick/joystick.h"

#include <iostream>
#include <unordered_map>
#include <vector>
#include <mutex>
#include <string>
#include <memory>
#include <thread>
#include <atomic>
#include <cstring>
#include <cerrno>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>

#define NUM_MOTORS 25
#define SHM_NAME "/casbot_mujoco_shm"

// Shared memory layout between simulator and bridge
struct SharedData {
    std::atomic<bool> sim_ready;
    std::atomic<bool> bridge_ready;
    double q[NUM_MOTORS];           // joint positions (from sensor)
    double dq[NUM_MOTORS];          // joint velocities
    double tau[NUM_MOTORS];         // joint torques
    double q_cmd[NUM_MOTORS];       // target positions (to simulator)
    double dq_cmd[NUM_MOTORS];      // target velocities
    double tau_ff[NUM_MOTORS];      // feedforward torque
    double kp[NUM_MOTORS];          // PD stiffness (model values, bus order)
    double kd[NUM_MOTORS];          // PD damping (model values, bus order)
    double imu_quat[4];             // IMU orientation quaternion
    double imu_gyro[3];             // angular velocity
    double imu_acc[3];              // linear acceleration
    double base_vel[3];             // base linear velocity
    double joy_axes[8];             // joystick axes for /motion/joy
    int    joy_buttons[16];         // joystick buttons for /motion/joy
};

class CasbotBridge : public rclcpp::Node
{
public:
    CasbotBridge(SharedData *shm)
        : Node("casbot_bridge"), shm_(shm)
    {
        js_ = std::make_unique<Joystick>("/dev/input/js0");
        if (js_->isFound()) {
            std::cout << "[CasbotBridge] Joystick found: /dev/input/js0" << std::endl;
        } else {
            std::cout << "[CasbotBridge] No joystick, using keyboard fallback" << std::endl;
        }
        joint_cmd_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/motion/joint_cmd", 10,
            std::bind(&CasbotBridge::handleJointCmd, this, std::placeholders::_1));

        joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
            "/motion/joint_state", 10);

        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(
            "/motion/imu", 10);

        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
            "/motion/cmd_vel", 10);

        joy_pub_ = this->create_publisher<crb_ros_msg::msg::JoystickCmdReport>(
            "/joystick_events", 10);

        pd_gains_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/motion/pd_gains", 10,
            std::bind(&CasbotBridge::handlePdGains, this, std::placeholders::_1));

        // Joint names in actuator order
        joint_names_ = {
            "leg_l1_joint", "leg_l2_joint", "leg_l3_joint",
            "leg_l4_joint", "leg_l5_joint", "leg_l6_joint",
            "leg_r1_joint", "leg_r2_joint", "leg_r3_joint",
            "leg_r4_joint", "leg_r5_joint", "leg_r6_joint",
            "head_yaw_joint", "head_pitch_joint",
            "waist_yaw_joint",
            "l_shoulder_pitch_joint", "l_shoulder_roll_joint", "l_shoulder_yaw_joint",
            "l_elbow_pitch_joint", "l_wrist_yaw_joint",
            "r_shoulder_pitch_joint", "r_shoulder_roll_joint", "r_shoulder_yaw_joint",
            "r_elbow_pitch_joint", "r_wrist_yaw_joint"
        };

        // 1000Hz control loop
        timer_ = this->create_wall_timer(
            std::chrono::microseconds(1000),
            std::bind(&CasbotBridge::run, this));

        shm_->bridge_ready = true;

        // Initialize PD gains in shared memory (exact ONNX model values, bus order)
        static const double bus_kp[NUM_MOTORS] = {
          276.311, 276.311, 156.310, 276.311, 156.310, 156.310,
          276.311, 276.311, 156.310, 276.311, 156.310, 156.310,
          0.000, 0.000,
          276.311,
          130.201, 130.201, 96.825, 130.201, 96.825,
          130.201, 130.201, 96.825, 130.201, 96.825
        };
        static const double bus_kd[NUM_MOTORS] = {
          17.591, 17.591, 9.951, 17.591, 9.951, 9.951,
          17.591, 17.591, 9.951, 17.591, 9.951, 9.951,
          0.000, 0.000,
          17.591,
          8.289, 8.289, 6.164, 8.289, 6.164,
          8.289, 8.289, 6.164, 8.289, 6.164
        };
        for (int i = 0; i < NUM_MOTORS; i++) {
          shm_->kp[i] = bus_kp[i];
          shm_->kd[i] = bus_kd[i];
        }
        std::cout << "[CasbotBridge] Bridge ready, waiting for simulator..." << std::endl;
    }

private:
    SharedData *shm_;
    std::vector<std::string> joint_names_;

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_cmd_sub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<crb_ros_msg::msg::JoystickCmdReport>::SharedPtr joy_pub_;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr pd_gains_sub_;
    std::unique_ptr<Joystick> js_;

    void handleJointCmd(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        if (!shm_->sim_ready) return;

        for (size_t j = 0; j < msg->name.size() && j < msg->position.size(); j++) {
            for (int i = 0; i < NUM_MOTORS; i++) {
                if (msg->name[j] == joint_names_[i]) {
                    if (j < msg->position.size()) shm_->q_cmd[i] = msg->position[j];
                    if (j < msg->velocity.size()) shm_->dq_cmd[i] = msg->velocity[j];
                    if (j < msg->effort.size())   shm_->tau_ff[i] = msg->effort[j];
                    break;
                }
            }
        }
    }

    void handlePdGains(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
    {
        if (msg->data.size() < NUM_MOTORS * 2) return;
        // Ignore zero Kp (PASSIVE state publishes all zeros)
        bool all_zero = true;
        for (int i = 0; i < NUM_MOTORS; i++) {
            if (msg->data[i] != 0.0) { all_zero = false; break; }
        }
        if (all_zero) return;
        for (int i = 0; i < NUM_MOTORS; i++) {
            shm_->kp[i] = msg->data[i];
            shm_->kd[i] = msg->data[i + NUM_MOTORS];
        }
    }

    void run()
    {
        if (!shm_->sim_ready) return;

        // Publish joint state
        auto joint_state_msg = sensor_msgs::msg::JointState();
        joint_state_msg.header.stamp = this->now();
        joint_state_msg.name = joint_names_;
        joint_state_msg.position.resize(NUM_MOTORS);
        joint_state_msg.velocity.resize(NUM_MOTORS);
        joint_state_msg.effort.resize(NUM_MOTORS);

        for (int i = 0; i < NUM_MOTORS; i++) {
            joint_state_msg.position[i] = shm_->q[i];
            joint_state_msg.velocity[i] = shm_->dq[i];
            joint_state_msg.effort[i] = shm_->tau[i];
        }
        joint_state_pub_->publish(joint_state_msg);

        // Publish IMU
        auto imu_msg = sensor_msgs::msg::Imu();
        imu_msg.header.stamp = this->now();
        imu_msg.header.frame_id = "imu";
        imu_msg.orientation.w = shm_->imu_quat[0];
        imu_msg.orientation.x = shm_->imu_quat[1];
        imu_msg.orientation.y = shm_->imu_quat[2];
        imu_msg.orientation.z = shm_->imu_quat[3];
        imu_msg.angular_velocity.x = shm_->imu_gyro[0];
        imu_msg.angular_velocity.y = shm_->imu_gyro[1];
        imu_msg.angular_velocity.z = shm_->imu_gyro[2];
        imu_msg.linear_acceleration.x = shm_->imu_acc[0];
        imu_msg.linear_acceleration.y = shm_->imu_acc[1];
        imu_msg.linear_acceleration.z = shm_->imu_acc[2];
        imu_pub_->publish(imu_msg);

        // Publish command velocity
        auto twist_msg = geometry_msgs::msg::Twist();
        twist_msg.linear.x = shm_->base_vel[0];
        twist_msg.linear.y = shm_->base_vel[1];
        twist_msg.linear.z = shm_->base_vel[2];
        cmd_vel_pub_->publish(twist_msg);

        // Publish joystick (JoystickCmdReport, /joystick_events)
        auto joy_msg = crb_ros_msg::msg::JoystickCmdReport();

        if (js_ && js_->isFound()) {
            js_->getState();

            // Map F710 DirectInput raw buttons → JoystickCmdReport Button IDs
            // A=0, B=1, X=2, Y=3, LB=4, RB=5, BACK=6, START=7, LEFT_AXIS=9, RIGHT_AXIS=10, LT=11, RT=12
            static const int btn_map[] = {
                2,   // 0: X
                0,   // 1: A
                1,   // 2: B
                3,   // 3: Y
                4,   // 4: LB
                5,   // 5: RB
                11,  // 6: LT  (F710 DirectInput: trigger is a button, not axis)
                12,  // 7: RT  (F710 DirectInput: trigger is a button, not axis)
                6,   // 8: BACK (Select)
                7,   // 9: START
               -1,   // 10: Guide (unused)
                9,   // 11: Left Stick
            };
            for (int i = 0; i < 20; i++) {
                if (js_->button_[i]) {
                    int id = btn_map[i];
                    if (id >= 0) {
                        joy_msg.pressed_buttons.push_back(id);
                    }
                }
            }

            int max_val = 32767;
            joy_msg.left_x  = static_cast<float>(js_->axis_[0]) / max_val;
            joy_msg.left_y  = -static_cast<float>(js_->axis_[1]) / max_val;
            joy_msg.right_x = static_cast<float>(js_->axis_[3]) / max_val;
            joy_msg.right_y = -static_cast<float>(js_->axis_[4]) / max_val;
            joy_msg.axis_x  = static_cast<int8_t>(js_->axis_[6]);
            joy_msg.axis_y  = static_cast<int8_t>(js_->axis_[7]);
        } else {
            // Fallback to keyboard via shared memory
            for (int i = 0; i < 16; i++) {
                if (shm_->joy_buttons[i]) {
                    joy_msg.pressed_buttons.push_back(i);
                }
            }
            joy_msg.left_x = static_cast<float>(shm_->joy_axes[0]);
            joy_msg.left_y = static_cast<float>(shm_->joy_axes[1]);
            joy_msg.right_x = static_cast<float>(shm_->joy_axes[2]);
            joy_msg.right_y = static_cast<float>(shm_->joy_axes[3]);
            joy_msg.axis_x = static_cast<int8_t>(shm_->joy_axes[6]);
            joy_msg.axis_y = static_cast<int8_t>(shm_->joy_axes[7]);
        }
        joy_pub_->publish(joy_msg);
    }
};

int main(int argc, char **argv)
{
    std::cout << "[CasbotBridge] Starting..." << std::endl;

    // Create shared memory
    int fd = shm_open(SHM_NAME, O_CREAT | O_RDWR, 0666);
    if (fd < 0) {
        std::cerr << "[ERROR] Failed to create shared memory" << std::endl;
        return 1;
    }
    if (ftruncate(fd, sizeof(SharedData)) != 0) {
        std::cerr << "[ERROR] Failed to resize shared memory: " << strerror(errno) << std::endl;
        return 1;
    }

    SharedData *shm = static_cast<SharedData *>(
        mmap(nullptr, sizeof(SharedData), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));
    close(fd);

    if (shm == MAP_FAILED) {
        std::cerr << "[ERROR] Failed to map shared memory" << std::endl;
        return 1;
    }

    // Initialize command values to zero (simulator will set actual positions)
    memset(shm->q_cmd, 0, sizeof(shm->q_cmd));
    memset(shm->dq_cmd, 0, sizeof(shm->dq_cmd));
    memset(shm->tau_ff, 0, sizeof(shm->tau_ff));

    rclcpp::init(argc, argv);
    auto node = std::make_shared<CasbotBridge>(shm);
    rclcpp::spin(node);
    rclcpp::shutdown();

    munmap(shm, sizeof(SharedData));
    return 0;
}
