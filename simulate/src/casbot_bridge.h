#pragma once

#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <iostream>
#include <unordered_map>
#include <vector>
#include <mutex>
#include <string>
#include <cmath>

#include "param.h"
#include "physics_joystick.h"

#define MOTOR_SENSOR_NUM 3

class CasbotBridge : public rclcpp::Node
{
public:
    CasbotBridge(mjModel *model, mjData *data)
        : Node("casbot_bridge"), mj_model_(model), mj_data_(data)
    {
        std::cout << "[CasbotBridge] Constructor start, nu=" << mj_model_->nu << std::endl;
        num_motor_ = mj_model_->nu;

        std::cout << "[CasbotBridge] declaring parameters..." << std::endl;
        declare_parameter("domain_id", param::config.domain_id);
        declare_parameter("interface", param::config.interface);

        std::cout << "[CasbotBridge] checking sensors..." << std::endl;
        _check_sensors();

        if (param::config.print_scene_information == 1) {
            std::cout << "[CasbotBridge] printing scene info..." << std::endl;
            printSceneInformation();
        }

        std::cout << "[CasbotBridge] init joint names..." << std::endl;
        _init_joint_names();
        std::cout << "[CasbotBridge] init pd params..." << std::endl;
        _init_pd_params();

        if (param::config.use_joystick == 1) {
            if (param::config.joystick_type == "xbox") {
                joystick_ = std::make_shared<XBoxJoystick>(
                    param::config.joystick_device, param::config.joystick_bits);
            } else if (param::config.joystick_type == "switch") {
                joystick_ = std::make_shared<SwitchJoystick>(
                    param::config.joystick_device, param::config.joystick_bits);
            } else {
                std::cerr << "Unsupported joystick type: " << param::config.joystick_type << std::endl;
                exit(EXIT_FAILURE);
            }
        }

        // ROS2 pub/sub
        joint_cmd_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/motion/joint_cmd", 10,
            std::bind(&CasbotBridge::handleJointCmd, this, std::placeholders::_1));

        joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
            "/motion/joint_state", 10);

        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(
            "/motion/imu", 10);

        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
            "/motion/cmd_vel", 10);

        // 1000Hz control loop
        timer_ = this->create_wall_timer(
            std::chrono::microseconds(1000),
            std::bind(&CasbotBridge::run, this));

        // Initialize targets to current position
        q_target_.resize(num_motor_, 0.0);
        dq_target_.resize(num_motor_, 0.0);
        tau_ff_.resize(num_motor_, 0.0);
        for (int i = 0; i < num_motor_; i++) {
            q_target_[i] = mj_data_->sensordata[i];
        }
        std::cout << "[CasbotBridge] Constructor done." << std::endl << std::flush;
    }

    void printSceneInformation()
    {
        auto printObjects = [this](const char* title, int count, int type, auto getIndex) {
            std::cout << "<<------------- " << title << " ------------->> " << std::endl;
            for (int i = 0; i < count; i++) {
                const char* name = mj_id2name(mj_model_, type, i);
                if (name) {
                    std::cout << title << "_index: " << getIndex(i)
                              << ", name: " << name;
                    if (type == mjOBJ_SENSOR) {
                        std::cout << ", dim: " << mj_model_->sensor_dim[i];
                    }
                    std::cout << std::endl;
                }
            }
            std::cout << std::endl;
        };

        printObjects("Link", mj_model_->nbody, mjOBJ_BODY, [](int i) { return i; });
        printObjects("Joint", mj_model_->njnt, mjOBJ_JOINT, [](int i) { return i; });
        printObjects("Actuator", mj_model_->nu, mjOBJ_ACTUATOR, [](int i) { return i; });

        int sensorIndex = 0;
        printObjects("Sensor", mj_model_->nsensor, mjOBJ_SENSOR, [&](int i) {
            int currentIndex = sensorIndex;
            sensorIndex += mj_model_->sensor_dim[i];
            return currentIndex;
        });
    }

    std::shared_ptr<CasBotJoystick> getJoystick() { return joystick_; }

private:
    mjModel *mj_model_;
    mjData *mj_data_;
    int num_motor_;

    // Sensor addresses
    int imu_quat_adr_ = -1;
    int imu_gyro_adr_ = -1;
    int imu_acc_adr_ = -1;
    int frame_pos_adr_ = -1;
    int frame_vel_adr_ = -1;

    // Joint name mapping: name -> motor_index
    std::unordered_map<std::string, int> joint_name_to_idx_;
    std::vector<std::string> joint_names_;

    // PD parameters (per joint)
    std::vector<double> kp_, kd_;

    // Command state from ROS2
    std::vector<double> q_target_;
    std::vector<double> dq_target_;
    std::vector<double> tau_ff_;
    std::mutex cmd_mutex_;

    // Joystick
    std::shared_ptr<CasBotJoystick> joystick_ = nullptr;

    // ROS2
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_cmd_sub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;

    void _check_sensors()
    {
        auto find_sensor = [this](const char* name) -> int {
            int id = mj_name2id(mj_model_, mjOBJ_SENSOR, name);
            return (id >= 0) ? mj_model_->sensor_adr[id] : -1;
        };

        imu_quat_adr_  = find_sensor("imu_quat");
        imu_gyro_adr_  = find_sensor("imu_gyro");
        imu_acc_adr_   = find_sensor("imu_acc");
        frame_pos_adr_ = find_sensor("frame_pos");
        frame_vel_adr_ = find_sensor("frame_vel");

        if (imu_quat_adr_ < 0) {
            std::cerr << "[WARN] imu_quat sensor not found" << std::endl;
        }
    }

    void _init_joint_names()
    {
        joint_names_.reserve(num_motor_);
        for (int i = 0; i < num_motor_; i++) {
            const char* name = mj_id2name(mj_model_, mjOBJ_ACTUATOR, i);
            if (name) {
                joint_names_.push_back(name);
                joint_name_to_idx_[name] = i;
            } else {
                joint_names_.push_back("unknown_" + std::to_string(i));
            }
        }
    }

    void _init_pd_params()
    {
        kp_.resize(num_motor_, 100.0);
        kd_.resize(num_motor_, 5.0);

        for (int i = 0; i < num_motor_; i++) {
            // Leg joints get higher stiffness
            if (joint_names_[i].find("leg_") != std::string::npos) {
                kp_[i] = 300.0;
                kd_[i] = 3.0;
            }
            // Arm/shoulder joints
            if (joint_names_[i].find("shoulder") != std::string::npos ||
                joint_names_[i].find("elbow") != std::string::npos) {
                kp_[i] = 150.0;
                kd_[i] = 5.0;
            }
            // Waist
            if (joint_names_[i].find("waist") != std::string::npos) {
                kp_[i] = 200.0;
                kd_[i] = 5.0;
            }
            // Head
            if (joint_names_[i].find("head") != std::string::npos) {
                kp_[i] = 50.0;
                kd_[i] = 3.0;
            }
            // Wrist
            if (joint_names_[i].find("wrist") != std::string::npos) {
                kp_[i] = 50.0;
                kd_[i] = 2.0;
            }

            this->declare_parameter<double>("kp." + joint_names_[i], kp_[i]);
            this->declare_parameter<double>("kd." + joint_names_[i], kd_[i]);
        }
    }

    void handleJointCmd(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        for (size_t j = 0; j < msg->name.size() && j < msg->position.size(); j++) {
            auto it = joint_name_to_idx_.find(msg->name[j]);
            if (it != joint_name_to_idx_.end()) {
                int idx = it->second;
                if (j < msg->position.size()) q_target_[idx] = msg->position[j];
                if (j < msg->velocity.size()) dq_target_[idx] = msg->velocity[j];
                if (j < msg->effort.size())   tau_ff_[idx] = msg->effort[j];
            }
        }
    }

    void run()
    {
        if (!mj_data_) return;

        // Update joystick
        if (joystick_) {
            joystick_->update();
        }

        // Update Kp/Kd from ROS2 parameters
        for (int i = 0; i < num_motor_; i++) {
            kp_[i] = this->get_parameter("kp." + joint_names_[i]).as_double();
            kd_[i] = this->get_parameter("kd." + joint_names_[i]).as_double();
        }

        // PD control: ctrl[i] = tau_ff + kp*(q_target - q) + kd*(dq_target - dq)
        {
            std::lock_guard<std::mutex> lock(cmd_mutex_);
            for (int i = 0; i < num_motor_; i++) {
                double q_actual = mj_data_->sensordata[i];
                double dq_actual = mj_data_->sensordata[i + num_motor_];
                mj_data_->ctrl[i] = tau_ff_[i]
                                  + kp_[i] * (q_target_[i] - q_actual)
                                  + kd_[i] * (dq_target_[i] - dq_actual);
            }
        }

        // Publish joint state
        auto joint_state_msg = sensor_msgs::msg::JointState();
        joint_state_msg.header.stamp = this->now();
        joint_state_msg.name.reserve(num_motor_);
        joint_state_msg.position.reserve(num_motor_);
        joint_state_msg.velocity.reserve(num_motor_);
        joint_state_msg.effort.reserve(num_motor_);

        for (int i = 0; i < num_motor_; i++) {
            joint_state_msg.name.push_back(joint_names_[i]);
            joint_state_msg.position.push_back(mj_data_->sensordata[i]);
            joint_state_msg.velocity.push_back(mj_data_->sensordata[i + num_motor_]);
            joint_state_msg.effort.push_back(mj_data_->sensordata[i + 2 * num_motor_]);
        }
        joint_state_pub_->publish(joint_state_msg);

        // Publish IMU
        if (imu_quat_adr_ >= 0 && imu_gyro_adr_ >= 0 && imu_acc_adr_ >= 0) {
            auto imu_msg = sensor_msgs::msg::Imu();
            imu_msg.header.stamp = this->now();
            imu_msg.header.frame_id = "imu";

            imu_msg.orientation.w = mj_data_->sensordata[imu_quat_adr_ + 0];
            imu_msg.orientation.x = mj_data_->sensordata[imu_quat_adr_ + 1];
            imu_msg.orientation.y = mj_data_->sensordata[imu_quat_adr_ + 2];
            imu_msg.orientation.z = mj_data_->sensordata[imu_quat_adr_ + 3];

            imu_msg.angular_velocity.x = mj_data_->sensordata[imu_gyro_adr_ + 0];
            imu_msg.angular_velocity.y = mj_data_->sensordata[imu_gyro_adr_ + 1];
            imu_msg.angular_velocity.z = mj_data_->sensordata[imu_gyro_adr_ + 2];

            imu_msg.linear_acceleration.x = mj_data_->sensordata[imu_acc_adr_ + 0];
            imu_msg.linear_acceleration.y = mj_data_->sensordata[imu_acc_adr_ + 1];
            imu_msg.linear_acceleration.z = mj_data_->sensordata[imu_acc_adr_ + 2];

            imu_pub_->publish(imu_msg);
        }

        // Publish cmd_vel (base velocity)
        if (frame_vel_adr_ >= 0) {
            auto twist_msg = geometry_msgs::msg::Twist();
            twist_msg.linear.x = mj_data_->sensordata[frame_vel_adr_ + 0];
            twist_msg.linear.y = mj_data_->sensordata[frame_vel_adr_ + 1];
            twist_msg.linear.z = mj_data_->sensordata[frame_vel_adr_ + 2];
            cmd_vel_pub_->publish(twist_msg);
        }
    }
};
