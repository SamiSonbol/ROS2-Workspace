#pragma once

#include <iostream>
#include <memory>
#include <functional>
#include <cstdio>

#include <rclcpp/rclcpp.hpp>

#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <eigen3/Eigen/Dense>

#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/time_reference.hpp>
#include <geographic_msgs/msg/geo_point.hpp>
#include <geodesy/utm.h>
#include <geodesy/wgs84.h>

#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/time_reference.hpp>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

namespace Extended_Kalman_Filter {

    class State {

        public:

        /*state vector X = [position.x, position.y, position.z,  
                            linear_velocity.x, linear_velocity.y, linear_velocity.z, 
                            angular_velocity.x, angular_velocity.y, angular_velocity.z,
                            linear_acceleration.x, linear_acceleration.y, linear_acceleration.z, 
                            orientation.w, orientation.x, orientation.y, orientation.z]*/

        static constexpr size_t state_size = 16;
        static constexpr size_t position_x = 0; static constexpr size_t position_y = 1; static constexpr size_t position_z = 2;
        static constexpr size_t linear_velocity_x = 3; static constexpr size_t linear_velocity_y = 4; static constexpr size_t linear_velocity_z = 5;
        static constexpr size_t angular_velocity_x = 6; static constexpr size_t angular_velocity_y = 7; static constexpr size_t angular_velocity_z = 8;
        static constexpr size_t linear_acceleration_x = 9; static constexpr size_t linear_acceleration_y = 10; static constexpr size_t linear_acceleration_z = 11;
        static constexpr size_t orientation_w = 12; static constexpr size_t orientation_x = 13; static constexpr size_t orientation_y = 14; static constexpr size_t orientation_z = 15;
        
        Eigen::VectorXd X;
        Eigen::MatrixXd covariance;
        static constexpr double initial_state_covariance = 1.0; //high uncertainty initially
        
        const Eigen::Vector3d get_position() const;
        const Eigen::Vector3d get_linear_velocity() const;
        const Eigen::Vector3d get_angular_velocity() const;
        const Eigen::Vector3d get_linear_acceleration() const;
        const Eigen::Quaterniond get_normalized_orientation() const;

        State() {

            this->X = Eigen::VectorXd::Zero(this->state_size);
            this->X(State::orientation_w) = 1.0;

            this->covariance = Eigen::MatrixXd::Zero(this->state_size, this->state_size);
            for (size_t i = 0; i < this->state_size; i++) { this->covariance(i, i) = this->initial_state_covariance; };

        };

        State (const Eigen::VectorXd& X, const Eigen::MatrixXd& covariance) : 
        
            X(X),
            covariance(covariance) {

        };

    };//State class bracket

    //we need to map as row-major because ROS 2 uses row-major flattening
    template <size_t N>
    Eigen::Matrix<double, N, N> flattened_array_to_row_major_matrix(const std::array<double, N * N>& data_array) {

        Eigen::Matrix<double, N, N, Eigen::RowMajor> row_major_matrix = Eigen::Map<const Eigen::Matrix<double, N, N, Eigen::RowMajor>>(data_array.data());

        return row_major_matrix;

    };

    Eigen::Quaterniond multiply_quaternion_by_scalar(const Eigen::Quaterniond& quaternion, const double& scalar);
    Eigen::Quaterniond add_quaternion_by_offset(const Eigen::Quaterniond& quaternion, const double& offset);
    Eigen::Quaterniond add_quaternion(const Eigen::Quaterniond& a, const Eigen::Quaterniond& b);

    State predict_next_state(const State& current_state, const Eigen::Vector3d& measured_angular_velocity, const Eigen::Vector3d& measured_angular_velocity_variances, const double& delta_time);
    Eigen::MatrixXd calculate_kalman_gain(const State& predicted_state, const Eigen::MatrixXd& observation_matrix, const Eigen::MatrixXd& measurement_noise_covariance_matrix);
    State correct_predicted_state(const State& predicted_state, const Eigen::MatrixXd& kalman_gain, const Eigen::MatrixXd& observation_matrix, const Eigen::VectorXd& innovation_vector);

    const Eigen::MatrixXd get_accelerometer_observation_matrix(const Extended_Kalman_Filter::State& predicted_state, const Eigen::Vector3d& gravity_in_world_frame);
    const Eigen::MatrixXd get_accelerometer_covariance_matrix(const sensor_msgs::msg::Imu::SharedPtr& message);
    State accelerometer_correct_state(const State& predicted_state, const sensor_msgs::msg::Imu::SharedPtr& message);

    const Eigen::MatrixXd get_magnetometer_observation_matrix(const Extended_Kalman_Filter::State& predicted_state, const Eigen::Vector3d& earth_magnetic_field_in_world_frame);
    const Eigen::Matrix3d get_magnetometer_covariance_matrix(const sensor_msgs::msg::MagneticField::SharedPtr& message);
    State magnetometer_correct_state(const State& predicted_state, const sensor_msgs::msg::MagneticField::SharedPtr& message);

    const Eigen::MatrixXd get_gnss_observation_matrix();  
    const Eigen::MatrixXd get_gnss_covariance_matrix(const sensor_msgs::msg::NavSatFix::SharedPtr& message);
    State gnss_correct_state(const sensor_msgs::msg::NavSatFix::SharedPtr& message, const geographic_msgs::msg::GeoPoint& original_location, const State& predicted_state);

    class Filter : public rclcpp::Node {

        private:

        bool received_first_imu_message;
        std::string imu_subscription_topic;
        sensor_msgs::msg::Imu::SharedPtr stored_imu_message;
        std::shared_ptr<rclcpp::Subscription<sensor_msgs::msg::Imu>> imu_subscription;

        std::string magnetometer_subscription_topic;
        sensor_msgs::msg::MagneticField::SharedPtr stored_magnetometer_message;
        std::shared_ptr<rclcpp::Subscription<sensor_msgs::msg::MagneticField>> magnetometer_subscription;     
            
        bool gnss_caught_first_fix;
        geographic_msgs::msg::GeoPoint gnss_first_fix_location;
        std::string gnss_subscription_topic;
        sensor_msgs::msg::NavSatFix::SharedPtr stored_gnss_message;
        std::shared_ptr<rclcpp::Subscription<sensor_msgs::msg::NavSatFix>> gnss_subscription;

        std::shared_ptr<tf2_ros::TransformBroadcaster> transformation_broadcaster;

        Extended_Kalman_Filter::State current_state;
        Extended_Kalman_Filter::State predicted_state;
        Extended_Kalman_Filter::State corrected_state;
        rclcpp::Time last_recorded_time;
        std::string child_frame_id;
        std::string frame_id;
        
        void gyroscope_and_accelerometer_filter_callback(const sensor_msgs::msg::Imu::SharedPtr imu_message);
        void magnetometer_filter_callback(const sensor_msgs::msg::MagneticField::SharedPtr imu_message);
        void gnss_filter_callback(const sensor_msgs::msg::NavSatFix::SharedPtr gnss_message);


        public:

        Filter(const std::string& frame_id, const std::string& child_frame_id, const std::string& imu_subscription_topic = "", const std::string& magnetometer_subscription_topic = "", const std::string& gnss_subscription_topic = "");

    };
    
};