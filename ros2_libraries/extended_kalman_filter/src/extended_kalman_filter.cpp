#include "extended_kalman_filter/extended_kalman_filter.h"

const Eigen::Vector3d Extended_Kalman_Filter::State::get_position() const {
            
    return Eigen::Vector3d(this->X(this->position_x), this->X(this->position_y), this->X(this->position_z));
    
};
const Eigen::Vector3d Extended_Kalman_Filter::State::get_linear_velocity() const {
    
    return Eigen::Vector3d(this->X(this->linear_velocity_x), this->X(this->linear_velocity_y), this->X(this->linear_velocity_z));
    
};
const Eigen::Vector3d Extended_Kalman_Filter::State::get_angular_velocity() const {
    
    return Eigen::Vector3d(this->X(this->angular_velocity_x), this->X(this->angular_velocity_y), this->X(this->angular_velocity_z));
    
};
// const Eigen::Vector3d Extended_Kalman_Filter::State::get_linear_acceleration() const {
    
//     return Eigen::Vector3d(this->X(this->linear_acceleration_x), this->X(this->linear_acceleration_y), this->X(this->linear_acceleration_z));
    
// };
const Eigen::Quaterniond Extended_Kalman_Filter::State::get_normalized_orientation() const {

    Eigen::Quaterniond quaternion(this->X(this->orientation_w), this->X(this->orientation_x), this->X(this->orientation_y), this->X(this->orientation_z));
    if (quaternion.norm() < 1e-6) {

        std::cerr << "WARNING: Orientation quaternion near-zero in get_orientation()! Identity Quaternion will be returned!\n";
        quaternion = Eigen::Quaterniond::Identity();

    };

    return quaternion.normalized();

};

//====================================================================================================

double Extended_Kalman_Filter::get_yaw_from_quaternion(const Eigen::Quaterniond& quaternion) {

    double first_term = 2.0 * (quaternion.w() * quaternion.z() + quaternion.x() * quaternion.y());
    double second_term = 1.0 - 2.0 * (quaternion.y() * quaternion.y() + quaternion.z() * quaternion.z());
    return std::atan2(first_term, second_term);

};

Eigen::Quaterniond Extended_Kalman_Filter::quaternionExp(const Eigen::Vector3d& v) {

    double angle = v.norm();
    if (angle < 1e-6) {
        
        return Eigen::Quaterniond::Identity();

    } else {

        Eigen::Vector3d axis = v.normalized();
        Eigen::AngleAxisd aa(angle, axis);
        return Eigen::Quaterniond(aa);

    };

};
Eigen::Vector3d Extended_Kalman_Filter::get_innovation_vector(const Eigen::Quaterniond& measured_orientation, const Eigen::Quaterniond& predicted_orientation) {

    Eigen::Quaterniond orientation_error = measured_orientation * predicted_orientation.conjugate();
    if(orientation_error.w() < 0) { orientation_error.coeffs() *= -1.0; };
    Eigen::AngleAxisd angle_axis(orientation_error);
    return angle_axis.axis() * angle_axis.angle();

};
Eigen::Vector3d Extended_Kalman_Filter::compute_rotation_innovation_vector(const geometry_msgs::msg::Quaternion& measured_orientation, const State& predicted_state) {

    Eigen::Quaterniond measured_quaternion(measured_orientation.w, measured_orientation.x, measured_orientation.y, measured_orientation.z); measured_quaternion.normalize();
    return Extended_Kalman_Filter::get_innovation_vector(measured_quaternion, predicted_state.get_normalized_orientation());

};

Extended_Kalman_Filter::State Extended_Kalman_Filter::predict_next_state(const State& current_state, const Eigen::VectorXd& control_vector, const Eigen::VectorXd& control_vector_variances, const double& delta_time) {

    //Formula: new_state = (A * previous_state) + (B * control_variable)
    //matrix A is basically an identity matrix that was modified to contain delta_time as elements and is used to transition the previous state through time
    //vector control_variable is the variables that affects our velocity, in most cases its acceleration or gravity
    //matrix B contains delta_time and (0.5 * delta_time^2) as elements to be multiplied with the control_variable to integrate our velocity through time based off acceleration or gravity
    //double process_noise_variance is just the error or uncertainty on our process
    //matrix Q is the process noise modeled as matrix which is B * B.transpose * process_noise_vaiance

    Eigen::MatrixXd A = Eigen::MatrixXd::Identity(State::state_size, State::state_size);
    //Integrate position from velocity
    A(State::position_x, State::linear_velocity_x) = delta_time;//x position depends on x velocity
    A(State::position_y, State::linear_velocity_y) = delta_time;//y position depends on y velocity
    A(State::position_z, State::linear_velocity_z) = delta_time;//z position depends on z velocity
    
    //Integrate velocity from acceleration
    //A(State::linear_velocity_x, State::linear_acceleration_x) = delta_time;//x velocity depends on x linear acceleration
    //A(State::linear_velocity_y, State::linear_acceleration_y) = delta_time;//y velocity depends on y linear acceleration
    //A(State::linear_velocity_z, State::linear_acceleration_z) = delta_time;//z velocity depends on z linear acceleration

    Eigen::MatrixXd B = Eigen::MatrixXd::Zero(State::state_size, control_vector.size());
    double half_delta_time_squared = 0.5 * (delta_time * delta_time);

    //extract orientation from state (quat: w, x, y, z)
    Eigen::Matrix3d rotation_matrix = current_state.get_normalized_orientation().toRotationMatrix();

    // --- Linear motion ---
    //position update from acceleration => Δposition = 0.5 * acceleration * dt^2, but since the acceleration is measured in the IMU frame we have to rotate it into the world frame
    //=> this means Δposition = 0.5 * R * a * dt^2
    //B.block<3,3>(State::position_x, 0) = rotation_matrix * half_delta_time_squared;

    //linear velocity update from linear acceleration => Δv = acceleration * dt, but we also have to transform the measurements into world frame
    // => Δv = R * acceleration * dt
    //B.block<3,3>(State::linear_velocity_x, 0) = rotation_matrix * delta_time;

    //angular velocity update => this is set to identity which means we take the measured angular velocity directly and use it as it is in our filter
    B.block<3,3>(State::angular_velocity_x, 0) = Eigen::Matrix3d::Identity();

    //linear acceleration update => this is set to identity which means we take the measured linear acceleration directly and use it as it is in our filter
    //B.block<3,3>(State::linear_acceleration_x, 0) = Eigen::Matrix3d::Identity();

    if(B.hasNaN()) {

        std::cerr<<"ERROR: NaN values in B Matrix inside function predict_next_state\n";

    };

    Eigen::VectorXd predicted_X = A * current_state.X + B * control_vector;
    //extracting quaternion and angular velocity from the predicted_X
    Eigen::Quaterniond predicted_orientation(predicted_X(State::orientation_w), predicted_X(State::orientation_x), predicted_X(State::orientation_y), predicted_X(State::orientation_z));
    predicted_orientation.normalize();
    Eigen::Vector3d predicted_angular_velocity(predicted_X(State::angular_velocity_x), predicted_X(State::angular_velocity_y), predicted_X(State::angular_velocity_z));

    //computing quaternion derivative: q̇ = 0.5 * q ⊗ [0, ω]
    Eigen::Quaterniond q_dot(0, predicted_angular_velocity(0), predicted_angular_velocity(1), predicted_angular_velocity(2));
    q_dot = predicted_orientation * q_dot;
    q_dot.coeffs() *= 0.5;

    // Integrate quaternion using Euler method
    predicted_orientation.coeffs() += q_dot.coeffs() * delta_time;
    predicted_orientation.normalize(); // Keep quaternion unit-length

    // Update predicted state with the new quaternion
    predicted_X(State::orientation_w) = predicted_orientation.w();
    predicted_X(State::orientation_x) = predicted_orientation.x();
    predicted_X(State::orientation_y) = predicted_orientation.y();
    predicted_X(State::orientation_z) = predicted_orientation.z();

    size_t control_vector_size = control_vector.size();
    if(control_vector_size != control_vector_variances.size()) { std::cerr<<"ERROR: control vector size isnt the same as control variances size in prediction step!\n"; };
    Eigen::MatrixXd process_noise_matrix = Eigen::MatrixXd::Zero(control_vector_size, control_vector_size);
    for(size_t i = 0; i < control_vector_size; i++) { process_noise_matrix(i, i) = control_vector_variances(i); };
    Eigen::MatrixXd Q = B * process_noise_matrix * B.transpose();
    if(Q.hasNaN()) {

        std::cerr<<"ERROR: NaN values in process noise matrix Matrix inside function predict_next_state\n";

    };
    Eigen::MatrixXd predicted_variance_covariance = A * current_state.variance_covariance * A.transpose() + Q;
    
    return {predicted_X, predicted_variance_covariance};

};
Eigen::MatrixXd Extended_Kalman_Filter::calculate_kalman_gain(const State& state, const Eigen::MatrixXd& observation_matrix, const Eigen::MatrixXd& measurement_covariance) {

    //Formula: (variance_covariance_matrix * observation_matrix.transpose) / (observation_matrix * variance_covariance_matrix * observation_matrix.transpose + measurement_covariance)
    //using multiplication by inverse to mimic division
    //the measurement_covariance matrix is how mouch error or how much we trust the measurements, it should be populated by covariance delivered from our hardware message or from a data sheet that came with our hardware
    Eigen::MatrixXd denominator = observation_matrix * state.variance_covariance * observation_matrix.transpose() + measurement_covariance;
    if(denominator.hasNaN()) {

        std::cerr<<"ERROR: NaN values in denominator Matrix inside function calculate_kalman_gain\n";

    };
    Eigen::LDLT<Eigen::MatrixXd> ldlt(denominator);
    if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) {

        std::cerr << "ERROR: Kalman gain denominator is not positive definite!\n";

    };

    return (state.variance_covariance * observation_matrix.transpose()) * denominator.inverse();

};
Extended_Kalman_Filter::State Extended_Kalman_Filter::correct_predicted_state(const State& predicted_state, const Eigen::MatrixXd& kalman_gain, const Eigen::MatrixXd& observation_matrix, const Eigen::VectorXd& measured_values) {

    Eigen::MatrixXd identity = Eigen::MatrixXd::Identity(predicted_state.variance_covariance.rows(), predicted_state.variance_covariance.cols());
    Eigen::VectorXd kalman_correction = kalman_gain * (measured_values - observation_matrix * predicted_state.X);

    Eigen::VectorXd corrected_X = predicted_state.X + kalman_correction;

    //handle quaternion correction via rotation vector (last 3 of the correction vector)
    //this approach works based off of our exact state which orientation is at end as w,x,y,z)

    //correction for orientation is (delta_theta):
    Eigen::Vector3d delta_theta = 2.0 * kalman_correction.segment<4>(State::orientation_w).tail<3>();

    //exponential map to SO(3) -- builds delta quaternion
    Eigen::Quaterniond delta_orientation = quaternionExp(delta_theta);
    delta_orientation.normalize();

    //update quaternion: q_new = dq * q_pred
    Eigen::Quaterniond corrected_orientation = delta_orientation * predicted_state.get_normalized_orientation();
    if (fabs(corrected_orientation.x()) < 1e-12 && fabs(corrected_orientation.y()) < 1e-12 && fabs(corrected_orientation.z()) < 1e-12 && fabs(corrected_orientation.w()) < 1e-12) {
        std::cerr << "ERROR: Zero quaternion detected in corrected_orientation Quaternion in function correct_predicted_state!\n";
        corrected_orientation = Eigen::Quaterniond::Identity(); // Force recover
    };

    corrected_orientation.normalize();
    corrected_X(State::orientation_w) = corrected_orientation.w();
    corrected_X(State::orientation_x) = corrected_orientation.x();
    corrected_X(State::orientation_y) = corrected_orientation.y();
    corrected_X(State::orientation_z) = corrected_orientation.z();
    
    if(corrected_X.hasNaN()) {

        std::cerr<<"ERROR: NaN values in corrected_X Vector inside function correct_predicted_state\n";

    };

    Eigen::MatrixXd corrected_variance_covariance = (identity - kalman_gain * observation_matrix) * predicted_state.variance_covariance;
    if(corrected_variance_covariance.hasNaN()) {

        std::cerr<<"ERROR: NaN values in corrected_variance_covariance Matrix inside function correct_predicted_state\n";

    };
    
    return {corrected_X, corrected_variance_covariance};

};

const Eigen::MatrixXd Extended_Kalman_Filter::get_gyroscope_observation_matrix() {

    /*since the gyroscope returns angular_velocity
      this means that the observation vector here is
      z = [angular_velocity.x, angular_velocity.y, angular_velocity.z]
      such that the formula says H.size = (z.size, state.X.size)*/

    size_t observation_vector_size = 3;
    Eigen::MatrixXd observation_matrix = Eigen::MatrixXd::Zero(observation_vector_size, State::state_size);

    observation_matrix(0, State::angular_velocity_x) = 1.0;
    observation_matrix(1, State::angular_velocity_y) = 1.0;
    observation_matrix(2, State::angular_velocity_z) = 1.0;

    if(observation_matrix.hasNaN()) {

        std::cerr<<"ERROR: NaN values in gyroscope observation matrix\n"; 

    };

    return observation_matrix;

};
const Eigen::MatrixXd Extended_Kalman_Filter::get_gyroscope_covariance_matrix(const sensor_msgs::msg::Imu::SharedPtr& message) {

    //imu message has 3 covariance flattened arrays, each of size 9 => each equates to 3x3 matrix => a single R matrix from all 3 covariance matrices would be 9x9
    Eigen::Matrix3d covariance_matrix = flattened_array_to_row_major_matrix<3>(message->angular_velocity_covariance);

    if(covariance_matrix.hasNaN()) {

        std::cerr<<"ERROR: NaN values in gyroscope covariance matrix\n"; 

    };

    return covariance_matrix;

};

const Eigen::MatrixXd Extended_Kalman_Filter::get_accelerometer_observation_matrix(const Extended_Kalman_Filter::State& predicted_state) {

    /*since the accelerometer returns linear_acceleration
      this means that the observation vector here is
      z = [linear_acceleration.x, linear_acceleration.y, linear_acceleration.z]
      such that the formula says H.size = (z.size, state.X.size)*/

    size_t observation_vector_size = 3;
    Eigen::MatrixXd observation_matrix = Eigen::MatrixXd::Zero(observation_vector_size, State::state_size);

    // observation_matrix(0, State::linear_acceleration_x) = 1.0;
    // observation_matrix(1, State::linear_acceleration_y) = 1.0;
    // observation_matrix(2, State::linear_acceleration_z) = 1.0;

    // 1) Get gravity in world frame
    Eigen::Vector3d gravity(0.0, 0.0, 9.81);

    // 2) Rotation matrix from quaternion
    Eigen::Matrix3d rotation_matrix = predicted_state.get_normalized_orientation().toRotationMatrix();

    // 3) Predicted accelerometer reading: a = R^T * g
    Eigen::Vector3d predicted_acceleration = rotation_matrix.transpose() * gravity;

    // 4) The Jacobian wrt small orientation error (δθ)
    //
    //    H_orientation = - [predicted_acceleration]_x
    //
    // Where [v]_x is the skew-symmetric matrix of v.
    Eigen::Matrix3d skew;
    skew <<     0,        -predicted_acceleration(2),  predicted_acceleration(1),
             predicted_acceleration(2),     0,        -predicted_acceleration(0),
            -predicted_acceleration(1),  predicted_acceleration(0),      0;

    // IMPORTANT:
    // EKF uses *3* orientation error states (δθx, δθy, δθz),
    // but your quaternion is stored in *4* state variables.
    //
    // So we map orientation error to the quaternion through a 3×4 Jacobian.
    //
    // For simplicity, we use the minimal representation:
    // Only x,y,z parts of quaternion carry the orientation error for EKF correction.

    // Map 3×3 skew into the 3×4 quaternion block:
    observation_matrix.block<3,3>(0, State::orientation_x) = -skew;  // affects x,y,z parts only
    observation_matrix.block<3,1>(0, State::orientation_w).setZero(); // w does NOT affect the small-angle approximation

    if(observation_matrix.hasNaN()) {

        std::cerr<<"ERROR: NaN values in accelerometer observation matrix\n"; 

    };

    return observation_matrix;

};
const Eigen::MatrixXd Extended_Kalman_Filter::get_accelerometer_covariance_matrix(const sensor_msgs::msg::Imu::SharedPtr& message) {

    //imu message has 3 covariance flattened arrays, each of size 9 => each equates to 3x3 matrix => a single R matrix from all 3 covariance matrices would be 9x9
    Eigen::Matrix3d covariance_matrix = flattened_array_to_row_major_matrix<3>(message->linear_acceleration_covariance);
                                      
    if(covariance_matrix.hasNaN()) {

        std::cerr<<"ERROR: NaN values in accelerometer covariance matrix\n"; 

    };

    return covariance_matrix;

};
Extended_Kalman_Filter::State Extended_Kalman_Filter::accelerometer_correct_state(const Extended_Kalman_Filter::State& predicted_state, const sensor_msgs::msg::Imu::SharedPtr& message) {

    Eigen::Vector3d measured_acceleration(message->linear_acceleration.x, message->linear_acceleration.y, message->linear_acceleration.z);
    Eigen::MatrixXd observation_matrix = Extended_Kalman_Filter::get_accelerometer_observation_matrix(predicted_state);
    Eigen::MatrixXd covariance_matrix = Extended_Kalman_Filter::get_accelerometer_covariance_matrix(message);
    Eigen::MatrixXd kalman_gain = Extended_Kalman_Filter::calculate_kalman_gain(predicted_state, observation_matrix, covariance_matrix);
    return Extended_Kalman_Filter::correct_predicted_state(predicted_state, kalman_gain, observation_matrix, measured_acceleration);

};

const Eigen::MatrixXd Extended_Kalman_Filter::get_magnetometer_observation_matrix(const Extended_Kalman_Filter::State& predicted_state) {

    /*since the magnetometer returns the magnetic field as xyz, but we only need its measured data to fix yaw offset,
      this means that the observation vector here is
      z = [orientation.z]
      such that the formula says H.size = (z.size, state.X.size)*/

    size_t observation_vector_size = 1;
    Eigen::MatrixXd observation_matrix = Eigen::MatrixXd::Zero(observation_vector_size, State::state_size);

    //observation_matrix(0, State::orientation_z) = 1.0;

    //extract quaternion
    Eigen::Quaterniond orientation = predicted_state.get_normalized_orientation();

    //common terms as if we are getting yaw
    double first_term = 2.0 * (orientation.w() * orientation.z() + orientation.x() * orientation.y());
    double second_term = 1.0 - 2.0 * (orientation.y() * orientation.y() + orientation.z() * orientation.z());
    double denominator = (first_term * first_term + second_term * second_term);

    //partial derivatives of yaw wrt quaternion components
    double dpsi_dw = (2.0 * orientation.z() * second_term) / denominator;
    double dpsi_dx = (2.0 * orientation.y() * second_term) / denominator;
    double dpsi_dy = (2.0 * orientation.x() * second_term + 4.0 * orientation.y() * first_term) / denominator;
    double dpsi_dz = (2.0 * orientation.w() * second_term + 4.0 * orientation.z() * first_term) / denominator;

    //put into proper state indices
    observation_matrix(0, State::orientation_w) = dpsi_dw;
    observation_matrix(0, State::orientation_x) = dpsi_dx;
    observation_matrix(0, State::orientation_y) = dpsi_dy;
    observation_matrix(0, State::orientation_z) = dpsi_dz;

    if(observation_matrix.hasNaN()) {

        std::cerr<<"ERROR: NaN values in magnetometer observation matrix\n"; 

    };

    return observation_matrix;

};    
const Eigen::MatrixXd Extended_Kalman_Filter::get_magnetometer_covariance_matrix(const sensor_msgs::msg::MagneticField::SharedPtr& message) {

    //MagneticField message has covariance flattened array with 9 elements => equates to 3x3 matrix    
    //but since we only need yaw correction from it we only take the last element in the array which is the covariance of yaw
    //Eigen::MatrixXd covariance_matrix = Eigen::MatrixXd::Zero(1, 1);
    //covariance_matrix(0, 0) = message->magnetic_field_covariance[8];

    Eigen::Matrix3d magnetic_field_covariance_matrix = flattened_array_to_row_major_matrix<3>(message->magnetic_field_covariance);
    // compute Jacobian J = d(yaw)/d(mx,my,mz)
    // yaw = atan2(-my, mx)
    double s = message->magnetic_field.x * message->magnetic_field.x + message->magnetic_field.y * message->magnetic_field.y;
    if (s < 1e-12) s = 1e-12; // guard

    Eigen::RowVector3d jacobian;
    jacobian <<  message->magnetic_field.y / s, -message->magnetic_field.x / s, 0.0;

    // yaw variance = J * R3 * J^T
    double yaw_variance = (jacobian * magnetic_field_covariance_matrix * jacobian.transpose())(0,0);

    // enforce minimum variance
    if (yaw_variance < 1e-8) yaw_variance = 1e-8;

    Eigen::MatrixXd yaw_covariance_matrix(1,1);
    yaw_covariance_matrix(0,0) = yaw_variance;

    if(yaw_covariance_matrix.hasNaN()) {

        std::cerr<<"ERROR: NaN values in magnetometer covariance matrix\n"; 

    };

    return yaw_covariance_matrix;

};
Extended_Kalman_Filter::State Extended_Kalman_Filter::magnetometer_correct_state(const Extended_Kalman_Filter::State& predicted_state, const sensor_msgs::msg::MagneticField::SharedPtr& message) {

    Eigen::Vector3d magnetic_field(message->magnetic_field.x, message->magnetic_field.y, message->magnetic_field.z);
    Eigen::Vector3d rotated_magnetic_field_into_world_frame = predicted_state.get_normalized_orientation() * magnetic_field;
    double measured_yaw = std::atan2(rotated_magnetic_field_into_world_frame.y(), rotated_magnetic_field_into_world_frame.x());
    Eigen::Vector<double, 1> measured_yaw_vector; measured_yaw_vector(0) = measured_yaw;
    Eigen::MatrixXd observation_matrix = Extended_Kalman_Filter::get_magnetometer_observation_matrix(predicted_state);
    Eigen::MatrixXd covariance_matrix = Extended_Kalman_Filter::get_magnetometer_covariance_matrix(message);
    Eigen::MatrixXd kalman_gain = Extended_Kalman_Filter::calculate_kalman_gain(predicted_state, observation_matrix, covariance_matrix);
    return Extended_Kalman_Filter::correct_predicted_state(predicted_state, kalman_gain, observation_matrix, measured_yaw_vector);

};

const Eigen::MatrixXd Extended_Kalman_Filter::get_gnss_observation_matrix() {

    /*since the gnss returns the position
      this means that the observation vector here is
      z = [position.x, position.y, position.z]
      such that the formula says H.size = (z.size, state.X.size)*/

    size_t observation_vector_size = 3;
    Eigen::MatrixXd observation_matrix = Eigen::MatrixXd::Zero(observation_vector_size, State::state_size);

    observation_matrix(0, State::position_x) = 1.0;
    observation_matrix(1, State::position_y) = 1.0;
    observation_matrix(2, State::position_z) = 1.0;

    if(observation_matrix.hasNaN()) {

        std::cerr<<"ERROR: NaN values in gnss observation matrix\n"; 

    };

    return observation_matrix;


};
const Eigen::MatrixXd Extended_Kalman_Filter::get_gnss_covariance_matrix(const sensor_msgs::msg::NavSatFix::SharedPtr& message) {

    //NavSatFix message has covariance array for position x,y,z, but since its in longitude,latitute,altitude with each having 3 components => flattened array has 9 elements => equates to 3x3 matrix
    Eigen::Matrix3d covariance_matrix = flattened_array_to_row_major_matrix<3>(message->position_covariance);

    if(covariance_matrix.hasNaN()) {

        std::cerr<<"ERROR: NaN values in gnss covariance matrix\n"; 

    };

    return covariance_matrix;

};    
Extended_Kalman_Filter::State Extended_Kalman_Filter::gnss_correct_state(const sensor_msgs::msg::NavSatFix::SharedPtr& message, const geographic_msgs::msg::GeoPoint& original_location, const State& predicted_state) {

    // input: lat, lon, alt in degrees/meters
    geographic_msgs::msg::GeoPoint current_location;
    current_location.latitude  = message->latitude;
    current_location.longitude = message->longitude;
    current_location.altitude  = message->altitude;

    geodesy::UTMPoint utm_current_location;
    geodesy::convert<geographic_msgs::msg::GeoPoint, geodesy::UTMPoint>(current_location, utm_current_location);

    geodesy::UTMPoint utm_original_location;
    geodesy::convert<geographic_msgs::msg::GeoPoint, geodesy::UTMPoint>(original_location, utm_original_location);

    double east = utm_current_location.easting - utm_original_location.easting;
    double north = utm_current_location.northing - utm_original_location.northing;
    double up = utm_current_location.altitude - utm_current_location.altitude;
    Eigen::Vector3d measured_values(east, north, up);
    printf("ENU: x=%.3f y=%.3f z=%.3f", measured_values.x(), measured_values.y(), measured_values.z());

    Eigen::MatrixXd observation_matrix = Extended_Kalman_Filter::get_gnss_observation_matrix();
    Eigen::MatrixXd measurement_covariance_matrix = Extended_Kalman_Filter::get_gnss_covariance_matrix(message);
    Eigen::MatrixXd kalman_gain = Extended_Kalman_Filter::calculate_kalman_gain(predicted_state, observation_matrix, measurement_covariance_matrix);
    return Extended_Kalman_Filter::correct_predicted_state(predicted_state, kalman_gain, observation_matrix, measured_values);

};

const Eigen::MatrixXd Extended_Kalman_Filter::get_odometry_observation_matrix() {

    /*since the odometry returns linear_velocity and angular_velocity
      this means that the observation vector here is
      z = [position.x, position.y, position.z
           linear_velocity.x, linear_velocity.y, linear_velocity.z,
           angular_velocity.x, angular_velocity.y, angular_velocity.z,
           orientation.x, orientation.y, orientation.z]
      such that the formula says H.size = (z.size, state.X.size)*/

    size_t observation_vector_size = 12;
    Eigen::MatrixXd observation_matrix = Eigen::MatrixXd::Zero(observation_vector_size, State::state_size);

    observation_matrix(0, State::position_x) = 1;
    observation_matrix(1, State::position_y) = 1;
    observation_matrix(2, State::position_z) = 1;

    observation_matrix(3, State::linear_velocity_x) = 1;
    observation_matrix(4, State::linear_velocity_y) = 1;
    observation_matrix(5, State::linear_velocity_z) = 1;

    observation_matrix(6, State::angular_velocity_x) = 1;
    observation_matrix(7, State::angular_velocity_y) = 1;
    observation_matrix(8, State::angular_velocity_z) = 1;

    // For quaternion: the mapping is not simply setting a 1 in a column!
    // Instead, orientation difference is a function, not a matrix element.

    if(observation_matrix.hasNaN()) {

        std::cerr<<"ERROR: NaN values in function: get_odometry_observation_matrix\n"; 

    };

    return observation_matrix;
    
};
const Eigen::MatrixXd Extended_Kalman_Filter::get_odometry_covariance_matrix(const nav_msgs::msg::Odometry::SharedPtr& message) {
  
    //odometry message pos covariance has the covariance for pos_x,pos_y,pos_z,
                                                           //roll,pitch,yaw 
                                                           //=> hence 6 elements => 6x6 matrix

    //odometry message twist covariance has the covariance for linear_velocity_x,linear_velocity_y,linear_velocity_z,
                                                             //angular_velocity_x,angular_velocity_y,angular_velocity_z
                                                             // => hence 6 elements => 6x6 matrix
                                            
    //so a single R matrix from both would be 12x12

    Eigen::MatrixXd covariance_matrix = Eigen::MatrixXd::Zero(12, 12);
    Eigen::MatrixXd pose_cov = flattened_array_to_row_major_matrix<6>(message->pose.covariance);
    Eigen::MatrixXd twist_cov = flattened_array_to_row_major_matrix<6>(message->twist.covariance);

    covariance_matrix.block<3,3>(0,0) = pose_cov.block<3,3>(0,0);// position from upper left of pose matrix
    covariance_matrix.block<3,3>(3,3) = twist_cov.block<3,3>(0,0);// linear velocity from upper left of twist matrix
    covariance_matrix.block<3,3>(6,6) = twist_cov.block<3,3>(3,3);// angular velocity from lower right of twist matrix
    covariance_matrix.block<3,3>(9,9) = pose_cov.block<3,3>(3,3);// orientation from lower right of pose matrix

    if(covariance_matrix.hasNaN()) {

        std::cerr<<"ERROR: NaN values in function: get_odometry_covariance_matrix\n"; 

    };

    return covariance_matrix;

};
Extended_Kalman_Filter::State Extended_Kalman_Filter::odometry_correct_state(const nav_msgs::msg::Odometry::SharedPtr& message, const State& predicted_state) {

   size_t n_measured_values = 9;
   Eigen::VectorXd measured_values(n_measured_values);
   measured_values << message->pose.pose.position.x, message->pose.pose.position.y, message->pose.pose.position.z,
                      message->twist.twist.linear.x, message->twist.twist.linear.y, message->twist.twist.linear.z,
                      message->twist.twist.angular.x, message->twist.twist.angular.y, message->twist.twist.angular.z;
   
   //append orientation innovation
   Eigen::VectorXd full_measured_values(n_measured_values + 3);
   full_measured_values.head(n_measured_values) = measured_values;
   full_measured_values.tail(3) = Extended_Kalman_Filter::compute_rotation_innovation_vector(message->pose.pose.orientation, predicted_state);

   Eigen::MatrixXd observation_matrix = Extended_Kalman_Filter::get_odometry_observation_matrix();
   Eigen::MatrixXd measurement_covariance_matrix = Extended_Kalman_Filter::get_odometry_covariance_matrix(message);
   Eigen::MatrixXd kalman_gain = Extended_Kalman_Filter::calculate_kalman_gain(predicted_state, observation_matrix, measurement_covariance_matrix);
   return Extended_Kalman_Filter::correct_predicted_state(predicted_state, kalman_gain, observation_matrix, full_measured_values);

};

//================================================================================================================

void Extended_Kalman_Filter::Filter::gyroscope_and_accelerometer_filter_callback(const sensor_msgs::msg::Imu::SharedPtr message) {

    RCLCPP_INFO(this->get_logger(), "Recieved IMU message from topic *%s*\n", this->imu_subscription_topic.c_str());
   
   //if time recieved from message (current time) is smaller than our stored time then we reset our position and rotation, otherwise we update them
   rclcpp::Time current_time = rclcpp::Time(message->header.stamp, this->get_clock()->get_clock_type());
   double delta_time = (current_time - this->last_recorded_time).seconds();
   
   if(current_time.seconds() < this->last_recorded_time.seconds()) {

        RCLCPP_INFO(this->get_logger(), "State reset!");
        this->current_state = Extended_Kalman_Filter::State();
        this->last_state = Extended_Kalman_Filter::State();
        this->last_recorded_time = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
        return;

   } else {

        this->last_recorded_time = current_time;

        RCLCPP_INFO(this->get_logger(), "About to broadcast updated transformation...");

        RCLCPP_INFO(this->get_logger(), "Updated State");

        Eigen::Vector3d angular_velocity(message->angular_velocity.x, message->angular_velocity.y, message->angular_velocity.z);
        
        double epsilon = 1e-12;
        Eigen::Vector3d control_vector_variances(3); control_vector_variances << std::max(message->angular_velocity_covariance[0], epsilon), std::max(message->angular_velocity_covariance[4], epsilon), std::max(message->angular_velocity_covariance[8], epsilon);
        
        //we use gyro data to predict next state and accel data to correct its tilt
        this->current_state = Extended_Kalman_Filter::predict_next_state(this->current_state, angular_velocity, control_vector_variances, delta_time);
        this->current_state.X(State::position_x) = 0.0;
        this->current_state.X(State::position_y) = 0.0;
        this->current_state.X(State::position_z) = 0.0;
        this->last_state = this->current_state;
        this->current_state = Extended_Kalman_Filter::accelerometer_correct_state(this->current_state, message);

        this->current_state.X(State::position_x) = 0.0;
        this->current_state.X(State::position_y) = 0.0;
        this->current_state.X(State::position_z) = 0.0;

        //broadcast
        geometry_msgs::msg::TransformStamped updated_transformation;
        updated_transformation.header.stamp = current_time;
        updated_transformation.header.frame_id = this->frame_id;
        updated_transformation.child_frame_id = this->child_frame_id;

        Eigen::Vector3d position = this->current_state.get_position();
        updated_transformation.transform.translation.x = position.x();
        updated_transformation.transform.translation.y = position.y();
        updated_transformation.transform.translation.z = position.z();

        Eigen::Quaterniond orientation = this->current_state.get_normalized_orientation();
        updated_transformation.transform.rotation.w = orientation.w();
        updated_transformation.transform.rotation.x = orientation.x();
        updated_transformation.transform.rotation.y = orientation.y();
        updated_transformation.transform.rotation.z = orientation.z();

        this->stored_imu_message = std::make_shared<sensor_msgs::msg::Imu>(*message);
       
        this->transformation_broadcaster->sendTransform(updated_transformation);
        RCLCPP_INFO(this->get_logger(), "Broadcasting transformation under frame_id *%s* and child_frame_id *%s*\n", this->frame_id.c_str(), this->child_frame_id.c_str());

   };

};

void Extended_Kalman_Filter::Filter::magnetometer_filter_callback(const sensor_msgs::msg::MagneticField::SharedPtr message) {

    RCLCPP_INFO(this->get_logger(), "Recieved magnetometer message from topic *%s*\n", this->magnetometer_subscription_topic.c_str());
   
   //if time recieved from message (current time) is smaller than our stored time then we reset our position and rotation, otherwise we update them
   rclcpp::Time current_time = rclcpp::Time(message->header.stamp, this->get_clock()->get_clock_type());
   double delta_time = (current_time - this->last_recorded_time).seconds();
   
   if(current_time.seconds() < this->last_recorded_time.seconds()) {

        RCLCPP_INFO(this->get_logger(), "State reset!");
        this->current_state = Extended_Kalman_Filter::State();
        this->last_state = Extended_Kalman_Filter::State();
        this->last_recorded_time = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
        return;

   } else {

        this->last_recorded_time = current_time;
        this->last_state = this->current_state;

        RCLCPP_INFO(this->get_logger(), "About to broadcast updated transformation...");

        this->current_state = Extended_Kalman_Filter::magnetometer_correct_state(this->current_state, message); 
        this->current_state.X(State::position_x) = 0.0;
        this->current_state.X(State::position_y) = 0.0;
        this->current_state.X(State::position_z) = 0.0;

        //broadcast
        geometry_msgs::msg::TransformStamped updated_transformation;
        updated_transformation.header.stamp = current_time;
        updated_transformation.header.frame_id = this->frame_id;
        updated_transformation.child_frame_id = this->child_frame_id;

        Eigen::Vector3d position = this->current_state.get_position();
        updated_transformation.transform.translation.x = position.x();
        updated_transformation.transform.translation.y = position.y();
        updated_transformation.transform.translation.z = position.z();

        Eigen::Quaterniond orientation = this->current_state.get_normalized_orientation();
        updated_transformation.transform.rotation.w = orientation.w();
        updated_transformation.transform.rotation.x = orientation.x();
        updated_transformation.transform.rotation.y = orientation.y();
        updated_transformation.transform.rotation.z = orientation.z();

        this->stored_magnetometer_message = std::make_shared<sensor_msgs::msg::MagneticField>(*message);
       
        this->transformation_broadcaster->sendTransform(updated_transformation);
        RCLCPP_INFO(this->get_logger(), "Broadcasting transformation under frame_id *%s* and child_frame_id *%s*\n", this->frame_id.c_str(), this->child_frame_id.c_str());

   };

};

void Extended_Kalman_Filter::Filter::odometry_filter_callback(const nav_msgs::msg::Odometry::SharedPtr odometry_message) {

    RCLCPP_INFO(this->get_logger(), "Recieved Odometry message from topic *%s*\n", this->odometry_subscription_topic.c_str());
   
   //if time recieved from message (current time) is smaller than our stored time then we reset our position and rotation, otherwise we update them
   rclcpp::Time current_time = rclcpp::Time(odometry_message->header.stamp, this->get_clock()->get_clock_type());
   double delta_time = (current_time - this->last_recorded_time).seconds();
   
   if(current_time.seconds() < this->last_recorded_time.seconds()) {

        RCLCPP_INFO(this->get_logger(), "State reset!");
        this->current_state = Extended_Kalman_Filter::State();
        this->last_recorded_time = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
        return;

   } else {

        this->last_recorded_time = current_time;

        RCLCPP_INFO(this->get_logger(), "About to broadcast updated transformation...");

        RCLCPP_INFO(this->get_logger(), "Updated State");

        Eigen::Vector3d angular_acceleration;
        angular_acceleration.x() = odometry_message->twist.twist.angular.x - this->stored_odometry_message->twist.twist.angular.x;
        angular_acceleration.y() = odometry_message->twist.twist.angular.y - this->stored_odometry_message->twist.twist.angular.y;
        angular_acceleration.z() = odometry_message->twist.twist.angular.z - this->stored_odometry_message->twist.twist.angular.z;
        angular_acceleration /= delta_time;

        Eigen::Vector3d linear_acceleration;
        linear_acceleration.x() = odometry_message->twist.twist.linear.x - this->stored_odometry_message->twist.twist.linear.x;
        linear_acceleration.y() = odometry_message->twist.twist.linear.y - this->stored_odometry_message->twist.twist.linear.y;
        linear_acceleration.z() = odometry_message->twist.twist.linear.z - this->stored_odometry_message->twist.twist.linear.z;
        linear_acceleration /= delta_time;

        Eigen::VectorXd control_vector(9);
        control_vector << linear_acceleration.x(), linear_acceleration.y(), linear_acceleration.z(),
                          odometry_message->twist.twist.angular.x, odometry_message->twist.twist.angular.y, odometry_message->twist.twist.angular.z,
                          angular_acceleration.x(), angular_acceleration.y(), angular_acceleration.z();

        //this->current_state = Extended_Kalman_Filter::predict_next_state(this->current_state, control_vector, 0.01, delta_time);
        this->current_state = Extended_Kalman_Filter::odometry_correct_state(odometry_message, this->current_state);

        //broadcast
        geometry_msgs::msg::TransformStamped updated_transformation;
        updated_transformation.header.stamp = current_time;
        updated_transformation.header.frame_id = this->frame_id;
        updated_transformation.child_frame_id = this->child_frame_id;

        Eigen::Vector3d position = this->current_state.get_position();
        updated_transformation.transform.translation.x = position.x();
        updated_transformation.transform.translation.y = position.y();
        updated_transformation.transform.translation.z = position.z();

        Eigen::Quaterniond orientation = this->current_state.get_normalized_orientation();
        updated_transformation.transform.rotation.w = orientation.w();
        updated_transformation.transform.rotation.x = orientation.x();
        updated_transformation.transform.rotation.y = orientation.y();
        updated_transformation.transform.rotation.z = orientation.z();

        this->stored_odometry_message = std::make_shared<nav_msgs::msg::Odometry>(*odometry_message);
       
        this->transformation_broadcaster->sendTransform(updated_transformation);
        RCLCPP_INFO(this->get_logger(), "Broadcasting transformation under frame_id *%s* and child_frame_id *%s*\n", this->frame_id.c_str(), this->child_frame_id.c_str());

   };

};

void Extended_Kalman_Filter::Filter::gnss_filter_callback(const sensor_msgs::msg::NavSatFix::SharedPtr message) {

    
    RCLCPP_INFO(this->get_logger(), "Recieved NavSatFix message from topic *%s*\n", this->gnss_subscription_topic.c_str());
   
   //if time recieved from message (current time) is smaller than our stored time then we reset our position and rotation, otherwise we update them
   rclcpp::Time current_time = rclcpp::Time(message->header.stamp, this->get_clock()->get_clock_type());
   double delta_time = (current_time - this->last_recorded_time).seconds();
   
   if(current_time.seconds() < this->last_recorded_time.seconds()) {

        RCLCPP_INFO(this->get_logger(), "State reset!");
        this->current_state = Extended_Kalman_Filter::State();
        this->last_state = Extended_Kalman_Filter::State();
        this->last_recorded_time = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
        return;

   } else {

        this->last_recorded_time = current_time;

        if (message->status.status == message->status.STATUS_NO_FIX) {

            RCLCPP_INFO(this->get_logger(), "NavSatFix message from topic *%s* has no fix! Message will be dropped!\n", this->gnss_subscription_topic.c_str());
            return;
        
        };

        if (!this->gnss_caught_first_fix) {

            this->gnss_first_fix_location.longitude = message->longitude;
            this->gnss_first_fix_location.latitude = message->latitude;
            this->gnss_first_fix_location.altitude = message->altitude;
            this->gnss_caught_first_fix = true;

        };

        this->last_state = current_state;

        RCLCPP_INFO(this->get_logger(), "About to broadcast updated transformation...");

        RCLCPP_INFO(this->get_logger(), "Updated State");

        Eigen::VectorXd control_vector(6);
        control_vector << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;

        //this->current_state = Extended_Kalman_Filter::predict_next_state(this->current_state, control_vector, 0.01, delta_time);
        this->current_state = Extended_Kalman_Filter::gnss_correct_state(message, this->gnss_first_fix_location, this->current_state); 

        //broadcast
        geometry_msgs::msg::TransformStamped updated_transformation;
        updated_transformation.header.stamp = current_time;
        updated_transformation.header.frame_id = this->frame_id;
        updated_transformation.child_frame_id = this->child_frame_id;

        Eigen::Vector3d position = this->current_state.get_position();
        updated_transformation.transform.translation.x = position.x();
        updated_transformation.transform.translation.y = position.y();
        updated_transformation.transform.translation.z = position.z();

        Eigen::Quaterniond orientation = this->current_state.get_normalized_orientation();
        updated_transformation.transform.rotation.w = orientation.w();
        updated_transformation.transform.rotation.x = orientation.x();
        updated_transformation.transform.rotation.y = orientation.y();
        updated_transformation.transform.rotation.z = orientation.z();

        this->stored_gnss_message = std::make_shared<sensor_msgs::msg::NavSatFix>(*message);
       
        this->transformation_broadcaster->sendTransform(updated_transformation);
        RCLCPP_INFO(this->get_logger(), "Broadcasting transformation under frame_id *%s* and child_frame_id *%s*\n", this->frame_id.c_str(), this->child_frame_id.c_str());

   };

};

Extended_Kalman_Filter::Filter::Filter(const std::string& frame_id, const std::string& child_frame_id, const std::string& imu_subscription_topic, const std::string& magnetometer_subscription_topic, const std::string& gnss_subscription_topic, const std::string& odometry_subscription_topic) : 

    rclcpp::Node("Kalman_Filter_Node"), 
    frame_id(frame_id),
    child_frame_id(child_frame_id),
    odometry_subscription_topic(odometry_subscription_topic),
    imu_subscription_topic(imu_subscription_topic),
    magnetometer_subscription_topic(magnetometer_subscription_topic),
    gnss_subscription_topic(gnss_subscription_topic),
    gnss_caught_first_fix(false),
    last_recorded_time(rclcpp::Time(0, 0, this->get_clock()->get_clock_type())) {

    std::cout << "Launched Filter Node!\n";

    rclcpp::QoS qos_profile(10);
    qos_profile.reliable();
    qos_profile.durability_volatile();
    qos_profile.history();
    
    if (odometry_subscription_topic != "") {

        this->odometry_subscription = this->create_subscription<nav_msgs::msg::Odometry>(odometry_subscription_topic, qos_profile, [this](const nav_msgs::msg::Odometry::SharedPtr message){ this->odometry_filter_callback(message); });

    };

    if (imu_subscription_topic != "") {

        this->imu_subscription = this->create_subscription<sensor_msgs::msg::Imu>(imu_subscription_topic, qos_profile, [this](const sensor_msgs::msg::Imu::SharedPtr message){ this->gyroscope_and_accelerometer_filter_callback(message); });

    };

    if (magnetometer_subscription_topic != "") {

        this->magnetometer_subscription = this->create_subscription<sensor_msgs::msg::MagneticField>(magnetometer_subscription_topic, qos_profile, [this](const sensor_msgs::msg::MagneticField::SharedPtr message){ this->magnetometer_filter_callback(message); });

    };

    if (gnss_subscription_topic != "") {

        this->gnss_subscription = this->create_subscription<sensor_msgs::msg::NavSatFix>(gnss_subscription_topic, qos_profile, [this](const sensor_msgs::msg::NavSatFix::SharedPtr message){ this->gnss_filter_callback(message); });

    };

    this->transformation_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    RCLCPP_INFO(this->get_logger(), "Kalman Filter TransformBroadcaster initialized successfully.");

    this->stored_odometry_message = std::make_shared<nav_msgs::msg::Odometry>();
    this->stored_imu_message = std::make_shared<sensor_msgs::msg::Imu>();
    this->stored_magnetometer_message = std::make_shared<sensor_msgs::msg::MagneticField>();
    this->stored_gnss_message = std::make_shared<sensor_msgs::msg::NavSatFix>();

};
