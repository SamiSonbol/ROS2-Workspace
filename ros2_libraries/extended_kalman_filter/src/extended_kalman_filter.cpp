#include "extended_kalman_filter/extended_kalman_filter.h"

Eigen::Quaterniond Extended_Kalman_Filter::multiply_quaternion_by_scalar(const Eigen::Quaterniond& quaternion, const double& scalar) {

    return Eigen::Quaterniond(quaternion.w() * scalar, quaternion.x() * scalar, quaternion.y() * scalar, quaternion.z() * scalar);

};
Eigen::Quaterniond Extended_Kalman_Filter::add_quaternion_by_offset(const Eigen::Quaterniond& quaternion, const double& offset) {

    return Eigen::Quaterniond(quaternion.w() + offset, quaternion.x() + offset, quaternion.y() + offset, quaternion.z() + offset);

};
Eigen::Quaterniond Extended_Kalman_Filter::add_quaternion(const Eigen::Quaterniond& a, const Eigen::Quaterniond& b) {

    return Eigen::Quaterniond(a.w() + b.w(), a.x() + b.x(), a.y() + b.y(), a.z() + b.z());  

};

const Eigen::Vector3d Extended_Kalman_Filter::State::get_position() const {
            
    return Eigen::Vector3d(this->X(this->position_x), this->X(this->position_y), this->X(this->position_z));
    
};
const Eigen::Vector3d Extended_Kalman_Filter::State::get_linear_velocity() const {
    
    return Eigen::Vector3d(this->X(this->linear_velocity_x), this->X(this->linear_velocity_y), this->X(this->linear_velocity_z));
    
};
const Eigen::Vector3d Extended_Kalman_Filter::State::get_angular_velocity() const {
    
    return Eigen::Vector3d(this->X(this->angular_velocity_x), this->X(this->angular_velocity_y), this->X(this->angular_velocity_z));
    
};
const Eigen::Vector3d Extended_Kalman_Filter::State::get_linear_acceleration() const {
    
    return Eigen::Vector3d(this->X(this->linear_acceleration_x), this->X(this->linear_acceleration_y), this->X(this->linear_acceleration_z));
    
};
const Eigen::Quaterniond Extended_Kalman_Filter::State::get_normalized_orientation() const {

    Eigen::Quaterniond quaternion(this->X(this->orientation_w), this->X(this->orientation_x), this->X(this->orientation_y), this->X(this->orientation_z));
    return quaternion.normalized();

};

//====================================================================================================

Extended_Kalman_Filter::State Extended_Kalman_Filter::predict_next_state(const State& current_state, const Eigen::Vector3d& measured_angular_velocity, const Eigen::Vector3d& measured_angular_velocity_variances, const double& delta_time) {

    /*THE INDIVIDUAL COORDINATES OF EACH ELEMENT IN THE STATE VECTOR HAVE TO BE ORDERED AFTER EACH OTHER!!!!!EXAMPLE POSITION_XYZ ORIENTATION_WXYZ ARE VALID!!!BUT POSITION_YXZ ORIENTATION_YZWX AND SUCH ARE NOT VALID!!!
    In our motion model matrix, we have the same number of functions as the number of elements in our state vector.
    each function simulates how each element is updated mathematically.
    for every measurement we can calculate the 3 functions of type xyz at once using vector or quaternion multiplication.
    even though we calculate xyz together as part of the same vector, we have to represent them in the matrix as 3 different functions since they are 3 different elements */
    Eigen::MatrixXd motion_model = Eigen::MatrixXd::Zero(State::state_size, 1);
    double half_delta_time = delta_time * 0.5;

    /*orientation wxyz => new_q = old_q + derivative_old_q * delta_time
    very important to note that since we are multiplying a quaternion and a vector together (orientation * angular velocity)
    => we have to use the hamilton prodcut rule which states that quat * vec3 = 0.5 * matrix from quat * [0, x, y, z] from vec3
    however since we are using the eigen3 library, it handles quaternion multiplication automatically as the hamilton rule
    => we simply turn the vec3 into a quaternion [0, x, y, z] and keep the fromula as 0.5 * quat orientaion * quat angular velocity 
    since eigen3 doesnt have quaternion and scalar multiplication, we have to do the following: quat * scalar = Quaterniond(quat.coeffs * scalar)
    it also doesnt have quaternion and quaternion addition, so we also need to use the .coeffs method 
    Moreover, the measured angular velocity here is the one returend from our gyroscope sensor directly and its in body frame. */
    Eigen::Vector3d rotation_vector = measured_angular_velocity * delta_time;
    double rotation_angle = rotation_vector.norm();
    Eigen::Quaterniond measured_quaternion(Eigen::AngleAxisd(rotation_angle, rotation_vector.normalized()));
    
    Eigen::Quaterniond old_orientation = current_state.get_normalized_orientation();
    Eigen::Quaterniond estimated_orientation = (old_orientation * measured_quaternion).normalized();
    // Eigen::Quaterniond measured_angular_velocity_quaternion(0.0, measured_angular_velocity.x() * 0.5, measured_angular_velocity.y() * 0.5, measured_angular_velocity.z() * 0.5);
    // Eigen::Quaterniond derivative_orientation = old_orientation * measured_angular_velocity_quaternion;
    // Eigen::Quaterniond estimated_orientation = (add_quaternion(old_orientation, multiply_quaternion_by_scalar(derivative_orientation, delta_time)));
    motion_model.block(State::orientation_w, 0, 4, 1) << estimated_orientation.w(), estimated_orientation.x(), estimated_orientation.y(), estimated_orientation.z();

    /*linear acceleration xyz => currently same as the measured values from accelerometer, we will correct it in its own correction step.
    Since the velocity depends on the acceleration and the position depends on velocity => both velocity and position depend on acceleration
    Since both velocity and postion are in world frame => we keep the world frame acceleration in our state and not the body frame acceleration */ 
    Eigen::Vector3d old_linear_acceleration = current_state.get_linear_acceleration();
    motion_model.block(State::linear_acceleration_x, 0, 3, 1) = old_linear_acceleration;

    //linear velocity xyz => new_v = old_v + delta_time * old_accel
    Eigen::Vector3d old_linear_velocity = current_state.get_linear_velocity();
    Eigen::Vector3d estimated_linear_velocity = old_linear_velocity + old_linear_acceleration * delta_time;
    motion_model.block(State::linear_velocity_x, 0, 3, 1) = estimated_linear_velocity;

    //position xyz => new_pos = old_pos + new_v * delta_time
    Eigen::Vector3d old_position = current_state.get_position();
    Eigen::Vector3d estimated_position = old_position + estimated_linear_velocity * delta_time;
    motion_model.block(State::position_x, 0, 3, 1) = estimated_position;

    //angular velocity xyz => same as the measured values from gyrocope
    motion_model.block(State::angular_velocity_x, 0, 3, 1) = measured_angular_velocity;

    /*
    our matrix jacobian_state is the jacobian of our motion model matrix with respect to each element in the state vector.
    it describes how the elements in the state vector affect each other and the next state. 
    Each row of the jacobian is made up of the partial derivatives of one function; thus, 
    each column is the derivative of said function with respect to one element from our state vector X. 
    The elements are chosen from our state vector X in chronological order.
    Hence, the number of none zero columns in each row is equal to the number of variables the function can take.
    ex: X = [posx, posy, posz, velx, vely, velz] Lets take the following example functions
    f1 = posx = old_posx + velx * delta_time, f2 = posy = old_posy + vely.....
    f4 = velx = old_velx + old_accx * delta_time, f5 = vely +......
                      posx       posy        posz      velx       vely       velz    
    Jacobian =  f1| df1/dposx  df1/dposy  df1/dposz  df1/dvelx  df1/dvely  df1/dvelz
                f2| ...        ...          ...         ...         ...     ...
                f3| 0.0         0.0          1.0       0.0          0.0     delta_time   <- here as an example of function f3, since f3 takes variables
                f4| ...                                                                  posz, velz, delta_time; thus, we can only differentiate using these
                f5| ...                                                                  3 variables, but since delta_time isnt an element from our
                f6| ...                                                                  state vector X but it is multiplied with the functions, we only differentiate with respect to posz and velz.                                                                          
    
    The partial derivatives of each function is calculated on paper with hand and then here written in code to avoid unnecessary code complexity. 
    Moreover, code was made very verbose in some parts with intention so the process is easier to understand and more readable. */
    Eigen::MatrixXd jacobian_state = Eigen::MatrixXd::Zero(State::state_size, State::state_size);

    //the partial derivatives of the function new_pos = old_pos + new_v * delta_time
    jacobian_state(State::position_x, State::position_x) = 1.0;
    jacobian_state(State::position_x, State::linear_velocity_x) = delta_time;
    jacobian_state(State::position_y, State::position_y) = 1.0;
    jacobian_state(State::position_y, State::linear_velocity_y) = delta_time;
    jacobian_state(State::position_z, State::position_z) = 1.0;
    jacobian_state(State::position_z, State::linear_velocity_z) = delta_time;

    //the partial derivatives of the function new_v = old_v + delta_time * old_accel
    jacobian_state(State::linear_velocity_x, State::linear_velocity_x) = 1.0;
    jacobian_state(State::linear_velocity_x, State::linear_acceleration_x) = delta_time;
    jacobian_state(State::linear_velocity_y, State::linear_velocity_y) = 1.0;
    jacobian_state(State::linear_velocity_y, State::linear_acceleration_y) = delta_time;
    jacobian_state(State::linear_velocity_z, State::linear_velocity_z) = 1.0;
    jacobian_state(State::linear_velocity_z, State::linear_acceleration_z) = delta_time;

    //since linear acceleration is taken in our prediction directly from the old value in the state => it depends entirely on the state => we set the jacobian columns to 1.0
    jacobian_state(State::linear_acceleration_x, State::linear_acceleration_x) = 1.0;
    jacobian_state(State::linear_acceleration_y, State::linear_acceleration_y) = 1.0;
    jacobian_state(State::linear_acceleration_z, State::linear_acceleration_z) = 1.0;

    /*since angular velocity is taken as is directly from the sensor => it has no integration or motion model 
    => its value is exactly the same as the one from sensor or if no sensor reading was active then we assume it to be exactly the same value as the last entry in the state vector
    => we set the jacobian columns to 0.0 */
    jacobian_state(State::angular_velocity_x, State::angular_velocity_x) = 1.0;
    jacobian_state(State::angular_velocity_y, State::angular_velocity_y) = 1.0;
    jacobian_state(State::angular_velocity_z, State::angular_velocity_z) = 1.0;

    /*the partial derivative with respect to orientation of the funciton estimated_orientation = last_orientation + derivative_orientation * delta_time = derivative (last_orientation + 0.5 * last_orientation * quaternion_from_angular_velocity * delta_time)
    due to the hamilton product rule, we can rewrite the derivative of our quaternion multiplication as 0.5 * 4x4 skew-symmetric matrix
    such that matrix =  |0              -angularv_x     -angularv_y     -angularv_z|
                        |angularv_x         0            angularv_z     -angularv_y|
                        |angularv_y     -angularv_z           0          angularv_x|
                        |angularv_z      angulav_y       -angularv_x         0     |
    => derivative(estimated_orientation) with respect to orientation = identity_matrix + 0.5 * skew-symmetric_matrix * delta_time */
    Eigen::Matrix4d skew_symmetric_with_respect_to_orientation = Eigen::Matrix4d::Zero();
    skew_symmetric_with_respect_to_orientation << 0.0, -measured_angular_velocity.x(), -measured_angular_velocity.y(), -measured_angular_velocity.z(),
                                                  measured_angular_velocity.x(), 0.0, measured_angular_velocity.z(), -measured_angular_velocity.y(),
                                                  measured_angular_velocity.y(), -measured_angular_velocity.z(), 0.0, measured_angular_velocity.x(),
                                                  measured_angular_velocity.z(), measured_angular_velocity.y(), -measured_angular_velocity.x(), 0.0;
    
    //we fill the derivative into the following coordinates in the matrix (w, w) (w, x) (w, y) (w, z) (x, w) (x, x) .... (z, z)
    Eigen::Matrix4d derivative_with_respect_to_orientation = Eigen::Matrix4d::Identity() + 0.5 * skew_symmetric_with_respect_to_orientation * delta_time;
    jacobian_state.block(State::orientation_w, State::orientation_w, 4, 4) = derivative_with_respect_to_orientation; 

    //derivative of orientation with respect to angular velocity is a 4x3 matrix consisting of only quaternion values. It has same layout has the other matrix but instead of 0.0 we write q.w
    Eigen::Matrix<double, 4, 3> skew_symmetric_with_respect_to_angular_velocity;
    skew_symmetric_with_respect_to_angular_velocity << -old_orientation.x(), -old_orientation.y(), -old_orientation.z(), 
                                                        old_orientation.w(), old_orientation.z(), -old_orientation.y(), 
                                                        -old_orientation.z(), old_orientation.w(), old_orientation.x(), 
                                                        old_orientation.y(), -old_orientation.x(), old_orientation.w();

    //we fill the derivative into the following coordinates in the matrix (qw, avx) (qw, avy) (qw, avz) (qx, avx) (qx, avy) (qx, avz) .... (qz, avz)
    Eigen::MatrixXd derivative_with_respect_to_angular_velocity = 0.5 * skew_symmetric_with_respect_to_angular_velocity * delta_time;
    jacobian_state.block(State::orientation_w, State::angular_velocity_x, 4, 3) = derivative_with_respect_to_angular_velocity;

    /*our jacobian_control matrix is the jacobian of our motion model matrix with respect to each element in the control vector.
    it describes how the elements in the control vector affect the next state. 
    Each row of the jacobian is made up of the partial derivatives of one function; thus, 
    each column is the derivative of said function with respect to one element from our control vector. 
    The elements are chosen from our control vector in chronological order. 
    IN OUR CASE THE CONTROL VECTOR IS MADE UP OF THE ANGULAR VELOCITY!!!! 
    => control vector = [angular_v_x, angular_v_y, angular_v_z]
    VIMP note that inside the columns of the B matrix, the indices for the angular vel are not the same as the ones in our state vector
    since we are using the elements of our control vector right now and not that of our state vector*/
    size_t control_vector_size = 3;
    size_t control_vector_angular_velocity_x_index = 0;
    size_t control_vector_angular_velocity_y_index = 1;
    size_t control_vector_angular_velocity_z_index = 2;
    Eigen::MatrixXd jacobian_control = Eigen::MatrixXd::Zero(State::state_size, control_vector_size);

    //since angular velocity is taken as is directly from the sensor which is part of the control vector
    //=> it depends entirely on the control vector => we set the jacobian columns to 1
    jacobian_control(State::angular_velocity_x, control_vector_angular_velocity_x_index) = 1.0;
    jacobian_control(State::angular_velocity_y, control_vector_angular_velocity_y_index) = 1.0;
    jacobian_control(State::angular_velocity_z, control_vector_angular_velocity_z_index) = 1.0;

    //partial derivative of the orientation functions with respect to the angular velocity, same as the one we calculated earlier in our state jacobian
    jacobian_control.block(State::orientation_w, control_vector_angular_velocity_x_index, 4, 3) = derivative_with_respect_to_angular_velocity;

    if(jacobian_state.hasNaN()) {

        std::cerr<<"ERROR: NaN values in F Matrix inside function predict_next_state\n";

    };
    if(jacobian_control.hasNaN()) {

        std::cerr<<"ERROR: NaN values in B Matrix inside function predict_next_state\n";

    };

    //setting the control noise covariance matrix and filling its diagonals 
    Eigen::MatrixXd control_noise_covariance = Eigen::MatrixXd::Zero(control_vector_size, control_vector_size);
    for(size_t i = 0; i < 3; i++) {

        control_noise_covariance(i, i) = measured_angular_velocity_variances(i);
        
    };
 
    Eigen::MatrixXd process_noise_covariance = Eigen::MatrixXd::Zero(State::state_size, State::state_size);

    process_noise_covariance(State::position_x, State::position_x) = 0.0001;
    process_noise_covariance(State::position_y, State::position_y) = 0.0001;
    process_noise_covariance(State::position_z, State::position_z) = 0.0001;

    process_noise_covariance(State::linear_velocity_x, State::linear_velocity_x) = 0.0001;
    process_noise_covariance(State::linear_velocity_y, State::linear_velocity_y) = 0.0001;
    process_noise_covariance(State::linear_velocity_z, State::linear_velocity_z) = 0.0001;

    process_noise_covariance(State::linear_acceleration_x, State::linear_acceleration_x) = 0.0001;
    process_noise_covariance(State::linear_acceleration_y, State::linear_acceleration_y) = 0.0001;
    process_noise_covariance(State::linear_acceleration_z, State::linear_acceleration_z) = 0.0001;

    process_noise_covariance(State::angular_velocity_x, State::angular_velocity_x) = 0.0001;
    process_noise_covariance(State::angular_velocity_y, State::angular_velocity_y) = 0.0001;
    process_noise_covariance(State::angular_velocity_z, State::angular_velocity_z) = 0.0001;

    process_noise_covariance(State::orientation_w, State::orientation_w) = 0.0001;
    process_noise_covariance(State::orientation_x, State::orientation_x) = 0.0001;
    process_noise_covariance(State::orientation_y, State::orientation_y) = 0.0001;
    process_noise_covariance(State::orientation_z, State::orientation_z) = 0.0001;

    Eigen::VectorXd predicted_X = motion_model;
    Eigen::MatrixXd jacobian_state_covariance = jacobian_state * current_state.covariance * jacobian_state.transpose();
    Eigen::MatrixXd jacobian_control_covariance = jacobian_control * control_noise_covariance * jacobian_control.transpose();
    Eigen::MatrixXd predicted_variance_covariance = jacobian_state_covariance + jacobian_control_covariance + process_noise_covariance;
    return {predicted_X, predicted_variance_covariance};

};
Eigen::MatrixXd Extended_Kalman_Filter::calculate_kalman_gain(const State& predicted_state, const Eigen::MatrixXd& observation_matrix, const Eigen::MatrixXd& measurement_noise_covariance_matrix) {

    /*Formula: 
    1- measurement_covariance_matrix = observation_matrix * state_covariance_matrix * transpose_observation_matrix + measurement_noise_covariance_matrix
    2- kalman_gain_matrix = state_covariance_matrix * transpose_observation_matrix * inverse_measurement_covariance_matrix */
    Eigen::MatrixXd measurement_covariance_matrix = observation_matrix * predicted_state.covariance * observation_matrix.transpose() + measurement_noise_covariance_matrix;
    Eigen::MatrixXd kalman_gain = predicted_state.covariance * observation_matrix.transpose() * measurement_covariance_matrix.inverse();
    if(kalman_gain.hasNaN()) {

        std::cerr<<"ERROR: NaN values in Kalman Gain matrix inside function calculate_kalman_gain\n";

    };

    return kalman_gain;

};
Extended_Kalman_Filter::State Extended_Kalman_Filter::correct_predicted_state(const State& predicted_state, const Eigen::MatrixXd& kalman_gain, const Eigen::MatrixXd& observation_matrix, const Eigen::VectorXd& innovation_vector) {

    Eigen::VectorXd corrected_X = predicted_state.X + kalman_gain * innovation_vector;
    if(corrected_X.hasNaN()) {

        std::cerr<<"ERROR: NaN values in corrected_X Vector inside function correct_predicted_state\n";

    };

    Eigen::MatrixXd corrected_variance_covariance = predicted_state.covariance - kalman_gain * observation_matrix * predicted_state.covariance;
    if(corrected_variance_covariance.hasNaN()) {

        std::cerr<<"ERROR: NaN values in corrected_variance_covariance Matrix inside function correct_predicted_state\n";

    };
    
    return {corrected_X, corrected_variance_covariance};

};

const Eigen::MatrixXd Extended_Kalman_Filter::get_accelerometer_observation_matrix(const Extended_Kalman_Filter::State& predicted_state, const Eigen::Vector3d& gravity_in_world_frame) {

    /*since the accelerometer returns the linear acceleration as xyz, this means that the observation vector here is
    obseration vector = [linear_acceleration.x, linear_acceleration.y, linear_acceleration.z].
    The measurement function of the accelerometer h(x) =  measured_linear_acceleration_in_body_frame - [world_to_body_frame_rotation matrix * (state_linear_acceleration_in_world_frame + gravity_in_world_frame)].
    Moreover, the observation matrix of the accelerometer is of size (observation_vector.size, state.X.size)
    and the jacobian of the measurement funciton => jacobian of world_to_body_frame_rotattion_matrix * observation_vector 
    => partial derivative of every row with respect to every coordinate wxyz of our orientation quaternion
    we calculate the final terms analog by hand and write the results into our observation matrix

    as a reminder, the Transpose rotation matrix of a quaternion is R =     |1-2(y^2 + z^2)    2(xy + wz)          2(xz - wy)    |
                                                                            |2(xy - wz)        1-2(x^2 + z^2)      2(yz + wx)    |
                                                                            |2(xz + wy)        2(yz - wx)          1-2(x^2 + y^2)|
    => function linear_acceleration_x = first row * earth linear acceleration in world frame = (1 - 2y^2 + 2z^2)*(accelx-gravx) + (2xy + 2wz)*(accely-gravy) + (2xz - 2wy)*(accelz-gravz)
    => function linear_acceleration_x partial derivative with respect to w = 2z * (accely-gravy) - 2y * (accelz-gravz)
       function linear_acceleration_x partial derivative with respect to x = 2y * (accely-gravy) + 2z * (accelz-gravz)
    => we keep doing this procedure for every function linear_acceleration_x, linear_acceleration_y, linear_acceleration_z and every quaternion coordinate respectively => the values are our observation matrix*/
    
    Eigen::Vector3d acceleration_gravity_difference_in_world_frame = predicted_state.get_linear_acceleration() - gravity_in_world_frame;
    double accel_grav_diff_x = acceleration_gravity_difference_in_world_frame.x();
    double accel_grav_diff_y = acceleration_gravity_difference_in_world_frame.y();
    double accel_grav_diff_z = acceleration_gravity_difference_in_world_frame.z();

    //row indices for each linear acceleration coordinate function in our jacobian matrix
    size_t linear_acceleration_x_function = 0;
    size_t linear_acceleration_y_function = 1;
    size_t linear_acceleration_z_function = 2;

    //column indices for each orientation coordinate in our jacobian matrix
    size_t quaternion_w = 0;
    size_t quaternion_x = 1;
    size_t quaternion_y = 2;
    size_t quaternion_z = 3;

    Eigen::Quaterniond orientation = predicted_state.get_normalized_orientation();
    double qw = orientation.w();
    double qx = orientation.x();
    double qy = orientation.y();
    double qz = orientation.z();

    //filling the pre differentiated by hand functions
    double partial_derivative_linear_acceleration_function_x_with_respect_to_qw = 2 * qz * accel_grav_diff_y - 2 * qy * accel_grav_diff_z;
    double partial_derivative_linear_acceleration_function_x_with_respect_to_qx = 2 * qy * accel_grav_diff_y + 2 * qz * accel_grav_diff_z;
    double partial_derivative_linear_acceleration_function_x_with_respect_to_qy = -4 * qy * accel_grav_diff_x + 2 * qx * accel_grav_diff_y - 2 * qw * accel_grav_diff_z;
    double partial_derivative_linear_acceleration_function_x_with_respect_to_qz = -4 * qz * accel_grav_diff_x + 2 * qw * accel_grav_diff_y + 2 * qx * accel_grav_diff_z;

    double partial_derivative_linear_acceleration_function_y_with_respect_to_qw = -2 * qz * accel_grav_diff_x + 2 * qx * accel_grav_diff_z;
    double partial_derivative_linear_acceleration_function_y_with_respect_to_qx = 2 * qy * accel_grav_diff_x - 4 * qx * accel_grav_diff_y + 2 * qw * accel_grav_diff_z;
    double partial_derivative_linear_acceleration_function_y_with_respect_to_qy = 2 * qx * accel_grav_diff_x + 2 * qz * accel_grav_diff_z;
    double partial_derivative_linear_acceleration_function_y_with_respect_to_qz = -2 * qw * accel_grav_diff_x - 4 * qz * accel_grav_diff_y + 2 * qy * accel_grav_diff_z;

    double partial_derivative_linear_acceleration_function_z_with_respect_to_qw = 2 * qy * accel_grav_diff_x - 2 * qx * accel_grav_diff_y;
    double partial_derivative_linear_acceleration_function_z_with_respect_to_qx = 2 * qz * accel_grav_diff_x - 2 * qw * accel_grav_diff_y - 4 * qx * accel_grav_diff_z;
    double partial_derivative_linear_acceleration_function_z_with_respect_to_qy = 2 * qw * accel_grav_diff_x + 2 * qz * accel_grav_diff_y - 4 * qy * accel_grav_diff_z;
    double partial_derivative_linear_acceleration_function_z_with_respect_to_qz = 2 * qx * accel_grav_diff_x + 2 * qy * accel_grav_diff_y;

    Eigen::Matrix<double, 3, 4> jacobian;
    jacobian(linear_acceleration_x_function, quaternion_w) = partial_derivative_linear_acceleration_function_x_with_respect_to_qw;
    jacobian(linear_acceleration_x_function, quaternion_x) = partial_derivative_linear_acceleration_function_x_with_respect_to_qx;
    jacobian(linear_acceleration_x_function, quaternion_y) = partial_derivative_linear_acceleration_function_x_with_respect_to_qy;
    jacobian(linear_acceleration_x_function, quaternion_z) = partial_derivative_linear_acceleration_function_x_with_respect_to_qz;

    jacobian(linear_acceleration_y_function, quaternion_w) = partial_derivative_linear_acceleration_function_y_with_respect_to_qw;
    jacobian(linear_acceleration_y_function, quaternion_x) = partial_derivative_linear_acceleration_function_y_with_respect_to_qx;
    jacobian(linear_acceleration_y_function, quaternion_y) = partial_derivative_linear_acceleration_function_y_with_respect_to_qy;
    jacobian(linear_acceleration_y_function, quaternion_z) = partial_derivative_linear_acceleration_function_y_with_respect_to_qz;

    jacobian(linear_acceleration_z_function, quaternion_w) = partial_derivative_linear_acceleration_function_z_with_respect_to_qw;
    jacobian(linear_acceleration_z_function, quaternion_x) = partial_derivative_linear_acceleration_function_z_with_respect_to_qx;
    jacobian(linear_acceleration_z_function, quaternion_y) = partial_derivative_linear_acceleration_function_z_with_respect_to_qy;
    jacobian(linear_acceleration_z_function, quaternion_z) = partial_derivative_linear_acceleration_function_z_with_respect_to_qz;

    size_t observation_vector_size = 3;
    Eigen::MatrixXd observation_matrix = Eigen::MatrixXd::Zero(observation_vector_size, State::state_size);
    observation_matrix.block(linear_acceleration_x_function, State::orientation_w, 3, 4) = jacobian;

    /*since linear_acceleration is part of our state and the sensor measurement naturally also affect it
    =>we need to partially differentiate h(x) with respect to linear acceleration
    =>the derivative of h(x) with respect to the linear acceleration state is just the world to body frame rotation matrix */
    Eigen::Matrix3d world_to_body_frame_rotation_matrix = predicted_state.get_normalized_orientation().toRotationMatrix().transpose();
    observation_matrix.block(linear_acceleration_x_function, State::linear_acceleration_x, 3, 3) = world_to_body_frame_rotation_matrix;

    if(observation_matrix.hasNaN()) {

        std::cerr<<"ERROR: NaN values in magnetometer observation matrix\n"; 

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

    //gravity here is dependent on the coordinate system we are working with, sometimes its either negative or the y coordinate is the gravity not the z
    Eigen::Vector3d gravity_in_world_frame (0.0, 0.0, -9.81);
    Eigen::Vector3d predicted_linear_acceleration_in_world_frame = predicted_state.get_linear_acceleration() - gravity_in_world_frame; 

    //since our measurement function for the accelerometer is in body frame but the predicted linear acceleration is in world frame => we rotate it into body frame 
    Eigen::Matrix3d world_to_body_frame_rotation_matrix = predicted_state.get_normalized_orientation().toRotationMatrix().transpose();
    Eigen::Vector3d predicted_linear_acceleration_in_body_frame = world_to_body_frame_rotation_matrix * predicted_linear_acceleration_in_world_frame;
    
    //the innovation vector is the difference between our measured linear acceleration and the predicted one
    Eigen::Vector3d measured_linear_acceleration_in_body_frame(message->linear_acceleration.x, message->linear_acceleration.y, message->linear_acceleration.z);
    Eigen::Vector3d innovation_vector = measured_linear_acceleration_in_body_frame - predicted_linear_acceleration_in_body_frame;
    std::string predicted_accel = "PREDICTED ACCEL X: " + std::to_string(predicted_linear_acceleration_in_body_frame.x()) + " Y: " + std::to_string(predicted_linear_acceleration_in_body_frame.y()) + " Z: " + std::to_string(predicted_linear_acceleration_in_body_frame.z());
    //RCLCPP_INFO(this->get_logger(), innovation_vector_as_string);
    std::cout<<predicted_accel<<std::endl;

    Eigen::MatrixXd observation_matrix = Extended_Kalman_Filter::get_accelerometer_observation_matrix(predicted_state, gravity_in_world_frame);
    Eigen::MatrixXd measurement_noise_covariance_matrix = Extended_Kalman_Filter::get_accelerometer_covariance_matrix(message);
    Eigen::MatrixXd kalman_gain = Extended_Kalman_Filter::calculate_kalman_gain(predicted_state, observation_matrix, measurement_noise_covariance_matrix);
    return Extended_Kalman_Filter::correct_predicted_state(predicted_state, kalman_gain, observation_matrix, innovation_vector);

};

const Eigen::MatrixXd Extended_Kalman_Filter::get_magnetometer_observation_matrix(const Extended_Kalman_Filter::State& predicted_state, const Eigen::Vector3d& earth_magnetic_field_in_world_frame) {

    /*since the magnetometer returns the magnetic field as xyz, this means that the observation vector here is
    obseration vector = [magnetic_field.x, magnetic_field.y, magnetic_field.z].
    The measurement function of the magnetometer h(x) = measured_magnetic_field_in_body_frame - world_to_body_frame_rotation_matrix * earth_magnetic_field_in_world_frame.
    Moreover, the observation matrix of the magnetometer is of size (observation_vector.size, state.X.size)
    and the jacobian of the measurement funciton => jacobian of world_to_body_frame_rotattion_matrix * observation_vector 
    => partial derivative of every row with respect to every coordinate wxyz of our orientation quaternion
    we calculate the final terms analog by hand and write the results into our observation matrix

    as a reminder, the Transpose rotation matrix of a quaternion is R =     |1-2(y^2 + z^2)    2(xy + wz)          2(xz - wy)    |
                                                                            |2(xy - wz)        1-2(x^2 + z^2)      2(yz + wx)    |
                                                                            |2(xz + wy)        2(yz - wx)          1-2(x^2 + y^2)|
    => function magnetic_field_x = first row * earth magnetic field in world frame = (1 - 2y^2 + 2z^2)*earthx + (2xy + 2wz)*earthy + (2xz - 2wy)*earthz
    => function magnetic_field_x partial derivative with respect to w = 2z * earthy - 2y * earthz
       function magnetic_field_x partial derivative with respect to x = 2y * earthy + 2z * earthz
    => we keep doing this procedure for every function magnetic_field_x, magnetic_field_y, magnetic_field_z and every quaternion coordinate respectively => the values are our observation matrix*/
                                                                                
    double earth_x = earth_magnetic_field_in_world_frame.x();
    double earth_y = earth_magnetic_field_in_world_frame.y();
    double earth_z = earth_magnetic_field_in_world_frame.z();

    //row indices for each magnetic field coordinate function in our jacobian matrix
    size_t magnetic_field_x_function = 0;
    size_t magnetic_field_y_function = 1;
    size_t magnetic_field_z_function = 2;

    //column indices for each orientation coordinate in our jacobian matrix
    size_t quaternion_w = 0;
    size_t quaternion_x = 1;
    size_t quaternion_y = 2;
    size_t quaternion_z = 3;

    Eigen::Quaterniond orientation = predicted_state.get_normalized_orientation();
    double qw = orientation.w();
    double qx = orientation.x();
    double qy = orientation.y();
    double qz = orientation.z();

    //filling the pre differentiated by hand functions
    double partial_derivative_magnetic_field_function_x_with_respect_to_qw = 2 * qz * earth_y - 2 * qy * earth_z;
    double partial_derivative_magnetic_field_function_x_with_respect_to_qx = 2 * qy * earth_y + 2 * qz * earth_z;
    double partial_derivative_magnetic_field_function_x_with_respect_to_qy = -4 * qy * earth_x + 2 * qx * earth_y - 2 * qw * earth_z;
    double partial_derivative_magnetic_field_function_x_with_respect_to_qz = -4 * qz * earth_x + 2 * qw * earth_y + 2 * qx * earth_z;

    double partial_derivative_magnetic_field_function_y_with_respect_to_qw = -2 * qz * earth_x + 2 * qx * earth_z;
    double partial_derivative_magnetic_field_function_y_with_respect_to_qx = 2 * qy * earth_x - 4 * qx * earth_y + 2 * qw * earth_z;
    double partial_derivative_magnetic_field_function_y_with_respect_to_qy = 2 * qx * earth_x + 2 * qz * earth_z;
    double partial_derivative_magnetic_field_function_y_with_respect_to_qz = -2 * qw * earth_x - 4 * qz * earth_y + 2 * qy * earth_z;

    double partial_derivative_magnetic_field_function_z_with_respect_to_qw = 2 * qy * earth_x - 2 * qx * earth_y;
    double partial_derivative_magnetic_field_function_z_with_respect_to_qx = 2 * qz * earth_x - 2 * qw * earth_y - 4 * qx * earth_z;
    double partial_derivative_magnetic_field_function_z_with_respect_to_qy = 2 * qw * earth_x + 2 * qz * earth_y - 4 * qy * earth_z;
    double partial_derivative_magnetic_field_function_z_with_respect_to_qz = 2 * qx * earth_x + 2 * qy * earth_y;

    Eigen::Matrix<double, 3, 4> jacobian;
    jacobian(magnetic_field_x_function, quaternion_w) = partial_derivative_magnetic_field_function_x_with_respect_to_qw;
    jacobian(magnetic_field_x_function, quaternion_x) = partial_derivative_magnetic_field_function_x_with_respect_to_qx;
    jacobian(magnetic_field_x_function, quaternion_y) = partial_derivative_magnetic_field_function_x_with_respect_to_qy;
    jacobian(magnetic_field_x_function, quaternion_z) = partial_derivative_magnetic_field_function_x_with_respect_to_qz;

    jacobian(magnetic_field_y_function, quaternion_w) = partial_derivative_magnetic_field_function_y_with_respect_to_qw;
    jacobian(magnetic_field_y_function, quaternion_x) = partial_derivative_magnetic_field_function_y_with_respect_to_qx;
    jacobian(magnetic_field_y_function, quaternion_y) = partial_derivative_magnetic_field_function_y_with_respect_to_qy;
    jacobian(magnetic_field_y_function, quaternion_z) = partial_derivative_magnetic_field_function_y_with_respect_to_qz;

    jacobian(magnetic_field_z_function, quaternion_w) = partial_derivative_magnetic_field_function_z_with_respect_to_qw;
    jacobian(magnetic_field_z_function, quaternion_x) = partial_derivative_magnetic_field_function_z_with_respect_to_qx;
    jacobian(magnetic_field_z_function, quaternion_y) = partial_derivative_magnetic_field_function_z_with_respect_to_qy;
    jacobian(magnetic_field_z_function, quaternion_z) = partial_derivative_magnetic_field_function_z_with_respect_to_qz;

    size_t observation_vector_size = 3;
    Eigen::MatrixXd observation_matrix = Eigen::MatrixXd::Zero(observation_vector_size, State::state_size);
    observation_matrix.block(magnetic_field_x_function, State::orientation_w, 3, 4) = jacobian;

    if(observation_matrix.hasNaN()) {

        std::cerr<<"ERROR: NaN values in magnetometer observation matrix\n"; 

    };

    return observation_matrix;

};    
const Eigen::Matrix3d Extended_Kalman_Filter::get_magnetometer_covariance_matrix(const sensor_msgs::msg::MagneticField::SharedPtr& message) {

    //MagneticField message has covariance flattened array with 9 elements => equates to 3x3 matrix    
    Eigen::Matrix3d magnetic_field_covariance_matrix = flattened_array_to_row_major_matrix<3>(message->magnetic_field_covariance);
    if(magnetic_field_covariance_matrix.hasNaN()) {

        std::cerr<<"ERROR: NaN values in magnetometer covariance matrix\n"; 

    };

    return magnetic_field_covariance_matrix;

};
Extended_Kalman_Filter::State Extended_Kalman_Filter::magnetometer_correct_state(const Extended_Kalman_Filter::State& predicted_state, const sensor_msgs::msg::MagneticField::SharedPtr& message) {

    /*the earths magnetic field here is simply from nature;
    however, the earth has different magnetic field values depending on the geographical location
    thus, this magnetic field vector has to be chosen depending on the enviroment we are working in
    => in our case we choose the magnetic field values of NRW 180 meter above sea level in Germany and measured in nanoTesla*/
    Eigen::Vector3d earth_magnetic_field_in_world_frame (19032.2, 1253.9, 45801.1);

    //since the magnetic field returned from our magnetometer is in body frame and microTesla units wherase the earths mganetic field is in world frame and nanoTesla units, we have to transform the former to nanoTesla and rotate the latter into body frame
    Eigen::Matrix3d world_to_body_frame_rotation_matrix = predicted_state.get_normalized_orientation().toRotationMatrix().transpose();
    Eigen::Vector3d earth_magnetic_field_in_body_frame = world_to_body_frame_rotation_matrix * earth_magnetic_field_in_world_frame;
    Eigen::Vector3d measured_magnetic_field(message->magnetic_field.x, message->magnetic_field.y, message->magnetic_field.z);
    measured_magnetic_field *= 1000.0;

    //the difference between our measurement which is returned from our magnetometer sensor and our prediction which is simply the earth magentic field in body frame
    Eigen::Vector3d innovation_vector = measured_magnetic_field - earth_magnetic_field_in_body_frame;

    Eigen::MatrixXd observation_matrix = Extended_Kalman_Filter::get_magnetometer_observation_matrix(predicted_state, earth_magnetic_field_in_world_frame);
    Eigen::MatrixXd measurement_noise_covariance_matrix = Extended_Kalman_Filter::get_magnetometer_covariance_matrix(message);
    Eigen::MatrixXd kalman_gain = Extended_Kalman_Filter::calculate_kalman_gain(predicted_state, observation_matrix, measurement_noise_covariance_matrix);
    return Extended_Kalman_Filter::correct_predicted_state(predicted_state, kalman_gain, observation_matrix, innovation_vector);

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

//================================================================================================================

void Extended_Kalman_Filter::Filter::gyroscope_and_accelerometer_filter_callback(const sensor_msgs::msg::Imu::SharedPtr message) {

    RCLCPP_INFO(this->get_logger(), "Recieved IMU message from topic *%s*\n", this->imu_subscription_topic.c_str());
   
   //if time recieved from message (current time) is smaller than our stored time then we reset our position and rotation, otherwise we update them
   rclcpp::Time current_time = rclcpp::Time(message->header.stamp, this->get_clock()->get_clock_type());
   double delta_time = (current_time - this->last_recorded_time).seconds();
   
   if(current_time.seconds() < this->last_recorded_time.seconds()) {

        RCLCPP_INFO(this->get_logger(), "State reset!");
        this->current_state = Extended_Kalman_Filter::State();
        this->predicted_state = Extended_Kalman_Filter::State();
        this->corrected_state = Extended_Kalman_Filter::State();
        this->last_recorded_time = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
        return;

   } else {

        this->last_recorded_time = current_time;
        RCLCPP_INFO(this->get_logger(), "About to broadcast updated transformation...");

        //we set the orientation of our initial state to whatever the IMU brought us. This is smart guess of what our orientation might be.
        if (!this->received_first_imu_message) {

            // this->current_state.X(State::orientation_w) = message->orientation.w;
            // this->current_state.X(State::orientation_x) = message->orientation.x;
            // this->current_state.X(State::orientation_y) = message->orientation.y;
            // this->current_state.X(State::orientation_z) = message->orientation.z;

            this->received_first_imu_message = true;

        };

        Eigen::Vector3d angular_velocity(message->angular_velocity.x, message->angular_velocity.y, message->angular_velocity.z);
        Eigen::Vector3d angular_velocity_variances(message->angular_velocity_covariance[0], message->angular_velocity_covariance[4], message->angular_velocity_covariance[8]);
        
        //we use gyro data to predict next state
        this->predicted_state = Extended_Kalman_Filter::predict_next_state(this->current_state, angular_velocity, angular_velocity_variances, delta_time);
        this->current_state = this->predicted_state;

        this->current_state.X(State::position_x) = 0.0;
        this->current_state.X(State::position_y) = 0.0;
        this->current_state.X(State::position_z) = 0.0;

        //we use accel data to correct predicted state
        this->corrected_state = Extended_Kalman_Filter::accelerometer_correct_state(this->current_state, message);
        this->current_state = this->corrected_state;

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
        this->predicted_state = Extended_Kalman_Filter::State();
        this->corrected_state = Extended_Kalman_Filter::State();
        this->last_recorded_time = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
        return;

   } else {

        this->last_recorded_time = current_time;

        RCLCPP_INFO(this->get_logger(), "About to broadcast updated transformation...");

        //this->corrected_state = Extended_Kalman_Filter::magnetometer_correct_state(this->current_state, message); 
        this->current_state = this->corrected_state;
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

void Extended_Kalman_Filter::Filter::gnss_filter_callback(const sensor_msgs::msg::NavSatFix::SharedPtr message) {

    
    RCLCPP_INFO(this->get_logger(), "Recieved NavSatFix message from topic *%s*\n", this->gnss_subscription_topic.c_str());
   
   //if time recieved from message (current time) is smaller than our stored time then we reset our position and rotation, otherwise we update them
   rclcpp::Time current_time = rclcpp::Time(message->header.stamp, this->get_clock()->get_clock_type());
   double delta_time = (current_time - this->last_recorded_time).seconds();
   
   if(current_time.seconds() < this->last_recorded_time.seconds()) {

        RCLCPP_INFO(this->get_logger(), "State reset!");
        this->current_state = Extended_Kalman_Filter::State();
        this->predicted_state = Extended_Kalman_Filter::State();
        this->corrected_state = Extended_Kalman_Filter::State();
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

        RCLCPP_INFO(this->get_logger(), "About to broadcast updated transformation...");

        RCLCPP_INFO(this->get_logger(), "Updated State");

        Eigen::VectorXd control_vector(6);
        control_vector << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;

        //this->current_state = Extended_Kalman_Filter::predict_next_state(this->current_state, control_vector, 0.01, delta_time);
        this->corrected_state = Extended_Kalman_Filter::gnss_correct_state(message, this->gnss_first_fix_location, this->current_state); 
        this->current_state = this->corrected_state;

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

Extended_Kalman_Filter::Filter::Filter(const std::string& frame_id, const std::string& child_frame_id, const std::string& imu_subscription_topic, const std::string& magnetometer_subscription_topic, const std::string& gnss_subscription_topic) : 

    rclcpp::Node("Kalman_Filter_Node"), 
    frame_id(frame_id),
    child_frame_id(child_frame_id),
    imu_subscription_topic(imu_subscription_topic),
    magnetometer_subscription_topic(magnetometer_subscription_topic),
    gnss_subscription_topic(gnss_subscription_topic),
    gnss_caught_first_fix(false),
    received_first_imu_message(false),
    last_recorded_time(rclcpp::Time(0, 0, this->get_clock()->get_clock_type())) {

    std::cout << "Launched Filter Node!\n";

    rclcpp::QoS qos_profile(10);
    qos_profile.reliable();
    qos_profile.durability_volatile();
    qos_profile.history();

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

    this->stored_imu_message = std::make_shared<sensor_msgs::msg::Imu>();
    this->stored_magnetometer_message = std::make_shared<sensor_msgs::msg::MagneticField>();
    this->stored_gnss_message = std::make_shared<sensor_msgs::msg::NavSatFix>();

};
