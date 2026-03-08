#include "Reactive_Navigation/Reactive_Navigation.hpp" 

//calculates time needed in seconds to rotate by an angle in radians, based off of our angular_velocity member variable
double Reactive_Navigation::Movement_Handler::calculate_needed_time_for_angular_rotation(const double &rotation_angle_in_radians) {

  return rotation_angle_in_radians / this->angular_velocity;

};

//calculates time needed in seconds to cross a distance in meters, based off of our linear_velocity member variable
double Reactive_Navigation::Movement_Handler::calculate_needed_time_for_crossing_distance(const double &distance_in_meters) {

  return distance_in_meters / this->linear_velocity;

};

// Der Roboter muss gestopt werden, dazu wird ein 0-Vektor initialisiert und an
// cmd_vel gepublisht
void Reactive_Navigation::Movement_Handler::stop_movement() {

  geometry_msgs::msg::Twist stop_vector;
  stop_vector.linear.x = 0.0;
  stop_vector.linear.y = 0.0;
  stop_vector.linear.z = 0.0;
  stop_vector.angular.x = 0.0;
  stop_vector.angular.y = 0.0;
  stop_vector.angular.z = 0.0;
  this->cmd_vel_publisher->publish(stop_vector);

};

//sends a velocity message with only the linear velocity part of the message having a value of linear_velocity affected by direction, whereas everything else has a value of 0
void Reactive_Navigation::Movement_Handler::move_linear(const direction& movement_direction) {

  geometry_msgs::msg::Twist velocity_vector;
  velocity_vector.linear.y = 0.0;
  velocity_vector.linear.z = 0.0;
  velocity_vector.angular.x = 0.0;
  velocity_vector.angular.y = 0.0;
  velocity_vector.angular.z = 0.0;

  switch (movement_direction) {

    case forwards: {

      velocity_vector.linear.x = this->linear_velocity;
      break;

    };

    case backwards: {

      velocity_vector.linear.x = -this->linear_velocity;
      break;

    };

  };

  this->cmd_vel_publisher->publish(velocity_vector);

};

//sends a velocity message with only the linear velocity part of the message having a value from the parameter whereas everything else has a value of 0
void Reactive_Navigation::Movement_Handler::move_linear(const direction& movement_direction, const double& vel) {

  geometry_msgs::msg::Twist velocity_vector;
  velocity_vector.linear.y = 0.0;
  velocity_vector.linear.z = 0.0;
  velocity_vector.angular.x = 0.0;
  velocity_vector.angular.y = 0.0;
  velocity_vector.angular.z = 0.0;

  switch (movement_direction) {

    case forwards: {

      velocity_vector.linear.x = vel;
      break;

    };

    case backwards: {

      velocity_vector.linear.x = -vel;
      break;

    };

  };

  this->cmd_vel_publisher->publish(velocity_vector);

};

//sends a velocity message with only the angular velocity part of the message having a value of angular_velocity, whereas everything else has a value of 0
void Reactive_Navigation::Movement_Handler::rotate(const double& rotation_angle_in_grad) {

  geometry_msgs::msg::Twist velocity_vector;
  velocity_vector.linear.x = 0.0;
  velocity_vector.linear.y = 0.0;
  velocity_vector.linear.z = 0.0;
  velocity_vector.angular.x = 0.0;
  velocity_vector.angular.y = 0.0;

  if (rotation_angle_in_grad > 0.0) {

    velocity_vector.angular.z = this->angular_velocity;

  } else {

    velocity_vector.angular.z = -this->angular_velocity;

  };

  double rotation_angle_in_radians = rotation_angle_in_grad * (M_PI / 180.0);
  double time_limit = this->calculate_needed_time_for_angular_rotation(rotation_angle_in_radians);

  double delta_time = 0.0;
  double last_recorded_time = this->get_clock()->now().seconds();
  while (true) {

    this->cmd_vel_publisher->publish(velocity_vector);
    delta_time = this->get_clock()->now().seconds() - last_recorded_time;

    if (delta_time >= time_limit) { break; };

  };

};

//extracts the yaw in radians from the robots orientation
double Reactive_Navigation::Movement_Handler::get_yaw_from_orientation(const geometry_msgs::msg::Quaternion& orientation) {

  tf2::Quaternion q;
  tf2::fromMsg(orientation, q);
  double roll, pitch, yaw;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
  return yaw;

};

//compares the orientation of a robot before and after rotation, if an over or under shoot was detected, the robot will be rotated in the other direction by the difference of the yaw values
void Reactive_Navigation::Movement_Handler::check_and_correct_rotation_overshoot(const geometry_msgs::msg::Quaternion& last_orientation, const geometry_msgs::msg::Quaternion& current_orientation, const double& target_rotation_in_radians) {

  //normalize to [-pi, pi]
  std::cout << "[CORRECTION]: Reached \n";
  auto normalize_angle = [](double angle) {

    return std::atan2(std::sin(angle), std::cos(angle));

  };

  // double last_yaw = normalize_angle(get_yaw_from_orientation(this->last_orientation));
  // double current_yaw = normalize_angle(get_yaw_from_orientation(this->current_orientation));

  // double predicted_yaw = normalize_angle(target_rotation_in_radians);//Was wäre der erwartete Yaw, wenn der Roboter wie geplant gedreht hätte?
  // double yaw_offset = normalize_angle(-current_yaw + predicted_yaw);//Die Differenz zwischen dem aktuell gemessenen Yaw und dem erwarteten Yaw wird berechnet
  // if(std::fabs(yaw_offset) >= 0.1) {// überprüfe die Abweichung, um zukorriegieren

  //   double angle_offsetin_grad = yaw_offset * (180.0 / M_PI);//rechnet die Abweichung in Grad um.
  //   std::cout << "[YAW_OFFSET_DEG]: " << angle_offsetin_grad << "\n";
  //   this->rotate(angle_offsetin_grad, velocity_publisher);//Drehe entsprechen um

  // };
  
};

//decides in which direction should the robot move after all directions were flagged as blocked, based off of direction priorities and minimum distances and velocities
void Reactive_Navigation::Movement_Handler::handle_blocked_directions(const double& front_scan_distance, const double& back_scan_distance, const double& right_scan_distance, const double& left_scan_distance) {

  //RCLCPP_INFO(this->get_logger(), "HANDLING BLOCKED DIRECTIONS INITIATED!\n");
  std::cout<<"HANDLING BLOCKED DIRECTIONS INITIATED!\n";

  if (left_scan_distance <= this->safe_distance_from_obstacles && right_scan_distance <= this->safe_distance_from_obstacles) {

    this->move_linear(backwards);

  } else {
  
    if (right_scan_distance > left_scan_distance && right_scan_distance > this->safe_distance_from_obstacles) {

      if(front_scan_distance > back_scan_distance && front_scan_distance > this->safe_distance_from_obstacles) { 
        
        this->move_linear(forwards, 0.01); 
      
      } else if (back_scan_distance > front_scan_distance && back_scan_distance > this->safe_distance_from_obstacles) { 
        
        this->move_linear(backwards, 0.01); 
      
      };

      this->rotate(-90.0);

    } else if (left_scan_distance > right_scan_distance && left_scan_distance > this->safe_distance_from_obstacles) {

      if(front_scan_distance > back_scan_distance && front_scan_distance > this->safe_distance_from_obstacles) { 
        
        this->move_linear(forwards, 0.01); 
      
      } else if (back_scan_distance > front_scan_distance && back_scan_distance > this->safe_distance_from_obstacles) { 
        
       this->move_linear(backwards, 0.01); 
      
      };

      this->rotate(90.0);

    }; 

  };

};

//checks if the robot can move forward, if it can then it calls the move_linear function, otherwise calls error handling
void Reactive_Navigation::Movement_Handler::go_forwards(const double& front_scan_distance, const double& back_scan_distance, const double& right_scan_distance, const double& left_scan_distance) {

  std::cout << "FORWARD IS FREE\n";
  if(front_scan_distance > this->safe_distance_from_obstacles) {

    this->move_linear(forwards);

  } else { 
    
    this->handle_blocked_directions(front_scan_distance, back_scan_distance, right_scan_distance, left_scan_distance); 
  
  };
  
};

//turns right
void Reactive_Navigation::Movement_Handler::turn_right(const double& right_scan_distance) {

  //RCLCPP_INFO(this->get_logger(), "TURNING RIGHT!\n");
  std::cout<<"TURNING RIGHT!\n";
  this->rotate(-90.0);

};

//turns left
void Reactive_Navigation::Movement_Handler::turn_left(const double& left_scan_distance) {

  //RCLCPP_INFO(this->get_logger(), "TURNING LEFT!\n");
  std::cout<<"TURNING LEFT!\n";
  this->rotate(90.0);

};

//sends the robot commands to move in a direction based off of direction priority and path free/blocking flags
void Reactive_Navigation::Movement_Handler::drive(const bool& is_front_obstructed, const double& front_scan_distance, const bool& is_right_obstructed, const double& right_scan_distance, const bool& is_left_obstructed, const double& left_scan_distance, const double& back_scan_distance) {

  std::cout << "distance returend from front scan: " << front_scan_distance << "\n";
  std::cout << "distance returend from right scan: " << right_scan_distance << "\n";
  std::cout << "distance returend from left scan: " << left_scan_distance << "\n";

  if (!is_front_obstructed) {

    this->go_forwards(front_scan_distance, back_scan_distance, right_scan_distance, left_scan_distance);

  } else if (!is_right_obstructed) {

    this->turn_right(right_scan_distance);

  } else if (!is_left_obstructed) {

    this->turn_left(left_scan_distance);

  } else {

    this->handle_blocked_directions(front_scan_distance, back_scan_distance, right_scan_distance, left_scan_distance);

  };

  //this->stop_movement();

};

//simple getters
bool Reactive_Navigation::Movement_Handler::getFrontObstacle() const { return this->front_flag; };
bool Reactive_Navigation::Movement_Handler::getLeftObstacle() const { return this->left_flag; };
bool Reactive_Navigation::Movement_Handler::getRightObstacle() const { return this->right_flag; };
float Reactive_Navigation::Movement_Handler::getFrontScan() const{return this->frontScan;};
float Reactive_Navigation::Movement_Handler::getLeftScan() const{return this->leftScan;};
float Reactive_Navigation::Movement_Handler::getRightScan() const{return this->rightScan;};
float Reactive_Navigation::Movement_Handler::getBackScan() const{return this->backScan;};

geometry_msgs::msg::Vector3 Reactive_Navigation::Movement_Handler::getCurrPos() const { return this->cur_pos; };

//geometry_msgs::msg::Vector3 Movement_Handler::getLastPos() const { return last_pos; }
geometry_msgs::msg::Quaternion Reactive_Navigation::Movement_Handler::getOrientation() const { return this->cur_orientation; };
//geometry_msgs::msg::Quaternion Movement_Handler::getLastOrientation() const { return last_orientation; }
std::vector<Reactive_Navigation::Point> Reactive_Navigation::Movement_Handler::getFreeRangeVector() const {return this->freeRanges;};
//std::vector<float> Movement_Handler::getRanges() const { return msg->ranges; }

//divides the laser data into sectors/views based off of angles, then checks if a view is blocked by counting the number of points that have a distance lower than the chosen minimumin distance, if the count is more than the threshhold than the view is flagged as blocked, otherwise free. The drive function is then called with these flags as input parameters
void Reactive_Navigation::Movement_Handler::laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
	
	RCLCPP_INFO(this->get_logger(), "NUMBER OF RETURNED POINTS: %d \n", msg->ranges.size());
	
	int ranges_size = msg->ranges.size();

	this->front_flag = false;
	this->left_flag = false;
	this->right_flag = false;
	
	this->frontScan = msg->ranges[0];
	this->leftScan = msg->ranges[static_cast<int>(ranges_size * 0.75)];
	this->rightScan = msg->ranges[static_cast<int>(ranges_size * 0.25)];
	this->backScan = msg->ranges[static_cast<int>(ranges_size * 0.50)];
	
	std::vector<double> front_distances; 
	std::vector<double> left_distances;
	std::vector<double> right_distances;
	
	size_t starting_index_of_front_view = static_cast<size_t>(ranges_size * 0.875);
	size_t ending_index_of_front_view = static_cast<size_t>(ranges_size * 0.125);
	size_t loop_limit_front_view = starting_index_of_front_view + (ranges_size - starting_index_of_front_view) + ending_index_of_front_view + 1;
	for (size_t i = starting_index_of_front_view; i < loop_limit_front_view; i++) {

		double range = msg->ranges[i % ranges_size];
		if(range >= msg->range_min && range <= msg->range_max) { front_distances.emplace_back(range); };

	};
	
	size_t starting_index_of_left_view = static_cast<size_t>(ranges_size * 0.625);
	size_t ending_index_of_left_view = starting_index_of_front_view;
	size_t loop_limit_left_view = ending_index_of_left_view + 1;
	for (size_t i = starting_index_of_left_view; i < loop_limit_left_view; i++) {
		
		double range = msg->ranges[i];
		if (range >= this->cur_range_min && range <= this->cur_range_max) { left_distances.emplace_back(range); };

	};

	size_t starting_index_of_right_view = ending_index_of_front_view;
	size_t ending_index_of_right_view = static_cast<size_t>(ranges_size * 0.375);
	size_t loop_limit_right_view = ending_index_of_right_view + 1;
	for (size_t i = starting_index_of_right_view; i < loop_limit_right_view; i++) {
		
		double range = msg->ranges[i];
		if (range >= this->cur_range_min && range <= this->cur_range_max) { right_distances.emplace_back(range); };

	};
	
	int counter = 0;
	int n_points_to_flag_as_obstacle_front = front_distances.size() * 0.3;
	for(auto& distance : front_distances) {
		
		if (distance <= this->safe_distance_from_obstacles) { counter += 1; };
		if (counter >= n_points_to_flag_as_obstacle_front) {

			counter = 0;
			this->front_flag = true;
			break;

		};

	};

	counter = 0;
	int n_points_to_flag_as_obstacle_left = left_distances.size() * 0.3;
	for(auto& distance : left_distances){

		if (distance <= this->safe_distance_from_obstacles) { counter += 1; };
		if (counter >= n_points_to_flag_as_obstacle_left) {

			counter = 0;
			this->left_flag = true;
			break;

		};

	};

	counter = 0;
	int n_points_to_flag_as_obstacle_right = right_distances.size() * 0.3;
	for(auto& distance : right_distances) {

		if (distance <= this->safe_distance_from_obstacles) { counter += 1; };
		if (counter >= n_points_to_flag_as_obstacle_right) {

			counter = 0;
			this->right_flag = true;
			break;

		};

	};

	counter = 0;
	bool startpoint = false;
	freeRanges = {Point(), Point(), Point(), Point(), Point(), Point()};
	size_t starting_index_of_full_view = starting_index_of_left_view;
	size_t ending_index_of_full_view = ending_index_of_right_view;
	size_t loop_limit_full_view = starting_index_of_full_view + (ranges_size - starting_index_of_full_view) + ending_index_of_full_view + 1;
	for (size_t i = starting_index_of_full_view; i < loop_limit_full_view; i++) {

		if(counter > 6) { break; };
		double range = msg->ranges[i % ranges_size];

		if(!startpoint && range > 0.05) {//starting point is the first detected point by the lidar which has a distance exceeding the minimum distance. Its index is the current incremented index in the loop
			
			freeRanges[counter].degree = i;
			freeRanges[counter].distance = range;
			startpoint = true;//after a point was detected as *starting_point* then the bool is set to true, inorder to flag that all following points *SHOULD* be on the same empty path
			counter +=1;

		} else if(startpoint && range <= 0.05){//if a starting_point was already detected, but the current point we are looking at has a distance equal or less than the minimum, then we are not looking at the empty path of the last starting point, hence said path ends at the point before our current point
			
			freeRanges[counter].degree = i - 1;
			freeRanges[counter].distance = range;
			startpoint = false;
			counter += 1;

		};

	};

	this->drive(this->getFrontObstacle(), this->getFrontScan(), this->getRightObstacle(), this->getRightScan(), this->getLeftObstacle(), this->getLeftScan(), this->getBackScan());
	
};

//extracts the robots position from the odometry message and saves it into the cur_pos member variable
void Reactive_Navigation::Movement_Handler::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {

	this->cur_pos.x = msg->pose.pose.position.x;
	this->cur_pos.y = msg->pose.pose.position.y;
	this->cur_pos.z = msg->pose.pose.position.z;
	//this->last_pos.x = cur_pos.x;
	//this->last_pos.y = cur_pos.y;
	//this->last_pos.z = cur_pos.z;

};

//extracts the robots orientation from the imu message and saves it into the cur_orientation member variable
void Reactive_Navigation::Movement_Handler::imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
	
	this->cur_orientation = msg->orientation;
	//this->last_orientation = cur_orientation;
	
};

Reactive_Navigation::Movement_Handler::Movement_Handler(const double& linear_velocity, const double& angular_velocity, const double& safe_distance_from_obstacles) :

  rclcpp::Node("Obstacle_Handler_Node"),
  robot_radius_in_meters(0.057),
  safe_distance_from_obstacles(safe_distance_from_obstacles + this->robot_radius_in_meters),
  linear_velocity(linear_velocity), angular_velocity(angular_velocity) {
	
	this->cmd_vel_publisher = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);
	this->laser_subscription = this->create_subscription<sensor_msgs::msg::LaserScan>("RPLIDAR_C1/laser_scan", 1, [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) { this->laser_callback(msg); });
	this->odom_subscription = this->create_subscription<nav_msgs::msg::Odometry>("/odom", 1, [this](const nav_msgs::msg::Odometry::SharedPtr msg) { this->odom_callback(msg); });
	this->imu_subscription = this->create_subscription<sensor_msgs::msg::Imu>("/data", 1, [this](const sensor_msgs::msg::Imu::SharedPtr msg) { this->imu_callback(msg); });

};

