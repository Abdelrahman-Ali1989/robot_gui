
#define CVUI_IMPLEMENTATION
#include "robot_gui/robot_gui_class.h"
#include "geometry_msgs/Twist.h"
#include "nav_msgs/Odometry.h"
#include "robotinfo_msgs/RobotInfo10Fields.h"
#include "ros/init.h"
#include "ros/node_handle.h"
#include "std_srvs/Empty.h"
#include "std_srvs/Trigger.h"

// Constructor
RobotGUI::RobotGUI(ros::NodeHandle *node_handle) {

  // initializing the node handle
  this->nh = node_handle;

  // initialize data members
  angular_vel.assign(3, 0);
  linear_vel.assign(3, 0);
  robot_info.assign(10, "Unavailable");
  travel_dist = 0.0;
  odom_x = 0.0;
  odom_y = 0.0;
  odom_z = 0.0;

  // creating the publisher
  ctrl_pub = nh->advertise<geometry_msgs::Twist>("/cooper_1/cmd_vel", 10);

  // creating the subscribers
  odom_sub = nh->subscribe("/cooper_1/odom", 10, &RobotGUI::odomCallback, this);
  info_sub = nh->subscribe("/robot_info", 10, &RobotGUI::infoCallback, this);

  // initializing sevices
  get_dist_client = nh->serviceClient<std_srvs::Trigger>("/get_distance");
  rst_dist_client = nh->serviceClient<std_srvs::Empty>("/reset_distance");

  // call reset distance to make sure the other get distance service in sync
  callResetDistanceService();

  // initializing GUI
  init_gui();
}

// get distance service call
void RobotGUI::callGetDistanceService() {

  std_srvs::Trigger get_dist_srv;

  if (get_dist_client.call(get_dist_srv)) {
    // get service response
    std::string response = get_dist_srv.response.message;
    // convert from string to float
    this->travel_dist = std::stof(response);
  } else {
    ROS_ERROR("Failed to call get_distance service");
  }
}

// reset distance service call
void RobotGUI::callResetDistanceService() {

  std_srvs::Empty rst_dist_srv;

  if (rst_dist_client.call(rst_dist_srv)) {
    // reset distance travelled
    this->travel_dist = 0.0;
  } else {
    ROS_ERROR("Failed to call reset_distance service");
  }
}

// Odometry subscriber callback function
void RobotGUI::odomCallback(const nav_msgs::OdometryConstPtr &msg) {

  // Filling class members with the odometry message details
  this->odom_x = msg->pose.pose.position.x;
  this->odom_y = msg->pose.pose.position.y;
  this->odom_z = msg->pose.pose.position.z;
}

// Robot Info subscriber callback function
void RobotGUI::infoCallback(const robotinfo_msgs::RobotInfo10Fields &msg) {
  // Filling class members with the message content
  robot_info[0] = msg.data_field_01;
  robot_info[1] = msg.data_field_02;
  robot_info[2] = msg.data_field_03;
  robot_info[3] = msg.data_field_04;
  robot_info[4] = msg.data_field_05;
  robot_info[5] = msg.data_field_06;
  robot_info[6] = msg.data_field_07;
  robot_info[7] = msg.data_field_08;
  robot_info[8] = msg.data_field_09;
  robot_info[9] = msg.data_field_10;
}

// teleop controls publishing function
void RobotGUI::publishTeleop() {

  geometry_msgs::Twist msg;

  // fill message data
  msg.angular.x = angular_vel[0];
  msg.angular.y = angular_vel[1];
  msg.angular.z = angular_vel[2];
  msg.linear.x = linear_vel[0];
  msg.linear.y = linear_vel[1];
  msg.linear.z = linear_vel[2];

  // publish the message
  ctrl_pub.publish(msg);
}

// definition of setters
void RobotGUI::incrementLinearVelocity() {
  /* if JUMP_UP_DN_VEL is configured, that means we have to zero
     out the velocity first if it was initially in the oposite direction */
  if (JUMP_UP_DN_VEL) {
    if (linear_vel[0] < 0) {
      linear_vel[0] = 0.0;
    }
  }
  // increment velocity in x direction
  linear_vel[0] += LINEAR_VEL_STEP;
}

void RobotGUI::decrementLinearVelocity() {
  /* if JUMP_UP_DN_VEL is configured, that means we have to zero
     out the velocity first if it was initially in the oposite direction */
  if (JUMP_UP_DN_VEL) {
    if (linear_vel[0] > 0) {
      linear_vel[0] = 0.0;
    }
  }
  // increment velocity in x direction
  linear_vel[0] -= LINEAR_VEL_STEP;
}

void RobotGUI::incrementAngularVelocity() {
  /* if JUMP_UP_DN_VEL is configured, that means we have to zero
     out the velocity first if it was initially in the oposite direction */
  if (JUMP_UP_DN_VEL) {
    if (angular_vel[2] < 0) {
      angular_vel[2] = 0.0;
    }
  }
  // increment velocity around z direction
  angular_vel[2] += ANGULAR_VEL_STEP;
}

void RobotGUI::decrementAngularVelocity() {
  /* if JUMP_UP_DN_VEL is configured, that means we have to zero
     out the velocity first if it was initially in the oposite direction */
  if (JUMP_UP_DN_VEL) {
    if (angular_vel[2] > 0) {
      angular_vel[2] = 0.0;
    }
  }
  // increment velocity around z direction
  angular_vel[2] -= ANGULAR_VEL_STEP;
}

void RobotGUI::stopRobot() {
  linear_vel[0] = 0.0;
  angular_vel[2] = 0.0;
}

// definition of getters
float RobotGUI::getOdomX() { return odom_x; }

float RobotGUI::getOdomY() { return odom_y; }

float RobotGUI::getOdomZ() { return odom_z; }

float RobotGUI::getTravelDistance() { return travel_dist; }

std::vector<float> RobotGUI::getAngularVelocity() { return angular_vel; }

std::vector<float> RobotGUI::getLinearVelocity() { return linear_vel; }

std::vector<std::string> RobotGUI::getRobotInfo() { return robot_info; }

void RobotGUI::init_gui() {

  frame = cv::Mat(800, 320, CV_8UC3);
  cv::namedWindow(WINDOW_NAME);
  cvui::init(WINDOW_NAME);
}

// A function that converts a float to a rounded single digit precision string
std::string RobotGUI::toString(float value, int precision) {
  std::stringstream value_string;
  value_string << std::fixed << std::setprecision(precision) << value;
  std::string ret_string = value_string.str();
  return ret_string;
}

// Main GUI execution function
void RobotGUI::run() {

  // fill the frame with background color (gray)
  frame = cv::Scalar(49, 52, 49);

  /* -------------- Add the Robot Info display window --------------- */
  // create the display window
  cvui::window(frame, 10, 10, 300, 230, "Info");

  // get info
  std::vector<std::string> info = getRobotInfo();

  // display info text in the window
  cvui::text(frame, 20, 40, info[0]);
  cvui::text(frame, 20, 60, info[1]);
  cvui::text(frame, 20, 80, info[2]);
  cvui::text(frame, 20, 100, info[3]);
  cvui::text(frame, 20, 120, info[4]);
  cvui::text(frame, 20, 140, info[5]);
  cvui::text(frame, 20, 160, info[6]);
  cvui::text(frame, 20, 180, info[7]);
  // cvui::text(frame, 20, 200, info[8]);
  // cvui::text(frame, 20, 220, info[9]);

  /* -------------- Add the Teleop buttons --------------- */
  // Forward button
  if (cvui::button(frame, 115, 250, 90, 50, "Forward")) {
    this->incrementLinearVelocity();
  }

  // Left button
  if (cvui::button(frame, 15, 310, 90, 50, "Left")) {
    this->incrementAngularVelocity();
  }

  // Stop button
  if (cvui::button(frame, 115, 310, 90, 50, "Stop")) {
    this->stopRobot();
  }

  // Right button
  if (cvui::button(frame, 215, 310, 90, 50, "Right")) {
    this->decrementAngularVelocity();
  }

  // Backward button
  if (cvui::button(frame, 115, 370, 90, 50, "Backward")) {
    this->decrementLinearVelocity();
  }

  /* -------------- Add current velocities window --------------- */
  // create the linear velocity display window
  cvui::window(frame, 10, 440, 145, 50, "Linear Velocity");

  // display info text in the window
  cvui::text(frame, 20, 470, toString(getLinearVelocity()[0], 3) + " m/sec");

  // create the angular velocity display window
  cvui::window(frame, 165, 440, 145, 50, "Angular Velocity");

  // display info text in the window
  cvui::text(frame, 175, 470,
             toString(getAngularVelocity()[2], 3) + " rad/sec");

  /* -------------- Add odometry based robot position --------------- */
  cvui::text(frame, 10, 510, "Estimated Robot position based off odometry");

  // add coordinates windows
  cvui::window(frame, 15, 530, 90, 100, "X");
  cvui::window(frame, 115, 530, 90, 100, "Y");
  cvui::window(frame, 215, 530, 90, 100, "Z");

  // scale text to a bigger size and print coordinates
  cvui::text(frame, 25, 580, toString(getOdomX(), 1), 0.7);
  cvui::text(frame, 125, 580, toString(getOdomY(), 1), 0.7);
  cvui::text(frame, 225, 580, toString(getOdomZ(), 1), 0.7);

  /* -------------- Add Distance travelled pane objects --------------- */
  // add pane title text
  cvui::text(frame, 15, 650, "Distance Travelled");

  // Get distance travelled service button
  if (cvui::button(frame, 15, 670, 90, 60, "Get")) {
    this->callGetDistanceService();
  }

  // Reset distance travelled service button
  if (cvui::button(frame, 15, 740, 90, 30, "Reset")) {
    this->callResetDistanceService();
  }

  // add distance display window
  cvui::window(frame, 115, 670, 190, 100, "Distance in meters");

  // display travelled distance value inside the window
  cvui::text(frame, 150, 715, toString(getTravelDistance(), 1), 0.7);

  // Update cvui internal stuff
  cvui::update();

  // Show everything on the screen
  cv::imshow(WINDOW_NAME, frame);
  cv::waitKey(1);
}