#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <control_msgs/msg/joint_jog.hpp>
#include <std_msgs/msg/bool.hpp>
#include <moveit_servo/servo.h>
#include <moveit_servo/servo_parameters.h>
#include <moveit_servo/make_shared_from_pool.h>
#include <std_srvs/srv/trigger.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <Eigen/Geometry>
#include <thread>
#include <atomic>

namespace arm_script
{
class JoyServoNode
{
public:
  JoyServoNode(const rclcpp::NodeOptions& options)
    : node_(std::make_shared<rclcpp::Node>("joy_servo_node_v2", options))
  {
  // 2. Declare parameters
    node_->declare_parameter("move_group_max_velocity_scaling_factor", 0.5);
    node_->declare_parameter("move_group_max_acceleration_scaling_factor", 0.5);
    node_->declare_parameter("servo_linear_scale", 0.5);
    node_->declare_parameter("servo_angular_scale", 1.0);
    node_->declare_parameter("servo_joint_scale", 1.0);

    // 1. Create the servo parameters
    auto servo_parameters = moveit_servo::ServoParameters::makeServoParameters(node_);
    if (!servo_parameters)
    {
      RCLCPP_FATAL(node_->get_logger(), "Failed to load the servo parameters");
      throw std::runtime_error("Failed to load the servo parameters");
    }

    // 2. Initialize the planning scene monitor
    planning_scene_monitor_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(
        node_, "robot_description");
    
    if (planning_scene_monitor_->getPlanningScene())
    {
      planning_scene_monitor_->startStateMonitor(servo_parameters->joint_topic);
      planning_scene_monitor_->startSceneMonitor(servo_parameters->monitored_planning_scene_topic);
      planning_scene_monitor_->setPlanningScenePublishingFrequency(25);
      planning_scene_monitor_->getStateMonitor()->enableCopyDynamics(true);
      planning_scene_monitor_->startPublishingPlanningScene(planning_scene_monitor::PlanningSceneMonitor::UPDATE_SCENE,
                                                            "/moveit_servo/publish_planning_scene");
    }
    else
    {
        RCLCPP_ERROR(node_->get_logger(), "Planning scene not configured");
    }

    // 3. Create the servo object
    RCLCPP_INFO(node_->get_logger(), "Step 3: Creating Servo object...");
    servo_parameters_ = servo_parameters; // Store for reset
    servo_ = std::make_unique<moveit_servo::Servo>(node_, servo_parameters_, planning_scene_monitor_);
    
    // Start the servo
    RCLCPP_INFO(node_->get_logger(), "Step 3.1: Starting Servo...");
    servo_->start();
    servo_enabled_ = true; // Default enabled
    RCLCPP_INFO(node_->get_logger(), "Step 3.2: Servo started.");

    // 4. Setup Joy Subscriber
    RCLCPP_INFO(node_->get_logger(), "Step 4: Setting up Joy Subscriber...");
    joy_sub_ = node_->create_subscription<sensor_msgs::msg::Joy>(
        "joy", 10, std::bind(&JoyServoNode::joyCallback, this, std::placeholders::_1));
    RCLCPP_INFO(node_->get_logger(), "Joy subscriber initialized on topic 'joy'");

    // 5. Setup Twist Publisher (to feed Servo)
    RCLCPP_INFO(node_->get_logger(), "Step 5: Setting up Publishers...");
    std::string twist_topic = servo_parameters->cartesian_command_in_topic;
    std::string joint_topic = servo_parameters->joint_command_in_topic;

    // Gravity Comp Toggle Publisher
    gravity_toggle_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/toggle_gravity_comp", 10);

    // Store the frame id for later use
    command_frame_id_ = servo_parameters->robot_link_command_frame;

    // Debug output for topic name
    RCLCPP_INFO(node_->get_logger(), "JoyServoNode publishing Twist to: %s", twist_topic.c_str());
    RCLCPP_INFO(node_->get_logger(), "JoyServoNode publishing JointJog to: %s", joint_topic.c_str());
    RCLCPP_INFO(node_->get_logger(), "Servo Command Frame: %s", servo_parameters->robot_link_command_frame.c_str());

    // Create publishers
    twist_pub_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>(twist_topic, 10);
    joint_pub_ = node_->create_publisher<control_msgs::msg::JointJog>(joint_topic, 10);

    // Also create a subscriber to monitor the output of Servo (JointTrajectory) for debugging
    std::string out_topic = servo_parameters->command_out_topic;
    debug_sub_ = node_->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        out_topic, 10, 
        [this, out_topic](const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
            RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, 
                "Servo is outputting JointTrajectory on %s with %zu points", 
                out_topic.c_str(), msg->points.size());
        });

    RCLCPP_INFO(node_->get_logger(), "JoyServoNode initialized. Monitoring Servo output on: %s", out_topic.c_str());

    // 6. Initialize MoveGroupInterface
    RCLCPP_INFO(node_->get_logger(), "Step 6: Initializing MoveGroupInterface...");
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_, "arm");
    
    // Apply speed scaling from parameters
    double max_vel_scaling = 1.0;
    double max_acc_scaling = 1.0;
    node_->get_parameter_or("move_group_max_velocity_scaling_factor", max_vel_scaling, 0.5);
    node_->get_parameter_or("move_group_max_acceleration_scaling_factor", max_acc_scaling, 0.5);
    
    move_group_->setMaxVelocityScalingFactor(max_vel_scaling);
    move_group_->setMaxAccelerationScalingFactor(max_acc_scaling);
    
    RCLCPP_INFO(node_->get_logger(), "Step 6: MoveGroupInterface initialized. Vel Scale: %.2f, Acc Scale: %.2f", max_vel_scaling, max_acc_scaling);
    
    // 7. Subscribe to joint_states to get the absolute latest state
    joint_state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", 10,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(joint_state_mutex_);
            latest_joint_state_ = msg;
        });

    // 8. Publish fake gripper states to satisfy PlanningSceneMonitor
    // This prevents the 10-second timeout when recreating Servo
    gripper_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    gripper_timer_ = node_->create_wall_timer(std::chrono::milliseconds(100), [this](){
        auto msg = std::make_unique<sensor_msgs::msg::JointState>();
        msg->header.stamp = node_->now();
        msg->name = {"gripper_left", "gripper_right"};
        // Publish open state based on joint limits (-0.04 for left, 0.04 for right)
        msg->position = {-0.04, 0.04};
        msg->velocity = {0.0, 0.0};
        msg->effort = {0.0, 0.0};
        gripper_pub_->publish(std::move(msg));
    });
  }

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface()
  {
    return node_->get_node_base_interface();
  }

  std::shared_ptr<rclcpp::Node> getNode() { return node_; }

private:
  void joyCallback(const sensor_msgs::msg::Joy::SharedPtr msg)
  {
    RCLCPP_INFO_ONCE(node_->get_logger(), "Received first Joy message");

    // ---------------------------------------------------------
    // Select Button (6) Logic - Toggle MoveIt Servo
    // ---------------------------------------------------------
    int btn_select = (msg->buttons.size() > 6) ? msg->buttons[6] : 0;
    
    if (btn_select == 1 && last_btn_select_ == 0) {
        if (is_moving_) {
            RCLCPP_WARN(node_->get_logger(), "Cannot toggle Servo while robot is moving!");
        } else {
            if (servo_) {
                RCLCPP_INFO(node_->get_logger(), "Select button pressed: Destroying MoveIt Servo...");
                servo_->setPaused(true);
                servo_.reset();
                servo_enabled_ = false;
                RCLCPP_INFO(node_->get_logger(), "MoveIt Servo destroyed.");
            } else {
                RCLCPP_INFO(node_->get_logger(), "Select button pressed: Recreating MoveIt Servo...");
                try {
                    servo_ = std::make_unique<moveit_servo::Servo>(node_, servo_parameters_, planning_scene_monitor_);
                    servo_->start();
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    servo_enabled_ = true;
                    RCLCPP_INFO(node_->get_logger(), "MoveIt Servo restarted and ready.");
                } catch (const std::exception& e) {
                    RCLCPP_ERROR(node_->get_logger(), "Failed to recreate Servo: %s", e.what());
                }
            }
        }
    }
    last_btn_select_ = btn_select;

    // ---------------------------------------------------------
    // Start Button (7) Logic - Stop Action & Switch to Servo
    // ---------------------------------------------------------
    int btn_start = (msg->buttons.size() > 7) ? msg->buttons[7] : 0;
    
    if (btn_start == 1 && last_btn_start_ == 0) {
        if (is_moving_) {
            RCLCPP_INFO(node_->get_logger(), "Start button pressed: Stopping current action...");
            if (move_group_) {
                move_group_->stop();
            }
        } else {
             RCLCPP_INFO(node_->get_logger(), "Start button pressed, but no action is running. Forcing Servo Mode ON.");
             if (!servo_enabled_ && servo_) {
                 servo_enabled_ = true;
             }
        }
    }
    last_btn_start_ = btn_start;

    // ---------------------------------------------------------
    // Home Button (8) Logic - Toggle Gravity Compensation
    // ---------------------------------------------------------
    int btn_home = (msg->buttons.size() > 8) ? msg->buttons[8] : 0;
    
    if (btn_home == 1 && last_btn_home_ == 0) {
        gravity_comp_enabled_ = !gravity_comp_enabled_;
        std_msgs::msg::Bool msg;
        msg.data = gravity_comp_enabled_;
        gravity_toggle_pub_->publish(msg);
        
        RCLCPP_INFO(node_->get_logger(), "Home button pressed: Gravity Comp Payload %s (+500g to Link7)", 
            gravity_comp_enabled_ ? "ENABLED" : "DISABLED");
    }
    last_btn_home_ = btn_home;

    // ---------------------------------------------------------
    // Button Logic for MoveGroup Actions
    // ---------------------------------------------------------
    
    auto handle_move_action = [&](int button_idx, const std::string& pose_name, const char* button_name) {
        int current_state = (msg->buttons.size() > (size_t)button_idx) ? msg->buttons[button_idx] : 0;
        
        // Rising edge detection
        if (current_state == 1 && last_button_states_[button_idx] == 0)
        {
            bool expected = false;
            if (!is_moving_.compare_exchange_strong(expected, true)) {
                // Only warn once per press if possible, but since this is inside the callback loop, 
                // we might want to suppress repeated warnings or just let it be.
                // The issue before was that last_button_states was resetting, causing this to fire 
                // on EVERY callback while the button was held.
                // Now it should only fire once per press.
                RCLCPP_WARN(node_->get_logger(), "Ignored button %s: Robot is already performing a move action!", button_name);
                return; 
            }

            RCLCPP_INFO(node_->get_logger(), "Button %s pressed: Moving to '%s' pose", button_name, pose_name.c_str());
            
            // Disable servo logic
            servo_enabled_ = false;
            
            // Stop Twist
            auto stop_twist = std::make_unique<geometry_msgs::msg::TwistStamped>();
            stop_twist->header.stamp = node_->now();
            stop_twist->header.frame_id = command_frame_id_;
            // Zero initialize all fields...
            twist_pub_->publish(std::move(stop_twist));
            
            // Execute in thread
            std::thread([this, pose_name]() {
                // Ensure is_moving_ is reset even if exception occurs
                struct MoveGuard {
                    std::atomic<bool>& flag;
                    ~MoveGuard() { flag = false; }
                } guard{this->is_moving_};

                // 1. Destroy Servo to clear state/filters and stop output
                // This ensures we don't have "pull back" when we resume.
                // Since we are now publishing fake gripper states, recreation should be fast.
                if (this->servo_) {
                    this->servo_->setPaused(true);
                    this->servo_.reset(); 
                }

                // 2. Perform Move
                this->moveToPose(pose_name);
                RCLCPP_INFO(this->node_->get_logger(), "Move action finished.");
                
                // 3. Dynamic Wait: Wait for robot to actually stop (Velocity -> 0)
                auto start_wait = std::chrono::steady_clock::now();
                while (std::chrono::steady_clock::now() - start_wait < std::chrono::milliseconds(1000)) {
                    bool stopped = true;
                    {
                        std::lock_guard<std::mutex> lock(this->joint_state_mutex_);
                        if (this->latest_joint_state_ && this->latest_joint_state_->velocity.size() > 0) {
                             for (double v : this->latest_joint_state_->velocity) {
                                 if (std::abs(v) > 0.05) { // Threshold for "stopped"
                                     stopped = false;
                                     break;
                                 }
                             }
                        }
                    }
                    if (stopped) break;
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                }
                
                // 4. Recreate Servo
                RCLCPP_INFO(this->node_->get_logger(), "Recreating Servo...");
                try {
                    // With fake gripper states, this should not block for 10s anymore
                    this->servo_ = std::make_unique<moveit_servo::Servo>(this->node_, this->servo_parameters_, this->planning_scene_monitor_);
                    this->servo_->start();
                    
                    // Small wait for initialization
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    
                    this->servo_enabled_ = true; 
                    RCLCPP_INFO(this->node_->get_logger(), "Servo restarted and ready.");
                } catch (const std::exception& e) {
                    RCLCPP_ERROR(this->node_->get_logger(), "Failed to recreate Servo: %s", e.what());
                }
            }).detach();
        }
        last_button_states_[button_idx] = current_state;
    };

    handle_move_action(0, "right", "A");
    handle_move_action(1, "normal", "B");
    handle_move_action(2, "wait", "X");
    handle_move_action(3, "ready_to_grab", "Y");

    if (!servo_enabled_) {
        return;
    }
    
    auto twist_msg = std::make_unique<geometry_msgs::msg::TwistStamped>();
    twist_msg->header.stamp = node_->now();
    twist_msg->header.frame_id = command_frame_id_; 

    // Mapping Configuration (New Logic)
    // 1. D-Pad (Cross key)
    //    Axis 7: Up/Down -> Originally X, now swapped to Y
    //    Axis 6: Left/Right -> Originally Y, now swapped to X
    double val_dpad_y = (msg->axes.size() > 6) ? msg->axes[6] : 0.0;
    double val_dpad_x = (msg->axes.size() > 7) ? -msg->axes[7] : 0.0;

    // 2. Right Joystick
    //    Axis 4: Up/Down -> Linear Z (Up is +, Down is -)
    //    Axis 3: Left/Right -> Originally Y, now swapped to X
    double val_stick_z = (msg->axes.size() > 4) ? msg->axes[4] : 0.0;
    double val_stick_y = (msg->axes.size() > 3) ? msg->axes[3] : 0.0;
      
    // Combine inputs - SWAPPED X/Y per user report
    // Old: val_lin_x = val_dpad_x; val_lin_y = val_dpad_y + val_stick_y;
    // New: Swap outputs
    double val_lin_x = val_dpad_y + val_stick_y; // Left/Right controls X
    double val_lin_y = val_dpad_x;               // Up/Down controls Y
    double val_lin_z = val_stick_z;
    
    // 3. Triggers -> Pitch (Angular Y)
    // RT -> Pitch Down (-), LT -> Pitch Up (+)
    double val_lt_raw = (msg->axes.size() > 2) ? msg->axes[2] : 1.0;
    double val_rt_raw = (msg->axes.size() > 5) ? msg->axes[5] : 1.0;
    
    double val_lt = (1.0 - val_lt_raw) / 2.0;
    double val_rt = (1.0 - val_rt_raw) / 2.0;
    
    double val_ang_y = (val_lt - val_rt); 
    double val_joint6 = 0.0; // Joint6 is now disabled on triggers

    // Debug Pitch Input
    if (std::abs(val_ang_y) > 0.01) {
         RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, 
            "Pitch Command Active: %.2f (LT: %.2f, RT: %.2f)", val_ang_y, val_lt, val_rt);
    }

    // 4. Other inputs (Joint control etc.) kept from original logic if needed
    // Left Joystick -> Joint1 Control (Was Yaw)
    double val_joint1 = (msg->axes.size() > 0) ? msg->axes[0] : 0.0; 
    
    // Shoulder Keys (LB/RB) -> Joint7 Control
    // LB -> Joint7 - (Counter-Clockwise)
    // RB -> Joint7 + (Clockwise)
    int btn_lb = (msg->buttons.size() > 4) ? msg->buttons[4] : 0;
    int btn_rb = (msg->buttons.size() > 5) ? msg->buttons[5] : 0;
    
    // Joint7 IS controlled by shoulders
    double val_joint7 = (double)(btn_rb - btn_lb);
    
    double val_ang_x = 0.0;
    double val_ang_z = 0.0;

    // Apply scales
    double scale_linear = 0.5;
    double scale_angular = 1.0;
    double scale_joint = 1.0;
    
    node_->get_parameter("servo_linear_scale", scale_linear);
    node_->get_parameter("servo_angular_scale", scale_angular);
    node_->get_parameter("servo_joint_scale", scale_joint);

    twist_msg->twist.linear.x = val_lin_x * scale_linear;
    twist_msg->twist.linear.y = val_lin_y * scale_linear;
    twist_msg->twist.linear.z = val_lin_z * scale_linear;

    // Apply Rotation Transform: Local (Tool) -> Global (Base)
    // We want the angular commands to be relative to the end-effector (e.g. "Pitch" nods the head),
    // but the linear commands to remain relative to the base (e.g. "Forward" moves away from base).
    // Since twist_msg->header.frame_id is set to base_link (command_frame_id_), we must rotate 
    // the angular velocity vector from Tool Frame to Base Frame manually.
    
    Eigen::Vector3d angular_local(val_ang_x * scale_angular, val_ang_y * scale_angular, val_ang_z * scale_angular);
    Eigen::Vector3d angular_global = angular_local; // Default to no transform if state unavailable

    if (planning_scene_monitor_ && planning_scene_monitor_->getStateMonitor()) {
        auto current_state = planning_scene_monitor_->getStateMonitor()->getCurrentState();
        // Make sure we have a valid state and transforms are available
        if (current_state) {
            // Get the transform from Base Link (command_frame_id_) to End Effector
            // Note: command_frame_id_ is assumed to be the Model Frame (usually base_link)
            const Eigen::Isometry3d& tf_base_to_ee = current_state->getGlobalLinkTransform(servo_parameters_->ee_frame_name);
            Eigen::Matrix3d R_base_to_ee = tf_base_to_ee.rotation();
            
            // Transform local angular velocity to base frame: w_base = R * w_local
            angular_global = R_base_to_ee * angular_local;
        }
    }

    twist_msg->twist.angular.x = angular_global.x();
    twist_msg->twist.angular.y = angular_global.y();
    twist_msg->twist.angular.z = angular_global.z();

    // Deadbands
    if (std::abs(twist_msg->twist.linear.x) < 0.1) twist_msg->twist.linear.x = 0.0;
    if (std::abs(twist_msg->twist.linear.y) < 0.1) twist_msg->twist.linear.y = 0.0;
    if (std::abs(twist_msg->twist.linear.z) < 0.1) twist_msg->twist.linear.z = 0.0;
    if (std::abs(twist_msg->twist.angular.x) < 0.1) twist_msg->twist.angular.x = 0.0;
    if (std::abs(twist_msg->twist.angular.y) < 0.1) twist_msg->twist.angular.y = 0.0;
    if (std::abs(twist_msg->twist.angular.z) < 0.1) twist_msg->twist.angular.z = 0.0;

    if (std::abs(val_joint1) < 0.1) val_joint1 = 0.0;
    if (std::abs(val_joint6) < 0.1) val_joint6 = 0.0;
    if (std::abs(val_joint7) < 0.1) val_joint7 = 0.0;

    // JointJog
    std::vector<std::string> joint_names;
    std::vector<double> joint_velocities;

    if (std::abs(val_joint1) > 0.0) {
        joint_names.push_back("Joint1");
        joint_velocities.push_back(val_joint1 * scale_joint);
    }
    
    if (std::abs(val_joint6) > 0.0) {
        joint_names.push_back("Joint6");
        joint_velocities.push_back(val_joint6 * scale_joint);
    }
    
    if (std::abs(val_joint7) > 0.0) {
        joint_names.push_back("Joint7");
        joint_velocities.push_back(val_joint7 * scale_joint);
    }
    
    if (!joint_names.empty()) {
        auto joint_msg = std::make_unique<control_msgs::msg::JointJog>();
        joint_msg->header.stamp = node_->now();
        joint_msg->header.frame_id = command_frame_id_;
        joint_msg->joint_names = joint_names;
        joint_msg->velocities = joint_velocities;
        
        joint_pub_->publish(std::move(joint_msg));
    }

    if (std::abs(twist_msg->twist.linear.x) > 0.01 || 
        std::abs(twist_msg->twist.linear.y) > 0.01 || 
        std::abs(twist_msg->twist.linear.z) > 0.01 ||
        std::abs(twist_msg->twist.angular.y) > 0.01) {
        
        RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, 
            "Twist: Lin[%.2f, %.2f, %.2f] Ang[%.2f, %.2f, %.2f]", 
            twist_msg->twist.linear.x, twist_msg->twist.linear.y, twist_msg->twist.linear.z, 
            twist_msg->twist.angular.x, twist_msg->twist.angular.y, twist_msg->twist.angular.z);
    }
    
    twist_pub_->publish(std::move(twist_msg));
  }

  void moveToPose(const std::string& pose_name)
  {
      try {
          if (!move_group_) {
             RCLCPP_ERROR(node_->get_logger(), "MoveGroupInterface not initialized!");
             return;
          }
          
          // Set goal tolerance
          move_group_->setGoalPositionTolerance(0.01);
          move_group_->setGoalOrientationTolerance(0.01);
          
          // Force replanning to ensure we are not using a stale plan
          // Use the PlanningSceneMonitor state which is more reliably updated for Servo
           if (planning_scene_monitor_) {
               // Lock the scene for reading
               planning_scene_monitor::LockedPlanningSceneRO scene(planning_scene_monitor_);
               
               // Create a copy of the current state to modify it
               moveit::core::RobotState start_state = scene->getCurrentState();
               
               // OVERRIDE with latest joint_states if available
               {
                   std::lock_guard<std::mutex> lock(joint_state_mutex_);
                   if (latest_joint_state_) {
                         // This updates the positions in the RobotState to match the latest message exactly
                         start_state.setVariablePositions(latest_joint_state_->name, latest_joint_state_->position);
                         // Ensure update of transforms
                         start_state.update();
                         RCLCPP_INFO(node_->get_logger(), "Overrode start state with latest /joint_states message.");
                    } else {
                        RCLCPP_WARN(node_->get_logger(), "No /joint_states message received yet!");
                   }
               }

               // Zero out velocities and accelerations to prevent "continuation" of servo motion
               start_state.setToDefaultValues(start_state.getJointModelGroup("arm"), "velocity");
               start_state.setToDefaultValues(start_state.getJointModelGroup("arm"), "acceleration");
               
               // Set this modified state as the start state
               move_group_->setStartState(start_state);
           } else {
               move_group_->setStartStateToCurrentState();
           }

          move_group_->setNamedTarget(pose_name);
          
          RCLCPP_INFO(node_->get_logger(), "Planning to pose: %s", pose_name.c_str());
          
          moveit::planning_interface::MoveGroupInterface::Plan my_plan;
          bool success = (move_group_->plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);

          if (success)
          {
            RCLCPP_INFO(node_->get_logger(), "Executing plan...");
            move_group_->execute(my_plan);
          }
          else
          {
            RCLCPP_ERROR(node_->get_logger(), "Planning failed!");
          }
      } catch (const std::exception& e) {
          RCLCPP_ERROR(node_->get_logger(), "Exception in moveToPose: %s", e.what());
      }
  }

  std::string command_frame_id_ = "base_link"; 
  std::atomic<bool> servo_enabled_;
  std::atomic<bool> is_moving_{false}; 
  
  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<const moveit_servo::ServoParameters> servo_parameters_; 
  std::unique_ptr<moveit_servo::Servo> servo_;
  planning_scene_monitor::PlanningSceneMonitorPtr planning_scene_monitor_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_pub_;
  rclcpp::Publisher<control_msgs::msg::JointJog>::SharedPtr joint_pub_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr debug_sub_; 
  
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  sensor_msgs::msg::JointState::SharedPtr latest_joint_state_;
  std::mutex joint_state_mutex_;

  // Publisher for fake gripper states
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr gripper_pub_;
  rclcpp::TimerBase::SharedPtr gripper_timer_;

  std::map<int, int> last_button_states_;
  int last_btn_start_ = 0;
  int last_btn_select_ = 0;
  int last_btn_home_ = 0;
  bool gravity_comp_enabled_ = false;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gravity_toggle_pub_;

  // Member MoveGroupInterface
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
};

} // namespace arm_script

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(arm_script::JoyServoNode)

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  auto joy_servo_node = std::make_shared<arm_script::JoyServoNode>(options);
  rclcpp::spin(joy_servo_node->getNode());
  rclcpp::shutdown();
  return 0;
}
