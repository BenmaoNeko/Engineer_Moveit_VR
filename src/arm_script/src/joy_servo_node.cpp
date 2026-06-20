#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <control_msgs/msg/joint_jog.hpp> // Include for JointJog
#include <moveit_servo/servo.h>
#include <moveit_servo/servo_parameters.h>
#include <moveit_servo/make_shared_from_pool.h>
#include <std_srvs/srv/trigger.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <thread>
#include <atomic>

namespace arm_script
{
class JoyServoNode
{
public:
  JoyServoNode(const rclcpp::NodeOptions& options)
    : node_(std::make_shared<rclcpp::Node>("joy_servo_node", options))
  {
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
    servo_parameters_ = servo_parameters; // Store for reset
    servo_ = std::make_unique<moveit_servo::Servo>(node_, servo_parameters_, planning_scene_monitor_);
    
    // Start the servo
    servo_->start();
    servo_enabled_ = true; // Default enabled

    // 4. Setup Joy Subscriber
    joy_sub_ = node_->create_subscription<sensor_msgs::msg::Joy>(
        "joy", 10, std::bind(&JoyServoNode::joyCallback, this, std::placeholders::_1));
    RCLCPP_INFO(node_->get_logger(), "Joy subscriber initialized on topic 'joy'");

    // 5. Setup Twist Publisher (to feed Servo)
    std::string twist_topic = servo_parameters->cartesian_command_in_topic;
    std::string joint_topic = servo_parameters->joint_command_in_topic;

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
    // This helps confirm if Servo is actually outputting anything
    std::string out_topic = servo_parameters->command_out_topic;
    debug_sub_ = node_->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        out_topic, 10, 
        [this, out_topic](const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
            RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, 
                "Servo is outputting JointTrajectory on %s with %zu points", 
                out_topic.c_str(), msg->points.size());
        });

    RCLCPP_INFO(node_->get_logger(), "JoyServoNode initialized. Monitoring Servo output on: %s", out_topic.c_str());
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
    // Button Logic for MoveGroup Actions
    // ---------------------------------------------------------
    
    // Helper lambda to handle move actions with Servo reset
    auto handle_move_action = [&](int button_idx, const std::string& pose_name, const char* button_name) {
        static std::map<int, int> last_button_states;
        int current_state = (msg->buttons.size() > (size_t)button_idx) ? msg->buttons[button_idx] : 0;
        
        // Check if button pressed (0->1) AND check if we are already busy moving
        if (current_state == 1 && last_button_states[button_idx] == 0)
        {
            // Atomic check-and-set to prevent multiple threads or repeated presses from triggering
            bool expected = false;
            if (!is_moving_.compare_exchange_strong(expected, true)) {
                RCLCPP_WARN(node_->get_logger(), "Ignored button %s: Robot is already performing a move action!", button_name);
                return; // Already moving, ignore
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

                // Pause servo
                if (this->servo_) this->servo_->setPaused(true);
                std::this_thread::sleep_for(std::chrono::milliseconds(200));

                this->moveToPose(pose_name);
                
                // Reset Servo
                RCLCPP_INFO(this->node_->get_logger(), "Resetting Servo...");
                if (this->servo_) {
                    this->servo_->setPaused(false);
                    this->servo_.reset(); 
                }
                // Wait longer to ensure PlanningSceneMonitor updates with the new robot state
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                
                // Recreate
                try {
                    this->servo_ = std::make_unique<moveit_servo::Servo>(this->node_, this->servo_parameters_, this->planning_scene_monitor_);
                    this->servo_->start();
                    
                    // Allow some time for Servo to initialize filters
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));

                    this->servo_enabled_ = true; 
                    RCLCPP_INFO(this->node_->get_logger(), "Servo reset complete.");
                } catch (const std::exception& e) {
                    RCLCPP_ERROR(this->node_->get_logger(), "Failed to recreate Servo: %s", e.what());
                    // Don't enable servo if failed
                }
                
                // guard destructor will reset is_moving_ here
            }).detach();
        }
        last_button_states[button_idx] = current_state;
    };

    // Button Mappings (Xbox/Logitech standard)
    // A (0) -> "right"
    // B (1) -> "normal"
    // X (2) -> "wait"
    // Y (3) -> (Unused)
    
    handle_move_action(0, "right", "A");
    handle_move_action(1, "normal", "B");
    handle_move_action(2, "wait", "X");

    // If servo is disabled (e.g. during move), do not process joystick for servo
    if (!servo_enabled_) {
        return;
    }
    
    // Convert Joy to TwistStamped
    auto twist_msg = std::make_unique<geometry_msgs::msg::TwistStamped>();
    twist_msg->header.stamp = node_->now();
    twist_msg->header.frame_id = command_frame_id_; 

    // Mapping Configuration
    // 1. Left D-Pad (Cross key) -> XY Axis (Linear)
    //    Axis 6: Left/Right -> Linear X (Was Y) - Relationship Inverted
    //    Axis 7: Up/Down    -> Linear Y (Was X) - Relationship Inverted
    double val_lin_y = (msg->axes.size() > 7) ? msg->axes[7] : 0.0;
    double val_lin_x = (msg->axes.size() > 6) ? msg->axes[6] : 0.0;

    // 2. Left Joystick -> Joint1 Control (Was Yaw)
    //    Axis 0: Left/Right -> Joint1 Velocity
    double val_joint1 = (msg->axes.size() > 0) ? msg->axes[0] : 0.0; 
    
    //    Yaw (Angular Z) is now unmapped (or could be mapped to something else)
    double val_ang_z = 0.0; 

      // 3. Right Joystick
      //    Axis 4: Up/Down -> Linear Z
      //    Axis 3: Left/Right -> Linear X (Additional control, matching D-Pad Left/Right)
      //    NOTE: Ensure this logic is preserved for simultaneous Z-X control
      double val_lin_z = (msg->axes.size() > 4) ? msg->axes[4] : 0.0;
      double val_lin_x_stick = (msg->axes.size() > 3) ? msg->axes[3] : 0.0;
      
      // Combine D-Pad and Right Stick for Linear X
      // D-Pad is Axis 6
      val_lin_x += val_lin_x_stick;
    
    // 4. Triggers -> Pitch (Angular Y)
    // Use raw difference to be robust against 0-centered vs 1-centered axes
    // Standard Xbox (Linux): Axes 2 (LT), 5 (RT). Range 1.0 (release) to -1.0 (press).
    // Formula: (RT - LT) gives positive value when RT pressed (more negative) - wait, 
    // RT pressed (-1) - LT released (1) = -2. 
    // We want: RT -> Pitch Down (-), LT -> Pitch Up (+)
    // Let's stick to the previous normalized logic but ensure it's correct.
    double val_lt_raw = (msg->axes.size() > 2) ? msg->axes[2] : 1.0;
    double val_rt_raw = (msg->axes.size() > 5) ? msg->axes[5] : 1.0;
    
    // Normalize to 0.0 (released) to 1.0 (pressed)
    // Assumes standard Linux joy mapping where 1.0 is released, -1.0 is pressed
    double val_lt = (1.0 - val_lt_raw) / 2.0;
    double val_rt = (1.0 - val_rt_raw) / 2.0;
    
    // Pitch: RT (down/negative) - LT (up/positive)
    // If RT pressed (1.0), val_ang_y = -1.0
    // If LT pressed (1.0), val_ang_y = +1.0
    double val_ang_y = (val_lt - val_rt); 
 

    // 5. Shoulder Keys (LB/RB) -> Joint7 Control (Was Roll/Angular X)
    int btn_lb = (msg->buttons.size() > 4) ? msg->buttons[4] : 0;
    int btn_rb = (msg->buttons.size() > 5) ? msg->buttons[5] : 0;
    double val_joint7 = (double)(btn_rb - btn_lb);
    
    // Angular X is now unmapped
    double val_ang_x = 0.0;

    // Apply scales
    double scale_linear = 0.5;
    double scale_angular = 1.0;
    double scale_joint = 1.0; // Scale for Joint1 and Joint7 control

    twist_msg->twist.linear.x = val_lin_x * scale_linear; // D-Pad Up/Down
    twist_msg->twist.linear.y = val_lin_y * scale_linear; // D-Pad Left/Right
    twist_msg->twist.linear.z = val_lin_z * scale_linear; // Right Stick Up/Down

    twist_msg->twist.angular.x = val_ang_x * scale_angular; // Unused (0.0)
    twist_msg->twist.angular.y = val_ang_y * scale_angular; // Pitch (Triggers)
    twist_msg->twist.angular.z = val_ang_z * scale_angular; // Unused (0.0)

    // Deadband
    if (std::abs(twist_msg->twist.linear.x) < 0.1) twist_msg->twist.linear.x = 0.0;
    
    // Increased deadband for Linear Y (Right Stick LR / D-Pad LR)
    if (std::abs(twist_msg->twist.linear.y) < 0.2) twist_msg->twist.linear.y = 0.0;
    
    if (std::abs(twist_msg->twist.linear.z) < 0.1) twist_msg->twist.linear.z = 0.0;
    if (std::abs(twist_msg->twist.angular.x) < 0.1) twist_msg->twist.angular.x = 0.0;
    if (std::abs(twist_msg->twist.angular.y) < 0.1) twist_msg->twist.angular.y = 0.0;
    if (std::abs(twist_msg->twist.angular.z) < 0.1) twist_msg->twist.angular.z = 0.0;

    // Joint Deadbands
    if (std::abs(val_joint1) < 0.1) val_joint1 = 0.0;
    if (std::abs(val_joint7) < 0.1) val_joint7 = 0.0;

    // Prepare JointJog data
    std::vector<std::string> joint_names;
    std::vector<double> joint_velocities;

    if (std::abs(val_joint1) > 0.0) {
        joint_names.push_back("Joint1");
        joint_velocities.push_back(val_joint1 * scale_joint);
    }
    
    if (std::abs(val_joint7) > 0.0) {
        joint_names.push_back("Joint7");
        joint_velocities.push_back(val_joint7 * scale_joint);
    }
    
    // Check if we are moving (either Twist or JointJog)
    // (Used for logging/debug if needed, logic now removed)
    // bool is_moving_twist = ...
                            
    // 6. Null Space Swing (Home Key -> Index 8)
    //    Feature removed as per request to rely on PickIK solver instead.
    
    // Publish JointJog if needed
    if (!joint_names.empty()) {
        auto joint_msg = std::make_unique<control_msgs::msg::JointJog>();
        joint_msg->header.stamp = node_->now();
        joint_msg->header.frame_id = command_frame_id_;
        joint_msg->joint_names = joint_names;
        joint_msg->velocities = joint_velocities;
        
        joint_pub_->publish(std::move(joint_msg));
    }

    // Debug output for non-zero commands
    if (std::abs(twist_msg->twist.linear.x) > 0.01 || 
        std::abs(twist_msg->twist.linear.y) > 0.01 || 
        std::abs(twist_msg->twist.linear.z) > 0.01 ||
        std::abs(twist_msg->twist.angular.x) > 0.01 ||
        std::abs(twist_msg->twist.angular.y) > 0.01 ||
        std::abs(val_joint1) > 0.01 ||
        std::abs(val_joint7) > 0.01) {
        
        RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, 
            "Twist: Lin[%.2f, %.2f, %.2f] Ang[%.2f, %.2f, %.2f] Joint1: %.2f Joint7: %.2f", 
            twist_msg->twist.linear.x, twist_msg->twist.linear.y, twist_msg->twist.linear.z, 
            twist_msg->twist.angular.x, twist_msg->twist.angular.y, twist_msg->twist.angular.z,
            val_joint1, val_joint7);
    }
    
    twist_pub_->publish(std::move(twist_msg));
  }

  void moveToPose(const std::string& pose_name)
  {
      try {
          auto move_group = moveit::planning_interface::MoveGroupInterface(node_, "arm");
          
          // Set goal tolerance
          move_group.setGoalPositionTolerance(0.01);
          move_group.setGoalOrientationTolerance(0.01);
          
          // Force replanning to ensure we are not using a stale plan
          move_group.setStartStateToCurrentState();

          move_group.setNamedTarget(pose_name);
          
          RCLCPP_INFO(node_->get_logger(), "Planning to pose: %s", pose_name.c_str());
          
          moveit::planning_interface::MoveGroupInterface::Plan my_plan;
          bool success = (move_group.plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);

          if (success)
          {
            RCLCPP_INFO(node_->get_logger(), "Plan successful. Trajectory points: %zu", my_plan.trajectory_.joint_trajectory.points.size());
            
            if (my_plan.trajectory_.joint_trajectory.points.empty()) {
                RCLCPP_WARN(node_->get_logger(), "Trajectory is empty! Robot might be already at goal.");
            } else {
                RCLCPP_INFO(node_->get_logger(), "Executing plan...");
                auto result = move_group.execute(my_plan);
                
                if (result == moveit::core::MoveItErrorCode::SUCCESS) {
                     RCLCPP_INFO(node_->get_logger(), "Execution reported SUCCESS.");
                } else {
                     RCLCPP_ERROR(node_->get_logger(), "Execution failed with code: %d", result.val);
                }
            }
          }
          else
          {
            RCLCPP_ERROR(node_->get_logger(), "Planning failed!");
          }
      } catch (const std::exception& e) {
          RCLCPP_ERROR(node_->get_logger(), "Exception in moveToPose: %s", e.what());
      }
  }

  std::string command_frame_id_ = "base_link"; // Default
  std::atomic<bool> servo_enabled_;
  std::atomic<bool> is_moving_{false}; // Flag to prevent concurrent moves
  
  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<const moveit_servo::ServoParameters> servo_parameters_; // Stored params
  std::unique_ptr<moveit_servo::Servo> servo_;
  planning_scene_monitor::PlanningSceneMonitorPtr planning_scene_monitor_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_pub_;
  rclcpp::Publisher<control_msgs::msg::JointJog>::SharedPtr joint_pub_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr debug_sub_; // Debug subscriber
};

} // namespace arm_script

// Register the node
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(arm_script::JoyServoNode)

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  // options.use_intra_process_comms(true); // Disabled to avoid QoS compatibility issues with MoveIt Servo
  
  auto joy_servo_node = std::make_shared<arm_script::JoyServoNode>(options);
  
  // Spin the node contained in the class
  rclcpp::spin(joy_servo_node->getNode());
  
  rclcpp::shutdown();
  return 0;
}
