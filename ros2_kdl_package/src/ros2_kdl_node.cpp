// Copyright  (C)  2007  Francois Cauwe <francois at cauwe dot org>
 
// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Lesser General Public
// License as published by the Free Software Foundation; either
// version 2.1 of the License, or (at your option) any later version.
 
#include <stdio.h>
#include <iostream>
#include <chrono>
#include <cstdlib>
#include <memory>

#include "std_msgs/msg/float64_multi_array.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/wait_for_message.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "ros2_kdl_package/action/execute_trajectory.hpp"

#include "kdl_robot.h"
#include "kdl_control.h"
#include "kdl_planner.h"
#include "kdl_parser/kdl_parser.hpp"
 
using namespace KDL;
using FloatArray = std_msgs::msg::Float64MultiArray;
using namespace std::chrono_literals;

using ExecuteTrajectory = ros2_kdl_package::action::ExecuteTrajectory;
using GoalHandleExecuteTrajectory = rclcpp_action::ServerGoalHandle<ExecuteTrajectory>;

class Iiwa_pub_sub : public rclcpp::Node
{
    public:
        Iiwa_pub_sub()
        : Node("ros2_kdl_node"), 
        node_handle_(std::shared_ptr<Iiwa_pub_sub>(this))
        {
            // declare cmd_interface parameter (position, velocity)
            declare_parameter("cmd_interface", "position"); // default to "position"
            get_parameter("cmd_interface", cmd_interface_);
            RCLCPP_INFO(get_logger(),"Current cmd interface is: '%s'", cmd_interface_.c_str());

            if (!(cmd_interface_ == "position" || cmd_interface_ == "velocity" || cmd_interface_ == "effort" ))
            {
                RCLCPP_ERROR(get_logger(),"Selected cmd interface is not valid! Use 'position', 'velocity' or 'effort' instead..."); return;
            }

            // declare traj_type parameter (linear, circular)
            declare_parameter("traj_type", "linear");
            get_parameter("traj_type", traj_type_);
            RCLCPP_INFO(get_logger(),"Current trajectory type is: '%s'", traj_type_.c_str());
            if (!(traj_type_ == "linear" || traj_type_ == "circular"))
            {
                RCLCPP_INFO(get_logger(),"Selected traj type is not valid!"); return;
            }

            // declare s_type parameter (trapezoidal, cubic)
            declare_parameter("s_type", "trapezoidal");
            get_parameter("s_type", s_type_);
            RCLCPP_INFO(get_logger(),"Current s type is: '%s'", s_type_.c_str());
            if (!(s_type_ == "trapezoidal" || s_type_ == "cubic"))
            {
                RCLCPP_INFO(get_logger(),"Selected s type is not valid!"); return;
            }

            declare_parameter("ctrl", "velocity_ctrl"); // Valore default
            get_parameter("ctrl", ctrl_type_);
            RCLCPP_INFO(get_logger(),"Selected controller is: '%s'", ctrl_type_.c_str());

            declare_parameter("lambda", 50.0);
            get_parameter("lambda", lambda_);

            declare_parameter("traj_duration", 1.5);
            get_parameter("traj_duration", traj_duration_);
        
            declare_parameter("acc_duration", 0.5);
            get_parameter("acc_duration", acc_duration_);

            declare_parameter("total_time", 1.5);
            get_parameter("total_time", total_time_);
        
            declare_parameter("trajectory_len", 150);
            get_parameter("trajectory_len", trajectory_len_);
            
            declare_parameter("Kp", 5);
            get_parameter("Kp", Kp_);

            declare_parameter("Kp_vision", 1.0);
            get_parameter("Kp_vision", Kp_vision_);

            RCLCPP_INFO(get_logger(), "Kp_vision: %f", Kp_vision_);
            RCLCPP_INFO(get_logger(), "Loaded param 'traj_duration': %f", traj_duration_);
            RCLCPP_INFO(get_logger(), "Loaded param 'acc_duration': %f", acc_duration_);
            RCLCPP_INFO(get_logger(), "Loaded param 'total_time': %f", total_time_);
            RCLCPP_INFO(get_logger(), "Loaded param 'trajectory_len': %d", trajectory_len_);
            RCLCPP_INFO(get_logger(), "Loaded param 'Kp': %d", Kp_);
            
            iteration_ = 0; t_ = 0;
            joint_state_available_ = false; 

            // retrieve robot_description param
            auto parameters_client = std::make_shared<rclcpp::SyncParametersClient>(node_handle_, "robot_state_publisher");
            while (!parameters_client->wait_for_service(1s)) {
                if (!rclcpp::ok()) {
                    RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the service. Exiting.");
                    rclcpp::shutdown();
                }
                RCLCPP_INFO(this->get_logger(), "service not available, waiting again...");
            }
            auto parameter = parameters_client->get_parameters({"robot_description"});

            // create KDLrobot structure
            KDL::Tree robot_tree;
            if (!kdl_parser::treeFromString(parameter[0].value_to_string(), robot_tree)){
                std::cout << "Failed to retrieve robot_description param!";
            }
            robot_ = std::make_shared<KDLRobot>(robot_tree);
            
            controller_ptr_ = std::make_shared<KDLController>(*robot_);
            
            // Create joint array
            unsigned int nj = robot_->getNrJnts();
            KDL::JntArray q_min(nj), q_max(nj);
            q_min.data << -2.96,-2.09,-2.96,-2.09,-2.96,-2.09,-2.96; //-2*M_PI,-2*M_PI; // TODO: read from urdf file
            q_max.data <<  2.96,2.09,2.96,2.09,2.96,2.09,2.96; //2*M_PI, 2*M_PI; // TODO: read from urdf file          
            robot_->setJntLimits(q_min,q_max);            
            joint_positions_.resize(nj); 
            joint_velocities_.resize(nj); 
            joint_positions_cmd_.resize(nj); 
            joint_velocities_cmd_.resize(nj); 
            joint_efforts_cmd_.resize(nj); joint_efforts_cmd_.data.setZero();

            // Subscriber to jnt states
            jointSubscriber_ = this->create_subscription<sensor_msgs::msg::JointState>(
                "/joint_states", 10, std::bind(&Iiwa_pub_sub::joint_state_subscriber, this, std::placeholders::_1));

            // Wait for the joint_state topic
            while(!joint_state_available_){
                rclcpp::spin_some(node_handle_);
            }

            // Update KDLrobot object
            robot_->update(toStdVector(joint_positions_.data),toStdVector(joint_velocities_.data));

            KDL::Frame f_T_ee;

            if (ctrl_type_ == "vision") { 

                KDL::Vector p_cam(0.0, 0.0, 0.2);
                KDL::Rotation R_cam = KDL::Rotation::RPY(0.0, 0.0, -1.57);
                f_T_ee = KDL::Frame(R_cam, p_cam);

            }
            else{

                f_T_ee = KDL::Frame::Identity();

            }

            robot_->addEE(f_T_ee);
            robot_->update(toStdVector(joint_positions_.data),toStdVector(joint_velocities_.data));

            // Compute EE frame
            init_cart_pose_ = robot_->getEEFrame();
            // std::cout << "The initial EE pose is: " << std::endl;  
            // std::cout << init_cart_pose_ <<std::endl;

           if(cmd_interface_ == "position"){
                cmdPublisher_ = this->create_publisher<FloatArray>("/iiwa_arm_controller/commands", 10);
            }
            else if(cmd_interface_ == "velocity"){
                cmdPublisher_ = this->create_publisher<FloatArray>("/velocity_controller/commands", 10);
            }
            else if(cmd_interface_ == "effort"){
                cmdPublisher_ = this->create_publisher<FloatArray>("/effort_controller/commands", 10);
            }

            if (ctrl_type_ == "vision") { 
                arucoSub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
                    "/aruco_single/pose", 10,
                    std::bind(&Iiwa_pub_sub::aruco_pose_callback, this, std::placeholders::_1));
                RCLCPP_INFO(get_logger(), "Vision mode: listening on /aruco_single/pose");
            }

            using namespace std::placeholders;
            this->action_server_ = rclcpp_action::create_server<ExecuteTrajectory>(
                this,
                "execute_trajectory", 
                std::bind(&Iiwa_pub_sub::handle_goal, this, _1, _2),
                std::bind(&Iiwa_pub_sub::handle_cancel, this, _1),
                std::bind(&Iiwa_pub_sub::handle_accepted, this, _1));
            
            RCLCPP_INFO(get_logger(), "Action server 'execute_trajectory' ready.");

            if (ctrl_type_ == "vision") {
               
                int loop_rate = static_cast<int>(trajectory_len_ / total_time_);
                double dt_ms = (1.0 / loop_rate) * 1000.0;

                timer_ = this->create_wall_timer(
                    std::chrono::milliseconds(static_cast<int>(dt_ms)),
                    std::bind(&Iiwa_pub_sub::cmd_publisher, this));
                RCLCPP_INFO(get_logger(), "Vision mode: control timer start.");
            }

        }

    private:

        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr arucoSub_;
        geometry_msgs::msg::Pose aruco_pose_;
        bool aruco_pose_available_ = false;
        double Kp_vision_;

        rclcpp_action::GoalResponse handle_goal(
            const rclcpp_action::GoalUUID & uuid,
            std::shared_ptr<const ExecuteTrajectory::Goal> goal)
        {
            RCLCPP_INFO(this->get_logger(), "Received new goal for the trajectory!");
            (void)uuid;
            
            if(current_goal_handle_ && current_goal_handle_->is_active())
            {
                RCLCPP_WARN(get_logger(), "Another goal is already active.");
                return rclcpp_action::GoalResponse::REJECT;
            }

            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        }

        rclcpp_action::CancelResponse handle_cancel(
            const std::shared_ptr<GoalHandleExecuteTrajectory> goal_handle)
        {
            RCLCPP_INFO(this->get_logger(), "Cancellation request received");
            (void)goal_handle;
            if (timer_) {
                timer_->cancel();
            }
            return rclcpp_action::CancelResponse::ACCEPT;
        }

        void handle_accepted(
            const std::shared_ptr<GoalHandleExecuteTrajectory> goal_handle)
        {
            if (ctrl_type_ == "vision") {
                RCLCPP_WARN(get_logger(), "The node is in 'vision' mode. Ignored the goal of the trajectory.");
                auto result = std::make_shared<ExecuteTrajectory::Result>();
                result->success = false;
                goal_handle->abort(result);
                return;
            }

            this->current_goal_handle_ = goal_handle;
            this->current_goal_ = goal_handle->get_goal();

            t_ = 0.0;
            iteration_ = 0;
            
            robot_->update(toStdVector(joint_positions_.data),toStdVector(joint_velocities_.data));
            KDL::Frame f_start = robot_->getEEFrame();
            Eigen::Vector3d init_position(f_start.p.data);

            Eigen::Vector3d end_position;
            end_position << current_goal_->target_position.x,
                            current_goal_->target_position.y,
                            current_goal_->target_position.z;
            
            RCLCPP_INFO(get_logger(), "Start trajectory from [%f, %f, %f] to [%f, %f, %f]",
                        init_position[0], init_position[1], init_position[2],
                        end_position[0], end_position[1], end_position[2]);

            planner_ = KDLPlanner(traj_duration_, acc_duration_, init_position, end_position);
            
            int loop_rate = static_cast<int>(trajectory_len_ / total_time_);
            double dt_ms = (1.0 / loop_rate) * 1000.0;

            timer_ = this->create_wall_timer(
                std::chrono::milliseconds(static_cast<int>(dt_ms)),
                std::bind(&Iiwa_pub_sub::cmd_publisher, this));
        }

        void aruco_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {
            aruco_pose_ = msg->pose;
            aruco_pose_available_ = true;
        }

        void cmd_publisher(){

            if (ctrl_type_ == "vision")
            {
                if (!aruco_pose_available_) {
                    RCLCPP_WARN_ONCE(get_logger(), "Vision control active, waiting for marker ArUco...");
                    std::fill(desired_commands_.begin(), desired_commands_.end(), 0.0);
                } else {
                    RCLCPP_INFO_ONCE(get_logger(), "Marker ArUco detected, start visual servoing.");
                    Eigen::Vector3d cPo_;
                    cPo_ << aruco_pose_.position.x, aruco_pose_.position.y, aruco_pose_.position.z;

                    joint_velocities_cmd_.data = controller_ptr_->vision_ctrl(
                        cPo_,
                        joint_positions_.data,
                        Kp_vision_
                    );
                    
                    for (long int i = 0; i < joint_velocities_.data.size(); ++i) {
                        desired_commands_[i] = joint_velocities_cmd_(i);
                    }
                }
               
                std_msgs::msg::Float64MultiArray cmd_msg;
                cmd_msg.data = desired_commands_;
                cmdPublisher_->publish(cmd_msg);
                robot_->update(toStdVector(joint_positions_.data),toStdVector(joint_velocities_.data));
                return; 
            }

            if (!current_goal_handle_ || !current_goal_handle_->is_active()) {
              RCLCPP_WARN(get_logger(), "Goal cancelled or not active.");
              if(timer_) timer_->cancel();
              return;
            }

            if (current_goal_handle_->is_canceling()) {
              auto result = std::make_shared<ExecuteTrajectory::Result>();
              result->success = false;
              current_goal_handle_->canceled(result);
              RCLCPP_INFO(get_logger(), "Goal cancelled.");
              if(timer_) timer_->cancel();
              return;
            }

            iteration_ = iteration_ + 1;

            int loop_rate = static_cast<int>(trajectory_len_ / total_time_);
            double dt = 1.0 / loop_rate;
            t_+=dt;

            auto feedback = std::make_shared<ExecuteTrajectory::Feedback>();

            if (t_ < total_time_){

                // Set endpoint twist
                // double t = iteration_;
                // joint_velocities_.data[2] = 2 * 0.3 * cos(2 * M_PI * t / trajectory_len);
                // joint_velocities_.data[3] = -0.3 * sin(2 * M_PI * t / trajectory_len);

                // Integrate joint velocities
                // joint_positions_.data += joint_velocities_.data * dt;

                // Retrieve the trajectory point based on the trajectory type
                if(traj_type_ == "linear"){
                    if(s_type_ == "trapezoidal")
                    {
                        p_ = planner_.linear_traj_trapezoidal(t_);
                    }else if(s_type_ == "cubic")
                    {
                        p_ = planner_.linear_traj_cubic(t_);
                    }
                } 
                else if(traj_type_ == "circular")
                {
                    if(s_type_ == "trapezoidal")
                    {
                        p_ = planner_.circular_traj_trapezoidal(t_);
                    }else if(s_type_ == "cubic")
                    {
                        p_ = planner_.circular_traj_cubic(t_);
                    }
                }

                // Compute EE frame
                KDL::Frame cartpos = robot_->getEEFrame();           

                // Compute desired Frame
                KDL::Frame desFrame; desFrame.M = cartpos.M; desFrame.p = toKDL(p_.pos); 

                // compute errors
                Eigen::Vector3d error = computeLinearError(p_.pos, Eigen::Vector3d(cartpos.p.data));
                Eigen::Vector3d o_error = computeOrientationError(toEigen(init_cart_pose_.M), toEigen(cartpos.M));
                //std::cout << "The error norm is : " << error.norm() << std::endl;

                feedback->position_error_norm = error.norm();
                current_goal_handle_->publish_feedback(feedback);

                if(cmd_interface_ == "position"){
                    // Next Frame
                    KDL::Frame nextFrame; nextFrame.M = cartpos.M; nextFrame.p = cartpos.p + (toKDL(p_.vel) + toKDL(Kp_*error))*dt; 

                    // Compute IK
                    joint_positions_cmd_ = joint_positions_;
                    robot_->getInverseKinematics(nextFrame, joint_positions_cmd_);
                }
                else if(cmd_interface_ == "velocity"){
                    // Compute differential IK
                    Eigen::VectorXd cartvel(6); 
                    cartvel.head(3) = p_.vel + Kp_*error;
                    cartvel.tail(3) = o_error; 

                    if (ctrl_type_ == "velocity_ctrl_null")
                    {
                        joint_velocities_cmd_.data = controller_ptr_->velocity_ctrl_null(cartvel, lambda_);
                    }
                    else 
                    {
                        joint_velocities_cmd_.data = pseudoinverse(robot_->getEEJacobian().data) * cartvel;
                    }
                }
                else if(cmd_interface_ == "effort"){
                    joint_efforts_cmd_.data[0] = 0.1*std::sin(2*M_PI*t_/total_time_);
                }

                // Update KDLrobot structure
                robot_->update(toStdVector(joint_positions_.data),toStdVector(joint_velocities_.data));

                if(cmd_interface_ == "position"){
                    // Set joint position commands
                    for (long int i = 0; i < joint_positions_.data.size(); ++i) {
                        desired_commands_[i] = joint_positions_cmd_(i);
                    }
                }
                else if(cmd_interface_ == "velocity"){
                    // Set joint velocity commands
                    for (long int i = 0; i < joint_velocities_.data.size(); ++i) {
                        desired_commands_[i] = joint_velocities_cmd_(i);
                    }
                }
                else if(cmd_interface_ == "effort"){
                    // Set joint effort commands
                    for (long int i = 0; i < joint_efforts_cmd_.data.size(); ++i) {
                        desired_commands_[i] = joint_efforts_cmd_(i);
                    }
                } 

                // Create msg and publish
                std_msgs::msg::Float64MultiArray cmd_msg;
                cmd_msg.data = desired_commands_;
                cmdPublisher_->publish(cmd_msg);

                // std::cout << "/////////////////////////////////////////////////" <<std::endl <<std::endl;
                // std::cout << "EE pose is: " << robot_->getEEFrame() <<std::endl;  
                // std::cout << "Jacobian: " << robot_->getEEJacobian().data <<std::endl;
                // std::cout << "joint_positions_: " << joint_positions_.data <<std::endl;
                // std::cout << "joint_velocities_: " << joint_velocities_.data <<std::endl;
                // std::cout << "iteration_: " << iteration_ <<std::endl <<std::endl;
                // std::cout << "/////////////////////////////////////////////////" <<std::endl <<std::endl;
            }
            else{
                RCLCPP_INFO_ONCE(this->get_logger(), "Trajectory executed successfully ...");
                
                // Ferma il timer
                if(timer_) timer_->cancel();

                // Send joint velocity commands
                if(cmd_interface_ == "position"){
                    // Set joint position commands
                    for (long int i = 0; i < joint_positions_.data.size(); ++i) {
                        desired_commands_[i] = joint_positions_cmd_(i);
                    }
                }
                else if(cmd_interface_ == "velocity"){
                    // Set joint velocity commands
                    for (long int i = 0; i < joint_velocities_.data.size(); ++i) {
                        desired_commands_[i] = 0.0;
                    }
                }
                else if(cmd_interface_ == "effort"){
                    // Set joint effort commands
                    for (long int i = 0; i < joint_efforts_cmd_.data.size(); ++i) {
                        desired_commands_[i] = joint_efforts_cmd_(i);
                    }
                }
                
                // Create msg and publish
                std_msgs::msg::Float64MultiArray cmd_msg;
                cmd_msg.data = desired_commands_;
                cmdPublisher_->publish(cmd_msg);

                auto result = std::make_shared<ExecuteTrajectory::Result>();
                result->success = true;
                current_goal_handle_->succeed(result);
            }
        }

        void joint_state_subscriber(const sensor_msgs::msg::JointState& sensor_msg){

            // for (size_t i = 0; i < sensor_msg.effort.size(); ++i) {
            //     RCLCPP_INFO(this->get_logger(), "Positions %zu: %f", i, sensor_msg.position[i]);                
            // }
            // std::cout<<"\n";
            // for (size_t i = 0; i < sensor_msg.effort.size(); ++i) {
            //     RCLCPP_INFO(this->get_logger(), "Velocities %zu: %f", i, sensor_msg.velocity[i]);
            // }
            // std::cout<<"\n";
            // for (size_t i = 0; i < sensor_msg.effort.size(); ++i) {
            //     RCLCPP_INFO(this->get_logger(), "Efforts %zu: %f", i, sensor_msg.effort[i]);
            // }

            joint_state_available_ = true;
            for (unsigned int i  = 0; i < sensor_msg.position.size(); i++){
                joint_positions_.data[i] = sensor_msg.position[i];
                joint_velocities_.data[i] = sensor_msg.velocity[i];
            }
        }

        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointSubscriber_;
        rclcpp::Publisher<FloatArray>::SharedPtr cmdPublisher_;
        rclcpp::TimerBase::SharedPtr timer_; 
        rclcpp::TimerBase::SharedPtr subTimer_;
        rclcpp::Node::SharedPtr node_handle_;

        std::vector<double> desired_commands_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        KDL::JntArray joint_positions_;
        KDL::JntArray joint_velocities_;

        KDL::JntArray joint_positions_cmd_;
        KDL::JntArray joint_velocities_cmd_;
        KDL::JntArray joint_efforts_cmd_;

        std::shared_ptr<KDLRobot> robot_;
        KDLPlanner planner_;

        trajectory_point p_;

        int iteration_;
        bool joint_state_available_;
        double t_;
        std::string cmd_interface_;
        std::string traj_type_;
        std::string s_type_;

        KDL::Frame init_cart_pose_;

        double traj_duration_, acc_duration_, total_time_;
        int trajectory_len_, Kp_;
        std::vector<double> end_position_components_;

        std::shared_ptr<KDLController> controller_ptr_;
        std::string ctrl_type_;
        double lambda_;

        rclcpp_action::Server<ExecuteTrajectory>::SharedPtr action_server_;
        std::shared_ptr<GoalHandleExecuteTrajectory> current_goal_handle_;
        std::shared_ptr<const ExecuteTrajectory::Goal> current_goal_;
};

 
int main( int argc, char** argv )
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Iiwa_pub_sub>());
    rclcpp::shutdown();
    return 1;
}