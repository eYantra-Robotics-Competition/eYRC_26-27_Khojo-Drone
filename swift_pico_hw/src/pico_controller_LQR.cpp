/*This cpp file runs a ROS 2-node of name pico_control which holds the position of Swift Pico Drone at the given setpoint.
This node publishes and subsribes the following topics:

		PUBLICATIONS			SUBSCRIPTIONS
		/drone/rc_command		/whycode_node/markers
		/pos_error
		/controller_heartbeat

		SERVICE CLIENTS
		/drone/cmd/arming		(rc_msgs/srv/CommandBool, served by crsf_ros)

Rather than using different variables, use arrays. eg : setpoint[3] = {1,2,3}, where index corresponds to x,y,z ...rather than defining x_setpoint = 1, y_setpoint = 2
CODE MODULARITY AND TECHNIQUES MENTIONED LIKE THIS WILL HELP YOU GAINING MORE MARKS WHILE CODE EVALUATION.*/

// Include Necessary Libraries for LQR
//////////////////////////////////////////////




//////////////////////////////////////////////
#include <chrono>
#include <thread>
#include <functional>
#include <memory>
#include <atomic>
#include <csignal>
#include <cmath>
#include <algorithm>

#include <Eigen/Dense>

#include "whycode_interfaces/msg/marker_array.hpp"
#include "rc_msgs/msg/rc_message.hpp"
#include "rc_msgs/srv/command_bool.hpp"
#include "error_msg/msg/error.hpp"
#include "std_msgs/msg/header.hpp"
#include "rclcpp/rclcpp.hpp"

using std::placeholders::_1;
using namespace std::chrono_literals;

// Set when Ctrl+C is pressed. The controller then disarms the drone before it exits.
std::atomic<bool> g_stop_requested{false};
void handle_sigint(int) { g_stop_requested = true; }

const int MIN_ROLL = 1000;
const int BASE_ROLL = 1500;
const int MAX_ROLL = 2000;
const int SUM_ERROR_ROLL_LIMIT = 5000;

const int MIN_PITCH = 1000;
const int BASE_PITCH = 1500;
const int MAX_PITCH = 2000;
const int SUM_ERROR_PITCH_LIMIT = 5000;

const int MIN_THROTTLE = 1250;
const int BASE_THROTTLE = 1500;
const int MAX_THROTTLE = 2000;
const int SUM_ERROR_THROTTLE_LIMIT = 5000;


class Swift_Pico : public rclcpp::Node
{
    public:
        Swift_Pico() : Node("pico_controller") //initializing ros node with name pico_controller
        {
            m = 0.052;  // Quadcopter mass (kg), Swift Pico = 52 g
            g = 9.81;   // Gravity (m/s^2)





            /* Desired state [x, y, z, x_dot, y_dot, z_dot]
            In WhyCode coordinates: metres and metres/second from the camera. Z is the distance from the camera down to the marker.*/
            desired_state << 0.0, 0.0, 2.1, 0.0, 0.0, 0.0;   // Target state vector



            // Current state [x ,y ,z ,x_dot ,y_dot ,z_dot]
            current_state << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;










            /*////////////////////////////////////////////////////////////////////////////////////////////
            Derive the system dynamics matrices A and B
            Define the A matrix and B matrix for the state-space representation of the quadcopter*/



            A =  // Define the A matrix (6 x 6)



            B =  // Define the B matrix (6 x 3)



            /*///////////////////////////////////////////////////////////////////////////////////////////////////
            Understand the the state vector and input vector
            State vector: [x, y, z, x_dot, y_dot, z_dot] (Q matrix corresponds to these states)
            Input vector: [roll, pitch, throttle]  (R matrix corresponds to these inputs)

            Define the Q and R matrices for the LQR controller
            Q matrix penalizes deviations from the desired state
            R matrix penalizes control effort


            The Q and R matrices for LQR are defined to balance state error and control effort
            These Matrices are Diagonal Matrices
            You need to tune the values in these matrices to get the desired performance*/


            Q =           // Define the Q matrix (6 x 6)

            R =           // Define the R matrix (3 x 3)




            /*///////////////////////////////////////////////////////////////////////////////////////////////////


            Compute the LQR gain matrix K (eg: solve the Riccati equation with Eigen, or compute K
            offline and hardcode it)

            K matrix Gain is computed using the LQR method using the A, B, Q, R matrices defined above*/

            //Compute LQR gains
            K =           // Calculate the LQR gain matrix K (3 x 6)





            //Declaring a cmd of message type rc_msgs/RCMessage and initializing values
            cmd.rc_roll = 1500;
            cmd.rc_pitch = 1500;
            cmd.rc_yaw = 1500;
            cmd.rc_throttle = 1400;













            /* Hint : Add variables for storing previous errors in each axis, like prev_error[3] = {0,0,0} where corresponds to [pitch, roll, throttle]
            Add variables for limiting the values like max_values[3] = {2000,2000,2000} corresponding to [roll, pitch, throttle]
                                                       min_values[3] = {1000,1000,1000} corresponding to [roll, pitch, throttle]
            You can change the upper limit and lower limit accordingly.
            ---------------------------------------------------------------------------------------------------------*/


            //------------------------Add other ROS 2 Publishers here-----------------------------------------------------


            /*This is the sample time in which you need to run the controller. Choose any time which you seem fit.*/

            sample_time = 33ms; //in milli-seconds



            // ===============================
            //  Publishers and Subscribers
            // ===============================
            //Publishing /drone/rc_command, /pos_error, /controller_heartbeat
            command_pub = this->create_publisher<rc_msgs::msg::RCMessage>("/drone/rc_command", 10);
            pos_error_pub = this->create_publisher<error_msg::msg::Error>("/pos_error", 10);
            // /controller_heartbeat is published ONCE, when the controller starts, and carries the
            // start time in its stamp. Your submission is timed from it.
            // Reliable and transient local (latched): the rosbag receives it even if it subscribes
            // a little after the controller starts.
            // DO NOT change this QoS, the topic name or the heartbeat code: a bag without a valid
            // heartbeat cannot be graded.
            heartbeat_pub = this->create_publisher<std_msgs::msg::Header>(
                "/controller_heartbeat", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());

            //Client for the arming service of crsf_ros
            arming_client = this->create_client<rc_msgs::srv::CommandBool>("/drone/cmd/arming");


            //Subscribing to /whycode_node/markers
            whycode_sub = this->create_subscription<whycode_interfaces::msg::MarkerArray>("/whycode_node/markers", 1, std::bind(&Swift_Pico::whycode_callback, this, _1));

            // Publish the heartbeat once, stamped with the time the controller started. Do not change it.
            publish_heartbeat();

            std::this_thread::sleep_for(500ms); // short pause before arming
            //Arming the drone
            arm();


            //Creating a timer to run the controller function periodically, refer ROS 2 tutorials on how to create a publisher subscriber(C++)




        }

    private:

        //declare all the variables, arrays, strcuts etc. here
        double m;
        double g;
        Eigen::Matrix<double, 6, 1> desired_state;
        Eigen::Matrix<double, 6, 1> current_state;
        Eigen::Matrix<double, 6, 6> A;
        Eigen::Matrix<double, 6, 3> B;
        Eigen::Matrix<double, 6, 6> Q;
        Eigen::Matrix<double, 3, 3> R;
        Eigen::Matrix<double, 3, 6> K;
        rc_msgs::msg::RCMessage cmd;
        std::chrono::milliseconds sample_time;

        //declare the publishers and subscribers here
        rclcpp::Publisher<rc_msgs::msg::RCMessage>::SharedPtr command_pub;
        rclcpp::Publisher<error_msg::msg::Error>::SharedPtr pos_error_pub;
        rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr heartbeat_pub;

        rclcpp::Subscription<whycode_interfaces::msg::MarkerArray>::SharedPtr whycode_sub;
        rclcpp::Client<rc_msgs::srv::CommandBool>::SharedPtr arming_client;

        //define functions and callbacks here

        // Called once in the constructor. Do not call it again or on a timer: the grader takes this stamp as your start time.
        void publish_heartbeat()
        {
            auto hb = std_msgs::msg::Header();
            hb.stamp = this->get_clock()->now(); // controller start time
            hb.frame_id = "pico_controller_active";
            heartbeat_pub->publish(hb);
        }

        // Arming and disarming go through the /drone/cmd/arming service of crsf_ros.
        // Do not arm by writing aux channels on /drone/rc_command: crsf_ros ignores them.
        void set_arming(bool value)
        {
            while (!arming_client->wait_for_service(1s))
            {
                if (g_stop_requested) { return; } // Ctrl+C pressed while waiting
                RCLCPP_INFO(this->get_logger(), "Arming service /drone/cmd/arming not available (is crsf_ros running?), waiting...");
            }
            auto request = std::make_shared<rc_msgs::srv::CommandBool::Request>();
            request->value = value;
            auto result = arming_client->async_send_request(request);
            if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), result) ==
                rclcpp::FutureReturnCode::SUCCESS)
            {
                RCLCPP_INFO(this->get_logger(), "%s", result.get()->data.c_str());
            }
        }

        void disarm()
        {
            set_arming(false);
        }

        void arm()
        {
            disarm(); // start from a known, safe state
            set_arming(true);
        }


        // Whycode callback function
        // The function gets executed each time when /whycode_node publishes /whycode_node/markers
        void whycode_callback(const whycode_interfaces::msg::MarkerArray & msg)
        {
            current_state(0) = msg.markers[0].position.position.x;  // x position
            /*--------------------Set the remaining co-ordinates of the drone from msg----------------------------------------------

            Calculate velocities (x_dot, y_dot, z_dot) from the position data
            Hint : You can use the previous position and current position to calculate velocity
            Velocity = (Current Position - Previous Position) / Sample Time


            After the calculation of the velocities update them into the current_state variable accordingly
            current_state(3) = x_dot
            current_state(4) = y_dot
            current_state(5) = z_dot


            ---------------------------------------------------------------------------------------------------------------*/


            // Hint : You can define a function for filtering the whycode data if you feel the need for it
        }


        // This function maps angles to the RC controlller stick range
        double linear_map(double x)
        {
            double y = ((1000 / M_PI) * x) + 1500;
            return y;
        }


        // This function maps the thrust force to the RC controller stick range
        int force_to_throttle_linear(double thrust_force)
        {
            double hover_thrust = m * g;
            double total_thrust = hover_thrust + thrust_force;
            double max_thrust = 2.0 * hover_thrust;
            double slope = (MAX_THROTTLE - BASE_THROTTLE) / (max_thrust - hover_thrust);
            double throttle = BASE_THROTTLE + slope * (total_thrust - hover_thrust);
            return static_cast<int>(std::clamp(throttle, static_cast<double>(MIN_THROTTLE), static_cast<double>(MAX_THROTTLE)));
        }






        void controller()
        {
            // ===============================
            // 1. Compute State Error
            // ===============================

            Eigen::Matrix<double, 6, 1> error = current_state - desired_state;







            // ===============================
            // 2. Compute Control Input
            // ===============================

            // The U matrix is the control input matrix for the LQR controller
            // It is computed as the product of the state error and the LQR gain matrix K (u = -K * error)

            Eigen::Matrix<double, 3, 1> u =               // Control input from LQR  (Explore How the Matrix Multiplication is done in Eigen)













            // The Clampped values of roll, pitch and throttle are then mapped to the RC controller stick range using the linear_map and force_to_throttle_linear functions defined above
            double roll  = std::clamp(-u(0), -M_PI / 12, M_PI / 12);
            double pitch = std::clamp(u(1), -M_PI / 12, M_PI / 12);


            cmd.rc_roll = static_cast<int>(linear_map(roll));
            cmd.rc_pitch = static_cast<int>(linear_map(pitch));
            cmd.rc_throttle = force_to_throttle_linear(-u(2));





            // ===============================
            // Publish LQR error
            // ===============================

            // Publish LQR error
            auto pos_error = error_msg::msg::Error();
            pos_error.pitch_error = error(0);

            //------------------------------------------------------------------------------------------------------------------------
            // fill in the remaining error values for roll and throttle







            //------------------------------------------------------------------------------------------------------------------------
            command_pub->publish(cmd);
            //calculate throttle error, pitch error and roll error, then publish it accordingly
            pos_error_pub->publish(pos_error);
        }
};

// SAFETY: disarm the drone when the controller exits (Ctrl+C or a crash). crsf_ros keeps
// sending the last command, so never exit with the drone armed. Uses its own small node, so
// it also works if the controller crashed while starting up. Gives up after a few seconds
// instead of waiting forever if crsf_ros is not running. Do not remove it.
void disarm_on_exit()
{
    auto node = rclcpp::Node::make_shared("pico_controller_disarm");
    auto client = node->create_client<rc_msgs::srv::CommandBool>("/drone/cmd/arming");
    if (!client->wait_for_service(2s))
    {
        RCLCPP_ERROR(node->get_logger(), "Could not reach /drone/cmd/arming. If the drone is armed, disarm it by hand NOW.");
        return;
    }
    auto request = std::make_shared<rc_msgs::srv::CommandBool::Request>();
    request->value = false;
    auto result = client->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node, result, 2s) == rclcpp::FutureReturnCode::SUCCESS)
    {
        RCLCPP_INFO(node->get_logger(), "%s", result.get()->data.c_str());
    }
    else
    {
        RCLCPP_ERROR(node->get_logger(), "Disarm request timed out. If the drone is armed, disarm it by hand NOW.");
    }
}

int main(int argc, char * argv[])
{
    // Ctrl+C only sets g_stop_requested instead of shutting ROS down straight away,
    // so the drone can still be disarmed before the controller exits.
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT, handle_sigint);

    try
    {
        auto swift_pico = std::make_shared<Swift_Pico>();
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(swift_pico);
        while (rclcpp::ok() && !g_stop_requested)
        {
            executor.spin_once(100ms);
        }
        RCLCPP_INFO(swift_pico->get_logger(), "Ctrl+C, shutting down.");
    }
    catch (const std::exception & e)
    {
        RCLCPP_ERROR(rclcpp::get_logger("pico_controller"), "Controller crashed: %s", e.what());
    }

    // SAFETY: runs on Ctrl+C and also if your code crashes. Do not remove it.
    disarm_on_exit();

    rclcpp::shutdown();
    return 0;
}
