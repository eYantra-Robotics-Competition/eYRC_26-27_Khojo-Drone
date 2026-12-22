/*This cpp file runs a ROS 2-node of name pico_control which holds the position of Swift Pico Drone at the given setpoint.
This node publishes and subsribes the following topics:

		PUBLICATIONS			SUBSCRIPTIONS
		/drone/rc_command		/whycode_node/markers
		/pos_error			    /throttle_pid
		/controller_heartbeat	/pitch_pid
		            			/roll_pid

		SERVICE CLIENTS
		/drone/cmd/arming		(rc_msgs/srv/CommandBool, served by crsf_ros)

Rather than using different variables, use list. eg : self.setpoint = [1,2,3], where index corresponds to x,y,z ...rather than defining self.x_setpoint = 1, self.y_setpoint = 2
CODE MODULARITY AND TECHNIQUES MENTIONED LIKE THIS WILL HELP YOU GAINING MORE MARKS WHILE CODE EVALUATION.*/

// importing the required libraries
#include <chrono>
#include <thread>
#include <functional>
#include <memory>
#include <atomic>
#include <csignal>

#include "whycode_interfaces/msg/marker_array.hpp"
#include "rc_msgs/msg/rc_message.hpp"
#include "rc_msgs/srv/command_bool.hpp"
#include "controller_msg/msg/pid_tune.hpp"
#include "error_msg/msg/error.hpp"
#include "std_msgs/msg/header.hpp"
#include "rclcpp/rclcpp.hpp"

using std::placeholders::_1;
using namespace std::chrono_literals;

// Set when Ctrl+C is pressed. The controller then disarms the drone before it exits.
std::atomic<bool> g_stop_requested{false};
void handle_sigint(int) { g_stop_requested = true; }

struct ERROR
{
    float roll_error;
    float pitch_error;
    float throttle_error;
    float yaw_error;

};


class Swift_Pico : public rclcpp::Node
{
    public:
        Swift_Pico() : Node("pico_controller") //initializing ros node with name pico_controller
        {
            /* This corresponds to your current position of drone. This value must be updated each time in your whycode callback
		     [x,y,z]*/
            drone_position[0] = 0.0;
            drone_position[1] = 0.0;
            drone_position[2] = 0.0;

            /* [x_setpoint, y_setpoint, z_setpoint]
            In WhyCode coordinates, in metres from the camera. Z is the distance from the camera down to the marker.*/
            setpoint[0] = 0.0;
            setpoint[1] = 0.0;
            setpoint[2] = 2.1;

            //Declaring a cmd of message type rc_msgs/RCMessage and initializing values
            cmd.rc_roll = 1500;
            cmd.rc_pitch = 1500;
            cmd.rc_yaw = 1500;
            cmd.rc_throttle = 1500;

            /*initial setting of Kp, Kd and ki for [roll, pitch, throttle]. eg: self.Kp[2] corresponds to Kp value in throttle axis
		    after tuning and computing corresponding PID parameters, change the parameters*/

            //proportional
            Kp[0] = 0;
            Kp[1] = 0;
            Kp[2] = 0;

            //integral
            Ki[0] = 0;
            Ki[1] = 0;
            Ki[2] = 0;

            //derivative
            Kd[0] = 0;
            Kd[1] = 0;
            Kd[2] = 0;
            /*-----------------------Add other required variables for pid here ----------------------------------------------*/









            /* Hint : Add variables for storing previous errors in each axis, like prev_error = [0,0,0] where corresponds to [pitch, roll, throttle]. 
            Add variables for limiting the values like max_values = [2000,2000,2000] corresponding to [roll, pitch, throttle]
            										   min_values = [1000,1000,1000] corresponding to [roll, pitch, throttle]
            Add variables for publishing error.
            You can change the upper limit and lower limit accordingly. 
            ---------------------------------------------------------------------------------------------------------*/

            /*This is the sample time in which you need to run pid. Choose any time which you seem fit.*/
        
            sample_time = 33ms; //in milli-seconds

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


            //Add othher ROS 2 Publishers here

            //Subscribing to /whycode_node/markers, /throttle_pid, /pitch_pid, roll_pid
            whycode_sub = this->create_subscription<whycode_interfaces::msg::MarkerArray>("/whycode_node/markers", 1, std::bind(&Swift_Pico::whycode_callback, this, _1));
            throttle_pid_sub = this->create_subscription<controller_msg::msg::PIDTune>("/throttle_pid", 1, std::bind(&Swift_Pico::altitude_set_pid, this, _1));

            //------------------------Add other ROS 2 Subscribers here-----------------------------------------------------


            // Publish the heartbeat once, stamped with the time the controller started. Do not change it.
            publish_heartbeat();

            std::this_thread::sleep_for(500ms); // short pause before arming
            //Arming the drone
            arm();

            //Creating a timer to run the pid function periodically, refer ROS 2 tutorials on how to create a publisher subscriber(C++)




        }

    private:

        //declare all the variables, arrays, strcuts etc. here
        float drone_position[3];
        float setpoint[3];
        rc_msgs::msg::RCMessage cmd;
        std::chrono::milliseconds sample_time;
        float Kp[3];
        float Ki[3];
        float Kd[3];

        //declare the publishers and subscribers here
        rclcpp::Publisher<rc_msgs::msg::RCMessage>::SharedPtr command_pub;
        rclcpp::Publisher<error_msg::msg::Error>::SharedPtr pos_error_pub;
        rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr heartbeat_pub;

        rclcpp::Subscription<whycode_interfaces::msg::MarkerArray>::SharedPtr whycode_sub;
        rclcpp::Subscription<controller_msg::msg::PIDTune>::SharedPtr throttle_pid_sub;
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

        void whycode_callback(const whycode_interfaces::msg::MarkerArray & msg)
        {
            drone_position[0] = msg.markers[0].position.position.x;
            /*--------------------Set the remaining co-ordinates of the drone from msg----------------------------------------------



	
		    ------------------------------------------------------------------------------------------------------------------------*/

        }

        //Callback function for /throttle_pid
	    //This function gets executed each time when /drone_pid_tuner publishes /throttle_pid
	
        void altitude_set_pid(const controller_msg::msg::PIDTune & alt)
        {
            Kp[2] = alt.kp * 0.03;  // This is just for an example. You can change the ratio/fraction value accordingly
		    Ki[2] = alt.ki * 0.008;
		    Kd[2] = alt.kd * 0.6;
        }


        //----------------------------Define callback function like altitide_set_pid to tune pitch, roll--------------

        //----------------------------------------------------------------------------------------------------------------------


        void pid()
        {
            auto error_pub = error_msg::msg::Error();
            /*-----------------------------Write the PID algorithm here--------------------------------------------------------------

            # Steps:
            # 	1. Compute error in each axis. eg: error[0] = self.drone_position[0] - self.setpoint[0] ,where error[0] corresponds to error in x...
            #	2. Compute the error (for proportional), change in error (for derivative) and sum of errors (for integral) in each axis. Refer "Understanding PID.pdf" to understand PID equation.
            #	3. Calculate the pid output required for each axis. For eg: calcuate self.out_roll, self.out_pitch, etc.
            #	4. Reduce or add this computed output value on the avg value ie 1500. For eg: self.cmd.rcRoll = 1500 + self.out_roll. LOOK OUT FOR SIGN (+ or -). EXPERIMENT AND FIND THE CORRECT SIGN
            #	5. Don't run the pid continously. Run the pid only at the a sample time. self.sampletime defined above is for this purpose. THIS IS VERY IMPORTANT.
            #	6. Limit the output value and the final command value between the maximum(2000) and minimum(1000)range before publishing. For eg : if self.cmd.rcPitch > self.max_values[1]:
            #																														self.cmd.rcPitch = self.max_values[1]
            #	7. Update previous errors.eg: self.prev_error[1] = error[1] where index 1 corresponds to that of pitch (eg)
            #	8. Add error_sum


















            #------------------------------------------------------------------------------------------------------------------------*/
            command_pub->publish(cmd);
            //calculate throttle error, pitch error and roll error, then publish it accordingly
            pos_error_pub->publish(error_pub);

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
