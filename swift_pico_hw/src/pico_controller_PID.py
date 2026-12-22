#!/usr/bin/env python3

'''
This python file runs a ROS 2-node of name pico_control which holds the position of Swift Pico Drone on the given drone.
This node publishes and subsribes the following topics:

		PUBLICATIONS			SUBSCRIPTIONS
		/drone/rc_command		/whycode_node/markers
		/pos_error				/throttle_pid
		/controller_heartbeat	/pitch_pid
								/roll_pid

		SERVICE CLIENTS
		/drone/cmd/arming		(rc_msgs/srv/CommandBool, served by crsf_ros)

Rather than using different variables, use list. eg : self.desired_state = [1,2,3], where index corresponds to x,y,z ...rather than defining self.x_desired_state = 1, self.y_desired_state = 2
CODE MODULARITY AND TECHNIQUES MENTIONED LIKE THIS WILL HELP YOU GAINING MORE MARKS WHILE CODE EVALUATION.
'''

# Importing the required libraries


from rc_msgs.msg import RCMessage
from rc_msgs.srv import CommandBool
from whycode_interfaces.msg import MarkerArray
from controller_msg.msg import PIDTune
from error_msg.msg import Error
from std_msgs.msg import Header
import time
import signal
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy


class Swift_Pico(Node):
	def __init__(self):
		super().__init__('pico_controller')  # initializing ros node with name pico_controller

		# This corresponds to your current position of drone. This value must be updated in your whycode callback
		# [x,y,z]
		self.current_state = [0.0, 0.0, 0.0]




		# This corresponds to the setpoint you want the drone to reach or hold
		# [x_desired_state, y_desired_state, z_desired_state]
		# In WhyCode coordinates, in metres from the camera. Z is the distance from the camera down to the marker.
		self.desired_state = [0.0, 0.0, 2.1]




		# Declaring a cmd of message type rc_msgs/RCMessage and initializing values
		self.cmd = RCMessage()
		self.cmd.rc_roll = 1500
		self.cmd.rc_pitch = 1500
		self.cmd.rc_yaw = 1500
		self.cmd.rc_throttle = 1500

		#initial setting of Kp, Kd and ki for [roll, pitch, throttle]. eg: self.Kp[2] corresponds to Kp value in throttle axis
		#after tuning and computing corresponding PID parameters, change the parameters

		self.Kp = [0, 0, 0]
		self.Ki = [0, 0, 0]
		self.Kd = [0, 0, 0]

		#-----------------------Add other required variables for pid here ----------------------------------------------









		# Hint : Add variables for storing previous errors in each axis, like self.prev_error = [0,0,0] where corresponds to [pitch, roll, throttle]		#		 Add variables for limiting the values like self.max_values = [2000,2000,2000] corresponding to [roll, pitch, throttle]
		#													self.min_values = [1000,1000,1000] corresponding to [pitch, roll, throttle]
		#																	You can change the upper limit and lower limit accordingly. 
		#----------------------------------------------------------------------------------------------------------

		# # This is the sample time in which you need to run pid. Choose any time which you seem fit.
	
		self.sample_time = 0.033  # in seconds

		# Publishing /drone/rc_command, /pos_error, /controller_heartbeat
		self.command_pub = self.create_publisher(RCMessage, '/drone/rc_command', 10)
		self.pos_error_pub = self.create_publisher(Error, '/pos_error', 10)
		# /controller_heartbeat is published ONCE, when the controller starts, and carries the
		# start time in its stamp. Your submission is timed from it.
		# Reliable and transient local (latched): the rosbag receives it even if it subscribes
		# a little after the controller starts.
		# DO NOT change this QoS, the topic name or the heartbeat code: a bag without a valid
		# heartbeat cannot be graded.
		heartbeat_qos = QoSProfile(
			history=HistoryPolicy.KEEP_LAST,
			depth=1,
			reliability=ReliabilityPolicy.RELIABLE,
			durability=DurabilityPolicy.TRANSIENT_LOCAL,
		)
		self.heartbeat_pub = self.create_publisher(Header, '/controller_heartbeat', heartbeat_qos)

		# Client for the arming service of crsf_ros
		self.arming_client = self.create_client(CommandBool, '/drone/cmd/arming')

		#------------------------Add other ROS 2 Publishers here-----------------------------------------------------


		# Subscribing to /whycode_node/markers, /throttle_pid, /pitch_pid, roll_pid
		self.create_subscription(MarkerArray, '/whycode_node/markers', self.whycode_callback, 1)
		self.create_subscription(PIDTune, "/throttle_pid", self.altitude_set_pid, 1)

		#------------------------Add other ROS Subscribers here-----------------------------------------------------

		# Publish the heartbeat once, stamped with the time the controller started. Do not change it.
		self.publish_heartbeat()

		time.sleep(0.5)  # short pause before arming
		self.arm()  # ARMING THE DRONE

		# Creating a timer to run the pid function periodically, refer ROS 2 tutorials on how to create a publisher subscriber(Python)


	# Called once in __init__. Do not call it again or on a timer: the grader takes this stamp as your start time.
	def publish_heartbeat(self):
		hb = Header()
		hb.stamp = self.get_clock().now().to_msg()  # controller start time
		hb.frame_id = 'pico_controller_active'
		self.heartbeat_pub.publish(hb)

	# Arming and disarming go through the /drone/cmd/arming service of crsf_ros.
	# Do not arm by writing aux channels on /drone/rc_command: crsf_ros ignores them.
	def set_arming(self, value):
		while not self.arming_client.wait_for_service(timeout_sec=1.0):
			self.get_logger().info('Arming service /drone/cmd/arming not available (is crsf_ros running?), waiting...')
		req = CommandBool.Request()
		req.value = value
		future = self.arming_client.call_async(req)
		rclpy.spin_until_future_complete(self, future)
		self.get_logger().info(future.result().data)

	def disarm(self):
		self.set_arming(False)

	def arm(self):
		self.disarm()  # start from a known, safe state
		self.set_arming(True)




	# Whycode callback function
	# The function gets executed each time when /whycode_node publishes /whycode_node/markers
	def whycode_callback(self, msg):
		self.current_state[0] = msg.markers[0].position.position.x
		#--------------------Set the remaining co-ordinates of the drone from msg----------------------------------------------



	
		#---------------------------------------------------------------------------------------------------------------


	# Callback function for /throttle_pid
	# This function gets executed each time when /drone_pid_tuner publishes /throttle_pid
	def altitude_set_pid(self, alt):
		self.Kp[2] = alt.kp * 0.03  # This is just for an example. You can change the ratio/fraction value accordingly
		self.Ki[2] = alt.ki * 0.008
		self.Kd[2] = alt.kd * 0.6

	#----------------------------Define callback function like altitide_set_pid to tune pitch, roll--------------

	#----------------------------------------------------------------------------------------------------------------------


	def pid(self):
	#-----------------------------Write the PID algorithm here--------------------------------------------------------------

	# Steps:
	# 	1. Compute error in each axis. eg: error[0] = self.current_state[0] - self.desired_state[0] ,where error[0] corresponds to error in x...
	#	2. Compute the error (for proportional), change in error (for derivative) and sum of errors (for integral) in each axis. Refer "Understanding PID.pdf" to understand PID equation.
	#	3. Calculate the pid output required for each axis. For eg: calcuate self.out_roll, self.out_pitch, etc.
	#	4. Reduce or add this computed output value on the avg value ie 1500. For eg: self.cmd.rcRoll = 1500 + self.out_roll. LOOK OUT FOR SIGN (+ or -). EXPERIMENT AND FIND THE CORRECT SIGN
	#	5. Don't run the pid continously. Run the pid only at the a sample time. self.sampletime defined above is for this purpose. THIS IS VERY IMPORTANT.
	#	6. Limit the output value and the final command value between the maximum(2000) and minimum(1000)range before publishing. For eg : if self.cmd.rcPitch > self.max_values[1]:
	#																														self.cmd.rcPitch = self.max_values[1]
	#	7. Update previous errors.eg: self.prev_error[1] = error[1] where index 1 corresponds to that of pitch (eg)
	#	8. Add error_sum


















	#------------------------------------------------------------------------------------------------------------------------
		self.command_pub.publish(self.cmd)
		# calculate throttle error, pitch error and roll error, then publish it accordingly
		# Update the error message for visualization (eg: in PlotJuggler) before publishing it:
		# create it once in __init__ as self.pos_error = Error(), then fill
		# self.pos_error.throttle_error, self.pos_error.pitch_error and self.pos_error.roll_error here
		self.pos_error_pub.publish(self.pos_error)



# SAFETY: disarm the drone when the controller exits (Ctrl+C or a crash). crsf_ros keeps
# sending the last command, so never exit with the drone armed. Uses its own small node, so
# it also works if the controller crashed while starting up. Gives up after a few seconds
# instead of waiting forever if crsf_ros is not running. Do not remove it.
def disarm_on_exit():
	node = rclpy.create_node('pico_controller_disarm')
	try:
		client = node.create_client(CommandBool, '/drone/cmd/arming')
		if not client.wait_for_service(timeout_sec=2.0):
			node.get_logger().error('Could not reach /drone/cmd/arming. If the drone is armed, disarm it by hand NOW.')
			return
		req = CommandBool.Request()
		req.value = False
		future = client.call_async(req)
		rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
		if future.done():
			node.get_logger().info(future.result().data)
		else:
			node.get_logger().error('Disarm request timed out. If the drone is armed, disarm it by hand NOW.')
	finally:
		node.destroy_node()


def main(args=None):
	# Ctrl+C raises KeyboardInterrupt here instead of shutting ROS down straight away,
	# so the drone can still be disarmed before the controller exits.
	rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
	signal.signal(signal.SIGINT, signal.default_int_handler)  # make sure Ctrl+C raises KeyboardInterrupt
	swift_pico = None

	try:
		swift_pico = Swift_Pico()
		rclpy.spin(swift_pico)
	except KeyboardInterrupt:
		print('KeyboardInterrupt, shutting down.')
	finally:
		if swift_pico is not None:
			swift_pico.destroy_node()
		# SAFETY: runs on Ctrl+C and also if your code crashes. Do not remove it.
		disarm_on_exit()
		if rclpy.ok():
			rclpy.shutdown()


if __name__ == '__main__':
	main()