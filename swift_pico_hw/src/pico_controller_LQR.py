#!/usr/bin/env python3

'''
This python file runs a ROS 2-node of name pico_control which holds the position of Swift Pico Drone on the given drone.
This node publishes and subsribes the following topics:

		PUBLICATIONS			SUBSCRIPTIONS
		/drone/rc_command		/whycode_node/markers
		/pos_error
		/controller_heartbeat

		SERVICE CLIENTS
		/drone/cmd/arming		(rc_msgs/srv/CommandBool, served by crsf_ros)

Rather than using different variables, use list. eg : self.setpoint = [1,2,3], where index corresponds to x,y,z ...rather than defining self.x_setpoint = 1, self.y_setpoint = 2
CODE MODULARITY AND TECHNIQUES MENTIONED LIKE THIS WILL HELP YOU GAINING MORE MARKS WHILE CODE EVALUATION.
'''

# Import Necessary Libraries for LQR
##############################################




##############################################
import math
from rc_msgs.msg import RCMessage
from rc_msgs.srv import CommandBool
from whycode_interfaces.msg import MarkerArray
from error_msg.msg import Error
from std_msgs.msg import Header

import time
import signal
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

MIN_ROLL = 1000
BASE_ROLL = 1500
MAX_ROLL = 2000
SUM_ERROR_ROLL_LIMIT = 5000

MIN_PITCH = 1000
BASE_PITCH = 1500
MAX_PITCH = 2000
SUM_ERROR_PITCH_LIMIT = 5000

MIN_THROTTLE = 1250
BASE_THROTTLE = 1500
MAX_THROTTLE = 2000
SUM_ERROR_THROTTLE_LIMIT = 5000


class Swift_Pico(Node):
	def __init__(self):
		super().__init__('pico_controller')  # initializing ros node with name pico_controller

		self.m = 0.052  # Quadcopter mass (kg), Swift Pico = 52 g
		self.g = 9.81 # Gravity (m/s^2)





		# Desired state [x, y, z, x_dot, y_dot, z_dot]
		# In WhyCode coordinates: metres and metres/second from the camera. Z is the distance from the camera down to the marker.
		self.desired_state = [0.0, 0.0, 2.1, 0.0, 0.0, 0.0]   # Target state vector



		# Current state [x ,y ,z ,x_dot ,y_dot ,z_dot]
		self.current_state = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]              # Current position [x ,y ,z ,x_dot ,y_dot ,z_dot]










		##############################################################################################
		# Derive the system dynamics matrices A and B
		# Define the A matrix and B matrix for the state-space representation of the quadcopter



		self.A =  # Define the A matrix



		self.B =  # Define the B matrix



		#####################################################################################################
		# Understand the the state vector and input vector
		# State vector: [x, y, z, x_dot, y_dot, z_dot] (Q matrix corresponds to these states)
		# Input vector: [roll, pitch, throttle]  (R matrix corresponds to these inputs)

		# Define the Q and R matrices for the LQR controller
		# Q matrix penalizes deviations from the desired state
		# R matrix penalizes control effor


		# The Q and R matrices for LQR are defined to balance state error and control effort
		# These Matrices are Diagonal Matrices
		# You need to tune the values in these matrices to get the desired performance


		self.Q =           #  Define the Q matrix

		self.R =           # Define the R matrix




		#####################################################################################################


		# Compute the LQR gain matrix K using the necessary library (explore the necessary library for this e.g: control etc.)

		# K matrix Gain is computed using the LQR method using the A, B, Q, R matrices defined above

		#Compute LQR gains
		self.K =           # Calculate the LQR gain matrix K





		# Declaring a cmd of message type rc_msgs/RCMessage and initializing values
		self.cmd = RCMessage()
		self.cmd.rc_roll = 1500
		self.cmd.rc_pitch = 1500
		self.cmd.rc_yaw = 1500
		self.cmd.rc_throttle = 1400













		# Hint : Add variables for storing previous errors in each axis, like self.prev_error = [0,0,0] where corresponds to [pitch, roll, throttle]		#		 Add variables for limiting the values like self.max_values = [2000,2000,2000] corresponding to [roll, pitch, throttle]
		# self.min_values = [1000,1000,1000] corresponding to [pitch, roll, throttle]
		# You can change the upper limit and lower limit accordingly.
		#----------------------------------------------------------------------------------------------------------


		#------------------------Add other ROS 2 Publishers here-----------------------------------------------------


		# # This is the sample time in which you need to run pid. Choose any time which you seem fit.

		self.sample_time = 0.033  # in seconds



		# ===============================
		#  Publishers and Subscribers
		# ===============================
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


		# Subscribing to /whycode_node/markers
		self.create_subscription(MarkerArray, '/whycode_node/markers', self.whycode_callback, 1)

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

		self.current_state[0] = msg.markers[0].position.position.x  # x position
		#--------------------Set the remaining co-ordinates of the drone from msg----------------------------------------------

		# Calculate velocities (x_dot, y_dot, z_dot) from the position data
		# Hint : You can use the previous position and current position to calculate velocity
		# Velocity = (Current Position - Previous Position) / Sample Time


		# After the calculation of the velocities update them into the self.current_state variable accordingly
		# self.current_state[3] = x_dot
		# self.current_state[4] = y_dot
		# self.current_state[5] = z_dot


		#---------------------------------------------------------------------------------------------------------------


		# Hint : You can define a function for filtering the whycode data if you feel the need for it


	# This function maps angles to the RC controlller stick range
	def linear_map(self,x):
		y = ((1000/math.pi) * x) + 1500
		return y


	# This function maps the thrust force to the RC controller stick range
	def force_to_throttle_linear(self, thrust_force):
		hover_thrust = self.m * self.g
		total_thrust = hover_thrust + thrust_force
		max_thrust = 2.0 * hover_thrust
		slope = (MAX_THROTTLE - BASE_THROTTLE) / (max_thrust - hover_thrust)
		throttle = BASE_THROTTLE + slope * (total_thrust - hover_thrust)
		return int(np.clip(throttle, MIN_THROTTLE, MAX_THROTTLE))






	def controller(self):
		# ===============================
		# 1. Compute State Error
		# ===============================

		error = self.current_state - self.desired_state







		# ===============================
		# 2. Compute Control Input
		# ===============================

		# The U matrix is the control input matrix for the LQR controller
		# It is computed as the product of the state error and the LQR gain matrix K (u = -K * error)

		u =               # Control input from LQR  (Explore How the Matrix Multiplication is done in the necessary library you are using)













		# The Clampped values of roll, pitch and throttle are then mapped to the RC controller stick range using the linear_map and force_to_throttle_linear functions defined above
		roll  = np.clip(-u[0], -math.pi/12, math.pi/12)
		pitch = np.clip(u[1], -math.pi/12, math.pi/12)


		self.cmd.rc_roll = int(self.linear_map(roll))
		self.cmd.rc_pitch = int(self.linear_map(pitch))
		self.cmd.rc_throttle = int(self.force_to_throttle_linear(-u[2]))





		# ===============================
		# Publish LQR error
		# ===============================

		# Publish LQR error
		pos_error = Error()
		pos_error.pitch_error = error[0]

		#------------------------------------------------------------------------------------------------------------------------
		# fill in the remaining error values for roll and throttle







		#------------------------------------------------------------------------------------------------------------------------
		self.command_pub.publish(self.cmd)
		# calculate throttle error, pitch error and roll error, then publish it accordingly
		self.pos_error_pub.publish(pos_error)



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
