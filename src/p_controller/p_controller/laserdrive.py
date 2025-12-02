import rclpy
import math
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
import threading

class LaserDrive(Node):
	def __init__(self):
		super().__init__("simple_laser_drive")
		self.pub = self.create_publisher(Twist, "/jillbot/cmd_vel", 10)
		self.sub = self.create_subscription(LaserScan, "/jillbot/scan", self.laserCallback, 10)
	
		self.laserData = None
		self.minAngle = None
		self.maxAngle = None
		self.deltaAngle = None
		self.maxRange = None
	
		self.wanderFlag = 1
		self.leftWFlag = 0
		self.rightWFlag = 0
		self.switchFlag = 0
		
		self.timer = self.create_timer(0.1, self.move)
		
		self.lock = threading.Lock()
	
	def laserCallback(self, data):
		self.lock.acquire()
		
		self.minAngle = data.angle_min
		self.maxAngle = data.angle_max
		self.deltaAngle = data.angle_increment
		self.maxRange = data.range_max
		self.laserData = data.ranges
		
		for i in range (0, len(self.laserData)):
			if math.isinf(self.laserData[i]):
				self.laserData[i] = self.maxRange
				
		self.lock.release()
				
	def rightWallFollow(self):
		""" Forward Detection """
		forwardSum = 1000
		count = 0
		
		for i in range (self.angleToIndex(-10 * math.pi / 180), self.angleToIndex(10 * math.pi/180), 1):
			if (forwardSum > self.laserData[i]):
				forwardSum = self.laserData[i]
		
		forwardSum /= self.maxRange
			
			
		""" Right Side Detection """
		rightSum = 0
		count = 0
		
		for i in range (self.angleToIndex(-90 * math.pi/180), self.angleToIndex(-80 * math.pi/180), 1):
			rightSum = self.laserData[i]
			count += 1
		
		rightSum /= count
		#rightSum /= self.maxRange
		
		msg = Twist()
		msg.linear.x = 3.0
		if (forwardSum >= 0.4 and rightSum >= 0.5):
			msg.angular.z = 0.7
		elif (forwardSum >= 0.4 and rightSum < 0.5):
			msg.angular.z = -0.7
		elif (forwardSum < 0.4):
			msg.linear.x = -1.0
			msg.angular.z = 1.0
		
		if (self.rightWFlag <= 180):
			self.rightWFlag += 1;
		else:
			self.wanderFlag = 1
			self.leftWFlag = 0
			self.rightWFlag = 0
			self.switchFlag = 1
			
		# switch to safe wander or leftwall follow when needed, setting the necessary flags
		print(f"Forward Strength: {forwardSum}")
		print(f"Right Strength: {rightSum}")
		self.pub.publish(msg)
		
		
	def leftWallFollow(self):
		""" Forward Detection """
		forwardSum = 1000
		count = 0
		
		for i in range (self.angleToIndex(-10 * math.pi / 180), self.angleToIndex(10 * math.pi/180), 1):
			if (forwardSum > self.laserData[i]):
				forwardSum = self.laserData[i]
		
		forwardSum /= self.maxRange
			
			
		""" Left Side Detection """
		leftSum = 0
		count = 0
		
		for i in range (self.angleToIndex(60 * math.pi / 180), self.angleToIndex(70 * math.pi/180), 1):
			leftSum = self.laserData[i]
			count += 1

		leftSum /= count
		#leftSum /= self.maxRange
		
		msg = Twist()
		msg.linear.x = 3.0
		if (forwardSum >= 0.4 and leftSum >= 0.5):
			msg.angular.z = -0.7
		elif (forwardSum >= 0.4 and leftSum < 0.5):
			msg.angular.z = 0.7
		elif (forwardSum < 0.4):
			msg.linear.x = -1.0
			msg.angular.z = -1.0
		
		# swtich to safe wander or right wall follow when needed, setting the proper flags
		if (self.leftWFlag <= 180):
			self.leftWFlag += 1;
		else:
			self.rightWFlag = 0
			self.leftWFlag = 0
			self.wanderFlag = 1
			self.switchFlag = 0
			
		print(f"Forward Strength: {forwardSum}")
		print(f"Left Strength: {leftSum}")
		
		self.pub.publish(msg)
	
	def safeWander(self):
		forwardSum = 1000
		count = 0
		
		for i in range(self.angleToIndex(-10*math.pi/180), self.angleToIndex(10*math.pi/180), 1):
			if (forwardSum > self.laserData[i]):
				forwardSum = self.laserData[i]
				
				
		forwardSum /= self.maxRange
		
		rightSum = 0
		count = 0
		
		for i in range (self.angleToIndex(self.minAngle), self.angleToIndex(-10 * math.pi/180), 1):
			rightSum = self.laserData[i]
			count += 1
		
		rightSum /= count
		
		leftSum = 0
		count = 0
		
		for i in range (self.angleToIndex(10 * math.pi / 180), self.angleToIndex(self.maxAngle), 1):
			leftSum = self.laserData[i]
			count += 1

		leftSum /= count
		#leftSum /= self.maxRange
		
		# Add logic that will switch to left or right wall follow
		# maybe by random, but also with consideration of the read values
		# set self.safeWander flag = 0
		# set the respective wall follow flag to 1 depending on which gets selected.
		
		if (self.wanderFlag <= 60):
			self.wanderFlag += 1;
		elif (self.switchFlag == 1):
			self.leftWFlag = 1
			self.rigthWFlag = 0
			self.wanderFlag = 0
		elif (self.switchFlag == 0):
			self.rightWFlag = 1
			self.leftWFlag = 0
			self.wanderFlag = 0
		
		msg = Twist()
		msg.linear.x = forwardSum * 8
		msg.angular.z = ((leftSum * 2) - (rightSum * 2)) * 10
		self.pub.publish(msg)
		
		print(f"Forward Strength: {forwardSum}")
		print(f"Left Strength: {leftSum}")
		print(f"Right Strength: {rightSum}")
				
	def move(self):
		if (self.laserData != None):
			if (self.wanderFlag >= 1):
				self.safeWander()
			elif (self.leftWFlag >= 1):
				self.leftWallFollow()
			elif (self.rightWFlag >= 1):
				self.rightWallFollow()
					
			
	def angleToIndex(self, angle):
		return math.floor((angle - self.minAngle) / self.deltaAngle)
			
	def indexToAngle(self, index):
		return (index * self.deltaAngle) + self.minAngle
			

def main(args=None):
	rclpy.init(args=args)
	mover = LaserDrive()
	rclpy.spin(mover)
	mover.destroy_node()
	rclpy.shutdown()
	
if __name__ == '__main__':
	main()		
			
			
			
			
			
			
			
			
			
			
			
			
			
			
			
			
			
			
			
			
			
			
			
			
			
