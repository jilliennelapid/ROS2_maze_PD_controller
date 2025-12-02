import rclpy
import math
import threading
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray

class LLNode:
	def __init__(self, data):
		self.data = data
		self.next = None
		
		#self.lock = threading.Lock()
		
		
	def insertNode(self, head, newNode):
		#self.lock.acquire()
		"""
		if (head == None):
			newNode.next == None
			head = newNode
		"""
		
		current = head
		temp = head
		
		while (current != None):
			if (current == head and newNode.data[1] > current.data[1]):
				newNode.next = current
				head = newNode
				break
				
			elif (newNode.data[1] > current.data[1]):
				temp.next = newNode
				newNode.next = current
				break
				
			elif (newNode.data[1] < current.data[1]):
				temp = current
				current = current.next
			
			if (current == None):
				temp.next = newNode
				newNode.next = None
				break
		
		#self.lock.acquire()
		return head
		
		
class LaserProcessing(Node):
	def __init__(self):
		super().__init__("laser_processing")
		self.pub = self.create_publisher(Float32MultiArray, "/processedScan", 10)
		self.scan_sub = self.create_subscription(LaserScan, "/jillbot/scan", self.laserCallback, 10)
		
		# LaserScan Variables
		self.laserData = None
		self.minAngle = None
		self.maxAngle = None
		self.deltaAngle = None
		self.maxRange = None
		
		# Scan Sum Variables
		self.forwardSum = None
		self.leftSum = None
		self.rightSum = None
		self.backwardSum = None
	
		
		self.timer = self.create_timer(0.3, self.timerCallback)
		
		self.lock = threading.Lock()
		
		
	def laserCallback(self, data):
		self.lock.acquire()
		
		self.minAngle = data.angle_min
		self.maxAngle = data.angle_max
		self.deltaAngle = data.angle_increment
		self.maxRange = data.range_max
		self.laserData = data.ranges
		
		"""
		for i in range (0, len(self.laserData)):
			if math.isinf(self.laserData[i]):
				self.laserData[i] = self.maxRange
		"""
				
		self.lock.release()
		
	def angleToIndex(self, angle):
		return math.floor((angle - self.minAngle) / self.deltaAngle)
			
	def indexToAngle(self, index):
		return (index * self.deltaAngle) + self.minAngle
	
	def scanStrengths(self):
		self.lock.acquire()
		
		""" Right Side Detection """
		self.rightSum = 0
		count = 1
		
		for i in range (self.angleToIndex(-100 * math.pi/180), self.angleToIndex(-80 * math.pi/180), 1):
			self.rightSum += self.laserData[i]
			count += 1
		
		self.rightSum /= count
		
		
		# where forward is the original forward direction
		""" Forward Detection """
		self.forwardSum = 0
		count = 1
		
		for i in range (self.angleToIndex(-10 * math.pi / 180), self.angleToIndex(10 * math.pi/180), 1):
			self.forwardSum += self.laserData[i]
			count += 1
			
		self.forwardSum /= count
		
		
		""" Left Side Detection """
		self.leftSum = 0
		count = 1
		
		for i in range (self.angleToIndex(80 * math.pi / 180), self.angleToIndex(100 * math.pi/180), 1):
			self.leftSum += self.laserData[i]
			count += 1

		self.leftSum /= count
	
		
		
		""" Backwards Detection """
		leftBSum = 0
		rightBSum = 0
		self.backwardSum = 0
		count = 1
		
		for i in range (self.angleToIndex(169 * math.pi / 180), self.angleToIndex(self.maxAngle), 1):
			leftBSum += self.laserData[i]
			count += 1
	
		
		for i in range (self.angleToIndex(self.minAngle * math.pi / 180), self.angleToIndex(-169), 1):
			rightBSum += self.laserData[i]
			count+= 1
		
		#self.backwardSum = leftBSum + rightBSum
		self.backwardSum = ((leftBSum + rightBSum) / count) + 15

		
		self.lock.release()
		
		"""
		print(f"Forward Sum: {self.forwardSum}")
		print(f"Left Sum: {self.leftSum}")
		print(f"Right Sum: {self.rightSum}")
		print(f"Backward Sum: {self.backwardSum}")
		print("__________________________________")
		"""
		
		
		
	def timerCallback(self):
		self.scanStrengths()
		

		msg = Float32MultiArray()
		msg.data = [self.forwardSum, self.leftSum, self.rightSum, self.backwardSum]
		
		# print(f"Sending Data: {msg.data}")
		
		self.pub.publish(msg)
		
		
		
def main(args=None):
	rclpy.init(args=args)
	processing = LaserProcessing()
	print("Scan Started")
	rclpy.spin(processing)
	
	processing.destroy_node()
	rclpy.shutdown()
	
	
if __name__ == '__main__':
	main()	

		
	
			
		
