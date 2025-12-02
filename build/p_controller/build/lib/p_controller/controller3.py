import rclpy
import math
import threading
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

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
		
		
		
class ProportionalController(Node):
	def __init__(self):
		super().__init__("oneD_controller")
		self.pub = self.create_publisher(Twist, "/jillbot/cmd_vel", 10)
		self.scan_sub = self.create_subscription(LaserScan, "/jillbot/scan", self.laserCallback, 10)
		self.tf_sub = self.create_subscription(TFMessage, "/tf", self.tfCallback, 10)
		
		# Controller Variables
		self.curr_val = 0
		self.target_val = 0
		self.prev_error = 0
		self.k_p = 0.3
		self.k_d = 0.3
		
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
		
		# Flags
		self.currentDir = None
		self.resetDir = 1
		self.dontReturnDir = 10
		
		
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
		#count = 1
		
		for i in range (self.angleToIndex(-100 * math.pi/180), self.angleToIndex(-80 * math.pi/180), 1):
			self.rightSum += self.laserData[i]
			#count += 1
		
		#self.rightSum /= count
		
		
		# where forward is the original forward direction
		""" Forward Detection """
		self.forwardSum = 0
		#count = 1
		
		for i in range (self.angleToIndex(-10 * math.pi / 180), self.angleToIndex(10 * math.pi/180), 1):
			self.forwardSum += self.laserData[i]
			#count += 1
			
		#self.forwardSum /= count
		
		
		""" Left Side Detection """
		self.leftSum = 0
		#count = 1
		
		for i in range (self.angleToIndex(80 * math.pi / 180), self.angleToIndex(100 * math.pi/180), 1):
			self.leftSum += self.laserData[i]
			#count += 1

		#self.leftSum /= count
	
		
		
		""" Backwards Detection """
		leftBSum = 0
		rightBSum = 0
		self.backwardSum = 0
		#count = 1
		
		for i in range (self.angleToIndex(169 * math.pi / 180), self.angleToIndex(self.maxAngle), 1):
			leftBSum += self.laserData[i]
			#count += 1
	
		
		for i in range (self.angleToIndex(self.minAngle * math.pi / 180), self.angleToIndex(-169), 1):
			rightBSum += self.laserData[i]
			#count+= 1
		
		self.backwardSum = leftBSum + rightBSum
		#self.backwardSum = ((leftBSum + rightBSum) / count) + 15

		
		self.lock.release()
		
		"""
		print(f"Forward Sum: {self.forwardSum}")
		print(f"Left Sum: {self.leftSum}")
		print(f"Right Sum: {self.rightSum}")
		print(f"Backward Sum: {self.backwardSum}")
		print("__________________________________")
		"""

				
	def tfCallback(self, data):
		self.lock.acquire()
		for entry in data.transforms:
			if entry.child_frame_id == "jillbot_base_link":
				self.pos_x = entry.transform.translation.x
				self.pos_y = entry.transform.translation.y
				# self.pos_z = entry.transform.translation.z
		
		self.lock.release()
		#print(f"X Position: {self.pos_x}")
		#print(f"Y Position: {self.pos_y}")
		#print("____________________________")

		
	def compareStrengths(self):
		self.lock.acquire()

		# Use a linked list to sort the sums
		fNode = LLNode([0, self.forwardSum])
		lNode = LLNode([1, self.leftSum])
		rNode = LLNode([2, self.rightSum])
		bNode = LLNode([3, self.backwardSum])
		
		headNode = fNode
		
		headNode = headNode.insertNode(headNode, lNode)
		headNode = headNode.insertNode(headNode, rNode)
		headNode = headNode.insertNode(headNode, bNode)
		
		"""	
		temp = headNode
		
		
		while temp != None:
			print(f"ID: {temp.data[0]}  Sum: {temp.data[1]}")
			temp = temp.next
			
		print("________________________________________")
		"""
		
		self.lock.release()
		
		return headNode
			
		  
		
	def timerCallback(self):
	
		self.scanStrengths()
		
		msg = Twist()
		
		self.forwardSum /= 21
		self.leftSum /= 21
		self.rightSum /= 21
		self.backwardSum /= 21
		self.backwardSum += 15
		
		headNode = self.compareStrengths()
		
	
		self.lock.acquire()
		
		# 1) Choose the direction to travel
		## code should handle such that robot travels as far in one direction as possible
		## if new direction is selected, reset flags
		
		# 2) Determine the assumed x position
		
		# 3) Calculate the control
		
		# 4) Add control to input speed/accel
		
		# 5) Check to see if wall is approached
		## if wall is upcoming, go back to direction to travel logic
	
		maxSumNode = headNode
		
		
		foundFirst = 0
		# maybe somehow implement saving the second to last direction traveled in so as to not double back
		# Step 1
		if (self.resetDir == 1):
			self.resetDir = 0
			
			print(f"Max Sum 1 Index: {maxSumNode.data[0]}")
			
			# Chosing the Greatest Sum given the FIRST greatest sum
			# (0) Forward Sum is greatest
			if (maxSumNode.data[0] == 0 and self.dontReturnDir != 0):
				print("Setting forward speed")
				self.currentDir = 0
				self.dontReturnDir = 3
				msg.linear.x = 0.2
				foundFirst = 1
			
			# (1) Left Sum is greatest	
			elif (maxSumNode.data[0] == 1 and self.dontReturnDir != 1):
				print("Setting left speed")
				self.currentDir = 1
				self.dontReturnDir = 2
				msg.linear.y = -0.2
				foundFirst = 1
			
			# (2) Right Sum is greatest
			elif (maxSumNode.data[0] == 2 and self.dontReturnDir != 2):
				print("Setting right speed")
				self.currentDir = 2
				self.dontReturnDir = 1
				msg.linear.y = 0.2
				foundFirst = 1
			
			# (3) Backward Sum is greatest
			elif (maxSumNode.data[0] == 3 and self.dontReturnDir != 3):
				print("Setting backward speed")
				self.currentDir = 3
				self.dontReturnDir = 0
				msg.linear.x = -0.2
				foundFirst = 1
			
			
		
			if (foundFirst == 0):
				maxSumNode = headNode.next
				
				print(f"Max Sum 2 Index: {maxSumNode.data[0]}")
				# Chosing the Greatest Sum given the SECOND greatest sum
				# (0) Forward Sum is greatest
				if (maxSumNode.data[0] == 0 and self.dontReturnDir != 0):
					self.currentDir = 0
					self.dontReturnDir = 3
					msg.linear.x = 0.2
				
				# (1) Left Sum is greatest	
				elif (maxSumNode.data[0] == 1 and self.dontReturnDir != 1):
					self.currentDir = 1
					self.dontReturnDir = 2
					msg.linear.y = -0.2
				
				# (2) Right Sum is greatest
				elif (maxSumNode.data[0] == 2 and self.dontReturnDir != 2):
					self.currentDir = 2
					self.dontReturnDir = 1
					msg.linear.y = 0.2
				
				# (3) Backward Sum is greatest
				elif (maxSumNode.data[0] == 3 and self.dontReturnDir != 3):
					self.currentDir = 3
					self.dontReturnDir = 0
					msg.linear.x = -0.2
		
		
		#print(f"Current Direction: {self.currentDir}")
		
		
		# Step 2
		if (self.currentDir == 0 or self.currentDir == 3):
			self.curr_val = self.pos_x
			
			if (self.currentDir == 0):
				self.target_val = self.pos_x + (self.forwardSum / 5)
				
			elif (self.currentDir == 3):
				self.target_val = self.pos_x - (self.backwardSum / 5)
			
		elif (self.currentDir == 1 or self.currentDir == 2):
			self.curr_val = self.pos_y
			
			if (self.currentDir == 1):
				self.target_val = self.pos_y + (self.leftSum / 5)
				
			elif (self.currentDir == 2):
				self.target_val = self.pos_y - (self.rightSum / 5)
				

		
		# Step 3
		# Messages should be sent every 10 ms
		# So since dt = tn - tn-1, change should be a consistent 0.1
		d_t = 0.1
		
		# E(t) Calculation
		e_t = self.target_val - self.curr_val
		
		# P(t) Calculation
		p_t = self.k_p * (e_t)
		
		# Change in E(t) (Derivative of Error) Calculation
		de_t = e_t - self.prev_error
		
		# PD(t) Calculation
		pd_t = p_t + (self.k_d * (de_t / d_t))
		
		#print(f"Target Value: {self.target_val}")
		#print(f"Current Value: {self.curr_val}")
		#print(f"Control Value: {pd_t}")
		
		print("-----")
		
		print(f"Forward Sum: {self.forwardSum}")
		print(f"Left Sum: {self.leftSum}")
		print(f"Right Sum: {self.rightSum}")
		print(f"Backward Sum: {self.backwardSum}")
	
		
		# Step 4
		
		if ((self.currentDir == 0 and self.forwardSum > 10) or (self.currentDir == 3 and self.backwardSum > 10)):
			msg.linear.x += pd_t * 2
			print("Going In X direction")
			
		elif ((self.currentDir == 0 and self.forwardSum < 10) or (self.currentDir == 3 and self.backwardSum < 10)):
			msg.linear.x += pd_t * 3
			print("Reset Direction !")
			self.resetDir = 1
			
			
		elif ((self.currentDir == 1 and self.leftSum > 10) or (self.currentDir == 2 and self.rightSum > 10)):
			msg.linear.y -= pd_t * 2
			print("Going In Y direction")
			
		elif ((self.currentDir == 1 and self.leftSum < 10) or (self.currentDir == 2 and self.rightSum < 10)):
			msg.linear.y -= pd_t * 3
			print("Reset Direction !")
			self.resetDir = 1
			
		
		self.prev_error = e_t
		
		self.lock.release()
		
		self.pub.publish(msg)
		
		
		print("__________________________________")
		
			
			

def main(args=None):
	rclpy.init(args=args)
	controller = ProportionalController()
	rclpy.spin(controller)
	controller.destroy_node()
	rclpy.shutdown()
	
if __name__ == '__main__':
	main()	

