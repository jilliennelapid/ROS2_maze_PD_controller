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
		
	def insertNode(self, head, newNode):
		if (head == None):
			newNode.next == None
			head = newNode
			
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
		
		return head
		
		
		
class ProportionalController(Node):
	def __init__(self):
		super().__init__("oneD_controller")
		self.pub = self.create_publisher(Twist, "/jillbot/cmd_vel", 10)
		self.scan_sub = self.create_subscription(LaserScan, "/jillbot/scan", self.laserCallback, 10)
		self.tf_sub = self.create_subscription(TFMessage, "/tf", self.tfCallback, 10)
		
		self.curr_val = 0
		self.target_val = 0
		self.prev_error = 0
		self.k_p = 0.3
		self.k_d = 0.3
		

		self.laserData = None
		self.minAngle = None
		self.maxAngle = None
		self.deltaAngle = None
		self.maxRange = None
		
		self.forwardSum = None
		self.leftSum = None
		self.rightSum = None
		self.backwardSum = None
		
		
		self.currentDir = None
		self.resetDir = 1
		self.dontReturnDir = None
		
		
		self.timer = self.create_timer(0.3, self.timerCallback)
		
		self.lock = threading.Lock()
		
		
	def laserCallback(self, data):
		#self.lock.acquire()
		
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
				
		#self.lock.release()
		
	def angleToIndex(self, angle):
		return math.floor((angle - self.minAngle) / self.deltaAngle)
			
	def indexToAngle(self, index):
		return (index * self.deltaAngle) + self.minAngle
	
	def scanStrengths(self):
		#self.lock.acquire()
		# where forward is the original forward direction
		""" Forward Detection """
		self.forwardSum = 0
		count = 1
		
		for i in range (self.angleToIndex(-10 * math.pi / 180), self.angleToIndex(10 * math.pi/180), 1):
			self.forwardSum += self.laserData[i]
			count += 1
			"""
			if (forwardSum > self.laserData[i]):
				forwardSum += self.laserData[i]
				count += 1
			"""
		self.forwardSum /= count
		
		
		""" Left Side Detection """
		self.leftSum = 0
		count = 1
		
		for i in range (self.angleToIndex(80 * math.pi / 180), self.angleToIndex(100 * math.pi/180), 1):
			self.leftSum += self.laserData[i]
			count += 1

		self.leftSum /= count
		
		
		""" Right Side Detection """
		self.rightSum = 0
		count = 1
		
		for i in range (self.angleToIndex(-100 * math.pi/180), self.angleToIndex(-80 * math.pi/180), 1):
			self.rightSum += self.laserData[i]
			count += 1
		
		self.rightSum /= count
		
		
		""" Backwards Detection """
		leftBSum = 0
		rightBSum = 0
		self.backwardSum = 0
		count = 1
		
		for i in range (self.angleToIndex(170 * math.pi / 180), self.angleToIndex(self.maxAngle), 1):
			leftBSum += self.laserData[i]
			count += 1
	
		
		for i in range (self.angleToIndex(self.minAngle * math.pi / 180), self.angleToIndex(-170), 1):
			rightBSum += self.laserData[i]
			count+= 1
		
		
		self.backwardSum = (leftBSum + rightBSum) / count
		
		#self.lock.release()
		
		
		print(f"Forward Sum: {self.forwardSum}")
		print(f"Left Sum: {self.leftSum}")
		print(f"Right Sum: {self.rightSum}")
		print(f"Backward Sum: {self.backwardSum}")
		print("__________________________________")

				
	def tfCallback(self, data):
		for entry in data.transforms:
			if entry.child_frame_id == "jillbot_base_link":
				self.pos_x = entry.transform.translation.x
				self.pos_y = entry.transform.translation.y
				# self.pos_z = entry.transform.translation.z
				
		#print(f"X Position: {self.pos_x}")
		#print(f"Y Position: {self.pos_y}")
		#print("____________________________")

		
	def compareStrengths(self):
		#self.lock.acquire()

		# Use a linked list to sort the sums
		fNode = LLNode(["0", self.forwardSum])
		lNode = LLNode(["1", self.leftSum])
		rNode = LLNode(["2", self.rightSum])
		bNode = LLNode(["3", self.backwardSum])
		
		headNode = fNode
		
		headNode = headNode.insertNode(headNode, lNode)
		headNode = headNode.insertNode(headNode, rNode)
		headNode = headNode.insertNode(headNode, bNode)
		
				
		temp = headNode
		
		"""
		while temp != None:
			print(f"ID: {temp.data[0]}  Sum: {temp.data[1]}")
			temp = temp.next
			
		print("________________________________________")
		"""
		
		#self.lock.release()
		
		return headNode
			
		  
		
	def timerCallback(self):
		self.scanStrengths()
		
		msg = Twist()
		
		headNode = self.compareStrengths()
		
		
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

		# Step 1
		if (self.resetDir == 1):
			self.resetDir = 0
			
			# Chosing the Greatest Sum given the FIRST greatest sum
			# (0) Forward Sum is greatest
			if (maxSumNode.data[0] == 0 and self.dontReturnDir != 0):
				self.currentDir = 0
				self.dontReturnDir = 3
				msg.linear.x = 0.2
			
			# (1) Left Sum is greatest	
			elif (maxSumNode.data[0] == 1 and self.dontReturnDir != 1):
				self.currentDir = 1
				self.dontReturnDir = 2
				msg.linear.x = 0.2
			
			# (2) Right Sum is greatest
			elif (maxSumNode.data[0] == 2 and self.dontReturnDir != 2):
				self.currentDir = 2
				self.dontReturnDir = 1
				msg.linear.x = -0.2
			
			# (3) Backward Sum is greatest
			elif (maxSumNode.data[0] == 3 and self.dontReturnDir != 3):
				self.currentDir = 3
				self.dontReturnDir = 0
				msg.linear.x = -0.2
			
			foundFirst = 1
		
		if (foundFirst == 0):
			maxSumNode = headNode.next
				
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
				msg.linear.x = 0.2
			
			# (2) Right Sum is greatest
			elif (maxSumNode.data[0] == 2 and self.dontReturnDir != 2):
				self.currentDir = 2
				self.dontReturnDir = 1
				msg.linear.x = -0.2
			
			# (3) Backward Sum is greatest
			elif (maxSumNode.data[0] == 3 and self.dontReturnDir != 3):
				self.currentDir = 3
				self.dontReturnDir = 0
				msg.linear.x = -0.2
		
		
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
		
		
		
		# Step 4
		
		if ((self.currentDir == 0 or self.currentDir) == 3 and (self.forwardSum > 7 or self.backwardSum > 7)):
			msg.linear.x += pd_t
			
		elif (self.currentDir == 0 or self.currentDir == 3):
			msg.linear.x += pd_t * 3
			self.resetDir = 1
			
			
		elif ((self.currentDir == 1 or self.currentDir == 2) and (self.leftSum > 7 or self.rightSum > 7)):
			msg.linear.y += pd_t
			
		elif (self.currentDir == 1 and self.leftSum < 7):
			msg.linear.y += pd_t * 3
			self.resetDir = 1
			
		
		self.prev_error = e_t
		
		# self.lock.release()
		
		self.pub.publish(msg)
		
		"""
		
		if (self.currentDir == 0 and self.forwardSum > 7):
			msg.linear.x += pd_t
			
		elif (self.currentDir == 0 and self.forwardSum < 7):
			msg.linear.x += pd_t * 3
			self.resetDir = 1
			
			
		elif (self.currentDir == 1 and self.leftSum > 7):
			msg.linear.y += pd_t
			
		elif (self.currentDir == 1 and self.leftSum < 7):
			msg.linear.y += pd_t * 3
			self.resetDir = 1
		
		
		elif (self.currentDir == 2 and self.rightSum > 7):
			msg.linear.y += pd_t
			
		elif (self.currentDir == 2 and self.rightSum < 7):
			msg.linear.y += pd_t * 3
			self.resetDir = 1
			
			
		elif (self.currentDir == 3 and self.backwardSum > 7):
			msg.linear.x += pd_t
			
		elif (self.currentDir == 3 and self.backwardSum < 7):
			msg.linear.x += pd_t * 3
			self.resetDir = 1
		
		
		self.prev_error = e_t
		
		self.lock.release()
		
		self.pub.publish(msg)
	
		
		"""
		"""
		if (self.fbFlag == 2 and self.lrFlag == 2):
			self.firstFlag = 1
			
			if (headNode.data[0] == 0 and self.noReturn != 0):
				#forward
				self.fbFlag = 0
				self.lfFlag = 2
				self.noReturn = 3
				msg.linear.x = 0.1	
			
			elif (results[0] == 1 and self.noReturn != 1):
				#left
				self.lfFlag = 0
				self.fbFlag = 2
				self.noReturn = 2
				msg.linear.y = 0.1
			
			elif (results[0] == 2 and self.noReturn != 2):
				#right
				self.lfFlag = 1
				self.fbFlag = 2
				self.noReturn = 1
				msg.linear.y = -0.1
			
			elif (results[0] == 3 and self.noReturn != 3):
				#backward
				self.fbFlag = 1
				self.lfFlag = 2
				self.noReturn = 0
				msg.linear.x = -0.1
				
				
			elif (results[1] == 0 and self.noReturn != 0):
				#forward
				self.fbFlag = 0
				self.lfFlag = 2
				self.noReturn = 3
				msg.linear.x = 0.1	
			
			elif (results[1] == 1 and self.noReturn != 1):
				#left
				self.lfFlag = 0
				self.fbFlag = 2
				self.noReturn = 2
				msg.linear.y = 0.1
			
			elif (results[1] == 2 and self.noReturn != 2):
				#right
				self.lfFlag = 1
				self.fbFlag = 2
				self.noReturn = 1
				msg.linear.y = -0.1
			
			elif (results[1] == 3 and self.noReturn != 3):
				#backward
				self.fbFlag = 1
				self.lfFlag = 2
				self.noReturn = 0
				msg.linear.x = -0.1
				
			self.currentDir = results[0]
		
		
		if (self.fbFlag != 2):
			self.curr_val = self.pos_x
			
			if (self.fbFlag == 0):
				self.target_val = self.pos_x + (self.forwardSum / 5)
				
			elif (self.fbFlag == 1):
				self.target_val = self.pos_x + (self.backwardSum / 5)
			
		elif (self.lrFlag != 2):
			self.curr_val = self.pos_y
			
			if (self.lrFlag == 0):
				self.target_val = self.pos_y + (self.leftSum / 5)
				
			elif (self.lrFlag == 1):
				self.target_val = self.pos_y + (self.rightSum / 5)
			
	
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
	
		
		# The linear values are acceleration
		if (self.fbFlag == 0 and self.forwardSum > 10):
			msg.linear.x += pd_t
			
		elif (self.fbFlag == 0 and self.forwardSum < 10):
			msg.linear.x -= pd_t
			self.fbFlag = 2
			self.lrFlag = 2
		
		elif (self.fbFlag == 1 and self.backwardSum > 10):
			msg.linear.x -= pd_t
			
		elif (self.fbFlag == 1 and self.backwardSum < 10):
			msg.linear.x += pd_t 
			self.fbFlag = 2
			self.lrFlag = 2
			
		elif (self.lfFlag == 0 and self.leftSum > 10):
			msg.linear.y += pd_t
			
		elif (self.lfFlag == 0 and self.leftSum < 10):
			msg.linear.y -= pd_t * 10
			self.fbFlag = 2
			self.lrFlag = 2
		
		elif (self.lfFlag == 1 and self.rightSum > 10):
			msg.linear.y -= pd_t
			
		elif (self.lfFlag == 1 and self.rightSum < 10):
			msg.linear.y += pd_t * 10
			self.fbFlag = 2
			self.lrFlag = 2
		
		
		self.prev_error = e_t
		
		self.pub.publish(msg)
		
		"""
			
			

def main(args=None):
	rclpy.init(args=args)
	controller = ProportionalController()
	rclpy.spin(controller)
	controller.destroy_node()
	rclpy.shutdown()
	
if __name__ == '__main__':
	main()	

