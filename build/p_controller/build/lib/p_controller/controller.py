import rclpy
import math
import threading
from rclpy.node import Node
from geometry_msgs.msg import Twist
from tf2_msgs.msg import TFMessage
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
		
		
		
class ProportionalController(Node):
	def __init__(self):
		super().__init__("oneD_controller")
		self.pub = self.create_publisher(Twist, "/jillbot/cmd_vel", 10)
		self.scan_sub = self.create_subscription(Float32MultiArray, "/processedScan", self.scanCallback, 10)
		self.tf_sub = self.create_subscription(TFMessage, "/tf", self.tfCallback, 10)
		
		# Controller Variables
		self.curr_val = 0
		self.target_val = 0
		self.prev_error = 0
		self.k_p = 0.3
		self.k_d = 0.3
		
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

		
	def angleToIndex(self, angle):
		return math.floor((angle - self.minAngle) / self.deltaAngle)
			
	def indexToAngle(self, index):
		return (index * self.deltaAngle) + self.minAngle

	def scanCallback(self, msg):
		self.lock.acquire()
		
		d = list(msg.data)
		
		self.forwardSum = d[0]
		self.leftSum = d[1]
		self.rightSum = d[2]
		self.backwardSum = d[3]
		
		self.lock.release()
				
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
		"""
		print(f"Forward Sum: {self.forwardSum}")
		print(f"Left Sum: {self.leftSum}")
		print(f"Right Sum: {self.rightSum}")
		print(f"Backward Sum: {self.backwardSum}")
		"""
		msg = Twist()
		
		headNode = self.compareStrengths()
		
	
		self.lock.acquire()
	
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
		
		if ((self.currentDir == 0 and self.forwardSum > 10) or (self.currentDir == 3 and self.backwardSum > 22)):
			msg.linear.x += pd_t
			print("Going In X direction")
			
		elif ((self.currentDir == 0 and self.forwardSum < 10) or (self.currentDir == 3 and self.backwardSum < 22)):
			msg.linear.x += pd_t * 3
			print("Reset Direction !")
			self.resetDir = 1
			
			
		elif ((self.currentDir == 1 and self.leftSum > 10) or (self.currentDir == 2 and self.rightSum > 5)):
			msg.linear.y -= pd_t
			print("Going In Y direction")
			
		elif ((self.currentDir == 1 and self.leftSum < 10) or (self.currentDir == 2 and self.rightSum < 5)):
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

