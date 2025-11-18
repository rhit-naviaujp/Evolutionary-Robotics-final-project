import pybullet as p  
import pyrosim.pyrosim as pyrosim
import pybullet_data
import numpy as np
import matplotlib.pyplot as plt
import time   

physicsClient = p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())

p.configureDebugVisualizer(p.COV_ENABLE_GUI,0)
p.setGravity(0,0,-9.8)
planeID = p.loadURDF("plane.urdf")
# robotID = p.loadURDF("robot1.urdf")
# snakeID = p.loadURDF("snake.urdf", basePosition=[0,0,0.5])
# time.sleep(1)
# pyrosim.Prepare_To_Simulate(snakeID)
# for i in range(2000):
#     p.stepSimulation()  # settle constraints with no gravity
# p.setGravity(0,0,-9.8)

snakeID = p.loadURDF("snake.urdf", basePosition=[0,0,0.3])
robotID = p.loadURDF("robot.urdf", basePosition=[5,5,0.3])
# p.changeDynamics(snakeID, -1, restitution=0, linearDamping=0.04, angularDamping=0.04)
# p.changeDynamics(planeID, -1, restitution=0)

pyrosim.Prepare_To_Simulate(snakeID)
# pyrosim.Prepare_To_Simulate(robotID)

# p.setPhysicsEngineParameter(numSolverIterations=100)
# for _ in range(60):
#     p.stepSimulation()
numlinks = p.getNumJoints(snakeID)
# for j in range(p.getNumJoints(snakeID)):
#     print(p.getJointInfo(snakeID, j)[0:2], p.getJointState(snakeID, j)[0])

# print("Pyrosim joints:", pyrosim.jointNamesToIndices)
# for i in range(p.getNumJoints(snakeID)):
#     info = p.getJointInfo(snakeID, i)
#     print(f"Joint {i}: name = {info[1].decode('utf-8')}")
duration = 10000
t = np.linspace(0,1,num=duration)
x = 4

# tp = np.sin(t*2*np.pi) *np.pi/4
# tp1 = np.zeros(duration)
# tp2 = np.zeros(duration)
posx = np.zeros((numlinks,duration))
posy = np.zeros((numlinks,duration))
posz = np.zeros((numlinks,duration))

c01 = np.zeros(duration)
c12 = np.zeros(duration)
c23 = np.zeros(duration)
c34 = np.zeros(duration)
c45 = np.zeros(duration)
c56 = np.zeros(duration)

legsensor = np.zeros(duration)
# linkstates = np.empty(numlinks)
linkState = p.getLinkState(snakeID,0)
posx_start = linkState[0][0]
posy_start = linkState[0][1]
for i in range(duration):
    p.stepSimulation()
    
    # tp1[i] = np.sin(x * t[i]*2*np.pi) * np.pi/4
    # tp2[i] = np.cos(x * t[i]*2*np.pi) * np.pi/4
    c01[i] = np.cos(x * t[i]*2*np.pi + 1 * np.pi/6)
    c12[i] = np.cos(x * t[i]*2*np.pi + 3 * np.pi/6)
    c23[i] = np.cos(x * t[i]*2*np.pi + 5 * np.pi/6)
    c34[i] = np.cos(x * t[i]*2*np.pi + 7 * np.pi/6)
    c45[i] = np.cos(x * t[i]*2*np.pi + 9 * np.pi/6)
    c56[i] = np.cos(x * t[i]*2*np.pi + 11 * np.pi/6)
    
    # Snake movements
    pyrosim.Set_Motor_For_Joint(bodyIndex = snakeID, 
                                jointName=b'0_1', 
                                controlMode = p.POSITION_CONTROL,
                                targetPosition= c01[i],
                                maxForce = 500)
    pyrosim.Set_Motor_For_Joint(bodyIndex = snakeID, 
                                jointName=b'1_2', 
                                controlMode = p.POSITION_CONTROL,
                                targetPosition= c12[i],
                                maxForce = 500)
    pyrosim.Set_Motor_For_Joint(bodyIndex = snakeID, 
                                jointName=b'2_3', 
                                controlMode = p.POSITION_CONTROL,
                                targetPosition= c23[i],
                                maxForce = 500)
    pyrosim.Set_Motor_For_Joint(bodyIndex = snakeID, 
                                jointName=b'3_4', 
                                controlMode = p.POSITION_CONTROL,
                                targetPosition= c34[i],
                                maxForce = 500)
    pyrosim.Set_Motor_For_Joint(bodyIndex = snakeID, 
                                jointName=b'4_5', 
                                controlMode = p.POSITION_CONTROL,
                                targetPosition= c45[i],
                                maxForce = 500)
    pyrosim.Set_Motor_For_Joint(bodyIndex = snakeID, 
                                jointName=b'5_6', 
                                controlMode = p.POSITION_CONTROL,
                                targetPosition= c56[i],
                                maxForce = 500)
    
    # Robot movements
    pyrosim.Set_Motor_For_Joint(bodyIndex = robotID, 
                                jointName=b'0_1', 
                                controlMode = p.POSITION_CONTROL,
                                targetPosition= c01[i],
                                maxForce = 500)
    pyrosim.Set_Motor_For_Joint(bodyIndex = robotID, 
                                jointName=b'1_2', 
                                controlMode = p.POSITION_CONTROL,
                                targetPosition= c12[i],
                                maxForce = 500)
    pyrosim.Set_Motor_For_Joint(bodyIndex = robotID, 
                                jointName=b'2_3', 
                                controlMode = p.POSITION_CONTROL,
                                targetPosition= c23[i],
                                maxForce = 500)
    pyrosim.Set_Motor_For_Joint(bodyIndex = robotID, 
                                jointName=b'3_4', 
                                controlMode = p.POSITION_CONTROL,
                                targetPosition= c34[i],
                                maxForce = 500)
    legsensor[i] = pyrosim.Get_Touch_Sensor_Value_For_Link("0")
    for j in range(numlinks):
        linkstate = p.getLinkState(snakeID, j)
        posx[j][i] = linkstate[0][0]
        posy[j][i] = linkstate[0][1]
        posz[j][i] = linkstate[0][2]

    time.sleep(1/1000)
linkState = p.getLinkState(snakeID,0)
posx_end = linkState[0][0]
posy_end = linkState[0][1]

distance = np.sqrt((posx_start - posx_end)**2 + (posy_start - posy_end)**2)
print(distance)
p.disconnect() 

plt.figure()
plt.plot(c01, label="0_1 Motor")
plt.plot(c12, label="1_2 Motor")
plt.plot(c23, label="2_3 Motor")
plt.plot(c34, label="3_4 Motor")
plt.plot(c45, label="4_5 Motor")
plt.plot(c56, label="5_6 Motor")
plt.xlabel("Duration")
plt.ylabel("Motor Activation")
plt.title("Snake Robot Motor Activations")
plt.legend()
plt.figure()
plt.plot(posx[0],label="x-pos")
plt.plot(posy[0],label="y-pos")
plt.plot(posz[0],label="z-pos")
plt.xlabel("Duration")
plt.ylabel("Position")
plt.title("Cartesian Position of Snake Head")
plt.legend()

plt.show()