import iz_eas as eas
import ctrnn

import pybullet as p  
import pyrosim.pyrosim as pyrosim
import pybullet_data
import time   

import numpy as np
import matplotlib.pyplot as plt

physicsClient = p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.configureDebugVisualizer(p.COV_ENABLE_GUI,0)
p.setGravity(0,0,-9.8)

planeId = p.loadURDF("plane.urdf")
robotId = p.loadURDF("snake.urdf", basePosition=[0,0,0.3], flags=p.URDF_USE_SELF_COLLISION)#_EXCLUDE_PARENT)
pyrosim.Prepare_To_Simulate(robotId)

p.resetDebugVisualizerCamera(
    cameraDistance=20.0,       # "Zoom out" — larger = farther away
    cameraYaw=45,             # Rotate around z-axis
    cameraPitch=-30,          # Look downward (negative = look from above)
    cameraTargetPosition=[0, 0, 0.5]  # Focus point (center of your robot)
)


duration = 10000
t = np.linspace(0,1,num=duration)

nnsize = 50
motor_outputs = 6

dt = 0.01
TimeConstMin = 1.0
TimeConstMax = 2.0
WeightRange = 10.0
BiasRange = 10.0

def fitnessFunction(genotype):

    nn = ctrnn.CTRNN(nnsize,0,motor_outputs)
    nn.setParameters(genotype,WeightRange,BiasRange,TimeConstMin,TimeConstMax)
    nn.initializeState(np.zeros(nnsize))


    output = np.zeros((duration,nnsize))
    motorout = np.zeros((duration,motor_outputs))

    linkState = p.getLinkState(robotId,0)
    posx_start = linkState[0][0]
    posy_start = linkState[0][1]

    # for i in range(duration):
    #     nn.step(dt,[])

    for i in range(duration):
        nn.step(dt,[])
        output[i] = nn.Output
        motorout[i] = nn.out()
        motoroutput = nn.out()
        p.stepSimulation()

        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"0_1", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = (motoroutput[0]*2-1),
                                    maxForce = 500
                                    )
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"1_2", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition =  (motoroutput[1]*2-1),
                                    maxForce = 500
                                    )    
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"2_3", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = (motoroutput[2]*2-1),
                                    maxForce = 500
                                    )
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"3_4", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition =  (motoroutput[3]*2-1),
                                    maxForce = 500
                                    )    
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"4_5", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = (motoroutput[4]*2-1),
                                    maxForce = 500
                                    )
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"5_6", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition =  (motoroutput[5]*2-1),
                                    maxForce = 500
                                    )   
         
        
        time.sleep(1/1000) # NEW 

    linkState = p.getLinkState(robotId,0)
    posx_end = linkState[0][0]
    posy_end = linkState[0][1]

    distance = np.sqrt((posx_start - posx_end)**2 + (posy_start - posy_end)**2)
    print(distance)

    return distance, output, motorout

# Load
best = np.load("coolsnake.npy")
fit, output, motorout = fitnessFunction(best)
print(fit)

p.disconnect() 

# Plot activity
# plt.plot(output,alpha=0.5)
plt.plot(motorout.T[0],'k', label = 'motor[0]')
plt.plot(motorout.T[1],'k:', label = 'motor[1]')
plt.plot(motorout.T[2],'r', label = 'motor[2]')
plt.plot(motorout.T[3],'r:', label = 'motor[3]')
plt.plot(motorout.T[4],'b', label = 'motor[4]')
plt.plot(motorout.T[5],'b:', label = 'motor[5]')
plt.legend()
plt.xlabel("Time")
plt.ylabel("Output")
plt.title("Motor Activations")
plt.show()
