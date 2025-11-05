import iz_eas as eas
import ctrnn

import pybullet as p  
import pyrosim.pyrosim as pyrosim
import pybullet_data
import time   

import numpy as np
import matplotlib.pyplot as plt

# physicsClient = p.connect(p.GUI) 
# physicsClient = p.connect(p.DIRECT) # NEW
# p.setAdditionalSearchPath(pybullet_data.getDataPath())
# p.configureDebugVisualizer(p.COV_ENABLE_GUI,0)
# p.setGravity(0,0,-9.8)

# planeId = p.loadURDF("plane.urdf")
# robotId = p.loadURDF("snake.urdf", basePosition=[0,0,0.3], flags=p.URDF_USE_SELF_COLLISION)

# pyrosim.Prepare_To_Simulate(robotId)

# transient = 1000
duration = 3000                 

nnsize = 50
nn_inputs = 0
motor_outputs = 6

dt = 0.01
TimeConstMin = 1.0
TimeConstMax = 2.0
WeightRange = 10.0
BiasRange = 10.0

def reset_robot(robotId, base_pos=[1.25/2,0,0.1], base_orn=[0,0,0,1]):
    # Reset base position and orientation
    p.resetBasePositionAndOrientation(robotId, base_pos, base_orn)

    # zero out velocity
    p.resetBaseVelocity(robotId, [0,0,0], [0,0,0])

    # Reset all joint angles and velocities
    num_joints = p.getNumJoints(robotId)
    for j in range(num_joints):
        p.resetJointState(robotId, j, targetValue=0.0, targetVelocity=0.0)
        
def fitnessFunction(genotype):
    # Reset joints / Reset the coordinates the body 
    reset_robot(robotId)
    nn = ctrnn.CTRNN(nnsize,nn_inputs,motor_outputs)
    nn.setParameters(genotype,WeightRange,BiasRange,TimeConstMin,TimeConstMax)
    nn.initializeState(np.zeros(nnsize))

    # Test period
    # Get starting position
    linkState = p.getLinkState(robotId,0)
    posx_start = linkState[0][0]
    posy_start = linkState[0][1]

    # Simulate both NN and Body
    for i in range(duration):
        # joint_angles = [p.getJointState(robotId, j)[0] for j in range(p.getNumJoints(robotId))]
        # nn.step(dt, joint_angles)
        nn.step(dt,[])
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
        
        #time.sleep(1/60) # NEW 

    # Get final position 
    linkState = p.getLinkState(robotId,0)
    posx_end = linkState[0][0]
    posy_end = linkState[0][1]

    distance = np.sqrt((posx_start - posx_end)**2 + (posy_start - posy_end)**2)
    return distance 

# EA Params
popsize = 50
genesize = nn_inputs*nnsize + nnsize*nnsize + 2*nnsize + motor_outputs*nnsize # last one is for the output weights 
recombProb = 0.5
mutatProb = 0.1
demeSize = 2
generations = 20
batch_size = 5


# Evolve and visualize fitness over generations
for i in range(batch_size):
    physicsClient = p.connect(p.DIRECT) # NEW
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.configureDebugVisualizer(p.COV_ENABLE_GUI,0)
    p.setGravity(0,0,-9.8)

    planeId = p.loadURDF("plane.urdf")
    robotId = p.loadURDF("snake.urdf", basePosition=[0,0,0.3], flags=p.URDF_USE_SELF_COLLISION)

    pyrosim.Prepare_To_Simulate(robotId)
    # ga = eas.Microbial(fitnessFunction, popsize, genesize, recombProb, mutatProb, demeSize, generations)
    ga = eas.ParallelHillClimber(popsize, fitnessFunction, genesize, mutatProb, generations)
    ga.run()
    ga.showFitness()

    # Get best evolved network
    af,bf,bi = ga.fitStats()

    # Save 
    np.save("nosense_%d.npy" % i,bi)

    p.disconnect() 


