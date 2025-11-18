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
duration = 4000                 

nnsize = 8
nn_inputs = 12
motor_outputs = 8

hip_range = np.pi/3
knee_range = np.pi/3
max_force = 150

dt = 0.01
TimeConstMin = 0.5
TimeConstMax = 2.0
WeightRange = 2.0
BiasRange = 2.0

# physicsClient = p.connect(p.DIRECT) # NEW
# p.setAdditionalSearchPath(pybullet_data.getDataPath())
# p.configureDebugVisualizer(p.COV_ENABLE_GUI,0)
# p.setGravity(0,0,-9.8)

# planeId = p.loadURDF("plane.urdf")
# robotId = p.loadURDF("quadbot.urdf", basePosition=[0,0,5], flags=p.URDF_USE_SELF_COLLISION)

# pyrosim.Prepare_To_Simulate(robotId)

def get_robot_inputs(robotId):
    # read joint angles in fixed order and normalize
    jstates = [p.getJointState(robotId, j)[0] for j in range(p.getNumJoints(robotId))]
    # adjust indices to match your URDF ordering (example)
    hip_idxs  = [0,2,4,6]
    knee_idxs = [1,3,5,7]

    hips = np.array([jstates[i] for i in hip_idxs]) / hip_range
    knees = np.array([jstates[i] for i in knee_idxs]) / knee_range

    lf = pyrosim.Get_Touch_Sensor_Value_For_Link("0")
    rf = pyrosim.Get_Touch_Sensor_Value_For_Link("2")
    df = pyrosim.Get_Touch_Sensor_Value_For_Link("4")
    uf = pyrosim.Get_Touch_Sensor_Value_For_Link("6")

    inputs = np.concatenate([hips, knees, [lf, rf, uf, df]])

    # pad or truncate to nn_inputs
    if len(inputs) < nn_inputs:
        inputs = np.pad(inputs, (0, nn_inputs - len(inputs)))
    else:
        inputs = inputs[:nn_inputs]
    return inputs

def reset_robot(robotId, base_pos=[0,0,6], base_orn=[0,0,0,1]):
    # Reset base position and orientation
    p.resetBasePositionAndOrientation(robotId, base_pos, base_orn)

    # zero out velocity
    p.resetBaseVelocity(robotId, [0,0,0], [0,0,0])

    # Reset all joint angles and velocities
    num_joints = p.getNumJoints(robotId)
    for j in range(num_joints):
        p.resetJointState(robotId, j, targetValue=0.0, targetVelocity=0.0)
        
def fitnessFunction(genotype):
    # Reload the robot fresh EACH time
    p.resetSimulation()
    p.setGravity(0,0,-9.8)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())

    planeId = p.loadURDF("plane.urdf")
    robotId = p.loadURDF("snake.urdf", basePosition=[0,0,6], flags=p.URDF_USE_SELF_COLLISION)

    pyrosim.Prepare_To_Simulate(robotId)
    # reset_robot(robotId)
    # Reset joints / Reset the coordinates the body 
    
    reset_robot(robotId)
    nn = ctrnn.CTRNN(nnsize,nn_inputs,motor_outputs)
    nn.setParameters(genotype,WeightRange,BiasRange,TimeConstMin,TimeConstMax)
    # nn.initializeState(np.zeros(nnsize))
    nn.initializeState(np.random.uniform(-0.1, 0.1, nnsize))

    # Test period
    # Get starting position
    linkState = p.getLinkState(robotId,0)
    posx_start = linkState[0][0]
    posy_start = linkState[0][1]
    motor_history = []
    # track start time pos earlier:
    start_x = p.getBasePositionAndOrientation(robotId)[0][0]
    start_y = p.getBasePositionAndOrientation(robotId)[0][1]

    
    for _ in range(200):
        # joint_angles = [p.getJointState(robotId, j)[0] for j in range(p.getNumJoints(robotId))]
        nn.step(dt, [0]*nn_inputs)
        p.stepSimulation()

    # Simulate both NN and Body
    for i in range(duration):
    #     joint_angles = [p.getJointState(robotId, j)[0] for j in range(p.getNumJoints(robotId))]
    #     nn.step(dt, joint_angles)
        # nn.step(dt,joint_angles)
        
        inputs = get_robot_inputs(robotId)
        nn.step(dt, inputs.tolist())
        # motor_raw = nn.out()
        # motor_norm = np.tanh(motor_raw)
        motor_norm = nn.out()

        motor_history.append(motor_norm)
        p.stepSimulation()

        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"0_1", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = motor_norm[0]*hip_range,
                                    maxForce = max_force
                                    )
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"1_2", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = motor_norm[1]*knee_range,
                                    maxForce = max_force
                                    )
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"2_3", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = motor_norm[2]*hip_range,
                                    maxForce = max_force
                                    )
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"3_4", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = motor_norm[3]*knee_range,
                                    maxForce = max_force
                                    )
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"4_5", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = motor_norm[4]*hip_range,
                                    maxForce = max_force
                                    )
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"5_6", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = motor_norm[5]*knee_range,
                                    maxForce = max_force
                                    )
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"6_7", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = motor_norm[6]*hip_range,
                                    maxForce = max_force
                                    )
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"7_8", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = motor_norm[7]*knee_range,
                                    maxForce = max_force
                                    )
        # time.sleep(1/1000)

    # Get final position 
    linkState = p.getLinkState(robotId,0)
    posx_end = linkState[0][0]
    posy_end = linkState[0][1]
    
    

    # at end
    end_x = p.getBasePositionAndOrientation(robotId)[0][0]
    end_y = p.getBasePositionAndOrientation(robotId)[0][1]

    dx = end_x - start_x
    avg_speed = dx / (duration * dt)   # m/s


    # motor activity bonus
    motor_history = np.array(motor_history)

    
    distance = np.sqrt((start_x - end_x)**2 + (start_y - end_y)**2)

    
    fitness = 10*distance + 10*avg_speed 


    return float(fitness)

# EA Params
popsize = 15
genesize = nnsize*nnsize + nn_inputs*nnsize + nnsize*motor_outputs + 2*nnsize
recombProb = 0.5
mutatProb = 0.2
demeSize = 5
generations =20
batch_size = 5


# Evolve and visualize fitness over generations
for i in range(batch_size):
    physicsClient = p.connect(p.DIRECT) # NEW
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.configureDebugVisualizer(p.COV_ENABLE_GUI,0)
    p.setGravity(0,0,-9.8)

    planeId = p.loadURDF("plane.urdf")
    robotId = p.loadURDF("snake.urdf", basePosition=[0,0,6], flags=p.URDF_USE_SELF_COLLISION)

    pyrosim.Prepare_To_Simulate(robotId)
    
    # bestfit = np.load("snakebatch2/fitness_0.npy")
    # print(bestfit)
  
    # best = np.load("snakebatch2/snake_0.npy")


    # fit = fitnessFunction(best)
    # print(fit)
    # ga = eas.Microbial(fitnessFunction, popsize, genesize, recombProb, mutatProb, demeSize, generations)
    ga = eas.ParallelHillClimber(popsize, fitnessFunction, genesize, mutatProb, generations)
    ga.run()
    # ga.showFitness()

    # Get best evolved network
    af,bf,bi,bh = ga.fitStats()

    # Save 
    # np.save("snake_%d.npy" % i, bi)
    np.save("snakebatch3/snake_%d.npy" % i,bi)
    np.save("snakebatch3/fitness_%d.npy" % i,bf)
    np.save("snakebatch3/history_%d.npy" % i,bh)

    p.disconnect() 


