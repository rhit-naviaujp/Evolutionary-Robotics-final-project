import iz_eas as eas
import ctrnn

import pybullet as p  
import pyrosim.pyrosim as pyrosim
import pybullet_data
import time   

import numpy as np
import matplotlib.pyplot as plt


duration = 4000                 

nnsize = 8
nn_inputs = 12
motor_outputs = 8

hip_range = 0.8
knee_range = 0.8
max_force = 500

dt = 0.01
TimeConstMin = 0.5
TimeConstMax = 2.0
WeightRange = 2.0
BiasRange = 2.0

def get_robot_inputs(robotId):
    jstates = [p.getJointState(robotId, j)[0] for j in range(p.getNumJoints(robotId))]

    hip_idxs  = [0,2,4,6]
    knee_idxs = [1,3,5,7]

    hips = np.array([jstates[i] for i in hip_idxs]) / hip_range
    knees = np.array([jstates[i] for i in knee_idxs]) / knee_range

    lf = pyrosim.Get_Touch_Sensor_Value_For_Link("lf")
    rf = pyrosim.Get_Touch_Sensor_Value_For_Link("rf")
    df = pyrosim.Get_Touch_Sensor_Value_For_Link("df")
    uf = pyrosim.Get_Touch_Sensor_Value_For_Link("uf")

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
    start_y = p.getBasePositionAndOrientation(robotId)[0][1]
    start_x = p.getBasePositionAndOrientation(robotId)[0][0]
    
    for _ in range(200):
        nn.step(dt, [0]*nn_inputs)
        p.stepSimulation()

    # Simulate both NN and Body
    for i in range(duration):
        
        inputs = get_robot_inputs(robotId)
        nn.step(dt, inputs.tolist())

        motor_norm = nn.out()

        motor_history.append(motor_norm)
        p.stepSimulation()

        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"b_lt", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = motor_norm[0]*hip_range,
                                    maxForce = max_force
                                    )
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"lt_ls", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = motor_norm[1]*knee_range,
                                    maxForce = max_force
                                    )
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"b_rt", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = motor_norm[2]*hip_range,
                                    maxForce = max_force
                                    )
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"rt_rs", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = motor_norm[3]*knee_range,
                                    maxForce = max_force
                                    )
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"b_ut", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = motor_norm[4]*hip_range,
                                    maxForce = max_force
                                    )
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"ut_us", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = motor_norm[5]*knee_range,
                                    maxForce = max_force
                                    )
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"b_dt", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = motor_norm[6]*hip_range,
                                    maxForce = max_force
                                    )
        
        pyrosim.Set_Motor_For_Joint(bodyIndex= robotId, 
                                    jointName=b"dt_ds", 
                                    controlMode = p.POSITION_CONTROL,
                                    targetPosition = motor_norm[7]*knee_range,
                                    maxForce = max_force
                                    )

    # Get final position 
    linkState = p.getLinkState(robotId,0)
    posx_end = linkState[0][0]
    posy_end = linkState[0][1]
    end_y = p.getBasePositionAndOrientation(robotId)[0][1]
    end_x = p.getBasePositionAndOrientation(robotId)[0][0]
    
    

    # at end
    # end_x = p.getBasePositionAndOrientation(robotId)[0][0]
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
generations = 20
batch_size = 10


# Evolve and visualize fitness over generations
for i in range(batch_size):
    physicsClient = p.connect(p.DIRECT) # NEW
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.configureDebugVisualizer(p.COV_ENABLE_GUI,0)
    p.setGravity(0,0,-9.8)

    planeId = p.loadURDF("plane.urdf")
    robotId = p.loadURDF("quadbot.urdf", basePosition=[0,0,6], flags=p.URDF_USE_SELF_COLLISION)

    pyrosim.Prepare_To_Simulate(robotId)
    # ga = eas.Microbial(fitnessFunction, popsize, genesize, recombProb, mutatProb, demeSize, generations)
    ga = eas.ParallelHillClimber(popsize, fitnessFunction, genesize, mutatProb, generations)
    ga.run()
    # ga.showFitness()

    # Get best evolved network
    af,bf,bi,bh = ga.fitStats()

    # Save 
    # np.save("quadbot_%d" %i,bi)
    np.save("quadbatch3/quadbot_%d.npy" % i,bi)
    np.save("quadbatch3/fitness_%d.npy" % i,bf)
    np.save("quadbatch3/history_%d.npy" % i,bh)

    p.disconnect() 


