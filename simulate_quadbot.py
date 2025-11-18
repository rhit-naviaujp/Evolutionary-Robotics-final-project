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
robotId = p.loadURDF("quadbot.urdf", basePosition=[0,0,6], flags=p.URDF_USE_SELF_COLLISION)#_EXCLUDE_PARENT)
pyrosim.Prepare_To_Simulate(robotId)

p.resetDebugVisualizerCamera(
    cameraDistance=20.0,       # "Zoom out" — larger = farther away
    cameraYaw=45,             # Rotate around z-axis
    cameraPitch=-50,          # Look downward (negative = look from above)
    cameraTargetPosition=[0, 0, 0.5]  # Focus point (center of your robot)
)


duration = 5000
t = np.linspace(0,1,num=duration)
x=2
feet = np.zeros((4, duration))

nnsize = 8
nn_inputs = 12
motor_outputs = 8

hip_range = 0.8
knee_range = 1.2
max_force = 500

dt = 0.01
TimeConstMin = 0.5
TimeConstMax = 2.0
WeightRange = 2.0
BiasRange = 2.0

def get_robot_inputs(robotId):
    # read joint angles in fixed order and normalize
    jstates = [p.getJointState(robotId, j)[0] for j in range(p.getNumJoints(robotId))]
    # adjust indices to match your URDF ordering (example)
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
    start_x = p.getBasePositionAndOrientation(robotId)[0][0]
    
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
        time.sleep(1/1000) # NEW 


    # Get final position 
    linkState = p.getLinkState(robotId,0)
    posx_end = linkState[0][0]
    posy_end = linkState[0][1]
    
    

    # at end
    end_x = p.getBasePositionAndOrientation(robotId)[0][0]
    dx = end_x - start_x
    avg_speed = dx / (duration * dt)   # m/s

    # upright penalty
    _, base_orn = p.getBasePositionAndOrientation(robotId)
    pitch, roll = p.getEulerFromQuaternion(base_orn)[1], p.getEulerFromQuaternion(base_orn)[0]
    orient_pen = 0.5*(abs(pitch) + abs(roll))
    height = p.getBasePositionAndOrientation(robotId)[0][2]
    height_bonus = max(0, height - 0.18)

    # motor activity bonus
    motor_history = np.array(motor_history)
    motor_std = np.std(motor_history, axis=0).mean()
    
    distance = np.sqrt((posx_start - posx_end)**2 + (posy_start - posy_end)**2)

    
    fitness = 10*distance + 10*avg_speed #+ 0*height_bonus + motor_std - 0*orient_pen


    return float(fitness)

# Load
best = np.load("bothbatch1/both_0.npy")
# best = np.load("best_genotype.npy")
# best = np.load("quadbot_0.npy")


fit = fitnessFunction(best)
print(fit)

p.disconnect() 

# plt.plot(feet[0],'k', label = 'motor[0]')
# plt.plot(feet[1],'k:', label = 'motor[1]')
# plt.plot(feet[2],'r', label = 'motor[2]')
# plt.plot(feet[3],'r:', label = 'motor[3]')

# Plot activity
# plt.plot(output,alpha=0.5)
# plt.plot(motorout.T[0],'k', label = 'motor[0]')
# plt.plot(motorout.T[1],'k:', label = 'motor[1]')
# plt.plot(motorout.T[2],'r', label = 'motor[2]')
# plt.plot(motorout.T[3],'r:', label = 'motor[3]')
# plt.plot(motorout.T[4],'b', label = 'motor[4]')
# plt.plot(motorout.T[5],'b:', label = 'motor[5]')
# plt.legend()
# plt.xlabel("Time")
# plt.ylabel("Output")
# plt.title("Motor Activations")
# plt.show()
