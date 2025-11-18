"""
Unified genotype evolution across quadbot and snake bodies.
The same CTRNN genotype controls both bodies. The fitness is:
      F = sqrt(Fsnake*Fquad)
"""

import iz_eas as eas
import ctrnn
import pybullet as p
import pyrosim.pyrosim as pyrosim
import pybullet_data
import numpy as np
import time


# Parameters

NN_SIZE = 8
NN_INPUTS = 12
NN_OUTPUTS = 8

DT = 0.01
DURATION = 4000

TIME_CONST_MIN = 0.5
TIME_CONST_MAX = 2.0
WEIGHT_RANGE  = 2.0
BIAS_RANGE    = 2.0

MAX_FORCE = 500



def evaluate_body(urdf_name, joint_map, sensor_map, hip_range, knee_range, genotype):
    """
    Runs one trial (quadbot or snake) and returns fitness.
    joint_map: list of tuples → (joint_name_bytes, is_hip)
    sensor_map: list of link names (strings)
    """

    
    physicsClient = p.connect(p.DIRECT)
    p.resetSimulation()
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0,0,-9.8)

    p.loadURDF("plane.urdf")
    robotId = p.loadURDF(urdf_name, basePosition=[0,0,6], flags=p.URDF_USE_SELF_COLLISION)

    pyrosim.Prepare_To_Simulate(robotId)

    
    nn = ctrnn.CTRNN(NN_SIZE, NN_INPUTS, NN_OUTPUTS)
    nn.setParameters(genotype, WEIGHT_RANGE, BIAS_RANGE, TIME_CONST_MIN, TIME_CONST_MAX)
    nn.initializeState(np.random.uniform(-0.1,0.1,NN_SIZE))

    # Get Inputs
    def get_inputs():
        joint_states = [p.getJointState(robotId, j)[0] for j in range(p.getNumJoints(robotId))]

        hips = []
        knees = []

        for (jname, is_hip, jid) in joint_map:
            angle = p.getJointState(robotId, jid)[0]
            if is_hip:
                hips.append(angle / hip_range)
            else:
                knees.append(angle / knee_range)

        touches = []
        for link in sensor_map:
            try:
                touches.append(pyrosim.Get_Touch_Sensor_Value_For_Link(link))
            except:
                touches.append(0.0)

        vec = np.array(hips + knees + touches)
        if len(vec) < NN_INPUTS:
            vec = np.pad(vec,(0,NN_INPUTS-len(vec)))
        return vec[:NN_INPUTS]

    # Start
    start_x = p.getBasePositionAndOrientation(robotId)[0][0]
    start_y = p.getBasePositionAndOrientation(robotId)[0][1]


    # Transient
    for _ in range(200):
        nn.step(DT, np.zeros(NN_INPUTS))
        p.stepSimulation()

    # Simulation
    for _ in range(DURATION):
        inputs = get_inputs()
        nn.step(DT, inputs.tolist())
        out = nn.out()

        # apply motors
        for idx, (jname,is_hip,jid) in enumerate(joint_map):
            rng = hip_range if is_hip else knee_range
            pyrosim.Set_Motor_For_Joint(
                bodyIndex=robotId,
                jointName=jname,
                controlMode=p.POSITION_CONTROL,
                targetPosition=out[idx]*rng,
                maxForce=MAX_FORCE
            )

        p.stepSimulation()

    # Fitness
    linkState = p.getLinkState(robotId,0)
    end_y = p.getBasePositionAndOrientation(robotId)[0][1]
    end_x = p.getBasePositionAndOrientation(robotId)[0][0]
    dx = end_x - start_x
    avg_speed = dx / (DURATION * DT)
    distance = np.sqrt((start_x - end_x)**2 + (start_y - end_y)**2)

    fitness = 10*distance + 10*avg_speed

    p.disconnect()
    return float(fitness)
    

# Total Fitness

def unified_fitness(genotype):

    # Quadbot Body
    quadbot_joints = [
        (b"b_lt", True,  0),
        (b"lt_ls", False,1),
        (b"b_rt", True,  2),
        (b"rt_rs", False,3),
        (b"b_ut", True,  4),
        (b"ut_us", False,5),
        (b"b_dt", True,  6),
        (b"dt_ds", False,7),
    ]
    
    quadbot_sensors = ["lf","rf","uf","df"]

    F_quad = evaluate_body(
        urdf_name="quadbot.urdf",
        joint_map=quadbot_joints,
        sensor_map=quadbot_sensors,
        hip_range=0.8,
        knee_range=0.8,
        genotype=genotype
    )

    # Snake Body
    snake_joints = [
        (b"0_1", True,  0),
        (b"1_2", False, 1),
        (b"2_3", True,  2),
        (b"3_4", False,3),
        (b"4_5", True,  4),
        (b"5_6", False,5),
        (b"6_7", True,  6),
        (b"7_8", False,7),
    ]
    
    snake_sensors = ["0","2","4","6"]

    F_snake = evaluate_body(
        urdf_name="snake.urdf",
        joint_map=snake_joints,
        sensor_map=snake_sensors,
        hip_range=np.pi/3,
        knee_range=np.pi/3,
        genotype=genotype
    )

    # Geometric mean for fitness
    return np.sqrt(F_quad*F_snake)



# Evolution

popsize   = 20
genesize  = NN_SIZE*NN_SIZE + NN_INPUTS*NN_SIZE + NN_SIZE*NN_OUTPUTS + 2*NN_SIZE
mut_prob  = 0.2
gens      = 30
batch_size = 5
for i in range(batch_size):
    ga = eas.ParallelHillClimber(popsize, unified_fitness, genesize, mut_prob, gens)
    ga.run()

    af, bf, bi, bh = ga.fitStats()
    # np.save("best_genotype.npy", bi)
    np.save("bothbatch1/both_%d.npy" % i,bi)
    np.save("bothbatch1/fitness_%d.npy" % i,bf)
    np.save("bothbatch1/history_%d.npy" % i,bh)

    # print("Done %d Best fitness: %.4f" % (i,bf))
