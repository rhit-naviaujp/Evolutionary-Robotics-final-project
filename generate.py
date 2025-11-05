import pyrosim.pyrosim as pyrosim


def World(n,xnum,ynum):
    pyrosim.Start_SDF("boxes.sdf")
    for x in range(xnum):
        for y in range(ynum):
            
            for i in range(n):
                s = 1 - i/n
                pyrosim.Send_Cube(name="Box", pos=[x,y,0.5 + i] , size=[s,s,s])
    pyrosim.End()

def Robot():
    pyrosim.Start_URDF("robot1.urdf")
    
    pyrosim.Send_Cube(name="0", pos=[0,0,0.5] , size=[1,1,1])
    pyrosim.Send_Joint(name="0_1", parent="0", child="1", type = "revolute", position=[0.5,0.5,1]) #Revolute means you set angle and it will adopt that angle
    pyrosim.Send_Cube(name="1", pos=[0.5,0.5,0.5] , size=[1,1,1])
    pyrosim.Send_Joint(name="1_2", parent="1", child="2", type = "revolute", position=[1,0,0]) #Revolute means you set angle and it will adopt that angle
    pyrosim.Send_Cube(name="2", pos=[0.5,-0.5,-0.5] , size=[1,1,1])
    pyrosim.Send_Joint(name="2_3", parent="2", child="3", type = "revolute", position=[0,1,0]) #Revolute means you set angle and it will adopt that angle
    pyrosim.Send_Cube(name="3", pos=[0,0.5,-0.5] , size=[1,1,1])
    pyrosim.Send_Joint(name="3_4", parent="3", child="4", type = "revolute", position=[-1,0,0]) #Revolute means you set angle and it will adopt that angle
    pyrosim.Send_Cube(name="4", pos=[-0.5,0.5,-0.5] , size=[1,1,1])


    pyrosim.End()

# def Snake():
#     pyrosim.Start_URDF("snake.urdf")
    
#     for i in range(6):
#         pyrosim.Send_Cube(name=f"{i}", pos=[0.5*i,0,0.1], size=[0.5,0.1,0.1])
#         if i > 0:
#             pyrosim.Send_Joint(name=f"{i-1}_{i}", parent=f"{i-1}", child=f"{i}", type="revolute", position=[0.5*i-0.25,0,0.1])
#     pyrosim.End()

n_links = 7
link_length = 1.25
link_width = 1
link_height = 0.1
link_radius = 0.25

def Snake():
    # First segment: base link
    pyrosim.Start_URDF("snake.urdf")
    pyrosim.Send_Cube(name="0", pos=[link_length/2,0,link_height], size=[link_length, link_width*2, link_height*2])
    pyrosim.Send_Joint(
            name="0_1",
            parent="0",
            child="1",
            type="revolute",
            position=[link_length, 0, link_height]  
        )
    pyrosim.Send_Cube(
            name="1",
            pos=[link_length/2, 0, 0],  
            size=[link_length, link_width*2, link_height*2]
        )
    # Build the chain
    for i in range(2, n_links):
        parent = str(i-1)
        child = str(i)
        joint_name = f"{parent}_{child}"

        
        pyrosim.Send_Joint(
            name=joint_name,
            parent=parent,
            child=child,
            type="revolute",
            position=[link_length, 0, 0]  
        )

        
        pyrosim.Send_Cube(
            name=child,
            pos=[link_length/2, 0, 0],  
            size=[link_length, link_width*2, link_height*2]
        )
    
    pyrosim.End()
    
Snake()
# Robot()
#World(10,5,5)
