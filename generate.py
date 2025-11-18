import pyrosim.pyrosim as pyrosim


def World(n,xnum,ynum):
    pyrosim.Start_SDF("boxes.sdf")
    for x in range(xnum):
        for y in range(ynum):
            
            for i in range(n):
                s = 1 - i/n
                pyrosim.Send_Cube(name="Box", pos=[x,y,0.5 + i] , size=[s,s,s])
    pyrosim.End()

sw = 1
sl = 3
sh = sw

tw = sw
tl = 4
th = sh

bw = 1.5
bl = 1.5
bh = 3

fw = 1
fl = fw
fh = 0.5

offset = 0.5

def QuadBot():
    pyrosim.Start_URDF("quadbot.urdf")
    pyrosim.Send_Cube(name="body", pos=[0,0,sh+bh/2+offset], size=[bw,bl,bh])
    pyrosim.Send_Joint(name="b_lt", parent="body", child="lt", type="revolute", position=[-bw/2, 0, sh+offset], jointAxis="0 1 0")
    pyrosim.Send_Cube(name="lt", pos=[-tl/2, 0, -tw/2], size=[tl, th, tw])
    pyrosim.Send_Joint(name="lt_ls", parent="lt", child="ls", type="revolute", position=[-tl, 0, -tw], jointAxis="0 1 0")
    pyrosim.Send_Cube(name="ls", pos=[-sh/2, 0, -sl/2], size = [sh,sw,sl])
    pyrosim.Send_Joint(name="ls_lf", parent="ls", child="lf", type="revolute", position=[0, 0, -sl], jointAxis="0 1 0")
    pyrosim.Send_Cube(name="lf", pos=[-sh/2, 0,-fh/2], size = [fw, fl, fh])
    
    pyrosim.Send_Joint(name="b_rt", parent="body", child="rt", type="revolute", position=[bw/2, 0, sh+offset], jointAxis="0 1 0")
    pyrosim.Send_Cube(name="rt", pos=[tl/2, 0, -tw/2], size = [tl, th, tw])
    pyrosim.Send_Joint(name="rt_rs", parent="rt", child="rs", type="revolute", position=[tl, 0, -tw], jointAxis="0 1 0")
    pyrosim.Send_Cube(name="rs", pos=[sh/2, 0, -sl/2], size = [sh, sw, sl])
    pyrosim.Send_Joint(name="rs_rf", parent="rs", child="rf", type="revolute", position=[0, 0, -sl], jointAxis="0 1 0")
    pyrosim.Send_Cube(name="rf", pos=[sh/2, 0,-fh/2], size = [fw, fl, fh])
    
    pyrosim.Send_Joint(name="b_ut", parent="body", child="ut", type="revolute", position=[0, bl/2, sh+offset], jointAxis="1 0 0")
    pyrosim.Send_Cube(name="ut", pos=[0, tl/2, -tw/2], size = [th, tl, tw])
    pyrosim.Send_Joint(name="ut_us", parent="ut", child="us", type="revolute", position=[0, tl, -tw], jointAxis="1 0 0")
    pyrosim.Send_Cube(name="us", pos=[0, sh/2, -sl/2], size = [sw, sh, sl])
    pyrosim.Send_Joint(name="us_uf", parent="us", child="uf", type="revolute", position=[0, 0, -sl], jointAxis="0 1 0")
    pyrosim.Send_Cube(name="uf", pos=[0, sh/2,-fh/2], size = [fw, fl, fh])
    
    pyrosim.Send_Joint(name="b_dt", parent="body", child="dt", type="revolute", position=[0, -bl/2, sh+offset], jointAxis="1 0 0")
    pyrosim.Send_Cube(name="dt", pos=[0, -tl/2, -tw/2], size = [th, tl, tw])
    pyrosim.Send_Joint(name="dt_ds", parent="dt", child="ds", type="revolute", position=[0, -tl, -tw], jointAxis="1 0 0")
    pyrosim.Send_Cube(name="ds", pos=[0, -sh/2, -sl/2], size = [sw, sh, sl])
    pyrosim.Send_Joint(name="ds_df", parent="ds", child="df", type="revolute", position=[0, 0, -sl], jointAxis="1 0 0")
    pyrosim.Send_Cube(name="df", pos=[0, -sh/2, -fh/2], size = [fw, fl, fh])
    
    pyrosim.End()







def Robot():
    pyrosim.Start_URDF("robot.urdf")
    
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

n_links = 9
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
# QuadBot()
#World(10,5,5)

