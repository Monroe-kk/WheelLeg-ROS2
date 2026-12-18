#!/usr/bin/env python3
"""Generate the inspection variant from the installed wheelleg_1 CAD assembly."""
import sys
import subprocess
from pathlib import Path
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory as share
import xacro
import cv2
import copy, os
from coupler import TAG_SIDE
from detail import coupling, vehicle_shapes, engine_room

def robot(root):
    raw = xacro.process_file(share('wheelleg_1')+'/description/robot.urdf.xacro')
    src = ET.fromstring(raw.toxml())
    # Centre base_link on the axle. Preserve the original CAD frame as chassis.
    xml = """<robot name="survey">
    <material name="white"><color rgba=".86 .91 .95 1"/></material><material name="blue"><color rgba=".05 .36 .62 1"/></material><material name="orange"><color rgba="1 .52 .1 1"/></material><material name="black"><color rgba=".1 .13 .16 1"/></material>
    <link name="base_footprint"/>
    <joint name="axle" type="fixed"><parent link="base_footprint"/><child link="base_link"/><origin xyz="0 0 .065"/></joint>
    <link name="base_link">
    <inertial><origin xyz="0 0 .256"/><mass value="3.215"/><inertia ixx=".04" iyy=".0474219" izz=".03127" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><origin xyz="0 0 .25"/><geometry><box size=".26 .25 .14"/></geometry></collision>
    <collision><origin xyz="0 0 .135"/><geometry><box size=".18 .29 .18"/></geometry></collision>
    <collision><origin xyz=".215 0 .225"/><geometry><box size=".22 .075 .075"/></geometry></collision>
    </link>
    <joint name="mount" type="fixed"><parent link="base_link"/><child link="chassis"/><origin xyz="-.11714 .0825 .19344"/></joint>
    """
    for name in ['base_link']+[f'leg{side}{i}_' for side in 'lr' for i in range(1,5)]:
        vis = src.find(f"link[@name='{name}']/visual")
        label = 'chassis' if name == 'base_link' else name
        xml += f'<link name="{label}">{ET.tostring(vis,encoding="unicode")}</link>'
        if name != 'base_link':
            j=src.find(f"joint[@name='{name[:-1]}']")
            parent=j.find('parent').get('link').replace('base_link','chassis')
            xml += f'<joint name="{name}lock" type="fixed"><parent link="{parent}"/><child link="{name}"/>{ET.tostring(j.find("origin"),encoding="unicode")}</joint>'
        color='Orange' if label=='chassis' else 'Blue'
        xml += f'<gazebo reference="{label}"><material>Gazebo/{color}</material></gazebo>'
    for side,y in [('l',.1745),('r',-.1745)]:
        name='wheel'+side
        mesh=src.find(f"link[@name='{name}_']/visual/geometry/mesh").get('filename')
        offset=-.058561 if side=='l' else -.015061
        xml+=f"""
        <link name="{name}">
        <inertial><mass value=".384"/><inertia ixx=".00095" iyy=".00112" izz=".00095" ixy="0" ixz="0" iyz="0"/></inertial>
        <visual><origin xyz="0 {offset} 0"/><geometry><mesh filename="{mesh}"/></geometry></visual>
        <collision><geometry><sphere radius=".065"/></geometry></collision>
        </link>
        <joint name="{name}_drive" type="continuous"><parent link="base_link"/><child link="{name}"/><origin xyz="0 {y} 0"/><axis xyz="0 1 0"/><limit effort="12" velocity="12"/></joint>
        <gazebo reference="{name}"><mu1>1.1</mu1><mu2>1.1</mu2><material>Gazebo/Black</material></gazebo>
"""
    xml+="""
    <link name="laser"><visual><geometry><cylinder radius=".055" length=".07"/></geometry></visual></link>
    <joint name="lidar" type="fixed"><parent link="base_link"/><child link="laser"/><origin xyz="0 0 .445"/></joint>
    <gazebo reference="laser"><material>Gazebo/Black</material>
    <sensor name="scan" type="ray"><always_on>true</always_on><update_rate>12</update_rate>
    <ray><scan><horizontal><samples>900</samples><resolution>1</resolution><min_angle>-3.14159265</min_angle><max_angle>3.14159265</max_angle></horizontal></scan>
    <range><min>.22</min><max>12</max><resolution>.005</resolution></range>
    <noise><type>gaussian</type><mean>0</mean><stddev>.0025</stddev></noise></ray>
    <plugin name="lidar_ros" filename="libgazebo_ros_ray_sensor.so"><ros><remapping>~/out:=scan_raw</remapping></ros><output_type>sensor_msgs/LaserScan</output_type><frame_name>laser</frame_name></plugin></sensor></gazebo>
    <link name="camera"><visual><geometry><box size=".05 .09 .05"/></geometry></visual></link>
    <joint name="front" type="fixed"><parent link="base_link"/><child link="camera"/><origin xyz=".155 0 .365"/></joint>
    <link name="camera_optical"/><joint name="optical" type="fixed"><parent link="camera"/><child link="camera_optical"/><origin rpy="-1.5707963 0 -1.5707963"/></joint>
    <gazebo reference="camera"><material>Gazebo/Black</material>
    <sensor name="front_camera" type="camera"><always_on>true</always_on><update_rate>10</update_rate>
    <camera><horizontal_fov>1.15</horizontal_fov><image><width>640</width><height>480</height><format>R8G8B8</format></image><clip><near>.04</near><far>14</far></clip></camera>
    <plugin name="camera_ros" filename="libgazebo_ros_camera.so"><camera_name>wheelleg_camera</camera_name><frame_name>camera_optical</frame_name></plugin></sensor></gazebo>
    """
    xml+=f"""
    <gazebo><plugin name="drive" filename="libwheel_lqr.so">
      <gains>coefficient.txt</gains><leg_height>0.19</leg_height>
      <logdir>{'nav' if (root/'deck.yaml').exists() else 'map'}</logdir>
    </plugin></gazebo></robot>"""
    return xml

def world(root):
    out="""<sdf version="1.6"><world name="lab">
    <physics type="ode"><ode><solver><type>world</type><iters>85</iters></solver><constraints><cfm>0.000001</cfm></constraints></ode><max_step_size>.002</max_step_size><real_time_update_rate>500</real_time_update_rate></physics>
    <scene><ambient>.59 .63 .68 1</ambient><background>.14 .2 .3 1</background><shadows>false</shadows></scene>
    <light name="sun" type="directional"><direction>-.4 .2 -1</direction><diffuse>.7 .7 .67 1</diffuse></light>
    <gui><camera name="view"><pose>-3 -4 6 0 .7 .65</pose></camera></gui>"""
    def box(name,x,y,z,w,d,h,color,solid=True):
        nonlocal out
        geom=f'<geometry><box><size>{w} {d} {h}</size></box></geometry>'
        col=f'<collision name="c">{geom}</collision>' if solid else ''
        out+=f"""<model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose><link name="body">{col}
        <visual name="v">{geom}<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual></link></model>"""
    navy='.06 .17 .27'
    teal='.06 .52 .55'
    yellow='1 .59 .06'
    box('deck',2.5,0,-.05,8.3,6.3,.1,'.29 .38 .44')
    for i,(x,y,w,d) in enumerate([(-1.55,0,.1,6.2),(6.55,0,.1,6.2),(2.5,3.05,8,.1),(2.5,-3.05,8,.1)]):
        box(f'wall{i}',x,y,1.2,w,d,2.4,'.69 .8 .84')
        box(f'band{i}',x,y,.92,w+.01,d+.01,.11,teal,False)
    for name,x,y,w,d,h in [('pump',2.35,.05,1.35,1.65,1.1),('rack',.45,2.68,1.3,.64,.95),('cabinet',4.65,-2.55,1.1,.9,1.2),('filters',5.9,2.45,1.2,1.1,.9),('tools',-.98,-2.55,1,.9,.75)]:
        box(name,x,y,h/2,w,d,h,navy)
        box(name+'stripe',x,y,h*.8,w+.01,d+.01,.085,yellow,False)
        box(name+'top',x,y,h+.02,w+.02,d+.02,.04,teal,False)
    for i,y in enumerate([-1.5,1.55]):
        box('lane'+str(i),2.4,y,.001,6,.035,.002,yellow,False)
    box('station',6.46,0,.56,.08,1.35,1.12,teal)
    out+="""
    <model name="witness"><static>true</static><pose>4.79 -1.12 .68 0 .315 1.37</pose>
    <link name="mount"><sensor name="side_camera" type="camera">
    <always_on>true</always_on><update_rate>3</update_rate>
    <camera><horizontal_fov>1.20</horizontal_fov><image><width>800</width><height>480</height><format>R8G8B8</format></image><clip><near>.04</near><far>12</far></clip></camera>
    <plugin name="side_view" filename="libgazebo_ros_camera.so"><camera_name>witness</camera_name><frame_name>witness</frame_name></plugin>
    </sensor></link></model>
    <plugin name="inspection_coupler" filename="libinspection_latch.so"><socket_z>SOCKZ</socket_z><trace>OUTPUT</trace></plugin>
    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
    <ros><namespace>/gazebo</namespace></ros><update_rate>10</update_rate></plugin>
    </world></sdf>"""
    return engine_room(out.replace('SOCKZ',str(Z)).replace('OUTPUT','mechanism.csv' if (root/'deck.yaml').exists() else 'idle.csv'))

def vehicle(root,second):
    # B travels in its local odometry frame. No duplicate global TF publishers.
    sdf=ET.fromstring(subprocess.check_output(['gz','sdf','-p',str(root/'survey.urdf')]))
    vehicle_shapes(sdf,second)
    body=sdf.find('model/link')
    body.remove(body.findall('collision')[-1])
    from detail import moving_legs
    moving_legs(sdf)
    coupling(sdf,True,Z)
    coupling(sdf,False,.29)
    # Small balance trim for the rear socket and the four-bar crank offsets.
    body.find('inertial/pose').text='-.0014 0 .321 0 0 0'
    if second:
        camera=body.find("sensor[@name='front_camera']")
        camera.set('name','peer_camera')
        camera.find('plugin').set('name','peer_camera_ros')
        camera.find('plugin/camera_name').text='peer_camera'
        camera.find('plugin/frame_name').text='peer_optical' 
    if not second:
        right=copy.deepcopy(body.find("sensor[@name='front_camera']"))
        right.set('name','right_camera')
        right.find('pose').text='.155 -.085 .43 0 0 0'
        right.find('plugin').set('name','right_camera_ros')
        right.find('plugin/camera_name').text='right_camera'
        right.find('plugin/frame_name').text='right_optical'
        if not os.getenv('RR_TRIAL'): body.append(right)
    for sensor in body.findall('sensor') if second else []:
        if sensor.get("name")!="peer_camera":body.remove(sensor)
    if os.getenv('ROUGH'):
        body.append(ET.fromstring("""<sensor name="landing_range" type="ray">
        <pose>0 0 .59 0 0 0</pose><always_on>true</always_on><update_rate>25</update_rate>
        <ray><scan><horizontal><samples>21</samples><min_angle>-.12</min_angle><max_angle>.12</max_angle></horizontal></scan>
        <range><min>.22</min><max>8</max><resolution>.0005</resolution></range>
        <noise><type>gaussian</type><mean>0</mean><stddev>.0006</stddev></noise></ray>
        <plugin name="landing_ros" filename="libgazebo_ros_ray_sensor.so"><ros><remapping>~/out:=/landing_range</remapping></ros>
        <output_type>sensor_msgs/LaserScan</output_type><frame_name>peer/laser</frame_name></plugin></sensor>"""))
        laser=body.find("sensor[@name='landing_range']")
        if second:
            rear=copy.deepcopy(laser)
            rear.set('name','stern_range')
            rear.find('pose').text='0 0 .59 0 0 3.14159265'
            rear.find('plugin').set('name','stern_ros')
            rear.find('plugin/ros/remapping').text='~/out:=/stern_range'
            body.append(rear)
        if not second:
            aft=copy.deepcopy(laser)
            aft.set('name','aft_range')
            aft.find('pose').text='0 0 .59 0 0 3.14159265'
            aft.find('plugin').set('name','aft_ros')
            aft.find('plugin/ros/remapping').text='~/out:=/aft_range'
            aft.find('plugin/frame_name').text='laser'
            body.append(aft)
            laser.set('name','bow_range')
            laser.find('plugin').set('name','bow_ros')
            laser.find('plugin/ros/remapping').text='~/out:=/bow_range'
            laser.find('plugin/frame_name').text='laser'
    plug=sdf.find('model/plugin')
    if second: plug.append(ET.fromstring('<ros><namespace>/peer</namespace></ros>'))
    if second: plug.set("name","peer_balance")
    def plate(name,x,y,z,w,d,h,color):
        body.append(ET.fromstring(f"""<visual name="{name}"><pose>{x} {y} {z} 0 0 0</pose>
          <geometry><box><size>{w} {d} {h}</size></box></geometry>
          <material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual>"""))
    cell=TAG_SIDE/6
    edge=TAG_SIDE+2*cell
    plate('bracket',-.163,0,Z+.115,.043,.052,.096,'.09 .12 .18')
    plate('bezel',-.185,0,Z+.14,.012,edge+.012,edge+.012,'.09 .14 .18')
    plate('panel',-.193,0,Z+.14,.004,edge,edge,'1 1 1')
    for a in [-1,1]:
        for b in [-1,1]:
            plate(f'screw{a}_{b}',-.192,a*(edge/2+.003),Z+.14+b*(edge/2+.003),.002,.003,.003,'.53 .61 .64')
    bits=cv2.aruco.drawMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100),7,6)
    # Rear panel, camera-right is peer -Y.
    for i,j in zip(*(bits==0).nonzero()):
        plate(f'tag{i}_{j}',-.197,(2.5-j)*cell,Z+.14+(2.5-i)*cell,.004,cell+.0001,cell+.0001,'0 0 0')
    ET.ElementTree(sdf).write(root/('peer.sdf' if second else 'survey.sdf'), encoding='utf-8')

def rviz_model(root):
    """Use the same visuals for the world and the TF display."""
    tree=ET.parse(root/'survey.urdf')
    for l in tree.findall('link'):
        for v in l.findall('visual'):
            l.remove(v)
    for link in ET.parse(root/'survey.sdf').findall('model/link'):
        target=tree.find("link[@name='%s']"%link.get('name'))
        if target is None and link.get('name')[1:2]=='_':
            name=link.get('name')
            target=ET.SubElement(tree.getroot(),'link',name=name)
            joint=ET.SubElement(tree.getroot(),'joint',name='display_'+name,type='continuous')
            ET.SubElement(joint,'parent',link='base_link')
            ET.SubElement(joint,'child',link=name)
            ET.SubElement(joint,'axis',xyz='0 1 0')
        if target is None:
            continue
        for v in link.findall('visual'):
            p=v.findtext('pose').split()
            vis=ET.SubElement(target,'visual')
            ET.SubElement(vis,'origin',xyz=' '.join(p[:3]),rpy=' '.join(p[3:]))
            g=ET.SubElement(vis,'geometry')
            obj=v.find('geometry')[0]
            ET.SubElement(g,obj.tag,{i.tag:i.text for i in obj})
            mat=ET.SubElement(vis,'material',name=v.get('name'))
            ET.SubElement(mat,'color',rgba=v.findtext('material/ambient'))
    tree.write(root/'display.urdf', encoding='utf-8')

if __name__=='__main__':
    root=Path(sys.argv[1])
    Z=.29+float(os.getenv('RR_HEIGHT','0.004'))
    (root/'map').mkdir(exist_ok=True)
    (root/'nav').mkdir(exist_ok=True)
    gains=Path('src/ctrl_blc_2/ctrl_blc_2/coefficient.txt')
    (root/'coefficient.txt').write_bytes(gains.read_bytes())
    (root/'survey.urdf').write_text(robot(root))
    layout=world(root)
    if os.getenv('ROUGH'):
        from terrain import course
        layout=course(layout)
    (root/'deck.world').write_text(layout)
    vehicle(root,False)
    vehicle(root,True)
    rviz_model(root)
