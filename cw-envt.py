import pybullet as p
import pybullet_data
import time
import numpy as np
import random
import creature
import genome
from simulation import Simulation # Ensure Simulation is imported
from creature import Creature # Ensure Creature is imported
import os # Import os for path handling

# Connect to the PyBullet GUI
client = p.connect(p.GUI)
if client < 0:
    print("Error: Could not connect to PyBullet GUI. Exiting.")
    exit()

# Disable unnecessary debug visualizer panels to clean up the GUI
p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0) # Hides all GUI elements for a cleaner view initially

# Set additional search path for PyBullet data (e.g., plane.urdf, etc.)
p.setAdditionalSearchPath(pybullet_data.getDataPath())

# >>> Set Gravity ONLY ONCE for the main GUI client right after connection. <<<
p.setGravity(0, 0, -10, physicsClientId=client) 

# --- Environment Setup (ONLY ONCE in cw-envt.py for GUI) ---
arena_size = 20

# Wall aesthetics
new_wall_thickness = 1.0
new_wall_height = 2.0
wall_color_rgba = [0.6, 0.1, 0.1, 1] # Darker red / Maroon

# Floor creation
floor_collision_shape = p.createCollisionShape(shapeType=p.GEOM_BOX, halfExtents=[arena_size/2, arena_size/2, new_wall_thickness / 2.0], physicsClientId=client)
floor_visual_shape = p.createVisualShape(shapeType=p.GEOM_BOX, halfExtents=[arena_size/2, arena_size/2, new_wall_thickness / 2.0], rgbaColor=[1, 0, 0, 1], physicsClientId=client) # Red color
p.createMultiBody(baseMass=0, baseCollisionShapeIndex=floor_collision_shape, baseVisualShapeIndex=floor_visual_shape, basePosition=[0, 0, -new_wall_thickness], physicsClientId=client)

# Walls creation (x-axis aligned)
wall_collision_shape_x = p.createCollisionShape(shapeType=p.GEOM_BOX, halfExtents=[arena_size/2, new_wall_thickness/2, new_wall_height/2], physicsClientId=client)
wall_visual_shape_x = p.createVisualShape(shapeType=p.GEOM_BOX, halfExtents=[arena_size/2, new_wall_thickness/2, new_wall_height/2], rgbaColor=wall_color_rgba, physicsClientId=client)
p.createMultiBody(baseMass=0, baseCollisionShapeIndex=wall_collision_shape_x, baseVisualShapeIndex=wall_visual_shape_x, basePosition=[0, arena_size/2, new_wall_height/2], physicsClientId=client)
p.createMultiBody(baseMass=0, baseCollisionShapeIndex=wall_collision_shape_x, baseVisualShapeIndex=wall_visual_shape_x, basePosition=[0, -arena_size/2, new_wall_height/2], physicsClientId=client)

# Walls creation (y-axis aligned)
wall_collision_shape_y = p.createCollisionShape(shapeType=p.GEOM_BOX, halfExtents=[new_wall_thickness/2, arena_size/2, new_wall_height/2], physicsClientId=client)
wall_visual_shape_y = p.createVisualShape(shapeType=p.GEOM_BOX, halfExtents=[new_wall_thickness/2, arena_size/2, new_wall_height/2], rgbaColor=wall_color_rgba, physicsClientId=client)
p.createMultiBody(baseMass=0, baseCollisionShapeIndex=wall_collision_shape_y, baseVisualShapeIndex=wall_visual_shape_y, basePosition=[arena_size/2, 0, new_wall_height/2], physicsClientId=client)
p.createMultiBody(baseMass=0, baseCollisionShapeIndex=wall_collision_shape_y, baseVisualShapeIndex=wall_visual_shape_y, basePosition=[-arena_size/2, 0, new_wall_height/2], physicsClientId=client)

# Mountain loading (ensure 'shapes' directory exists in the same location as cw-envt.py)
shapes_path = os.path.join(os.getcwd(), "shapes")
p.setAdditionalSearchPath(shapes_path, physicsClientId=client) # Pass client ID
mountain_position = (0, 0, -1)
mountain_orientation = p.getQuaternionFromEuler((0, 0, 0))
mountain = p.loadURDF("gaussian_pyramid.urdf", mountain_position, mountain_orientation, useFixedBase=1, physicsClientId=client) # Pass client ID

# Set initial camera view for the GUI
p.resetDebugVisualizerCamera(cameraDistance=15, cameraYaw=45, cameraPitch=-30, cameraTargetPosition=[0, 0, 2], physicsClientId=client)

# Creature initialization
cr = Creature(gene_count=3, fixed_morphology=True)

# Save creature URDF (for debugging/inspection)
with open('test.urdf', 'w') as f:
    f.write(cr.to_xml())

# Initialize simulation object with the *existing* GUI client
sim = Simulation(sim_id=0, physicsClientId=client)


creature_spawn_pos = [0, 0, 5.0] # Spawn much higher to ensure visibility during fall
creature_start_orientation = [0,0,0,1] # Identity quaternion

cid = -1 
try:
    cid = p.loadURDF('test.urdf', basePosition=creature_spawn_pos, baseOrientation=creature_start_orientation, physicsClientId=client)
    
    if cid >= 0:
        p.changeVisualShape(cid, -1, rgbaColor=[0, 1, 0, 1], physicsClientId=client) # -1 means apply to all links
        
        print(f"Creature loaded successfully with ID: {cid}. It should be green and at {creature_spawn_pos}.")
        print("Pausing for 2 seconds to let you see it before simulation starts...")
        time.sleep(2)

        p.resetBasePositionAndOrientation(cid, creature_spawn_pos, creature_start_orientation, physicsClientId=client)
        p.setRealTimeSimulation(1, physicsClientId=client) # Enable real-time simulation
        
        print("Simulation starting... creature should now move.")
        
        # Main simulation loop in cw-envt.py, now directly controlling the creature
        try:
            while p.isConnected(physicsClientId=client):
                # Update motors for the loaded creature (cid)
                # Need to use the creature's motor logic (cr.get_motors())
                for jid in range(p.getNumJoints(cid, physicsClientId=client)):
                    m = cr.get_motors()[jid] # Get motor object from creature instance
                    p.setJointMotorControl2(
                        cid, jid,
                        controlMode=p.VELOCITY_CONTROL,
                        targetVelocity=m.get_output(),
                        force=100,
                        physicsClientId=client
                    )
                
                # Update creature's internal position tracking
                pos, _ = p.getBasePositionAndOrientation(cid, physicsClientId=client)
                cr.update_position(pos)
                
                time.sleep(0.01) # Small sleep to yield CPU
        except KeyboardInterrupt:
            print("Interactive simulation interrupted by user.")
        
    else:
        print(f"ERROR: Failed to load URDF 'test.urdf'. Body ID is {cid}.")
        # Optionally print URDF content here again if loading failed
        with open('test.urdf', 'r') as f:
            print(f.read())

except Exception as e:
    print(f"\n--- ERROR DURING INITIAL CREATURE SETUP/LOADING ---")
    print(f"An unhandled error occurred: {e}")
    # This will catch errors from p.loadURDF directly here

finally:
    if p.isConnected(physicsClientId=client):
        p.disconnect(physicsClientId=client)
    print("\nPyBullet simulation finished or disconnected.")
def make_mountain(num_rocks=100, max_size=0.25, arena_size=10, mountain_height=5):
    def gaussian(x, y, sigma=arena_size/4):
        """Return the height of the mountain at position (x, y) using a Gaussian function."""
        return mountain_height * math.exp(-((x**2 + y**2) / (2 * sigma**2)))

    for _ in range(num_rocks):
        x = random.uniform(-1 * arena_size/2, arena_size/2)
        y = random.uniform(-1 * arena_size/2, arena_size/2)
        z = gaussian(x, y)  # Height determined by the Gaussian function

        # Adjust the size of the rocks based on height. Higher rocks (closer to the peak) will be smaller.
        size_factor = 1 - (z / mountain_height)
        size = random.uniform(0.1, max_size) * size_factor

        orientation = p.getQuaternionFromEuler([random.uniform(0, 3.14), random.uniform(0, 3.14), random.uniform(0, 3.14)])
        rock_shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=[size, size, size])
        rock_visual = p.createVisualShape(p.GEOM_BOX, halfExtents=[size, size, size], rgbaColor=[0.5, 0.5, 0.5, 1])
        rock_body = p.createMultiBody(baseMass=0, baseCollisionShapeIndex=rock_shape, baseVisualShapeIndex=rock_visual, basePosition=[x, y, z], baseOrientation=orientation)



def make_rocks(num_rocks=100, max_size=0.25, arena_size=10):
    for _ in range(num_rocks):
        x = random.uniform(-1 * arena_size/2, arena_size/2)
        y = random.uniform(-1 * arena_size/2, arena_size/2)
        z = 0.5  # Adjust based on your needs
        size = random.uniform(0.1,max_size)
        orientation = p.getQuaternionFromEuler([random.uniform(0, 3.14), random.uniform(0, 3.14), random.uniform(0, 3.14)])
        rock_shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=[size, size, size])
        rock_visual = p.createVisualShape(p.GEOM_BOX, halfExtents=[size, size, size], rgbaColor=[0.5, 0.5, 0.5, 1])
        rock_body = p.createMultiBody(baseMass=0, baseCollisionShapeIndex=rock_shape, baseVisualShapeIndex=rock_visual, basePosition=[x, y, z], baseOrientation=orientation)


def make_arena(arena_size=10, wall_height=1):
    wall_thickness = 0.5
    floor_collision_shape = p.createCollisionShape(shapeType=p.GEOM_BOX, halfExtents=[arena_size/2, arena_size/2, wall_thickness])
    floor_visual_shape = p.createVisualShape(shapeType=p.GEOM_BOX, halfExtents=[arena_size/2, arena_size/2, wall_thickness], rgbaColor=[1, 1, 0, 1])
    floor_body = p.createMultiBody(baseMass=0, baseCollisionShapeIndex=floor_collision_shape, baseVisualShapeIndex=floor_visual_shape, basePosition=[0, 0, -wall_thickness])

    wall_collision_shape = p.createCollisionShape(shapeType=p.GEOM_BOX, halfExtents=[arena_size/2, wall_thickness/2, wall_height/2])
    wall_visual_shape = p.createVisualShape(shapeType=p.GEOM_BOX, halfExtents=[arena_size/2, wall_thickness/2, wall_height/2], rgbaColor=[0.7, 0.7, 0.7, 1])  # Gray walls

    # Create four walls
    p.createMultiBody(baseMass=0, baseCollisionShapeIndex=wall_collision_shape, baseVisualShapeIndex=wall_visual_shape, basePosition=[0, arena_size/2, wall_height/2])
    p.createMultiBody(baseMass=0, baseCollisionShapeIndex=wall_collision_shape, baseVisualShapeIndex=wall_visual_shape, basePosition=[0, -arena_size/2, wall_height/2])

    wall_collision_shape = p.createCollisionShape(shapeType=p.GEOM_BOX, halfExtents=[wall_thickness/2, arena_size/2, wall_height/2])
    wall_visual_shape = p.createVisualShape(shapeType=p.GEOM_BOX, halfExtents=[wall_thickness/2, arena_size/2, wall_height/2], rgbaColor=[0.7, 0.7, 0.7, 1])  # Gray walls

    p.createMultiBody(baseMass=0, baseCollisionShapeIndex=wall_collision_shape, baseVisualShapeIndex=wall_visual_shape, basePosition=[arena_size/2, 0, wall_height/2])
    p.createMultiBody(baseMass=0, baseCollisionShapeIndex=wall_collision_shape, baseVisualShapeIndex=wall_visual_shape, basePosition=[-arena_size/2, 0, wall_height/2])



p.setGravity(0, 0, -10)

arena_size = 20
make_arena(arena_size=arena_size)

#make_rocks(arena_size=arena_size)

mountain_position = (0, 0, -1)  # Adjust as needed
mountain_orientation = p.getQuaternionFromEuler((0, 0, 0))
p.setAdditionalSearchPath('shapes/')
# mountain = p.loadURDF("mountain.urdf", mountain_position, mountain_orientation, useFixedBase=1)
# mountain = p.loadURDF("mountain_with_cubes.urdf", mountain_position, mountain_orientation, useFixedBase=1)

mountain = p.loadURDF("gaussian_pyramid.urdf", mountain_position, mountain_orientation, useFixedBase=1)

# generate a random creature
cr = creature.Creature(gene_count=3)
# save it to XML
with open('test.urdf', 'w') as f:
    f.write(cr.to_xml())
# load it into the sim
rob1 = p.loadURDF('test.urdf', (0, 0, 10))


p.setRealTimeSimulation(1)
try:
    while True:
        time.sleep(0.1)
except KeyboardInterrupt:
    print("Exiting...")
    p.disconnect()

