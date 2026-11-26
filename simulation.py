import pybullet as p
from multiprocessing import Pool
# from fitness import calculate_fitness # Uncomment if you have fitness.py and need it in sim.py

import pybullet_data
import os
import math
import random
import time

class Simulation:
    def __init__(self, sim_id=0, physicsClientId=None):
        # If physicsClientId is provided, use it (e.g., from GUI connection)
        if physicsClientId is not None:
            self.physicsClientId = physicsClientId
            # If already connected, ensure physics are reset only if necessary
            # For interactive mode, we'll avoid a full reset here as it's done by the caller (cw-envt)
            # Or if run_creature is used directly, it will handle it.
        else:
            # For headless simulations (e.g., in ThreadedSim), connect in DIRECT mode
            self.physicsClientId = p.connect(p.DIRECT)
        self.sim_id = sim_id

    def __del__(self):
        try:
            # Only disconnect if this Simulation instance created its own client
            # and it's still connected. Avoid disconnecting the main GUI client.
            if self.physicsClientId is not None and self.physicsClientId != p.GUI and p.isConnected(physicsClientId=self.physicsClientId):
                p.disconnect(physicsClientId=self.physicsClientId)
        except Exception as e:
            pass

    def run_creature(self, cr, iterations=2400, mountain_height=10, interactive=False):
        pid = self.physicsClientId

        # Reset simulation only if it's a headless run or if a fresh environment is needed
        # For interactive mode where cw-envt.py sets up the environment, we might skip this.
        # However, for consistency and robustness, let's keep it IF interactive=False
        # For interactive, we'll assume cw-envt sets up the environment.
        if not interactive: # Only reset and build environment if not in interactive GUI mode
            p.resetSimulation(physicsClientId=pid)
            p.setPhysicsEngineParameter(enableFileCaching=0, physicsClientId=pid)
            p.setGravity(0, 0, -10, physicsClientId=pid)

            # Environment setup - this part runs ONLY for non-interactive
            p.setAdditionalSearchPath(pybullet_data.getDataPath(), physicsClientId=pid)
            arena_size = 20
            new_wall_thickness = 1.0
            new_wall_height = 2.0
            wall_color_rgba = [0.6, 0.1, 0.1, 1]

            # Floor
            floor_collision_shape = p.createCollisionShape(shapeType=p.GEOM_BOX, halfExtents=[arena_size/2, arena_size/2, new_wall_thickness / 2.0], physicsClientId=pid)
            floor_visual_shape = p.createVisualShape(shapeType=p.GEOM_BOX, halfExtents=[arena_size/2, arena_size/2, new_wall_thickness / 2.0], rgbaColor=[1, 0, 0, 1], physicsClientId=pid)
            p.createMultiBody(baseMass=0, baseCollisionShapeIndex=floor_collision_shape, baseVisualShapeIndex=floor_visual_shape, basePosition=[0, 0, -new_wall_thickness], physicsClientId=pid)

            # Walls
            wall_collision_shape_x = p.createCollisionShape(shapeType=p.GEOM_BOX, halfExtents=[arena_size/2, new_wall_thickness/2, new_wall_height/2], physicsClientId=pid)
            wall_visual_shape_x = p.createVisualShape(shapeType=p.GEOM_BOX, halfExtents=[arena_size/2, new_wall_thickness/2, new_wall_height/2], rgbaColor=wall_color_rgba, physicsClientId=pid)
            p.createMultiBody(baseMass=0, baseCollisionShapeIndex=wall_collision_shape_x, baseVisualShapeIndex=wall_visual_shape_x, basePosition=[0, arena_size/2, new_wall_height/2], physicsClientId=pid)
            p.createMultiBody(baseMass=0, baseCollisionShapeIndex=wall_collision_shape_x, baseVisualShapeIndex=wall_visual_shape_x, basePosition=[0, -arena_size/2, new_wall_height/2], physicsClientId=pid)

            wall_collision_shape_y = p.createCollisionShape(shapeType=p.GEOM_BOX, halfExtents=[new_wall_thickness/2, arena_size/2, new_wall_height/2], physicsClientId=pid)
            wall_visual_shape_y = p.createVisualShape(shapeType=p.GEOM_BOX, halfExtents=[new_wall_thickness/2, arena_size/2, new_wall_height/2], rgbaColor=wall_color_rgba, physicsClientId=pid)
            p.createMultiBody(baseMass=0, baseCollisionShapeIndex=wall_collision_shape_y, baseVisualShapeIndex=wall_visual_shape_y, basePosition=[arena_size/2, 0, new_wall_height/2], physicsClientId=pid)
            p.createMultiBody(baseMass=0, baseCollisionShapeIndex=wall_collision_shape_y, baseVisualShapeIndex=wall_visual_shape_y, basePosition=[-arena_size/2, 0, new_wall_height/2], physicsClientId=pid)

            shapes_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "shapes")
            p.setAdditionalSearchPath(shapes_path, physicsClientId=pid)
            p.loadURDF("gaussian_pyramid.urdf",
                       basePosition=[0,0,-1],
                       baseOrientation=p.getQuaternionFromEuler([0,0,0]),
                       useFixedBase=1,
                       globalScaling=5,
                       physicsClientId=pid)


        if interactive:
            # Set camera for interactive mode ONLY IF THIS IS THE MAIN GUI CLIENT
            # The initial camera is set in cw-envt.py, but we can set it here too if needed
            p.resetDebugVisualizerCamera(15, 45, -30, [0,0,2], physicsClientId=pid)
            # Enable real-time simulation for smoother interactive viewing
            p.setRealTimeSimulation(1, physicsClientId=pid) # Moved here

        xml_file = f'temp{self.sim_id}.urdf'
        urdf_content = cr.to_xml()

        cid = -1
        try:
            with open(xml_file, 'w') as f:
                f.write(urdf_content)
            cid = p.loadURDF(xml_file, physicsClientId=pid)
        except Exception as e:
            print(f"ERROR (sim_id: {self.sim_id}): Exception during URDF saving/loading: {e}")
            print(f"Invalid URDF content:\n{urdf_content[:500]}...")
            cid = -1

        if cid < 0:
            print(f"ERROR (sim_id: {self.sim_id}): Failed to load URDF. Assigning 0 fitness.")
            cr.max_z_achieved_raw = 0.0
            cr.initial_z_position = 0.0
            try:
                os.remove(xml_file)
            except OSError as e:
                pass
            return cr

        # Reset creature to a starting position (e.g., just above the ground)
        p.resetBasePositionAndOrientation(cid, [0,0,1.0], [0,0,0,1], physicsClientId=pid)

        # Allow creature to settle after initial placement before starting motor control
        # Only step if not in real-time simulation (which handles its own stepping)
        if not interactive:
            for _ in range(20):
                p.stepSimulation(physicsClientId=pid)

        try:
            pos, _ = p.getBasePositionAndOrientation(cid, physicsClientId=pid)
        except p.error as e:
            print(f"ERROR (sim_id: {self.sim_id}): Creature (ID: {cid}) crashed immediately after spawning/settling. Error: {e}")
            cr.max_z_achieved_raw = 0.0
            cr.initial_z_position = 0.0
            try: p.removeBody(cid, physicsClientId=pid)
            except p.error: pass
            try: os.remove(xml_file)
            except OSError: pass
            return cr

        cr.update_position(pos) # Update initial position in creature object

        if interactive:
            try:
                while p.isConnected(physicsClientId=pid): # Loop indefinitely for interactive GUI
                    self.update_motors(cid, cr)
                    # p.stepSimulation() is handled by p.setRealTimeSimulation(1) in interactive mode
                    # No need for time.sleep() here, as PyBullet will manage simulation speed
                    pos, _ = p.getBasePositionAndOrientation(cid, physicsClientId=pid)
                    cr.update_position(pos)
                    time.sleep(0.01) # Small sleep to yield CPU
            except KeyboardInterrupt:
                print("Interactive simulation interrupted.")
                pass
            return cr
        
        # Original loop for non-interactive (headless) mode
        for step in range(iterations):
            p.stepSimulation(physicsClientId=pid)
            if step % 24 == 0: # Update motors less frequently than steps
                self.update_motors(cid, cr) 
            
            try:
                pos, _ = p.getBasePositionAndOrientation(cid, physicsClientId=pid)
            except p.error as e:
                print(f"PyBullet Error (sim_id: {self.sim_id}): Creature (ID: {cid}) became invalid during step {step}. Error: {e}")
                print("Assigning current max Z achieved as final fitness and stopping simulation for this creature.")
                try: p.removeBody(cid, physicsClientId=pid)
                except p.error: pass
                break
            
            cr.update_position(pos)

        try:
            os.remove(xml_file)
        except OSError as e:
            pass

        return cr

    def update_motors(self, cid, cr):
        try:
            p.getBodyInfo(cid, physicsClientId=self.physicsClientId)
        except p.error:
            return
        
        for jid in range(p.getNumJoints(cid, physicsClientId=self.physicsClientId)):
            m = cr.get_motors()[jid]
            # Ensure the targetVelocity is within valid range for joint type if necessary
            # For revolute joints, usually fine, but important for others
            p.setJointMotorControl2(
                cid, jid,
                controlMode=p.VELOCITY_CONTROL, # Using VELOCITY_CONTROL
                targetVelocity=m.get_output(),
                force=100, # Max force applied to reach target velocity
                physicsClientId=self.physicsClientId
            )

    def eval_population(self, pop, iterations):
        for cr in pop.creatures:
            self.run_creature(cr, iterations, interactive=False)


class ThreadedSim():
    def __init__(self, pool_size):
        self.pool_size = pool_size

    @staticmethod
    def static_run_creature(sim_id, cr, iterations, mountain_height):
        # Each thread gets its own DIRECT physics client
        physicsClient = p.connect(p.DIRECT)
        sim_instance = Simulation(sim_id=sim_id, physicsClientId=physicsClient)
        result_creature = sim_instance.run_creature(cr, iterations, mountain_height, interactive=False)
        p.disconnect(physicsClientId=physicsClient) # Disconnect client after run
        return result_creature

    def eval_population(self, pop, iterations, mountain_height=10):
        pool_args = []
        for i, cr in enumerate(pop.creatures):
            pool_args.append((i, cr, iterations, mountain_height))

        new_creatures = []
        with Pool(self.pool_size) as p_pool:
            new_creatures = p_pool.starmap(ThreadedSim.static_run_creature, pool_args)
        pop.creatures = new_creatures