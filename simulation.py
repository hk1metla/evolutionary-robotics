"""Run a creature from a clear starting position on the shared arena."""
import math
import tempfile
import time
from multiprocessing import Pool
from pathlib import Path

import pybullet as p
from terrain import build_arena, place_creature, support_height


class Simulation:
    def __init__(self, sim_id=0, physicsClientId=None):
        self._owns_client = physicsClientId is None
        self.physicsClientId = p.connect(p.DIRECT) if self._owns_client else physicsClientId
        self.sim_id = sim_id

    def __del__(self):
        if self._owns_client and p.isConnected(self.physicsClientId):
            p.disconnect(self.physicsClientId)

    def run_creature(self, cr, iterations=2400, mountain_height=10, interactive=False):
        client = self.physicsClientId
        p.resetSimulation(physicsClientId=client)
        p.setPhysicsEngineParameter(enableFileCaching=0, physicsClientId=client)
        p.setGravity(0, 0, -9.81, physicsClientId=client)
        p.setTimeStep(1 / 240, physicsClientId=client)
        ground = build_arena(client)
        cr.ground_gain = 0.0
        cr.invalid_trial = False
        cr.start_position = cr.last_position = cr.initial_z_position = None
        cr.max_z_achieved_raw = -math.inf
        with tempfile.TemporaryDirectory(prefix="robot-trial-") as work:
            model = Path(work) / "creature.urdf"
            model.write_text(cr.to_xml())
            body = p.loadURDF(str(model), physicsClientId=client)
        place_creature(client, body, ground)
        for _ in range(180):
            p.stepSimulation(physicsClientId=client)
        baseline = support_height(client, body, ground)
        start, _ = p.getBasePositionAndOrientation(body, physicsClientId=client)
        cr.update_position(start)
        if interactive:
            p.resetDebugVisualizerCamera(15, 45, -30, [0, 0, 1], physicsClientId=client)
        for step in range(iterations):
            if step % 24 == 0:
                self.update_motors(body, cr)
            p.stepSimulation(physicsClientId=client)
            pos, _ = p.getBasePositionAndOrientation(body, physicsClientId=client)
            linear, _ = p.getBaseVelocity(body, physicsClientId=client)
            if not all(math.isfinite(v) for v in (*pos, *linear)) or math.dist(linear, (0, 0, 0)) > 25:
                cr.invalid_trial = True
                cr.ground_gain = 0.0
                break
            cr.update_position(pos)
            height = support_height(client, body, ground)
            if height is not None:
                if baseline is None:
                    baseline = height
                cr.ground_gain = max(cr.ground_gain, height - baseline)
            if interactive:
                time.sleep(1 / 240)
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