from pathlib import Path
import random
import tempfile
import unittest

import numpy as np
import pybullet as p
from creature import Creature
from terrain import build_arena, place_creature
from simulation import Simulation


class TerrainTests(unittest.TestCase):
    def test_spawn_clears_both_terrain_bodies(self):
        client = p.connect(p.DIRECT)
        try:
            ground = build_arena(client)
            random.seed(7)
            np.random.seed(7)
            with tempfile.TemporaryDirectory() as work:
                path = Path(work) / "model.urdf"
                path.write_text(Creature(3).to_xml())
                body = p.loadURDF(str(path), physicsClientId=client)
            place_creature(client, body, ground)
            for surface in ground:
                self.assertFalse(p.getClosestPoints(body, surface, .01, physicsClientId=client))
        finally:
            p.disconnect(client)

    def test_measured_contact_gain_stays_within_terrain_height(self):
        random.seed(17)
        np.random.seed(17)
        sim = Simulation()
        cr = sim.run_creature(Creature(3), 240)
        self.assertFalse(cr.invalid_trial)
        self.assertGreaterEqual(cr.ground_gain, 0)
        self.assertLessEqual(cr.ground_gain, 5.1)
