"""Watch one seeded creature on the same terrain as the headless runner."""
import argparse
import random
import numpy as np
import pybullet as p
from creature import Creature
from simulation import Simulation

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--steps", type=int, default=2400)
    args = parser.parse_args()
    random.seed(args.seed)
    np.random.seed(args.seed)
    client = p.connect(p.GUI)
    try:
        creature = Simulation(physicsClientId=client).run_creature(Creature(3), args.steps, interactive=True)
        print(f"Maximum supported terrain gain: {creature.ground_gain:.4f} m")
    finally:
        p.disconnect(client)
