# Evolutionary robotics in PyBullet

Evolve articulated creatures on a fixed hill and measure the rise in the terrain supporting their bodies. The headless runner and the GUI now use the same mesh, spawn position, gravity and simulation timestep.

![Supported terrain gain for five random seeds](results/terrain-trials.png)

## What the runs show

Five runs used seeds 7, 17, 27, 37 and 47, six creatures, 30 generations and 240 simulation steps per creature. Across 900 trials, the best gains in the final generation ranged from **0.735 to 2.114 m**. The velocity and nonfinite checks rejected zero trials. Elitism carries the best genome forward, so an increasing best-of-generation line alone cannot establish that this search beats random sampling. [All 150 generation summaries](results/terrain-trials.csv)

The objective measures supported contact height after settling. A long limb can reach a higher patch while the body stays near the foot of the hill. Assessing locomotion would also require displacement and a comparison with a random-search baseline.

## Reproduce one run

```bash
python -m pip install -r requirements.txt
python run_experiment.py --population 6 --generations 30 --steps 240 --seed 17 --output outputs/seed-17.csv
python -m unittest discover -p 'test_*.py'
```

Use Python 3.11. Change `--seed` to regenerate another line. To watch a creature on a desktop, run `python cw-envt.py --seed 17`.

## How fitness is measured

1. Build a 20 m arena and an unscaled, concave hill mesh. Cast vertical rays across every link's footprint and check clearance before release.
2. Settle the creature for 180 physics steps. Use its highest valid supporting contact as baseline. When a creature settles later, use its first valid contact.
3. Track positive changes in the height of floor or hill contacts carrying upward load. Ignore airborne peaks and wall contacts. Reject nonfinite states or base speeds above 25 m/s.
4. Use fitness-weighted selection, crossover, mutation and elitism to generate the next population.

The [historical CSV](historical/) used an oversized terrain and a base-height score. Its roughly 967 m peak is a simulator artefact. It cannot be compared with the new trials or cited as a climbing result. [Project sources and framework](SOURCES.md)
