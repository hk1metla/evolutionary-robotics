![Evolutionary Robotics](assets/banner.svg)

# Evolutionary Robotics

Genetic search over simulated robot bodies and motor controllers, evaluated in a PyBullet terrain environment.

**Python · PyBullet · NumPy · evolutionary optimization**

## What to explore

| Component | Role |
| --- | --- |
| `genome.py` | Decode genes, crossover, mutation and CSV serialization |
| `creature.py` | Construct articulated URDF bodies and motor waveforms |
| `population.py` | Maintain a population and sample parents by fitness |
| `simulation.py` | Headless physics, terrain, motor updates and height tracking |
| `run_experiment.py` | Small seeded experiment with CSV output |
| `historical/` | Recovered experiment log, clearly separate from new smoke runs |

## Quick start

Use **Python 3.11** in a virtual environment.

```bash
python -m pip install -r requirements.txt
python run_experiment.py --population 6 --generations 3 --steps 240 --seed 42
python -m unittest test_genome test_population test_creature -v
```

Results are written to `outputs/smoke.csv`. Increase population, generations and physics steps deliberately: simulation cost grows with all three. `cw-envt.py` provides the recovered GUI environment and requires a graphical desktop. Historical experiment scripts are retained in `legacy_experiments/`; add the repository root to `PYTHONPATH` when running them. Terrain regeneration additionally needs `requirements-terrain.txt`.

## Method

Genes determine morphology and motor parameters. Each creature becomes a URDF model, runs under gravity in a bounded terrain, and receives height-based fitness. Fitness-weighted selection, crossover, point mutation, growth/shrink mutation and elitism form the next generation. The maintained runner adds an explicit seed and bounded default workload.

## Verification

**38 recovered unit checks passed** after updating outdated API/CSV expectations. A headless two-creature, two-generation, 120-step-per-creature run also completed. Tested with Python 3.11.18, PyBullet 3.2.7 and NumPy 2.4.6.

Preparation fixes preserve motor phase between updates, accept NumPy/list mutation inputs and CSV rows, and resolve terrain relative to the source directory. This changes execution relative to older saved logs.

## Limits and next experiments

Height alone is an imperfect objective: initial placement, morphology and contact dynamics can influence the score. A short successful run does not establish learning or robust climbing. Compare multiple seeds, equal simulation budgets, morphology constraints and alternative fitness definitions before making performance claims. Recovered 1,000-generation logs were not rerun in this preparation pass.


## Source and maintenance

Recovered implementations from Shahzaib Naeem’s project backups, maintained for public review. See [SOURCES.md](SOURCES.md) for origins, third-party components and preparation changes. Run records describe software checks, not independently validated research outcomes.
