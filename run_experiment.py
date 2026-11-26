"""Small, seeded entry point for the recovered evolutionary simulator."""
import argparse, csv, random
from pathlib import Path
import numpy as np
import pybullet as p
import creature, genome, population, simulation

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--population',type=int,default=6)
    parser.add_argument('--generations',type=int,default=3)
    parser.add_argument('--steps',type=int,default=240)
    parser.add_argument('--seed',type=int,default=42)
    parser.add_argument('--output',type=Path,default=Path('outputs/smoke.csv'))
    args=parser.parse_args()
    if min(args.population,args.generations,args.steps)<1:parser.error('sizes must be positive')
    random.seed(args.seed);np.random.seed(args.seed)
    pop=population.Population(pop_size=args.population,gene_count=3)
    sim=simulation.Simulation()
    args.output.parent.mkdir(parents=True,exist_ok=True)
    try:
        with args.output.open('w',newline='') as f:
            writer=csv.writer(f);writer.writerow(['generation','max_ground_gain_m','mean_ground_gain_m','seed','steps','invalid_trials'])
            for generation in range(args.generations):
                for cr in pop.creatures:sim.run_creature(cr,args.steps)
                fits=np.array([cr.ground_gain for cr in pop.creatures],dtype=float)
                if not np.isfinite(fits).all():raise RuntimeError('non-finite fitness')
                writer.writerow([generation,float(fits.max()),float(fits.mean()),args.seed,args.steps,sum(cr.invalid_trial for cr in pop.creatures)])
                print(f'generation={generation} max_ground_gain={fits.max():.4f} mean_ground_gain={fits.mean():.4f}')
                weights=population.Population.get_fitness_map(np.maximum(fits,0)+1e-9)
                elite=pop.creatures[int(np.argmax(fits))].dna.copy();children=[]
                for _ in range(args.population):
                    a=pop.creatures[population.Population.select_parent(weights)]
                    b=pop.creatures[population.Population.select_parent(weights)]
                    dna=genome.Genome.crossover(a.dna,b.dna)
                    dna=genome.Genome.point_mutate(dna,rate=.5,amount=.75)
                    dna=genome.Genome.shrink_mutate(dna,rate=.5)
                    dna=genome.Genome.grow_mutate(dna,rate=.25)
                    cr=creature.Creature(gene_count=3);cr.update_dna(dna);children.append(cr)
                children[0].update_dna(elite);pop.creatures=children
    finally:
        if p.isConnected(sim.physicsClientId):p.disconnect(sim.physicsClientId)
    print(args.output)
if __name__=='__main__':main()
