# If you on a Windows machine with any Python version
# or an M1 mac with any Python version
# or an Intel Mac with Python > 3.7
# this multi-threaded version does not work
# please use test_ga_single_thread.py on those setups

import unittest
import population
import simulation
import genome
import creature
import numpy as np
import csv

class TestGA(unittest.TestCase):
    def testBasicGA(self):
        pop_size_experiment = 50 # Experimenting with the count of 50
        total_generations = 1000 # Experimenting with the count of 1000
        sim_length_per_creature = 2400 # Experimenting with the count of 2400

        pop = population.Population(pop_size=pop_size_experiment, gene_count=3)
        sim = simulation.ThreadedSim(pool_size=1)
        # sim = simulation.Simulation() # Uncomment this if ThreadedSim causes issues on your system

        log_filename = f'fitness_log_pop{pop_size_experiment}_gen{total_generations}.csv'
        with open(log_filename, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['generation', 'fittest_z', 'mean_z', 'mean_links', 'max_links'])

            for iteration in range(total_generations): # This loop is NOW INSIDE the 'with' block
                sim.eval_population(pop, sim_length_per_creature) # Ensure correct sim length is passed
                
                fits = [cr.get_max_z_achieved() for cr in pop.creatures]
                links = [len(cr.get_expanded_links()) for cr in pop.creatures]

                fittest_z = np.max(fits)
                mean_z = np.mean(fits)
                mean_links = np.mean(links)
                max_links = np.max(links)

                print(iteration, "fittest:", np.round(fittest_z, 3),
                      "mean:", np.round(mean_z, 3), "mean links", np.round(mean_links), "max links", np.round(max_links))

                # --- Write data for the current generation to CSV ---
                writer.writerow([iteration, fittest_z, mean_z, mean_links, max_links])

                fit_map = population.Population.get_fitness_map(fits)
                new_creatures = []

                # --- Create new creatures via crossover and mutation ---
                for i in range(len(pop.creatures)):
                    p1_ind = population.Population.select_parent(fit_map)
                    p2_ind = population.Population.select_parent(fit_map)
                    p1 = pop.creatures[p1_ind]
                    p2 = pop.creatures[p2_ind]

                    dna = genome.Genome.crossover(p1.dna, p2.dna)
                    dna = genome.Genome.point_mutate(dna, rate=0.5, amount=0.75) # Experimenting with rates
                    dna = genome.Genome.shrink_mutate(dna, rate=0.5) # Experimenting with rates
                    dna = genome.Genome.grow_mutate(dna, rate=0.25) # Experimenting with rates

                    # --- FIX: Use the correct gene_count (same as population initialization) ---
                    cr = creature.Creature(gene_count=3) # Use gene_count=3
                    cr.update_dna(dna)
                    new_creatures.append(cr)

                # --- ELITISM FIX: Correctly identify and re-insert the fittest creature ---
                # Find the index of the creature that achieved the max_z_achieved
                max_fit_index = np.argmax(fits)
                elite_creature = pop.creatures[max_fit_index]

                # Replace the first new creature with the actual elite creature (no mutation/crossover)
                new_creatures[0] = elite_creature

                # Save the elite creature's DNA to a CSV for later visualization
                elite_filename = "elite_"+str(iteration)+".csv"
                genome.Genome.to_csv(elite_creature.dna, elite_filename) # Save the DNA of the actual elite

                pop.creatures = new_creatures # Update population for next generation

        # --- The file 'f' is automatically closed here when the 'with' block ends ---
        self.assertNotEqual(fittest_z, 0) # Use fittest_z here, not fits[0] (which might not be elite)

unittest.main()