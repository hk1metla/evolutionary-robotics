# If you on a Windows machine with any Python version
# or an M1 mac with any Python version
# or an Intel Mac with Python > 3.7
# the multi-threaded version does not work
# so instead, you can use this version.

import unittest
import population
import simulation
import genome
import creature
import numpy as np
import csv
import os

class TestGA(unittest.TestCase):
    def testBasicGA(self):
        pop_size_experiment = 50 # Adjust population size as needed for testing
        total_generations = 1000 # Adjust total generations as needed for testing
        sim_length_per_creature = 2400 # Adjust simulation length as needed for testing

        pop = population.Population(pop_size=pop_size_experiment, gene_count=3)
        sim = simulation.Simulation()

        log_filename = f'fitness_log_pop{pop_size_experiment}_gen{total_generations}.csv' #creating csv file name
        with open(log_filename, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['generation', 'fittest_z', 'mean_z', 'mean_links', 'max_links'])

            ## Run the genetic algorithm for the specified number of generations
            for iteration in range(total_generations):
                for cr in pop.creatures:
                    sim.run_creature(cr, sim_length_per_creature)

                fits = [cr.get_max_z_achieved() for cr in pop.creatures]
                links = [len(cr.get_expanded_links()) for cr in pop.creatures]

                fittest_z = np.max(fits)
                mean_z = np.mean(fits)
                mean_links = np.mean(links)
                max_links = np.max(links)

                print(iteration, "fittest:", np.round(fittest_z, 3),
                      "mean:", np.round(mean_z, 3), "mean links", np.round(mean_links), "max links", np.round(max_links))

                writer.writerow([iteration, fittest_z, mean_z, mean_links, max_links])

                fit_map = population.Population.get_fitness_map(fits)
                new_creatures = []

                for i in range(len(pop.creatures)):
                    p1_ind = population.Population.select_parent(fit_map)
                    p2_ind = population.Population.select_parent(fit_map)
                    p1 = pop.creatures[p1_ind]
                    p2 = pop.creatures[p2_ind]

                    dna = genome.Genome.crossover(p1.dna, p2.dna)
                    dna = genome.Genome.point_mutate(dna, rate=0.5, amount=0.75)
                    dna = genome.Genome.shrink_mutate(dna, rate=0.5)
                    dna = genome.Genome.grow_mutate(dna, rate=0.25)

                    cr = creature.Creature(gene_count=3)
                    cr.update_dna(dna)
                    new_creatures.append(cr)

                max_fit_index = np.argmax(fits)
                elite_creature = pop.creatures[max_fit_index]

                new_creatures[0] = elite_creature 
                pop.creatures = new_creatures

        self.assertNotEqual(fittest_z, 0)

    def testFixedMorphologyGA(self):
        print("\n--- Running Fixed Morphology GA Experiment (Evolving only Motors) ---")
        pop_size_experiment = 50 
        total_generations = 100 
        sim_length_per_creature = 2400

        motor_gene_count = 2 

        log_dir = f'logs/fixed_morph_pop{pop_size_experiment}_gen{total_generations}'
        os.makedirs(log_dir, exist_ok=True)
        log_filename = os.path.join(log_dir, 'fitness_log.csv')

        pop = population.Population(pop_size=pop_size_experiment, gene_count=motor_gene_count, fixed_morphology=True) 
        sim = simulation.Simulation()

        with open(log_filename, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['generation', 'fittest_z', 'mean_z', 'mean_links', 'max_links'])

            for iteration in range(total_generations):
                for cr in pop.creatures:
                    sim.run_creature(cr, sim_length_per_creature)

                fits = [cr.get_max_z_achieved() for cr in pop.creatures]
                links = [len(cr.get_expanded_links()) for cr in pop.creatures]

                fittest_z = np.max(fits)
                mean_z = np.mean(fits)
                mean_links = np.mean(links) # Expected to be constant for fixed morphology
                max_links = np.max(links)   # Expected to be constant for fixed morphology

                print(f"{iteration} fittest: {np.round(fittest_z, 3)} mean: {np.round(mean_z, 3)} mean links {np.round(mean_links)} max links {np.round(max_links)}")

                writer.writerow([iteration, fittest_z, mean_z, mean_links, max_links])

                fit_map = population.Population.get_fitness_map(fits)
                new_creatures = []

                for i in range(len(pop.creatures)):
                    p1_ind = population.Population.select_parent(fit_map)
                    p2_ind = population.Population.select_parent(fit_map)
                    p1 = pop.creatures[p1_ind]
                    p2 = pop.creatures[p2_ind]

                    # Crossover and mutations for the new creature's DNA
                    dna = genome.Genome.crossover(p1.dna, p2.dna)
                    dna = genome.Genome.point_mutate(dna, rate=0.5, amount=0.75)
                   
                    cr = creature.Creature(gene_count=motor_gene_count, fixed_morphology=True)
                    cr.update_dna(dna) # Update with the new, mutated DNA
                    new_creatures.append(cr)

                max_fit_index = np.argmax(fits)
                elite_creature = pop.creatures[max_fit_index]
                elite_fixed_cr = creature.Creature(gene_count=motor_gene_count, fixed_morphology=True)
                elite_fixed_cr.update_dna(elite_creature.dna) # Transfer its DNA
                
                new_creatures[0] = elite_fixed_cr # Place elite at the start of next generation
                pop.creatures = new_creatures

        self.assertNotEqual(fittest_z, 0)
        print(f"Fixed Morphology GA experiment log saved to: {log_filename}")

if __name__ == '__main__':
    unittest.main()
# # To run the test, use the command:
# python -m unittest test_ga_no_threads.py
# This will execute the test case defined in the TestGA class.
# Make sure you have the necessary modules and classes defined in your environment.
# The test will check if the genetic algorithm runs without errors and if the fittest creature's fitness is not zero, indicating that evolution is occurring.
## You can adjust the parameters like population size, number of generations, and simulation length as needed for your experiments.
# # The CSV file will be created in the current directory with the specified naming convention.
# # You can check the contents of the CSV file to analyze the fitness evolution over generations.
# # This test is designed to run without threading, making it suitable for environments where multi-threading is not supported or desired.
# # The test will also print the fitness statistics for each generation