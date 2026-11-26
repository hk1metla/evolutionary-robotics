import numpy as np
import random
import creature # Import the creature module

class Population:
    # MODIFIED: Added fixed_morphology parameter
    def __init__(self, pop_size=50, gene_count=3, fixed_morphology=False):
        self.creatures = []
        # Store fixed_morphology and gene_count to pass to new creatures
        self.fixed_morphology = fixed_morphology
        self.gene_count = gene_count

        for i in range(pop_size):
            # Pass fixed_morphology and gene_count to Creature constructor
            c = creature.Creature(gene_count=self.gene_count, fixed_morphology=self.fixed_morphology)
            self.creatures.append(c)

    @staticmethod
    def get_fitness_map(fits):
        fitness_map = []
        total_fit = 0
        for f in fits:
            total_fit += f
        
        # Handle case of zero total fitness to avoid division by zero
        if total_fit == 0:
            # If all fitnesses are zero, give equal probability to all individuals
            return [1.0 / len(fits)] * len(fits)

        current_prob = 0
        for f in fits:
            current_prob += (f / total_fit)
            fitness_map.append(current_prob)
        return fitness_map

    @staticmethod
    def select_parent(fit_map):
        r = random.random()
        for i in range(len(fit_map)):
            if r < fit_map[i]:
                return i
        return 0 # Fallback in case of floating point issues, should ideally not be reached

    def evaluate_fitness(self):
        for cr in self.creatures:
            pass