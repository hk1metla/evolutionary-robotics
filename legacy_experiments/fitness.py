import pybullet as p


def calculate_fitness(creature_obj):
    return creature_obj.get_max_z_achieved()