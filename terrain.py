"""Shared arena and surface-aware placement for GUI and headless trials."""
from pathlib import Path
import math

import pybullet as p

SPAWN = (-4.8, 0.0)


def build_arena(client):
    def box(extents, position, colour):
        shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=extents, physicsClientId=client)
        visual = p.createVisualShape(p.GEOM_BOX, halfExtents=extents, rgbaColor=colour, physicsClientId=client)
        return p.createMultiBody(0, shape, visual, position, physicsClientId=client)

    floor = box([10, 10, 0.25], [0, 0, -0.25], [.4, .44, .4, 1])
    for sign in (-1, 1):
        box([10, .15, 1], [0, 10 * sign, 1], [.4, .4, .5, 1])
        box([.15, 10, 1], [10 * sign, 0, 1], [.4, .4, .5, 1])
    mesh = str(Path(__file__).parent / "shapes" / "gaussian_pyramid.obj")
    shape = p.createCollisionShape(p.GEOM_MESH, fileName=mesh, flags=p.GEOM_FORCE_CONCAVE_TRIMESH,
                                   physicsClientId=client)
    visual = p.createVisualShape(p.GEOM_MESH, fileName=mesh, rgbaColor=[.39, .57, .34, 1], physicsClientId=client)
    hill = p.createMultiBody(0, shape, visual, physicsClientId=client)
    for body in (floor, hill):
        p.setCollisionFilterGroupMask(body, -1, 1, -1, physicsClientId=client)
    return floor, hill


def place_creature(client, body, ground):
    x, y = SPAWN
    p.resetBasePositionAndOrientation(body, [x, y, 0], [0, 0, 0, 1], physicsClientId=client)
    links = range(-1, p.getNumJoints(body, physicsClientId=client))
    boxes = [p.getAABB(body, link, physicsClientId=client) for link in links]
    for link in links:
        p.setCollisionFilterGroupMask(body, link, 2, -1, physicsClientId=client)
    # Sample the terrain under every link footprint before admitting the whole body.
    points = [(a[0] + (b[0] - a[0]) * i / 2, a[1] + (b[1] - a[1]) * j / 2)
              for a, b in boxes for i in range(3) for j in range(3)]
    hits = p.rayTestBatch([(a, b, 12) for a, b in points], [(a, b, -2) for a, b in points],
                          collisionFilterMask=1, physicsClientId=client)
    surface = max(hit[3][2] for hit in hits if hit[0] in ground)
    z = surface - min(a[2] for a, _ in boxes) + .04
    for _ in range(24):
        p.resetBasePositionAndOrientation(body, [x, y, z], [0, 0, 0, 1], physicsClientId=client)
        if all(not p.getClosestPoints(body, target, .015, physicsClientId=client) for target in ground):
            return
        z += .1
    raise ValueError('Could not place the complete creature above the terrain')


def support_height(client, body, ground):
    heights = [contact[6][2] for target in ground
               for contact in p.getContactPoints(body, target, physicsClientId=client)
               if contact[7][2] > .4 and contact[9] > 0 and contact[8] >= -.05
               and math.isfinite(contact[6][2])]
    return max(heights, default=None)
