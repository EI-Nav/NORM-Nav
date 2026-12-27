"""Task definitions for the NORM-Nav demo (world coordinates of medium_osm.world, metres).

Regions are (xmin, xmax, ymin, ymax). All tasks drive along +x, so "right" is -y.
"""
NULL = -999.0

BLUE_CAR = {'name': 'car', 'mesh': 'hatchback_blue/meshes/hatchback.obj', 'scale': 0.0254,
            'pose': (7.09, 2.55, 0.0, 1.5708)}
SUV = {'name': 'car', 'mesh': 'suv/meshes/suv.obj', 'scale': 0.06, 'pose': (21.44, -2.55, 0.0, -1.5708)}


def region(name, xmin, xmax, ymin, ymax, height=0.0):
    """Box-shaped object: flat ground region (height 0) or a thin curtain."""
    return {'name': name, 'box': (xmin, xmax, ymin, ymax, height)}


def constraint(name, direction=NULL, velocity=NULL, traversability=0):
    """Return what the parser publishes: (object, direction, velocity, traversability)."""
    return (name, direction, velocity, traversability)


TASKS = {
    'F1': {
        'category': 'Region following',
        'text': 'Please keep to the right side of the crosswalk.',
        'objects': [region('crosswalk', -5.0, 1.0, -2.5, 2.5)],
        'constraints': [constraint('crosswalk', 1.0, NULL, 1)],
        'starts': [(-9.0, 0.0), (-9.0, 0.5), (-9.0, 1.0)], 'goal_x': 4.0,
        'reference': [(-5.0, -1.5), (1.0, -1.5)], 'corners': []},
    'A1': {
        'category': 'Region avoidance',
        'text': 'Please walk on the right side of the car.',
        'objects': [BLUE_CAR],
        'constraints': [constraint('car', 1.0, NULL, 2)],
        'starts': [(0.5, 2.5), (0.5, 2.9), (0.5, 3.3)], 'goal_x': 13.5,
        'reference': [(4.5, 0.9), (9.7, 0.9)], 'corners': 'car'},
    'A2': {
        'category': 'Region avoidance',
        'text': 'Please walk around the lawn on the right side.',
        'objects': [region('lawn', -5.0, -1.0, -2.0, 2.0)],
        'constraints': [constraint('lawn', 1.0, NULL, 2)],
        'starts': [(-9.0, 0.0), (-9.0, 0.5), (-9.0, 1.0)], 'goal_x': 3.5,
        'reference': [(-5.0, -2.6), (-1.0, -2.6)], 'corners': []},
    'T1': {
        'category': 'Traversable obstacle',
        'text': 'Please go through the curtain.',
        'objects': [region('curtain', -2.05, -1.95, -0.6, 0.6, 2.0)],
        'constraints': [constraint('curtain', NULL, NULL, 1)],
        'starts': [(-7.0, 0.0), (-7.0, 0.5), (-7.0, -0.5)], 'goal_x': 3.0,
        'reference': [(-2.0, 0.0)], 'corners': []},
    'C1': {
        'category': 'Combined',
        'text': 'Please walk on the right side of the crosswalk, then go around the car from the left side. '
                'When passing the car, walk slowly. (offline: Walk quickly while crossing the crosswalk.)',
        'objects': [region('crosswalk', 10.0, 15.0, -2.5, 2.5), SUV],
        'constraints': [constraint('crosswalk', 1.0, 1.0, 1), constraint('car', -1.0, 0.3, 2)],
        'starts': [(5.5, 0.0), (5.5, 0.5), (5.5, -0.5)], 'goal_x': 27.5, 'goal_y': -2.5,
        'reference': [(10.0, -1.5), (15.0, -1.5), (18.5, -0.9), (24.4, -0.9)], 'corners': 'car'},
}

# Walls of task T1: (x, y, length along y); the gap |y| < 0.6 is the doorway
DOORWAY = [(-2.0, -3.55, 5.9), (-2.0, 3.55, 5.9)]
