import numpy as np

from rover_slam.room_truth import distance_to_obstacles, distance_to_surface

BOX = [(1.0, 0.0, 0.0, 0.5, 0.25, False)]


def test_distances():
    x, y = np.array([0.0, 1.0, 1.4]), np.zeros(3)
    assert np.allclose(distance_to_obstacles(x, y, BOX), [0.5, 0, 0])
    assert np.allclose(distance_to_surface(x, y, BOX), [0.5, 0.25, 0.1])
