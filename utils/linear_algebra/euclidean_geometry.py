from math import sqrt
import numpy as np

class Vector3D(np.ndarray):
    def __new__(cls, x: float, y: float, z: float):
        obj = np.array([x, y, z]).view(cls)
        return obj

    def magnitude(self):
        return sqrt(self[0]**2 + self[1]**2 + self[2]**2)

    def normalize(self):
        mag = self.magnitude()
        if mag == 0:
            raise ValueError("Cannot normalize a zero vector")
        return Vector3D(self[0] / mag, self[1] / mag, self[2] / mag)

class Point3D:
    def __init__(self, x: float, y: float, z: float):
        self.x = x
        self.y = y
        self.z = z

    def distance_to(self, other: 'Point3D'):
        return sqrt((self.x - other.x)**2 + (self.y - other.y)**2 + (self.z - other.z)**2)

def dot_product(v1: Vector3D, v2: Vector3D):
    return v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2]

def cross_product(v1: Vector3D, v2: Vector3D):
    return Vector3D(
        v1[1] * v2[2] - v1[2] * v2[1],
        v1[2] * v2[0] - v1[0] * v2[2],
        v1[0] * v2[1] - v1[1] * v2[0]
    )
