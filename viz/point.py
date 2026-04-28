import math

class Point:
    def __init__(self, x: float, y: float):
        self.x = x
        self.y = y

    def __add__(self, other):
        return Point(self.x + other.x, self.y + other.y)

    def __sub__(self, other):
        return Point(self.x - other.x, self.y - other.y)

    def __mul__(self, scalar: float):
        return Point(self.x * scalar, self.y * scalar)

    def norm(self):
        return math.hypot(self.x, self.y)

    def __repr__(self):
        return f"Point({self.x}, {self.y})"
