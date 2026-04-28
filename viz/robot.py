from typing import List
from point import Point
class Robot:
    def __init__(self, id_: int, radius: float):
        self.id = id_
        self.max_speed = 1.0
        self.radius = radius * 0.10
        self.priority = 0

        self.path: List[Point] = []
        self.segment_speeds: List[float] = []
        self.segment_times: List[float] = []

        self.start_time = 0.0
        self.end_time = 0.0

    @classmethod
    def from_txt_block(cls, robot_id: int, lines: List[str], robot_radius:float) -> 'Robot':
        """
        Create a Robot instance from lines in the txt file (excluding the 'Robot <id>' line).
        """
        robot = cls(robot_id, robot_radius)
        segment_time_acc = 0.0
        robot.segment_times = [0.0]

        for line in lines:
            parts = line.strip().split()
            if len(parts) < 6:
                continue

            x, y = float(parts[0]), float(parts[1])
            v = float(parts[3])
            dt = float(parts[5])

            robot.path.append(Point(x, y))
            robot.segment_speeds.append(v)

            segment_time_acc += dt
            robot.segment_times.append(segment_time_acc)

        robot.start_time = robot.segment_times[0]
        robot.end_time = robot.segment_times[-1]
        return robot

    def get_position_at_time(self, t: float) -> Point:
        """Returns robot's interpolated position at time t."""
        if t <= self.segment_times[0]:
            return self.path[0]
        if t >= self.segment_times[-1]:
            return self.path[-1]

        for i in range(len(self.segment_times) - 1):
            if self.segment_times[i] <= t < self.segment_times[i + 1]:
                try:
                    ratio = (t - self.segment_times[i]) / (self.segment_times[i + 1] - self.segment_times[i])
                    return self.path[i] + (self.path[i + 1] - self.path[i]) * ratio
                except IndexError:
                    pass
                    # print(f"IndexError at time {t} for robot {self.id}. Segment times: {self.segment_times}")

        return self.path[-1]

    def __repr__(self):
        return f"Robot(id={self.id}, path_len={len(self.path)}, time=[{self.start_time}, {self.end_time}])"
