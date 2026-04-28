from pprint import pprint
import math
import matplotlib
import matplotlib.pyplot as plt
import numpy as np
from sqlalchemy.dialects.postgresql import plainto_tsquery

matplotlib.use("tkAgg")
starts, goals = [], []
for i in range(50):
    x=math.cos(.01*i*math.pi*2) * 10.0
    y=math.sin(.01*i*math.pi*2) * 10.0
    pos = [x,y]
    negpos=[-x,-y]
    starts.append(pos)
    goals.append(negpos)

print("start: ", end="")
pprint(starts)

print("goal: ", end="")
pprint(goals)
starts = np.array(starts)
goals = np.array(goals)
plt.scatter(starts[:, 0], starts[: , 1])
plt.scatter(goals[:, 0], goals[: , 1])
plt.show()