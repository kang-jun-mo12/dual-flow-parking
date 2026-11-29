"""The parked cars as the cameras have shown them, in the world frame: what the parking plan is checked against and,
where the model's plan does not pass, routed around (scene_server.py) - in place of the simulator's boxes.

Every decision step system_server.py gives LotMap the refiner's static mask of that step with the evidence it came
from. A component of the mask is a parked car (or other large thing) where the DDP front end or YOLO-World saw a
vehicle or where it is large; a small one standing in the aisle is a prop, which the parking plan leaves to the
avoidance Flow, as the planner's training did; a small one off the aisle (a pole) counts as a car. The cells vote over
time. Known beforehand, from the task and the map and not from the scene: the goal slot is empty, the lot's bounds and
the aisle's line.
"""
import math

import numpy as np

import bev_truth as T

ORIGIN, SHAPE = (T.LOT_BOUND[0], T.LOT_BOUND[2]), (int(round((T.LOT_BOUND[1]-T.LOT_BOUND[0])/T.CELL)),
                                                  int(round((T.LOT_BOUND[3]-T.LOT_BOUND[2])/T.CELL)))
REACH = 12.                     # m around the car that vote: beyond it the refiner guesses
HIT, MISS, LOW, HIGH, OCCUPIED = 2, -1, -3, 6, 2
AISLE_X, AISLE_HALF = 285.45, 3.
VEHICLE_SHARE, LARGE = .15, 250                  # of a component's cells seen as a vehicle; cells (2.5 m2)
GOAL_LENGTH, GOAL_WIDTH = 4.9, 2.3
_X, _Y = T.cell_centres()
_NEAR = (np.hypot(_X, _Y) < REACH) & ~((np.abs(_X) < 2.5) & (np.abs(_Y) < 1.15))


def vehicles_of(static, evidence, pose):
    """The cells of the static mask [ROWS, COLS] that the parking plan keeps off."""
    import cv2
    static = np.asarray(static, bool)
    count, labels = cv2.connectedComponents(static.astype(np.uint8), connectivity=8)
    seen = (evidence[6] >= 128) | (evidence[3] > 0)
    cells = np.bincount(labels.ravel(), minlength=count).astype(float)
    vehicle = np.bincount(labels.ravel(), weights=seen.ravel(), minlength=count)
    c, s = math.cos(math.radians(pose[2])), math.sin(math.radians(pose[2]))
    aisle = np.abs(pose[0]+c*_X-s*_Y-AISLE_X) < AISLE_HALF
    inside = np.bincount(labels.ravel(), weights=aisle.ravel(), minlength=count)
    keep = (vehicle >= VEHICLE_SHARE*cells) | (cells >= LARGE) | (inside < .5*cells)
    keep[0] = False
    return keep[labels]


class LotMap:
    def __init__(self):
        self.reset()

    def reset(self, goal=None):
        self.score = np.zeros(SHAPE, np.int8)
        self.goal = goal

    def update(self, static, evidence, pose):
        """One decision step: the refiner's static mask, its evidence, the pose (x, y, yaw deg)."""
        cars = vehicles_of(static, evidence, pose)
        c, s = math.cos(math.radians(pose[2])), math.sin(math.radians(pose[2]))
        x, y = _X[_NEAR], _Y[_NEAR]
        i = np.floor((pose[0]+c*x-s*y-ORIGIN[0])/T.CELL).astype(int)
        j = np.floor((pose[1]+s*x+c*y-ORIGIN[1])/T.CELL).astype(int)
        ok = (i >= 0) & (i < SHAPE[0]) & (j >= 0) & (j < SHAPE[1])
        i, j, hit = i[ok], j[ok], cars[_NEAR][ok]
        touched = np.zeros(SHAPE, bool)
        touched[i, j] = True
        occupied = np.zeros(SHAPE, bool)
        occupied[i[hit], j[hit]] = True
        step = np.where(occupied, HIT, MISS)*touched
        self.score = np.clip(self.score+step, LOW, HIGH).astype(np.int8)

    def occupied(self):
        """[SHAPE] bool in the lot's world grid (scene_server.lot_world), the goal slot free."""
        out = self.score >= OCCUPIED
        if self.goal is not None:
            gx, gy, gyaw = self.goal
            i0, i1 = int((gx-ORIGIN[0]-3.)/T.CELL), int((gx-ORIGIN[0]+3.)/T.CELL)
            j0, j1 = int((gy-ORIGIN[1]-3.)/T.CELL), int((gy-ORIGIN[1]+3.)/T.CELL)
            i0, j0 = max(0, i0), max(0, j0)
            part = out[i0:i1, j0:j1]
            I, J = np.meshgrid(np.arange(i0, i0+part.shape[0]), np.arange(j0, j0+part.shape[1]), indexing='ij')
            dx, dy = ORIGIN[0]+(I+.5)*T.CELL-gx, ORIGIN[1]+(J+.5)*T.CELL-gy
            c, s = math.cos(gyaw), math.sin(gyaw)
            part[(np.abs(c*dx+s*dy) <= GOAL_LENGTH/2) & (np.abs(-s*dx+c*dy) <= GOAL_WIDTH/2)] = False
        return out


def pack(mask):
    return np.packbits(np.asarray(mask, bool)).tobytes()


def unpack(data):
    return np.unpackbits(np.frombuffer(data, np.uint8))[:SHAPE[0]*SHAPE[1]].reshape(SHAPE).astype(bool)
