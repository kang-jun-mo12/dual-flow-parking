"""Start pose perturbation for the random-route pedestrian benchmark (drive.py --walkers sfmrand, env START_JITTER).

START_JITTER=lat,along,yaw (m, m, deg): the car's start is moved from the DDP start by a uniform draw within +-lat
across its heading, +-along along it and +-yaw in heading. Only the car moves: the parked cars and the pedestrians'
plan (sfm_scene, made from the DDP start) stay as in the unperturbed benchmark. A draw is kept when the car's body
(4.79 x 2.16 m) with MARGIN m round it is clear of every parked car, lies in the aisle (AISLE_X) and in the lot's
length (LOT_Y), and is at least PED_CLEAR m from every pedestrian's waiting point; else it is drawn again (at most
TRIES). The draw depends on the episode and the scene set only (seed START_SEED + n + 1,000,000 x K), so every
configuration starts from the same poses. Pure Python, no CARLA.
"""
import math
import random

CAR_L, CAR_W = 4.79, 2.16       # vehicle.lincoln.mkz2017
MARGIN = .3                     # m round the car's body clear of parked cars
AISLE_X = (282.4, 288.6)        # the car's corners stay between the front ends of the two rows' parked cars
LOT_Y = (-247.2, -176.8)        # and within 1 m beyond the DDP starts' bodies at the lot's ends
PED_CLEAR = 1.0                 # m from the car's body to a pedestrian's waiting point
START_SEED = 770000
TRIES = 500


def parse(text):
    if not text:
        return None
    lat, along, yaw = (float(v) for v in text.split(','))
    return lat, along, yaw


def corners(x, y, yaw, length, width, grow=0.):
    c, s = math.cos(yaw), math.sin(yaw)
    hl, hw = length/2.+grow, width/2.+grow
    return [(x+c*u-s*v, y+s*u+c*v) for u, v in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]


def overlap(a, b):
    """Two convex quadrilaterals (corner lists) overlap (separating axis test)."""
    for poly in (a, b):
        for k in range(4):
            (x0, y0), (x1, y1) = poly[k], poly[(k+1) % 4]
            nx, ny = y1-y0, x0-x1
            pa = [nx*px+ny*py for px, py in a]
            pb = [nx*px+ny*py for px, py in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def point_box_distance(px, py, x, y, yaw, length, width):
    c, s = math.cos(yaw), math.sin(yaw)
    u, v = (px-x)*c+(py-y)*s, -(px-x)*s+(py-y)*c
    du, dv = max(abs(u)-length/2., 0.), max(abs(v)-width/2., 0.)
    return math.hypot(du, dv)


def valid(x, y, yaw, parked, waits):
    body = corners(x, y, yaw, CAR_L, CAR_W)
    if any(not (AISLE_X[0] <= cx <= AISLE_X[1] and LOT_Y[0] <= cy <= LOT_Y[1]) for cx, cy in body):
        return 'aisle'
    grown = corners(x, y, yaw, CAR_L, CAR_W, MARGIN)
    if any(overlap(grown, corners(*p)) for p in parked):
        return 'parked'
    if any(point_box_distance(px, py, x, y, yaw, CAR_L, CAR_W) < PED_CLEAR for px, py in waits):
        return 'pedestrian'
    return None


def draw(n, k, ideal, parked, waits, limits):
    """ideal: (x, y, yaw deg) the DDP start; parked: boxes (x, y, yaw rad, length, width); waits: pedestrians' waiting
    points; limits: (lat, along, yaw deg). Returns (x, y, yaw deg, info)."""
    lat, along, dyaw = limits
    rng = random.Random(START_SEED+n+1000000*k)
    x0, y0, yaw0 = ideal
    h = math.radians(yaw0)
    rejected = {}
    for tries in range(1, TRIES+1):
        a, b, d = rng.uniform(-along, along), rng.uniform(-lat, lat), rng.uniform(-dyaw, dyaw)
        x = x0+math.cos(h)*a-math.sin(h)*b
        y = y0+math.sin(h)*a+math.cos(h)*b
        yaw = yaw0+d
        why = valid(x, y, math.radians(yaw), parked, waits)
        if why is None:
            return x, y, yaw, dict(ideal=list(ideal), along=round(a, 3), across=round(b, 3), yaw=round(d, 2),
                                   tries=tries, rejected=rejected, limits=list(limits))
        rejected[why] = rejected.get(why, 0)+1
    return x0, y0, yaw0, dict(ideal=list(ideal), along=0., across=0., yaw=0., tries=TRIES, rejected=rejected,
                              limits=list(limits), fallback=True)
