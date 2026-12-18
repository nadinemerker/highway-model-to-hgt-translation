"""
Usage: 
This script generates an HGT instance of Abstract Highway Traffic Model
that can be used as input for the HGT model checker published on gitlab under:

https://gitlab.com/hgt-mc-group/HGT-MC-project

The script should be saved in the /examples/scripts directory.

For using default values, run:
    py ./examples/scripts/highway_model_translation.py

For setting custom values in a dialog run:
    py ./examples/scripts/highway_model_translation.py -no-default

The script generates a HGT instance of the Abstract Highway Traffic Model and 
saves it to a JSON file in the examples/hgt directory as 

highway_model_{NUM_LANES}-lanes-_{NUM_CARS}-cars-{identifier}.json

where {NUM_LANES} is the number of lanes, {NUM_CARS} is the number of cars and 
{identifier} is a six digit hash of the input values to identify the instance. 
The identifier for the default instance is 115873.

The output of this script can be used as input for the model checker.
However we aimed for the highway HGT file to parse successfully, we did not 
synthesize strategies for it.

"""

import json
from functools import reduce
import argparse
from collections import OrderedDict #, defaultdict
import hashlib

# constants
ACC_POS = 1
ACC_ZERO = 0
ACC_NEG = -1
CAR_SIZE = 1

CLAIM_MAX = 2 # max time to wait for lane change claim to be resolved
RES_MAX = 2 # time to uphold lane change reservation
REPEAT = 2 # time to wait before repeating a lane change attempt

# ---------------------------------------------------------------- argument parsing
def parse_args():
    p = argparse.ArgumentParser(description="Generate highway HGT instance")
    p.add_argument('--default', action='store_true')
    p.add_argument('--no-default', dest='default', action='store_false')
    p.set_defaults(default=True)
    return p.parse_args()

args = parse_args()
USE_DEFAULT = args.default

# default input values for the highway model HGT instance
NUM_LANES = 2
NUM_CARS = 2
# each car needs a lane and position to start from
# a starting speed, a maximum speed and a goal distance to reach
# we input those values as list with one entry per car
START_LANES = [1,2]
POSITIONS = [0.0,10.0]
SPEEDS = [8.0,4.0]
MAX_SPEEDS = [8.0,4.0]
GOALS = [20.0, 20.0]

if not USE_DEFAULT:
    print("Enter number of lanes:")
    NUM_LANES = int(input())
    print("Enter number of cars:")
    NUM_CARS = int(input())
    print ("for each car enter an interger lane number between 1 and" + f" {NUM_LANES} seperated by spaces:")
    START_LANES = list(map(int, input().split()))
    print ("for each car enter a position (float) seperated by spaces:")
    POSITIONS = list(map(float, input().split()))
    print ("for each car enter an initial speed (float) seperated by spaces:")
    SPEEDS = list(map(float, input().split()))
    print ("for each car enter a maximum speed (float, bigger or equal to initial speed) seperated by spaces:")
    MAX_SPEEDS = list(map(float, input().split()))
    print ("for each car enter a goal distance (float, non-negative) seperated by spaces:")
    GOALS = list(map(float, input().split()))

# ---------------------------------------------------------------- initialization, helpers, sanity checks
# sanity check the input values
if not (NUM_CARS == len(START_LANES) == len(POSITIONS) == len(SPEEDS) == len(MAX_SPEEDS)):
    raise ValueError("Number of inputs for initial lane, position, speed, maximum speed, and goal must each correspond to the number of cars.")

if not all(speed <= max_speed for speed, max_speed in zip(SPEEDS, MAX_SPEEDS)):
    raise ValueError("Each car's speed must not exceed its maximum speed")

if not all(goal > 0 for goal in GOALS):
    raise ValueError("Each car's goal distance must be equal or greater than zero")

if not all(lane in range(1, NUM_LANES + 1) for lane in START_LANES):
    raise ValueError("Each car's lane must be within the valid range of lanes")

# define the lanes and the cars and their initial states
START_LANES = [f"{i}" for i in range(1, NUM_LANES + 1)] 

CARS = [f"C_{i}" for i in range(1, NUM_CARS + 1)]
INIT = {
    car: {
        "lane":     str(START_LANES[i]),
        "pos":      str(POSITIONS[i]),
        "spd":      str(SPEEDS[i]),
        "max_spd":  str(MAX_SPEEDS[i]),
        "goal":     str(GOALS[i]),
    }
    for i, car in enumerate(CARS)
}

#helper function to get all pairs of cars or all other cars
def pairs():
    return [(CARS[a], CARS[b])
            for a in range(len(CARS)) for b in range(a + 1, len(CARS))]

def others(i):
    return [j for j in CARS if j != i]

# check that there is no collision at the initial state
# functions to calculate the safety distance dsafe based on a cars speed
def brk_calculation(speed):
    return - (speed * speed) / (2 * ACC_NEG)

def dsafe(speed):
    return CAR_SIZE + brk_calculation(speed)

def initial_collision(a,b):
    if INIT[a]["lane"] == INIT[b]["lane"]:
        if float(INIT[a]["pos"]) < float(INIT[b]["pos"]):
            return float(INIT[a]["pos"]) +dsafe(float(INIT[a]["spd"])) < float(INIT[a]["pos"])
        else:
            return float(INIT[b]["pos"]) +dsafe(float(INIT[b]["spd"])) < float(INIT[a]["pos"])

for a, b in pairs():
    if INIT[a]["lane"] == INIT[b]["lane"]:
        if initial_collision(a,b):
            raise ValueError(f"Initial positions of {a} and {b} are too close for safety.")

print(f"Generating highway model with {NUM_LANES} lanes and {NUM_CARS} cars.")
for i in CARS:
    print(f"Car {i} starts on lane {INIT[i]['lane']} at position {INIT[i]['pos']} with speed {INIT[i]['spd']}, max speed is {INIT[i]['max_spd']}, goal distance is {INIT[i]['goal']}.")

# ---------------------------------------------------------------- variables
variables = []
for i in CARS:
    variables += [
        {"name": f"pos_{i}",        "expression": INIT[i]["pos"]},
        {"name": f"spd_{i}",        "expression": INIT[i]["spd"]},
        {"name": f"acc_{i}",        "expression": str(ACC_ZERO)},
        {"name": f"spd_max_{i}",    "expression": INIT[i]["max_spd"]},
        {"name": f"pos_{i}",        "expression": INIT[i]["pos"]},
        {"name": f"main_lane_{i}",  "expression": INIT[i]["lane"]}, # main reserved lane
        {"name": f"sc_lane_{i}",    "expression": "-1"},   # second resered lane, -1 indicates none reserved
        {"name": f"cl_lane_{i}",    "expression": "-1"},   # claimed lane, -1 indicates none claimed
        {"name": f"t_lc_claim_{i}", "expression": "0"}, # timer for claiming a lane change
        {"name": f"t_lc_res_{i}",   "expression": "0"}, # timer for upholding a lane change reservation
        {"name": f"t_repeat_{i}",   "expression": "0"}, # timer for repeating a lane change attempt
        {"name": f"lc_claim_{i}",   "expression": "0"}, # indicates whether a lane change is claimed
        {"name": f"lc_res_{i}",     "expression": "0"}, # indicates whether a lane change is reserved
        {"name": f"repeat_{i}",     "expression": "0"}, # indicates a car is waiting to repeat a claim attempt
    ]

# ---------------------------------------------------------------- location, flow, invariant
flow = []
for i in CARS:
    flow += [
        {"expression": f"spd_{i}", "variable": f"pos_{i}"},
        {"expression": f"acc_{i}", "variable": f"spd_{i}"},
        {"expression": f"t_lc_claim_{i}", "variable": f"lc_claim_{i}"},
        {"expression": f"t_lc_res_{i}", "variable": f"lc_res_{i}"},
        {"expression": f"t_repeat_{i}", "variable": f"repeat_{i}"},
    ]

invariant = " && ".join(
    f"(spd_{i} >= {0} && spd_{i} <= spd_max_{i} && t_lc_claim_{i} <= {CLAIM_MAX} && t_lc_res_{i} <= {RES_MAX} && t_repeat_{i} <= {REPEAT})" for i in CARS
)

locations = [{
    "name": "drive",
    "initial": True,
    "flow": flow,
    "invariant": invariant,
}]

# ---------------------------------------------------------------- actions and edges
ACTIONS = ["cruise", "acc", "dec", "claim_left", "claim_right", "wd_claim", "res", "end_lc"]
# cruise listed first so the search explores speed-preserving choice before speed-changing options

edges = []
for i in CARS:
    edges.append({
        "guard": "true",
        "source": "drive", "action": "cruise", "target": "drive", "agent": i,
        "jump": [{"expression": str(ACC_ZERO), "variable": f"acc_{i}"}], # sets acceleration to 0
    })
    edges.append({
        "guard": f"spd_{i} < spd_max_{i}", # do I need the guard? already in invariant
        "source": "drive", "action": "acc", "target": "drive", "agent": i,
        "jump": [{"expression": str(ACC_POS), "variable": f"acc_{i}"}], # sets positive acceleration
    })
    edges.append({
        "guard": f"spd_{i} > 0",
        "source": "drive", "action": "dec", "target": "drive", "agent": i,
        "jump": [{"expression": str(ACC_NEG), "variable": f"acc_{i}"}], # sets negative acceleration
    })
    edges.append({
        "guard": f"cl_lane_{i} < 0 && sc_lane_{i} < 0 && main_lane_{i}-1 >= 1",
        "source": "drive", "action": "claim_left", "target": "drive", "agent": i,
        "jump": [
            {"expression": f"main_lane_{i} - 1", "variable": f"cl_lane_{i}"}, # claims lane left of main lane
            {"expression": "0", "variable": f"t_lc_claim_{i}"}, # start lane change claim timer
            {"expression": "1", "variable": f"lc_claim_{i}"},
            {"expression": "0", "variable": f"repeat_{i}"}, # stop repeat timer
        ],
    })
    edges.append({
        "guard": f"cl_lane_{i} < 0 && sc_lane_{i} < 0 && main_lane_{i}+1 <= {NUM_LANES}",
        "source": "drive", "action": "claim_right", "target": "drive", "agent": i,
        "jump": [
            {"expression": f"main_lane_{i} + 1", "variable": f"cl_lane_{i}"}, # claims lane left of main lane
            {"expression": "0", "variable": f"t_lc_claim_{i}"}, # start lane change claim timer
            {"expression": "1", "variable": f"lc_claim_{i}"},
            {"expression": "0", "variable": f"repeat_{i}"}, # stop repeat timer
        ],
    })
    edges.append({
        "guard": "true",
        "source": "drive", "action": "wd_claim", "target": "drive", "agent": i,
        "jump": [
            {"expression": "-1", "variable": f"cl_lane_{i}"}, # releases lane claim
            {"expression": "0", "variable": f"t_repeat_{i}"}, # start repeat timer
            {"expression": "1", "variable": f"repeat_{i}"},
            {"expression": "0", "variable": f"lc_claim_{i}"}, # stops lane change claim timer
        ],
    })
    edges.append({
        "guard": "true",
        "source": "drive", "action": "res", "target": "drive", "agent": i,
        "jump": [
            {"expression": f"cl_lane_{i}", "variable": f"sc_lane_{i}"}, # assigns claimed lane to second reserved lane
            {"expression": "-1", "variable": f"cl_lane_{i}"}, # then releases lane claim
            {"expression": "0", "variable": f"t_lc_res_{i}"}, # start lane change reservation timer
            {"expression": "1", "variable": f"lc_res_{i}"},
            {"expression": "0", "variable": f"lc_claim_{i}"}, # stops lane change claim timer
        ],
    })
    edges.append({
        "guard": f"cl_lane_{i} < 0 && sc_lane_{i} < 0 && main_lane_{i}-1 >= 1",
        "source": "drive", "action": "end_lc", "target": "drive", "agent": i,
        "jump": [
            {"expression": f"sc_lane_{i}", "variable": f"main_lane_{i}"}, # move second reserved lane to main lane
            {"expression": "-1", "variable": f"sc_lane_{i}"}, # then removes second reserved lane 
            {"expression": "0", "variable": f"lc_res_{i}"}, # stop lane change reservation timer
        ],
    })

# -----------------helpers: collision, potential collision, collision expected

# i and j are variables for cars

### defining collision expected

# time to reach min or max speed with acc and spd for time t
def t_to_minmax(acc, spd, spd_max,t):
    # assumes acc != 0
    return f"min(max(- ({spd} / {acc}), ({spd_max} - {spd}/{acc})),{t})"

# speed the car reaches after time t starting with acc and spd
def speed(acc,spd,spd_max,t):
    return f"min({spd_max}, max(0, {acc}*{t} + {spd}))"

# distance driven with the specefied parameters respecting min and max for speed
def dist(i, acc, spd, t):
    spd_max = f"spd_max_{i}"
    t_1 = f"{t_to_minmax(acc,spd,spd_max, t)}"
    return f"((1/2)*{acc}*{t_1} + {spd}*{t_1} + {speed(acc,spd,spd_max,t)}*({t}-{t_1}))"

def brk(spd):
    return f"(- ({spd} * {spd}) / (2 * {ACC_NEG}))"

def pos_end(spd, pos):
    return f"({pos} + {CAR_SIZE} + {brk(spd)})"

def compare_4_lanes(main_lane_i,sc_lane_i,main_lane_j,sc_lane_j):
    return f"({main_lane_i} == {main_lane_j} || {sc_lane_i} == {main_lane_j} || {main_lane_i} == {sc_lane_j} || {sc_lane_i} == {sc_lane_j})"

# calculates if a collision i expected in time t without actions in that time
# main_lane_i, sc_lane_i, acc for car i are set manually and can be set to test hypothetical changes
# will be used for trigger definition
def coll_expected(i, main_lane_i, sc_lane_i, acc, j, t):
    spd_i = f"spd_{i}"
    spd_j = f"spd_{j}"
    main_lane_j = f"main_lane_{j}"
    sc_lane_j = f"sc_lane_{j}"
    lane_comparison = f"{compare_4_lanes(main_lane_i,sc_lane_i,main_lane_j,sc_lane_j)}"
    new_pos_i = f"(pos_{i} + {dist(i,acc,spd_i,t)})"
    new_pos_j = f"(pos_{j} + {dist(i,acc,spd_j,t)})"
    coll_exp = f"{lane_comparison} && (pos_{i} < pos_{j}) && ({pos_end(spd_i,new_pos_i)} <= {new_pos_j})"
    return f"({coll_exp})"

### defining collison and potential collision

def compare_lanes_res_only(i,j):
    return compare_4_lanes(f"main_lane_{i}",f"sc_lane_{i}",f"main_lane_{j}",f"sc_lane_{j}")

# checks for overlap of two cars reserved intervalls [base position, end position]
def compare_pos(i,j):
    spd_i = f"spd_{i}"
    spd_j = f"spd_{j}"
    pos_i = f"pos_{i}"
    pos_j = f"pos_{j}"
    compare_i_behind_j = f"(pos_{i} <= pos_{j}) && ({pos_end(spd_i,pos_i)} >= pos_{i})"
    compare_j_behind_i = f"(pos_{j} <= pos_{i}) && ({pos_end(spd_j,pos_j)} >= pos_{i})"
    return f"(({compare_i_behind_j}) || ({compare_j_behind_i}))"

# detect any collision between any two cars - will be used a termination condition
def collision_with(i):
    coll = " || ".join(
        f"{compare_lanes_res_only(i,j)} && {compare_pos(i,j)}"
        for j in others(i)
    ) 
    return f"({coll})"


def compare_lanes_incl_clm(i,j):
    lanes_of_i = [f"main_lane_{i}",f"sc_lane_{i}",f"cl_lane_{i}"]
    lanes_of_j = [f"main_lane_{j}",f"sc_lane_{j}",f"cl_lane_{j}"]
    comps = [[f"{lane_i}=={lane_j}" for lane_i in lanes_of_i] for lane_j in lanes_of_j]
    comps_flat = reduce(lambda x, y: x + y, comps, []) # flattens 2 dim list
    comps_joint = " || ".join(
        f"{comparison}" for comparison in comps_flat
    )
    return f"({comps_joint})"
    

# checks for potential collision between two cars, true if
# overlap in any (main/second/claimed) lanes and resered interval
# will be used for trigger definition
def potential_coll(i):
    pc_i = " || ".join(
        f"({compare_lanes_incl_clm(i,j)} && {compare_pos(i,j)})"
        for j in others(i)
    )
    return f"({pc_i})"



# ---------------------------------------------------------------- triggers

#placeholder trigger:
triggers = []

# triggers derived from the invariant
for i in CARS:
    triggers += [
        {"agent": i, "trigger": f"spd_{i} >= spd_max_{i}"},
        {"agent": i, "trigger": f"spd_{i} <= 0"},
        {"agent": i, "trigger": f"t_lc_claim_{i} <= {CLAIM_MAX}"},
        {"agent": i, "trigger": f"t_lc_res_{i} <= {RES_MAX}"},
        {"agent": i, "trigger": f"t_repeat_{i} <= {REPEAT}"},
    ]

# collision in 1 time unit
def coll_ahead(i):
    main_lane_i = f"main_lane_{i}"
    sc_lane_i = f"sc_lane_{i}"
    acc = f"acc_{i}"
    return " || ".join(
        f"{coll_expected(i, main_lane_i, sc_lane_i, acc, j, '1')}"
        for j in others(i)
    )

# able to maximize speed without collision in 1 time unit
def car_too_slow(i):
    main_lane_i = f"main_lane_{i}"
    sc_lane_i = f"sc_lane_{i}"
    acc = f"{ACC_POS}" # maximal acceleration
    # speed and acceleration not maximal
    prerequisites = f"spd_{i} < spd_max_{i} && acc_{i} < {ACC_POS}"
    # does not cause a collision with any other car with max acceleration
    no_collision_exp = " && ".join(
        f"!({coll_expected(i, main_lane_i, sc_lane_i, acc, j, '1')})"
        for j in others(i)
    )
    return prerequisites + " && " + no_collision_exp

# cannot safely use max acceleration on this lane, useful for starting lane change
def lane_too_slow(i):
    main_lane_i = f"main_lane_{i}"
    sc_lane_i = f"sc_lane_{i}"
    acc = f"{ACC_POS}" # maximal acceleration
    # speed and acceleration not maximal
    prerequisites = f"spd_{i} < spd_max_{i} && acc_{i} < {ACC_POS} && sc_lane_{i} < 0"
    # does expect a collision with another car with max acceleration on current lane
    coll_exp_current_lane = " || ".join(
        f"{coll_expected(i, main_lane_i, sc_lane_i, acc, j, '1')}"
        for j in others(i)
    )
    return f"({prerequisites}) && ({coll_exp_current_lane})"

def lc_unsafe(i):
    # a lane is claimed
    prerequisites = f"cl_lane_{i} > 0"
    # a potential collision with another car is detected
    return prerequisites + " && " + potential_coll(i)

for i in CARS:
    triggers += [
        {"agent": i, "trigger": f"{coll_ahead(i)}",      "description": f"coll_ahead_{i}"},
        {"agent": i, "trigger": f"{car_too_slow(i)}",    "description": f"car_too_slow_{i}"},
        {"agent": i, "trigger": f"{lane_too_slow(i)}",   "description": f"lane_too_slow_{i}"},
        {"agent": i, "trigger": f"{lc_unsafe(i)}",       "description": f"lc_unsafe_{i}"}
    ]

# ---------------------------------------------------------------- queries
queries = []

# global safety is implemented by including collision as a termination state formula
# it is not neccessary to additionally define a query for this property

# reachability
# all cars working together make sure that each cars at least moves forward
# the goal distance from its starting position before the game terminates
coalition = ", ".join(CARS)

queries = [{"formula": f"<<{coalition}>> F " + " && ".join(f"(pos_{i} >= {float(INIT[i]['pos']) + float(INIT[i]['goal'])})" for i in CARS)}]

# ---------------------------------------------------------------- termination

collision = " || ".join(
    f"{collision_with(i)}" for i in CARS
)

termination = {
    "max_steps": "10",
    "time_bound": "30",
    "state_formula": f"{collision}",
}

# ---------------------------------------------------------------- assembly
game = OrderedDict([
    ("game_type", "HGT"),
    ("description",
     f"Highway Traffic Model with {NUM_LANES} lanes and {NUM_CARS} car(s) "),
    ("agents", [{"name": i} for i in CARS]),
    ("actions", [{"name": a} for a in ACTIONS]),
    ("variables", variables),
    ("triggers", triggers),
    ("locations", locations),
    ("edges", edges),
    ("queries", queries),
    ("termination_conditions", termination),
])


# define short identifier for the instance based on the input values
values = [NUM_CARS, NUM_LANES] + START_LANES + POSITIONS + SPEEDS + MAX_SPEEDS + GOALS 
identifier_long = "".join(str(v) for v in values)
identifier_hash = int(hashlib.md5(identifier_long.encode('utf-8')).hexdigest(), 16)
identifier_short = str(identifier_hash)[:6]  # take last 6 digits of hash of the long identifier string
#identifier_short = str(abs(hash(identifier_long)))[:6] # take first 6 digits of hash of the long identifier

out = f"examples/hgt/highway_model_{NUM_LANES}-lanes-_{NUM_CARS}-cars-{identifier_short}.json"
with open(out, "w") as f:
    json.dump(game, f, indent=4)
    f.write("\n")
