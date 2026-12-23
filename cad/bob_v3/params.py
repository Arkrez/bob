"""Bob V3 (crab): every number the CAD, the stress tests and the simulation share. mm, kg, N·m unless noted.

Frame: x forward, y left, z up. The limb module (yaw, pitch, knee) is the same part set for all 6 legs and both arms.
"""
from dataclasses import dataclass
from math import cos, radians, sin


@dataclass(frozen=True)
class Actuator:
    name: str
    peak: float      # N·m, short bursts
    rated: float     # N·m, continuous on the maker's heat sink
    speed: float     # rad/s, no load at 48 V
    mass: float      # kg
    od: float        # mm, housing
    depth: float     # mm
    price: float     # USD list
    armature: float  # kg·m^2, reflected rotor inertia (ESTIMATE)
    # Bolt circles come from a reseller's page: check them on a real unit. See README "Before you cut metal".
    out_bcd: float
    out_n: int
    out_screw: float
    case_bcd: float
    case_n: int
    case_screw: float


# Torque, speed, mass, envelope and bolt circles: store pages and manuals read 2026-12-23 (README, Sources).
# The RS06 bolt circles were not listed anywhere I could open: ESTIMATES. Reflected rotor inertias are ESTIMATES too.
RS02 = Actuator("RobStride 02", 17, 6, 42.9, 0.405, 78.5, 45.5, 145, 0.004, 24, 9, 3, 73, 6, 4)
RS06 = Actuator("RobStride 06", 36, 11, 50, 0.621, 88, 49, 239, 0.012, 32, 9, 4, 81, 8, 4)
RS03 = Actuator("RobStride 03", 60, 20, 20.9, 0.880, 106, 56, 250, 0.020, 30.35, 9, 4, 98, 8, 4)
RS04 = Actuator("RobStride 04", 120, 40, 20.9, 1.420, 120, 56, 319, 0.040, 35.86, 9, 5, 106, 10, 4)

YAW, PITCH, KNEE = RS02, RS04, RS06      # legs. An RS03 at the pitch joint ran over its continuous rating (rl/v3/eval.py)
ARM_YAW, ARM_PITCH = RS06, RS03          # arms. A sideways push on the end of a long tool overloads an RS02 (sizing.py)

# limb module
L_COXA = 100.0      # yaw axis -> pitch axis
L_FEMUR = 220.0     # pitch axis -> knee axis
L_TIBIA = 420.0     # knee axis -> centre of the foot ball (legs)
L_FORE = 360.0      # knee axis -> middle of the ball in the claw (arms)
FOOT_R = 22.0
TUBE_OD, TUBE_T = 30.0, 2.0
GAP = 104.0         # clear height between the two chassis decks, where the coxa turns

# yaw-axis positions (left side; the right side mirrors y) and the way each limb points at rest (deg from +x)
LEGS = {"F": (170.0, 140.0, 55.0), "M": (-20.0, 160.0, 90.0), "R": (-210.0, 140.0, 125.0)}
ARM = (290.0, 75.0, 0.0)

# standing pose: femur up FEMUR_UP deg, tibia vertical (so the knee motor carries almost nothing at rest)
FEMUR_UP = 45.0
STAND_R = L_COXA + L_FEMUR * cos(radians(FEMUR_UP))                   # yaw axis -> foot, horizontal
STAND_H = L_TIBIA + FOOT_R - L_FEMUR * sin(radians(FEMUR_UP))         # pitch axis above the ground

PLATE_FEMUR = 4.0
PLATE_COXA = 7.0
DECK = 4.0

# Carvera work area (Makera): 360 x 240 x 140 mm. The Air is 300 x 200 x 130.
CARVERA = (360, 240, 140)

# EGO tools: mass with the pack fitted (kg), overall length (m), grip points, balance point and working load (N).
# com and grips are measured from the rear end and are ESTIMATES from the layout (pack at the back, motor at the head):
# find each real tool's balance point and clamp the two balls either side of it.
LB = 0.45359237
TOOLS = {
    # mass sources: EGO product page (trimmer), Pro Tool Reviews (blower, hedge), gardenpowerscout + EGO battery manual (saw)
    "trimmer": dict(mass=(7.63 + 2.87) * LB, length=1.75, com=0.70, grips=(0.50, 0.88), force=15.0),
    "blower": dict(mass=9.81 * LB, length=0.95, com=0.30, grips=(0.14, 0.50), force=20.8),
    "hedge": dict(mass=10.5 * LB, length=1.18, com=0.38, grips=(0.20, 0.56), force=20.0),
    "polesaw": dict(mass=(9.37 + 2.87) * LB, length=2.33, com=1.00, grips=(0.40, 0.80), force=30.0),
    # push force: mean measured on a 35 kg walk-behind mower in 13 cm grass (peak 138 N); README, Sources
    "mower": dict(mass=69.5 * LB, length=1.4, com=0.0, grips=None, force=105.4),
}
