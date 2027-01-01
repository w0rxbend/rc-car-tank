"""All dimensions in mm. Values marked MEASURE are nominal, not checked on real parts.

Frames:
  Corner frame:     X forward, Y outboard, Z up. Origin = wheel centre at static ride.
  Front axle frame: X forward, Y left, Z up. Origin = car centreline at front axle (x_car = +125.0).
  Rear frame:       X forward (toward tub), Y left, Z up. Origin = rear live-axle static centre (x_car = -135.0).
                    NO 180-deg rotation: +X is forward in both front and rear frames.
  Car frame:        X forward, Y left, Z up. Origin at centre of tub (tub seams at x_car = +-80.0).

Hardpoints are for the +Y (left) side at static ride; the -Y (right) side is the mirror image.
"""
import math
import os


# ============================================================================
# Environment selectors (single-run overrides without editing code)
# ============================================================================

# Tire size: 100x44 default crawler tire; 88x40 fallback (+13.6% tractive force, -60 g).
TIRE_OD, TIRE_W = (float(v) for v in os.environ.get("RC_TIRE", "100x44").split("x"))

# Rear 2-stage step-up gear preset: all presets share Z_sum = 48 -> exact same CD = 24.0 mm & housing.
GEAR_MODULE = 1.0               # mm; 1.42 mm pitch tooth thickness (~3.6 walls on 0.4 mm nozzle)
GEAR_PA_DEG = 20.0              # standard involute pressure angle
GEAR_FACE_W = 7.0               # mm gear face width
GEAR_BACKLASH = 0.15            # mm circular backlash for FDM PETG
GEAR_Z_SUM = 48                 # z_drive + z_driven per stage (invariant across all presets)
GEAR_CENTER_DIST = GEAR_MODULE * GEAR_Z_SUM / 2.0   # 24.0 mm EXACT
GEAR_PRESETS = {
    "30x18": (30, 18, 0.0, 0.0),        # 2.78:1 torque  ( 83.3 RPM -> 0.436 / 0.384 m/s)
    "32x16": (32, 16, 0.0, 0.0),        # 4.00:1 default (120.0 RPM -> 0.628 / 0.553 m/s)
    "34x14": (34, 14, -0.20, 0.20),     # 5.90:1 speed   (176.9 RPM -> 0.926 / 0.815 m/s; zero-sum profile shift)
}
_GEAR_ALIASES = {"torque": "30x18", "default": "32x16", "speed": "34x14"}
_gear_raw = os.environ.get("RC_GEAR", "32x16").strip().lower()
GEAR_PRESET = _GEAR_ALIASES.get(_gear_raw, _gear_raw)
if GEAR_PRESET not in GEAR_PRESETS:
    raise ValueError(f"Unknown RC_GEAR={_gear_raw!r}; expected one of {tuple(GEAR_PRESETS)} or {tuple(_GEAR_ALIASES)}")
GEAR_Z_DRIVE, GEAR_Z_DRIVEN, GEAR_X_DRIVE, GEAR_X_DRIVEN = GEAR_PRESETS[GEAR_PRESET]
GEAR_RATIO = (GEAR_Z_DRIVE / GEAR_Z_DRIVEN) ** 2


# ============================================================================
# Car layout, printer envelope, fasteners, fits and finish
# ============================================================================

# --- Car layout (car frame: tub centered at x = 0, seams at x = +-80.0) ---
FRONT_AXLE_X = 125.0            # UNCHANGED from RC-car (45 mm forward of tub front seam)
REAR_AXLE_X = -135.0            # +10 mm rearward for live-axle trailing-arm bay (55 mm aft of tub rear seam)
WHEELBASE = FRONT_AXLE_X - REAR_AXLE_X   # 260.0 mm
TRACK = 210.0
GROUND_Z = -TIRE_OD / 2

# --- Printer (Bambu Lab A1 mini: 180 mm cube, 170 mm usable with 5 mm brim -> max XY <= 160 mm) ---
MAX_PRINT = 170.0               # every part, brim included
BRIM = 5.0

# --- Fasteners: 100% M3 button-head screws, single 2.0 mm hex key (ZERO M2 screws) ---
M3_PILOT = 2.6                  # thread cut in plastic; tune with coupon_screw
M3_CLEAR = 3.4                  # screw passes and is static
M3_PIVOT = 3.2                  # printed part turns on the screw
M3_HEAD_D = 5.7
M3_HEAD_H = 1.65
M3_CBORE_D = 6.4
M3_LENGTHS = (12.0, 20.0, 30.0)
M3_MIN_ENGAGE = 5.0

# --- General fits and finish ---
FIT_FIXED = 0.15                # per side, parts that do not move
FIT_SLIDE = 0.25                # per side, sliding parts
GAP_MOVING = 1.5                # minimum between parts that move past each other
SEAT_CLEAR = 0.05               # bearing press/snug seat clearance; tune with coupon_bearing
R_LARGE = 8.0                   # hoops, windows, plan corners of the body
R_SMALL = 3.0                   # openings, plates, lids, bumper
EDGE = 0.8                      # edge break


# ============================================================================
# Shared wheel & tire geometry (corner frame)
# ============================================================================

WHEEL_W = 36.0
RIM_OD = 72.0
RIM_ID = 67.0
RIM_WALL = 1.2                  # barrel wall between beads
RIM_WINDOWS = 6                 # radial windows; spokes align with front hub-cap screws
KINGPIN_KEY_D = 3.6             # radial hole through front rim and tire for kingpin hex key
RING_LEGS = 6                   # orange TPU accent ring legs locking tire to rim
# Wider than the rim mainly outboard; tread centre sets scrub radius on front corners.
TIRE_Y = (-WHEEL_W / 2 - (TIRE_W - WHEEL_W) * 3 / 8, WHEEL_W / 2 + (TIRE_W - WHEEL_W) * 5 / 8)
TIRE_LUGS = 12                  # per side
TIRE_WALL = 1.2                 # TPU carcass between lugs


# ============================================================================
# Front free-wheel corner: 6804Z (20x32x7) steel ball bearing (corner frame)
# ============================================================================

FRONT_BRG_ID, FRONT_BRG_OD, FRONT_BRG_W = 20.0, 32.0, 7.0   # 6804Z / 6804ZZ
FRONT_BRG_Y0 = 1.0              # inboard bearing face (+1.0 mm gives >= 2.9 mm wheel-to-c_hub gap at full lock + droop)
FRONT_BRG_Y1 = FRONT_BRG_Y0 + FRONT_BRG_W                   # 8.0 mm outboard bearing face
FRONT_SHOULDER_D = 22.8         # inner-race abutment (<= 23.6 mm; clears metal ZZ shield)
FRONT_LIP_ID = 29.2             # outer-race rim lip (>= 28.4 mm; clears metal ZZ shield)
FRONT_LIP_T = 1.5               # inboard rim lip thickness (housing inboard face y = -0.5 mm)
FRONT_HOUSING_OD = 44.8         # central bearing housing OD (R = 22.4 mm)
FRONT_HOUSING_Y1 = 10.5         # hub-cap seat (2.5 mm retention spigot depth)
FRONT_PLATE_T = 3.5             # hub-cap flange thickness (M3x12 seat at y = 14.0 mm)
FRONT_PLATE_SCREW_R = 19.55     # 3x M3x12: 2.225 mm radial wall to 32.05 mm bore, 1.55 mm to 44.8 mm OD
PLATE_SCREW_N = 3               # 3x M3x12 button-head screws
FRONT_BOSS_Y1 = 16.0            # outer cap face (recessed 2.0 mm inside rim lip, 0.35 mm above M3 heads)
FRONT_PLATE_FLARE_Y = 14.3      # 45 deg bevel starts here
FRONT_SPINDLE_CAP_T = 3.0       # stationary inner-race clamp disc (y = 8.0..11.0 mm, 1x M3x12 center screw)
FRONT_CAP_POCKET_Y = 13.7       # rotating cap inner ceiling (1.05 mm clear above stationary M3 head at y = 12.65)
FRONT_CAP_POCKET_D = 25.0       # rotating cap inner clearance bore (1.10 mm radial clear to spindle_cap)
FRONT_WINDOW_R = (23.5, 33.3)   # front rim spoke windows (1.1 mm outside housing R = 22.4)
FRONT_SPOKE_W = (9.0, 6.5)
FRONT_WINDOW_FILLET = 3.5

# Front upright hardpoints (UNCHANGED from RC-car; solid core, Z-symmetric -> 1 STL serves L & R)
SHOULDER_D = FRONT_SHOULDER_D   # alias used by c_hub stop-pad cut
TUBE_Y_IN = -23.5               # inboard spindle end face, flush with steering arm on print bed
PIVOT_Y = -10.0                 # kingpin axis
PIVOT_Z = 21.0                  # upright half height
PIVOT_PILOT = M3_PILOT          # 2.6 mm M3 into PETG
STEER_ARM = (-20.0, -19.0)      # tie-rod hole X, Y
MAX_STEER = 25.0                # inner wheel max angle (deg)
SCRUB = sum(TIRE_Y) / 2 - PIVOT_Y   # 11.0 mm (100x44) / 10.5 mm (88x40)


# ============================================================================
# Front suspension & steering (front axle frame; UNCHANGED from RC-car)
# ============================================================================

# --- C-hub (corner frame) ---
HUB_FORK_Z = (PIVOT_Z + 0.5, PIVOT_Z + 5.5)     # fork arm, mirrored in Z
HUB_FORK_W = 10.0
HUB_POST_X = (5.0, 14.0)
HUB_POST_Y = (-38.0, -28.0)
HUB_BLOCK_HALF_X = 9.0          # hinge block between wishbone ears
HUB_BLOCK_Y = (-39.0, -29.0)
HUB_BLOCK_Z = (13.5, 26.5)      # mirrored in Z
HUB_STOP_DEG = 22.0             # outer wheel hard steering stop

# --- Wishbone hardpoints (front axle frame, Y and Z) ---
LOWER_INNER = (20.0, -16.0)
LOWER_OUTER = (71.0, -18.0)
UPPER_INNER = (27.0, 15.0)
UPPER_OUTER = (71.0, 18.0)
TRAVEL_BUMP = 14.0
TRAVEL_DROOP = 7.0
ARM_T = 6.0                     # wishbone plate
EAR_X = (9.25, 15.25)           # outer ears each side of hub block, M3x30 through both
EAR_D = 8.5
UPPER_WINDOW_HALF_X = 14.0      # clear opening for front shock
UPPER_WINDOW_Y = (32.0, 59.0)

# --- Captive inner pivots: journals on arms, slots in front axle_module ---
RIB_X = (22.0, 28.0)            # transverse ribs, mirrored in X
JOURNAL_X = (21.7, 27.7)
JOURNAL_D = 8.0
JOURNAL_FLAT = 7.0              # height over print flats
JOURNAL_CLEAR = 0.3             # on diameter
ARM_BASE_HALF_X = 21.7          # arm between ribs: 0.3 mm side clearance
PIVOT_BAR_R = 4.4               # arm must stay inside this radius near inner axis

# --- TPU shock (shared identically on ALL 4 corners!) ---
SHOCK_LOWER = (56.0, -9.0)      # front axle frame (Y, Z) at X = 0
SHOCK_UPPER = (31.0, 58.0)      # front axle frame (Y, Z) at X = 0
SHOCK_LEN_DROOP = 76.0
SHOCK_LEN_STATIC = 71.5
SHOCK_LEN_BUMP = 62.5
SHOCK_OVERTRAVEL = 2.7          # extra closing allowed once spring is solid (solid at 59.8 mm)
SHOCK_EYE_W = 6.0               # along pin axis
SHOCK_EYE_D = 9.5
SHOCK_LUG_GAP = 6.4
SHOCK_LUG_T = 5.5               # M3x20 through both lugs
SHOCK_ROD_D = 6.4               # flats at +-3 so it prints lying down
SHOCK_ROD_TIP = 53.0            # from lower eye
SHOCK_PERCH = 10.0              # lower spring seat, from lower eye
SHOCK_TUBE_ID = 6.9
SHOCK_TUBE_OD = 13.0
SHOCK_EAR_R = 5.0               # bayonet ears on rod tip
SHOCK_BORE_END = 5.5            # end of tube bore, from upper eye
SHOCK_ENVELOPE = (22.4, 20.0)   # along pin axis, and across shock perpendicular to pin

# TPU spring: stacked ovals. SPRING_T is the single tuning parameter.
SPRING_T = 2.1
SPRING_B = 20.0                 # depth, print height
SPRING_A = 10.0                 # leaf half span
SPRING_GAPS = (2.6, 3.2, 3.9, 4.5)
SPRING_NODE = 4.0               # fused width where ovals meet
SPRING_HOLE_W = 7.2             # rod passage
SPRING_HOLE_H = 13.5            # in depth, including 45 deg roof
SPRING_PRELOAD = 0.5            # closing at full droop, prevents rattle
SPRING_FREE = sum(SPRING_GAPS) + 2 * len(SPRING_GAPS) * SPRING_T
SHOCK_TUBE_MOUTH = SHOCK_PERCH + SPRING_FREE - SPRING_PRELOAD

# --- Steering (front axle frame) ---
TIE_INNER = (-15.5, 28.0, 3.0)
TIE_OUTER = (STEER_ARM[0], TRACK / 2 + STEER_ARM[1], 5.0)
TIE_ROD_W = 3.0                 # X; preserves GAP_MOVING to spring at full lock
TIE_ROD_H = 6.0                 # Z
TIE_EYE_D = 8.0
TIE_EYE_T = 5.0
RACK_TRAVEL = 7.8               # each way: 25 deg inner / 20.6 deg outer
RACK_OVERTRAVEL = 8.4           # at hub stop
RACK_X = (-21.5, -3.5)
RACK_Z = (-7.8, 1.5)
RACK_HALF_Y = 21.0              # body; tongues continue to tie-rod eyes
CARRIER_X = (-21.5, -9.5)
CARRIER_Z = (1.7, 6.0)
RACK_WINDOW_X = (RACK_X[0] - FIT_SLIDE, RACK_X[1] + FIT_SLIDE)
RACK_WINDOW_Z = (RACK_Z[0] - FIT_SLIDE, CARRIER_Z[1] + FIT_SLIDE)
CORE_WALL_Y = (11.0, 15.0)      # front module side walls guiding rack, mirrored in Y

# TPU servo saver in the rack. SAVER_T is its tuning parameter.
SAVER_T = 2.4
SAVER_A = 6.5
SAVER_H = 6.6
SAVER_GAPS = (3.12, 3.12, 3.12)
SAVER_PRELOAD = 4.36
SAVER_FREE = sum(SAVER_GAPS) + 2 * len(SAVER_GAPS) * SAVER_T
SAVER_LEN = SAVER_FREE - SAVER_PRELOAD
SAVER_TRAVEL = sum(SAVER_GAPS) - SAVER_PRELOAD

# --- SG90 servo, output shaft down, lifts straight up (MEASURE, clones vary) ---
SERVO_AXIS = (-5.0, 0.0)
SERVO_BODY = (23.0, 12.2, 22.7)         # length, width, case height
SERVO_CLEAR = 0.3                       # per side; also fits MG90S
SERVO_AXIS_INSET = 6.0                  # output axis to near end of case
SERVO_EAR_SPAN = 32.5
SERVO_EAR_T = 2.5
SERVO_EAR_DROP = 4.3                    # case face to ear, along output
SERVO_SPLINE_L = 8.3                    # case face to spline tip, tallest clone (31 mm overall)
SERVO_HEIGHTS = (29.0, 30.0, 31.0)
HORN_PEG_MIN = 2.0
SERVO_CASE_Z = 18.0
SERVO_BODY_X = (SERVO_AXIS[0] - SERVO_AXIS_INSET,
                SERVO_AXIS[0] - SERVO_AXIS_INSET + SERVO_BODY[0])
SERVO_EAR_Z = SERVO_CASE_Z + SERVO_EAR_DROP
HORN_R = 12.0
HORN_PEG_D = 4.0
HORN_ADAPTER_Z = (6.6, 11.8)
HORN_ARM_W = 7.6
HORN_SLOT_W = 8.4
HORN_HUB_D = 11.5


# ============================================================================
# Rear live-axle suspension & 2-stage step-up gearbox (rear frame)
# ============================================================================

# --- 1218 right-angle N20 gearmotor: JL-N20-3V-12Z-301-43-C (MEASURE real unit) ---
MOTOR_1218_W = 12.0             # brass gearbox & N20 can height (perp to motor axis in XZ)
MOTOR_1218_H = 10.0             # brass gearbox & N20 flats thickness (along Y)
MOTOR_1218_GB_L = 18.0          # brass worm/spur gearbox housing length
MOTOR_1218_SHAFT_INSET = 4.5    # output shaft centre from far end of brass gearbox (13.5 mm to can seam)
MOTOR_1218_CAN_L = 15.0         # N20 motor can length
MOTOR_1218_WIRE_L = 3.0         # endbell & solder terminal allowance
MOTOR_1218_BOSS_D = 5.0         # brass shaft-locating boss OD
MOTOR_1218_BOSS_L = 1.5         # brass locating boss height
SHAFT_D = 3.0                   # output D-shaft OD
SHAFT_FLAT = 2.5                # thickness across the D flat
SHAFT_L = 10.0                  # output D-shaft protrusion from brass face
MOTOR_CLEAR = 0.3               # total pocket clearance
MOTOR_NOMINAL_V = 3.0           # 3V rated motor (NEVER feed 5V or 6V!)
MOTOR_RAIL_V = 3.2              # dedicated buck set to 3.2V to compensate DRV8833 drop
MOTOR_NO_LOAD_RPM = 30.0        # no-load output speed at 3.0V

# --- 3-shaft gearbox layout (rear frame, origin O = (0, 0) at rear axle static centre) ---
# Exact trigonometric definitions guarantee |L - O| == |M - L| == GEAR_CENTER_DIST (24.000 mm).
# Fits cleanly inside rear_module bay X in [-26.5, +51.0] across droop (-7.45) to solid bottom-out (+17.8),
# with 37.0 mm static ground clearance (31.0 mm on 88 mm tires) and Z_max = 65.9 mm < 70 mm roofline at +14 mm bump.
GEAR_LAY_ANGLE_DEG = 40.0       # angle of layshaft L from output O in XZ (+X = 0 deg, +Z = +90 deg)
GEAR_MOT_FROM_LAY_DEG = 132.0   # angle of motor M from layshaft L in XZ
MOTOR_TILT_DEG = -12.0          # motor body axis points forward-down toward tub rear wire slot
AXLE_SHAFT_XZ = (0.0, 0.0)
LAYSHAFT_XZ = (
    GEAR_CENTER_DIST * math.cos(math.radians(GEAR_LAY_ANGLE_DEG)),
    GEAR_CENTER_DIST * math.sin(math.radians(GEAR_LAY_ANGLE_DEG)),
)
MOTOR_SHAFT_XZ = (
    LAYSHAFT_XZ[0] + GEAR_CENTER_DIST * math.cos(math.radians(GEAR_MOT_FROM_LAY_DEG)),
    LAYSHAFT_XZ[1] + GEAR_CENTER_DIST * math.sin(math.radians(GEAR_MOT_FROM_LAY_DEG)),
)
GEAR_RADIAL_CLEAR = 1.0         # radial clearance from largest (34T) gear tips to pod cavity wall
GEAR_CASE_WALL = 2.0            # outer radial wall thickness of gearbox pod
GEAR_ELEPHANT_CHAMFER = 0.35    # bottom-face chamfer on flat-printed gears for elephant's-foot relief
LAYSHAFT_PIN_D = 3.0            # M3x30 double-shear through-bolt supported in both outer pod walls
LAYSHAFT_BORE_D = 3.25          # compound_laygear bore running clearance on M3 shank
LAYSHAFT_BOSS_OD = 9.0          # pod boss around layshaft pin (R = 4.5 mm; 3.4 mm clear of motor pocket)

# --- Symmetric gearbox pod Y-stackup (total width 32.65 mm, centred on Y = 0) ---
POD_WALL_R = (-16.30, -14.10)           # 2.20 mm right outer housing wall
MOTOR_BODY_Y = (-14.10, -3.80)          # 10.30 mm pocket for 10.0 mm 1218 gearbox & N20 flats
POD_BULKHEAD_Y = (-3.80, -1.80)         # 2.00 mm internal bulkhead (5.4 mm locating bore for 5.0 mm boss)
STAGE1_CAVITY_Y = (-1.80, 5.70)         # 7.50 mm bay; motor D-shaft reaches Y = +6.20 mm (7.75 mm hub engage)
STAGE1_Y = (-1.55, 5.45)                # 7.00 mm Stage 1 gears (motor 30/32/34T -> layshaft 18/16/14T)
STAGE2_CAVITY_Y = (6.45, 13.95)         # 7.50 mm bay; compound laygear collar bridges Y = 5.45..6.70 mm
STAGE2_Y = (6.70, 13.70)                # 7.00 mm Stage 2 gears (layshaft 30/32/34T -> output 18/16/14T)
POD_COVER_Y = (13.95, 16.35)            # 2.40 mm removable left gear cover (4x M3x12 perimeter screws)
POD_Y = (POD_WALL_R[0], POD_COVER_Y[1]) # (-16.30, +16.35) mm
POD_FLANGE_Y = 16.5                     # bolted keyed flange plane where L/R trailing arms attach (2x M3x20/side)

# --- Two-half printable rear drive axle, sleeves, bushings & wheel hub ---
REAR_AXLE_HEX_AF = 7.0                  # horizontally-printed PETG hex shaft across-flats (R_circ = 4.04 mm)
REAR_AXLE_HEX_CLEAR = 0.15              # per side -> 7.30 mm AF spool bore (1.74 mm min wall under 14T shifted roots)
REAR_AXLE_SPLIT_Y = 11.70               # split inside central output spool -> 6.0 mm hex engage per half-shaft
REAR_SPOOL_Y = (5.70, 17.70)            # 12.0 mm integral hex socket collar on gear_stage2_output
REAR_SPOOL_OD = 12.0                    # outboard collar OD passing through 12.4 mm bore in left cover
REAR_SLEEVE_OD = 12.0                   # vertically-printed smooth round journal sleeve (0.12 mm layers)
REAR_SLEEVE_HEX_CLEAR = 0.10            # per side -> 7.20 mm AF slide-on hex bore (1.84 mm wall at corners)
REAR_BUSH_RUN_CLEAR = 0.30              # diametral running clearance for greased PETG bushing
REAR_BUSH_ID = REAR_SLEEVE_OD + REAR_BUSH_RUN_CLEAR   # 12.30 mm
REAR_BUSH_OD = 18.0                     # press-fit into 18.10 mm bore in trailing-arm outboard boss
REAR_BUSH_LEN = 10.0
REAR_BUSH_Y = (89.0, 99.0)              # bushing centre |Y| = 94.0 mm -> 11.0 mm cantilever to wheel centre 105.0 mm
REAR_AXLE_TUBE_OD = 18.0                # live-axle tube between pod flange and bushing boss
REAR_AXLE_TUBE_ID = 10.5                # clears 7.0 mm AF hex shaft (R_circ = 4.04) by 1.21 mm radial
REAR_BUSH_HOUSING_OD = 22.0             # outboard bushing housing boss (R = 11.0 << 33.5 mm rim ID/2)
REAR_BUSH_HOUSING_Y = (88.0, 99.0)      # sits cleanly inside 67.0 mm ID rear rim barrel
REAR_CLIP_GROOVE_Y = (71.7, 74.3)       # 2.6 mm wide x 5.6 mm dia groove in 7.0 AF hex shaft (rear_axle_sleeve slides right over)
REAR_CLIP_SLOT_Y = (71.5, 74.5)         # 3.0 mm wide neutral-axis (-X) clip slot in trailing-arm axle tube
REAR_CLIP_GROOVE_D = 5.6                # 5.6 mm core (5.8 MPa shear at 200 Nmm stall -> 5x PETG safety factor)
REAR_CLIP_T = 2.3                       # axial thickness of orange PETG snap-in rear_axle_clip
REAR_THRUST_Y = (99.15, 100.35)         # 1.2 mm thrust collar (0.15 mm axial play to bushing face at |Y| = 99.0)
REAR_THRUST_OD = 14.5
REAR_HUB_HEX_AF = 12.0                  # integral wheel drive hex on outboard end of half-shaft
REAR_HUB_HEX_CLEAR = 0.15               # per side -> 12.30 mm AF drive pocket in rear_rim
REAR_HUB_Y = (100.35, 108.35)           # 8.0 mm axial engagement (corner frame y = -4.65..+3.35 mm)
REAR_HALF_SHAFT_R_LEN = REAR_HUB_Y[1] + REAR_AXLE_SPLIT_Y   # 120.05 mm (+10 brim = 130.05 <= 170 mm)
REAR_HALF_SHAFT_L_LEN = REAR_HUB_Y[1] - REAR_AXLE_SPLIT_Y   #  96.65 mm (+10 brim = 106.65 <= 170 mm)
REAR_RIM_HOUSING_OD = 36.0              # rear rim central hub boss OD
REAR_RIM_HUB_Y = (REAR_HUB_Y[0] - TRACK / 2, 8.5)           # (-4.65, +8.5) mm in corner frame
REAR_HUB_WASHER_OD = 12.0               # recessed printed washer under single M3x20 rear wheel screw
REAR_HUB_WASHER_T = 2.0
REAR_WINDOW_R = (19.5, 33.3)            # rear rim spoke windows (1.5 mm outside 18.0 mm hub R)
REAR_SPOKE_W = (9.0, 6.5)
REAR_WINDOW_FILLET = 3.5

# --- Rear live-axle trailing-arm kinematics (rear frame, planar XZ shocks -> ZERO binding) ---
REAR_PIVOT_XZ = (48.0, -4.0)            # trailing-arm hinge axis (Y-parallel, coaxial with shock eyes)
REAR_ARM_LEN = math.hypot(*REAR_PIVOT_XZ)                   # 48.166 mm
REAR_ARM_Y = 50.0                       # trailing-arm & shock plane, mirrored +-Y
REAR_ARM_W = 8.0                        # beam width in Y (fits inside REAR_CLEVIS_GAP = 8.4 mm)
REAR_CLEVIS_GAP = 8.4                   # rear_module trailing-arm clevis slot width
REAR_SHOCK_LOWER = (17.5, 50.0, 1.0)    # lower eye on top of trailing arm (3.78 mm clear of 18 mm axle tube)
REAR_SHOCK_UPPER = (50.5, 50.0, 64.5)   # upper eye in rear_shock_deck hoop (reuses exact front shock STLs!)
REAR_TRAVEL_BUMP = TRAVEL_BUMP          # 14.0 mm -> shock len 62.477 mm (spec 62.5)
REAR_TRAVEL_DROOP = 7.45                # 7.45 mm -> shock len 75.999 mm (spec 76.0; at -7.0 -> 75.738 mm)


# ============================================================================
# Chassis modules, tub, shell, bumpers, battery & electronics
# ============================================================================

# --- Front axle module and shock deck (front axle frame; UNCHANGED from RC-car) ---
MODULE_BACK_X = -45.0                   # face against tub (x_car = +80.0)
MODULE_BOTTOM_Z = -20.0
MODULE_TOP_Z = 19.6                     # deck underside between ribs
RIB_HALF_Y = 34.5
SKID_T = 2.4
DECK_T = 4.0
DECK_EDGE_Y = 29.0
HOOP_TOP_Z = 64.0

# --- Rear module and rear shock deck (rear frame) ---
REAR_TUB_FACE_X = -REAR_AXLE_X - 80.0   # +55.0 mm (meets tub seam at x_car = -80.0)
REAR_FLANGE_T = 4.0                     # front bulkhead flange x_rear = +51.0..+55.0
REAR_BRIDGE_Y = (29.0, 35.5)            # twin overhead bridge spars (+12.6 mm clear of pod, +3.3 mm clear of shocks)
REAR_BRIDGE_Z = (33.0, 41.0)            # top flat print/mount face at z = +41.0 mm
REAR_PROW_X = (-38.0, -26.5)            # rear bumper bulkhead (+2.8 mm clear of pod at full droop, +8.0 mm at static)
REAR_HOOP_TOP_Z = 70.0                  # flush with 70.0 mm white cabin roof peak
REAR_BUMPER_X = (-55.0, -28.3)          # reused front bumper STL rotated 180 deg about Z (leads 50 mm tire by 5 mm)

# --- Tub (car frame; widened across the central battery bay for generous holder & wire room) ---
TUB_HALF_X = 79.7                       # 0.3 mm clearance to modules at x_car = +-80.0
TUB_BOTTOM_Z = -20.0
TUB_TOP_Z = 18.0
TUB_WALL = 2.0
TUB_FLOOR = 1.6
JOINT_Y = 22.0                          # tub-module dovetails, mirrored in Y
DOVETAIL_NECK = 8.0
DOVETAIL_DEPTH = 5.0
DOVETAIL_TOP_Z = 12.0

# --- Shell (car frame; matches widened tub seamlessly across x = [-80, +80]) ---
SHADOW_GAP = 2.0
SHELL_BASE_Z = TUB_TOP_Z + SHADOW_GAP
SHELL_WALL = 1.6
SHELL_TAIL_T = 3.4                      # tail opening bead: first layer of 160 mm tall print
# (x, base half-width, roof half-width, roof z, roof edge radius)
# Widened to 51.5 mm half-width (103 mm outer / 99 mm inner) at battery bay centre,
# tapering back to 36.0 mm at x = +-80.0 so front & rear module seams stay unchanged.
BODY_STATIONS = ((-80.0, 36.0, 26.0, 50.0, 10.0),
                 (-42.0, 49.0, 34.5, 65.5, 12.0),
                 (0.0, 51.5, 35.5, 70.0, 12.0),
                 (42.0, 49.0, 31.0, 58.5, 12.0),
                 (80.0, 36.0, 24.0, 38.0, 9.0))
WINDOW_XZ = ((-46.0, 28.0), (40.0, 28.0), (13.0, 55.0), (-34.0, 55.0))
WINDOW_R = R_LARGE
FACE_ARC_X = 46.0                       # crest of prow arc (front axle frame)
BUMPER_X = (28.3, 55.0)                 # front axle frame; leads 50 mm tire radius by 5 mm

# --- Battery and electronics (MEASURE all; single DRV8833 + dedicated 3.2V motor buck + 5V logic buck) ---
BATTERY = (80.0, 78.0, 21.0)            # 4S 18650 holder, allow +-2
BATTERY_CLEAR = 1.0                     # per side
BATTERY_WIRE = 4.0                      # free at each end for tabs and wires
BATTERY_CELL_Y = (-29.25, -9.75, 9.75, 29.25)
ESP32 = (28.0, 63.0, 12.0)              # across car in front signal_sled
DRV8833 = (18.0, 21.0, 5.0)             # 1x DRV8833 (both H-bridges paralleled for single 3V N20)
BMS = (20.0, 60.0, 5.0)                 # 4S BMS on power_sled floor
BUCK = (22.0, 44.0, 15.0)               # 2x bucks: lower = 3.2V motor rail, upper = 5.0V ESP32 + SG90 rail
CAPACITOR = (10.0, 20.0)                # 1000 uF 16V low-ESR across 3.2V DRV8833 VM/GND
SWITCH = (13.0, 20.0)                   # rocker switch panel cut-out

# --- Loads used in structural checks (N, kg) ---
MASS_TARGET = 1.25
WHEEL_LOAD_DESIGN = 160.0
