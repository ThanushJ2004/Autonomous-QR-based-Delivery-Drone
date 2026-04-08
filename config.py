MAVLINK_PORT = "COM14"   # change if needed
MAVLINK_BAUD = 57600

IMG_WIDTH = 640
IMG_HEIGHT = 480

# -------------------------
# ALTITUDE CONTROL (TIME-BASED)
# -------------------------
DESCENT_VZ = 0.05     # m/s (VERY SLOW)
DESCENT_TIME = 20     # seconds to reach ~10 cm
HOVER_STABLE_TIME = 3.0

# -------------------------
# STABILITY
# -------------------------
QR_STABLE_TIME = 2.5
CENTER_STABLE_TIME = 3.0

CENTER_TOL_X = 0.03
CENTER_TOL_Y = 0.03

# -------------------------
# MOTION (VERY SLOW – LAG SAFE)
# -------------------------
MAX_VEL = 0.10
VEL_DEADBAND = 0.02
LPF_ALPHA = 0.15

# -------------------------
# SERVO
# -------------------------
SERVO_NUMBER = 9
SERVO_DROP_PWM = 1900
SERVO_HOLD_PWM = 1100
