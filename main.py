import cv2
import time
import math
from enum import Enum

from config import *
from mavlink_control import Drone
from vision_qr import QRDetectorQRDet
from pymavlink import mavutil 

# =========================
# CONFIGURATION
# =========================
# Mission Parameters
TAKEOFF_ALT = 5.0       
WAYPOINT_LAT = 13.2633555
WAYPOINT_LON = 80.0275985
WAYPOINT_ALT = 5.0      

# Servo Configuration (AUX 2 / Servo 10)
# NOTE: Ensure SERVO10_FUNCTION is set to 0 (Disabled) or 28 (Gripper) in Mission Planner
SERVO_CHANNEL = 10      # AUX 2 is typically Servo 10
SERVO_START_PWM = 1000  # Initial Position (Holding Payload)
SERVO_DROP_PWM = 2000   # Drop Position (Released)
ACTUATION_DELAY = 2.0   # Time to wait after drop

# Speed Parameters
SPEED_CRUISE = 4.0      
SPEED_APPROACH = 1.0    
SPEED_CREEP = 0.3       

# Distances
DIST_APPROACH = 20.0    
DIST_CREEP = 5.0        
DIST_ALIGNED = 1.0      

# Alignment Settings
ALIGN_TOLERANCE_PX = 40      
ALIGN_UPDATE_INTERVAL = 2.5 
ALIGN_VELOCITY = 0.20        
ALIGN_BURST_TIME = 0.4       

GROUND_WAIT_TIME = 5.0 

# =========================
# STATES
# =========================
class State(Enum):
    INIT = 0
    TAKEOFF = 1
    GOTO_WAYPOINT = 2
    ALIGN_AND_LAND = 3
    PAYLOAD_DROP = 4     # New State for Servo Logic
    RETAKEOFF = 5
    FLY_TO_HOME = 6 
    FINAL_LAND = 7

state = State.INIT

# =========================
# HELPER FUNCTIONS
# =========================
def get_distance_metres(lat1, lon1, lat2, lon2):
    dlat = lat2 - lat1
    dlong = lon2 - lon1
    return math.sqrt((dlat*dlat) + (dlong*dlong)) * 1.113195e5

def set_speed(master, speed_ms):
    print(f"[MISSION] Setting Speed to {speed_ms} m/s")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
        0, 1, speed_ms, -1, 0, 0, 0, 0
    )

def send_velocity(master, vx, vy, vz):
    master.mav.set_position_target_local_ned_send(
        0, master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
        0b0000111111000111, 0, 0, 0, vx, vy, vz, 0, 0, 0, 0, 0
    )

def get_global_position(master):
    msg = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=0.1)
    if msg: return msg.lat / 1e7, msg.lon / 1e7
    return None, None

def set_parameter(master, param_id, value):
    print(f"[PARAM] Setting {param_id} to {value}...")
    master.mav.param_set_send(
        master.target_system, master.target_component,
        param_id.encode('utf-8'),
        value,
        mavutil.mavlink.MAV_PARAM_TYPE_REAL32
    )
    time.sleep(1.0)

def set_servo(master, channel, pwm):
    """
    Sets the servo PWM value.
    Channel 10 = AUX 2.
    """
    print(f"[SERVO] Setting Channel {channel} to {pwm} PWM")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
        0,
        channel,  # Servo Instance (Channel)
        pwm,      # PWM Value
        0, 0, 0, 0, 0
    )

def arm_vehicle_with_override(master):
    print("[MISSION] Overriding Throttle to Minimum for Arming...")
    master.mav.rc_channels_override_send(
        master.target_system, master.target_component,
        0, 0, 1000, 0, 0, 0, 0, 0
    )
    time.sleep(1.0)
    print("[MISSION] Sending Arm Command...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0, 1, 0, 0, 0, 0, 0, 0
    )
    master.motors_armed_wait()
    print("[MISSION] Vehicle ARMED.")
    print("[MISSION] Releasing Throttle Override...")
    master.mav.rc_channels_override_send(
        master.target_system, master.target_component,
        0, 0, 0, 0, 0, 0, 0, 0 
    )
    time.sleep(0.5)

# =========================
# INITIALIZATION
# =========================
print("[SYSTEM] Initializing Drone...")
while True:
    try:
        drone = Drone(MAVLINK_PORT, MAVLINK_BAUD)
        msg = drone.master.wait_heartbeat(timeout=3)
        if msg:
            print("[SYSTEM] MAVLink Connected")
            print(f"[SYSTEM] System ID: {drone.master.target_system}")
            break
        print("[SYSTEM] Retrying connection...")
    except Exception:
        time.sleep(1)

drone.master.mav.request_data_stream_send(
    drone.master.target_system, drone.master.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1
)

qr = QRDetectorQRDet()
cap = cv2.VideoCapture(1, cv2.CAP_DSHOW)
if not cap.isOpened():
    cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)

cap.set(cv2.CAP_PROP_FRAME_WIDTH, IMG_WIDTH)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, IMG_HEIGHT)

# Variables
ground_wait_start = None
current_speed_stage = 0 
last_correction_time = 0
alignment_step_active = False
alignment_stop_time = 0

# Home Location Variables
HOME_LAT = 0
HOME_LON = 0
HOME_RECORDED = False

print(f"[SYSTEM] Ready. Starting Mission Logic.")

# =========================
# MAIN CONTROL LOOP
# =========================
while True:
    ret, frame = cap.read()
    if not ret: continue
    
    found, cx, cy, area, msg, bbox = qr.detect(frame)

    if bbox:
        x1, y1, x2, y2 = bbox
        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.circle(frame, (int(cx), int(cy)), 5, (0, 0, 255), -1)
        cv2.putText(frame, "TARGET", (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
        
    center_x, center_y = IMG_WIDTH // 2, IMG_HEIGHT // 2
    cv2.rectangle(frame, 
                  (center_x - ALIGN_TOLERANCE_PX, center_y - ALIGN_TOLERANCE_PX),
                  (center_x + ALIGN_TOLERANCE_PX, center_y + ALIGN_TOLERANCE_PX),
                  (0, 255, 255), 1)

    # 2. State Machine Logic
    
    # --- STATE: INIT ---
    if state == State.INIT:
        if not HOME_RECORDED:
            lat, lon = get_global_position(drone.master)
            if lat is not None and lat != 0:
                HOME_LAT = lat
                HOME_LON = lon
                HOME_RECORDED = True
                print(f"[MISSION] HOME SAVED: {HOME_LAT}, {HOME_LON}")
            else:
                print("[MISSION] Waiting for GPS lock to save Home...")
                time.sleep(1)
                continue 

        print("[MISSION] Setting Parameters...")
        # Optional: Disable GPS Arming check if testing inside
        # set_parameter(drone.master, "ARMING_CHECK", 72390) 
        set_parameter(drone.master, "COMPASS_MAG_CHECK", 1)
        
        # --- NEW: Initialize Servo to Start Position (2000) ---
        set_servo(drone.master, SERVO_CHANNEL, SERVO_START_PWM)
        time.sleep(1) # Wait for servo to move
        
        print("[MISSION] Switching to GUIDED...")
        drone.set_mode("GUIDED")
        time.sleep(1)
        
        arm_vehicle_with_override(drone.master)
        
        set_speed(drone.master, SPEED_CRUISE)
        
        print(f"[MISSION] Taking off to {TAKEOFF_ALT}m...")
        drone.master.mav.command_long_send(
            drone.master.target_system, drone.master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0, 0, 0, 0, 0, 0, TAKEOFF_ALT
        )
        state = State.TAKEOFF

    # --- STATE: TAKEOFF ---
    elif state == State.TAKEOFF:
        msg = drone.master.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=0.1)
        if msg:
            current_alt = msg.relative_alt / 1000.0
            if current_alt >= TAKEOFF_ALT * 0.95:
                print("[MISSION] Altitude Reached -> GOING TO WAYPOINT")
                drone.master.mav.mission_item_int_send(
                    drone.master.target_system, drone.master.target_component,
                    0, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                    mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                    2, 0, 0, 0, 0, 0,
                    int(WAYPOINT_LAT * 1e7), int(WAYPOINT_LON * 1e7), WAYPOINT_ALT
                )
                state = State.GOTO_WAYPOINT

    # --- STATE: GOTO WAYPOINT ---
    elif state == State.GOTO_WAYPOINT:
        if found:
            print("[MISSION] QR DETECTED! -> STOPPING & STARTING ALIGNMENT")
            send_velocity(drone.master, 0, 0, 0)
            state = State.ALIGN_AND_LAND
            last_correction_time = time.time()
            continue 

        cur_lat, cur_lon = get_global_position(drone.master)
        if cur_lat is not None:
            dist = get_distance_metres(cur_lat, cur_lon, WAYPOINT_LAT, WAYPOINT_LON)
            
            if dist > DIST_APPROACH and current_speed_stage != 0:
                set_speed(drone.master, SPEED_CRUISE)
                current_speed_stage = 0
            elif DIST_CREEP < dist <= DIST_APPROACH and current_speed_stage != 1:
                set_speed(drone.master, SPEED_APPROACH)
                current_speed_stage = 1
            elif dist <= DIST_CREEP and current_speed_stage != 2:
                set_speed(drone.master, SPEED_CREEP)
                current_speed_stage = 2

    # --- STATE: ALIGN AND LAND ---
    elif state == State.ALIGN_AND_LAND:
        now = time.time()
        
        if alignment_step_active and (now >= alignment_stop_time):
            send_velocity(drone.master, 0, 0, 0)
            alignment_step_active = False
            last_correction_time = now

        if not alignment_step_active:
            if (now - last_correction_time) > ALIGN_UPDATE_INTERVAL:
                if found:
                    err_x = cx - center_x
                    err_y = cy - center_y
                    
                    if abs(err_x) < ALIGN_TOLERANCE_PX and abs(err_y) < ALIGN_TOLERANCE_PX:
                        print(f"[ALIGN] CENTERED! (Within {ALIGN_TOLERANCE_PX}px) -> LANDING")
                        print("QuantumRealm")
                        time.sleep(1)
                        drone.set_mode("LAND")
                        # Flush heartbeat buffer so we catch the fresh disarm signal
                        while drone.master.recv_match(type='HEARTBEAT', blocking=False): pass
                        state = State.PAYLOAD_DROP # Go to Drop State
                    else:
                        vx = 0
                        vy = 0
                        if err_y < -ALIGN_TOLERANCE_PX: vx = ALIGN_VELOCITY
                        elif err_y > ALIGN_TOLERANCE_PX: vx = -ALIGN_VELOCITY
                        if err_x > ALIGN_TOLERANCE_PX: vy = ALIGN_VELOCITY
                        elif err_x < -ALIGN_TOLERANCE_PX: vy = -ALIGN_VELOCITY
                        
                        send_velocity(drone.master, vx, vy, 0)
                        alignment_step_active = True
                        alignment_stop_time = now + ALIGN_BURST_TIME
                else:
                    send_velocity(drone.master, 0, 0, 0)
                    last_correction_time = now

    # --- STATE: PAYLOAD DROP (Servo Logic) ---
    elif state == State.PAYLOAD_DROP:
        # 1. Wait for Disarm
        if ground_wait_start is None:
            msg = drone.master.recv_match(type='HEARTBEAT', blocking=True, timeout=1.0)
            if msg and msg.get_srcComponent() == 1:
                is_armed = msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                if not is_armed:
                    print("[MISSION] Touchdown Confirmed.")
                    
                    # 2. ACTUATE SERVO: Move from 2000 -> 1000
                    print("[ACTION] Actuating Servo (DROP)...")
                    set_servo(drone.master, SERVO_CHANNEL, SERVO_DROP_PWM)
                    
                    print(f"[MISSION] Waiting {ACTUATION_DELAY}s before takeoff...")
                    ground_wait_start = time.time()
        
        # 3. Wait Timer
        else:
            if time.time() - ground_wait_start >= ACTUATION_DELAY:
                print("[MISSION] Wait Complete -> RETAKEOFF")
                state = State.RETAKEOFF

    # --- STATE: RE-TAKEOFF ---
    elif state == State.RETAKEOFF:
        print("[MISSION] Switching to GUIDED & Arming...")
        drone.set_mode("GUIDED")
        time.sleep(1)
        
        # Reset Servo to Start (Optional, or leave it open?)
        # set_servo(drone.master, SERVO_CHANNEL, SERVO_START_PWM)

        arm_vehicle_with_override(drone.master)
        
        set_speed(drone.master, SPEED_CRUISE) 
        
        print(f"[MISSION] Taking off to {TAKEOFF_ALT}m...")
        drone.master.mav.command_long_send(
            drone.master.target_system, drone.master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0, 0, 0, 0, 0, 0, TAKEOFF_ALT
        )
        print("[MISSION] Ascending...")
        time.sleep(10) 
        state = State.FLY_TO_HOME

    # --- STATE: FLY TO HOME ---
    elif state == State.FLY_TO_HOME:
        print(f"[MISSION] Returning to Saved Home: {HOME_LAT}, {HOME_LON}")
        
        drone.master.mav.mission_item_int_send(
            drone.master.target_system, drone.master.target_component,
            0, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            2, 0, 0, 0, 0, 0,
            int(HOME_LAT * 1e7), int(HOME_LON * 1e7), TAKEOFF_ALT
        )
        
        while True:
            cur_lat, cur_lon = get_global_position(drone.master)
            if cur_lat:
                dist = get_distance_metres(cur_lat, cur_lon, HOME_LAT, HOME_LON)
                if dist < 2.0:
                    print("[MISSION] Home Reached -> LANDING")
                    state = State.FINAL_LAND
                    break
            
            if cap.isOpened():
                ret, frame = cap.read()
                if ret:
                    cv2.putText(frame, f"RETURNING HOME ({dist:.1f}m)", (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                    cv2.imshow("Drone Vision", frame)
                    cv2.waitKey(1)
            time.sleep(0.5)

    # --- STATE: FINAL LAND ---
    elif state == State.FINAL_LAND:
        drone.set_mode("LAND")
        print("[MISSION] Landing at Home. Mission Complete.")
        break

    status_text = f"MODE: {state.name}"
    if state == State.ALIGN_AND_LAND and alignment_step_active:
        status_text += " (NUDGING)"
    elif state == State.ALIGN_AND_LAND:
        status_text += " (WAITING)"
        
    cv2.putText(frame, status_text, (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    cv2.imshow("Drone Vision", frame)
    if cv2.waitKey(1) & 0xFF == 27:
        break

cap.release()
cv2.destroyAllWindows()