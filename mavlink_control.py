from pymavlink import mavutil
import time

class Drone:
    def __init__(self, port, baud=None):

        if port.startswith("udp"):
            # UDP telemetry (Skydroid)
            self.master = mavutil.mavlink_connection(
                port,
                autoreconnect=True,
                source_system=255
            )
        else:
            # USB Pixhawk — IMPORTANT: do NOT pass baud
            self.master = mavutil.mavlink_connection(
                port,
                autoreconnect=True,
                source_system=255
            )

        self.master.wait_heartbeat()
        print("MAVLink connected")

    def set_mode(self, mode):
        self.master.set_mode_apm(mode)
        time.sleep(1)

    def send_velocity(self, vx, vy, vz):
        self.master.mav.set_position_target_local_ned_send(
            0,
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED,
            0b0000111111000111,
            0, 0, 0,
            vx, vy, vz,
            0, 0, 0,
            0, 0
        )

    def land(self):
        self.set_mode("LAND")

    def is_landed(self):
        msg = self.master.recv_match(type='EXTENDED_SYS_STATE', blocking=False)
        if msg:
            return msg.landed_state == 1
        return False

    def set_servo(self, servo, pwm):
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
            0,
            servo, pwm,
            0, 0, 0, 0, 0
        )
