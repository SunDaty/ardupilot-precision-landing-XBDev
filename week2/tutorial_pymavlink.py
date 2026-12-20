from pymavlink import mavutil
import time 
import math

# 1. Kết nối với MAVLink
master = mavutil.mavlink_connection('udpin:localhost:14550')
master.wait_heartbeat()         # wait for heartbeat 
print("Kết nối! (system %u component %u)" % (master.target_system, master.target_component))

# 2. MODE GUIDED + ARM
mode_id = master.mode_mapping()['GUIDED']
master.set_mode(mode_id)

time.sleep(1)

while not master.motors_armed():
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0, 1, 0, 0, 0, 0, 0, 0
    )
    ack = master.recv_match(type='COMMAND_ACK', blocking=True, timeout=2)
    print("ARM ACK:", ack)
    time.sleep(1)

# 3. TAKEOFF REF_ALT
ref_alt = 13
master.mav.command_long_send(
    master.target_system,
    master.target_component,
    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
    0,
    0, 0, 0, 0, 0, 0, ref_alt) #Takeoff to 13m 

while True:
    msg = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
    alt = msg.relative_alt / 1000.0
    if alt >= ref_alt*0.8:  
        print("Alt = %.2f m" % ref_alt)
        break
    time.sleep(1)

def fly_to(x, y, alt):
    master.mav.set_position_target_local_ned_send(
        0, master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        0x0DF8, x, y, -alt,
        0, 0, 0, 0, 0, 0, 0, 0
    )
    while True:
        msg = master.recv_match(type='LOCAL_POSITION_NED', blocking=True)
        dist = math.hypot(x - msg.x, y - msg.y)
        if dist < 1.0:
            print(f"({x}, {y})")
            break

fly_to(10, 0, 13)
fly_to(10, 10, 13)
fly_to(0, 10, 13)
fly_to(0, 0, 13)

land_id = master.mode_mapping()["LAND"]  # Mã số 9
master.set_mode(land_id)
master.motors_disarmed_wait()            # Chờ chạm đất và tự tắt động cơ
print("Đã hạ cánh và Disarm thành công!")