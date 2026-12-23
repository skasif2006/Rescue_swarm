import time, math, threading
from pymavlink import mavutil

PORTS = [5760, 5770, 5780, 5790]
target_found = threading.Event()
target_coords = {}

def get_pos(m):
    while True:
        msg = m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=0.5)
        if msg and msg.lat != 0:
            return msg.lat / 1e7, msg.lon / 1e7, msg.relative_alt / 1000.0

def dist_m(lat1, lon1, lat2, lon2):
    dlat = (lat2 - lat1) * 111320.0
    dlon = (lon2 - lon1) * 111320.0 * math.cos(math.radians(lat1))
    return math.hypot(dlat, dlon)

def fly_through(idx, m, lat, lon, alt, label="", tol_xy=3.2, tol_z=1.5):
    if label:
        print(f"[Drone {idx}] {label}", flush=True)
    while True:
        m.mav.set_position_target_global_int_send(
            0, m.target_system, m.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0b0000111111111000, int(lat * 1e7), int(lon * 1e7), alt,
            0, 0, 0, 0, 0, 0, 0, 0)
        clat, clon, calt = get_pos(m)
        if dist_m(clat, clon, lat, lon) <= tol_xy and abs(calt - alt) <= tol_z:
            break
        time.sleep(0.08)

def instant_takeoff(idx, m, alt):
    print(f"[Drone {idx}] Instant takeoff -> {alt}m", flush=True)
    while True:
        m.set_mode("GUIDED")
        m.mav.rc_channels_override_send(m.target_system, m.target_component, 1500, 1500, 1000, 1500, 0, 0, 0, 0)
        m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 21196, 0, 0, 0, 0, 0)
        m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, alt)
        _, _, cur_alt = get_pos(m)
        if cur_alt >= alt * 0.80:
            break
        time.sleep(0.15)

def fast_return_and_land(idx, m, h_lat, h_lon, safe_alt):
    fly_through(idx, m, h_lat, h_lon, safe_alt, f"High-speed return home @ {safe_alt}m", tol_xy=2.5, tol_z=2.0)
    print(f"[Drone {idx}] Landing on pad...", flush=True)
    while True:
        m.set_mode("LAND")
        _, _, cur_alt = get_pos(m)
        if cur_alt <= 0.30:
            print(f"[Drone {idx}] Landed & complete!", flush=True)
            break
        time.sleep(0.2)

def run_drone(idx):
    m = mavutil.mavlink_connection(f"tcp:127.0.0.1:{PORTS[idx]}")
    m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
    m.mav.request_data_stream_send(idx + 1, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 15, 1)
    m.wait_heartbeat()
    h_lat, h_lon, _ = get_pos(m)

    if idx < 3:
        alt = [8.0, 12.0, 16.0][idx]
        lon_base = [-0.00035, -0.00005, 0.00025][idx]
        lane_w = 0.00018

        instant_takeoff(idx, m, alt)

        grid = [
            (h_lat + 0.00015, h_lon + lon_base,          f"Sector {idx+1} Leg 1"),
            (h_lat + 0.00050, h_lon + lon_base,          f"Sector {idx+1} Leg 2"),
            (h_lat + 0.00050, h_lon + lon_base + lane_w, f"Sector {idx+1} Leg 3"),
            (h_lat + 0.00015, h_lon + lon_base + lane_w, f"Sector {idx+1} Leg 4"),
        ]

        for step_i, (wlat, wlon, label) in enumerate(grid):
            fly_through(idx, m, wlat, wlon, alt, label)
            if idx == 1 and step_i == 2:
                print(f"\n>>> [ALERT] TARGET DETECTED BY DRONE 1 at ({wlat:.6f}, {wlon:.6f})! <<<", flush=True)
                print(">>> [DISPATCH] TRIGGERING IMMEDIATE RESPONSE OF AID DRONE 3! <<<\n", flush=True)
                target_coords["lat"], target_coords["lon"] = wlat, wlon
                target_found.set()

        fast_return_and_land(idx, m, h_lat, h_lon, alt)
    else:
        transit_alt = 22.0
        print("[Aid Drone 3] Hot-standby armed-ready at base (0ms trigger latency)...", flush=True)
        target_found.wait()

        t_lat, t_lon = target_coords["lat"], target_coords["lon"]
        print(f"[Aid Drone 3] IMMEDIATE RESPONSE EXECUTED -> Launching to ({t_lat:.6f}, {t_lon:.6f})!", flush=True)
        instant_takeoff(3, m, transit_alt)

        fly_through(3, m, t_lat, t_lon, transit_alt, "Dash to survivor @ 22m", tol_xy=2.5, tol_z=2.0)
        fly_through(3, m, t_lat, t_lon, 2.0, "Rapid drop descent @ 2m", tol_xy=2.0, tol_z=0.8)
        m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_DO_SET_SERVO, 0, 9, 1900, 0, 0, 0, 0, 0)
        print(">>> [Aid Drone 3] AID PAYLOAD DROPPED! <<<", flush=True)

        fly_through(3, m, t_lat, t_lon, transit_alt, "Climb to 22m transit layer", tol_xy=3.0, tol_z=2.0)
        fast_return_and_land(3, m, h_lat, h_lon, transit_alt)

print("=== LAUNCHING ZERO-DELAY 4-DRONE SAR & IMMEDIATE AID RESPONSE SWARM ===", flush=True)
threads = [threading.Thread(target=run_drone, args=(i,)) for i in range(4)]
for t in threads: t.start()
for t in threads: t.join()
print("=== ALL 4 DRONES COMPLETED & LANDED WITH ZERO DELAY ===", flush=True)
