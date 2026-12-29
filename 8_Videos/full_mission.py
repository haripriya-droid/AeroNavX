import collections, collections.abc
collections.MutableMapping = collections.abc.MutableMapping
import math, time, csv
import cv2
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from dronekit import connect, VehicleMode, LocationGlobalRelative
from pymavlink import mavutil

ALT = 10
SIDE = 30
OBSTACLES = [(30, 15, 3)]     # north m, east m, radius m (simulated)
SAFE = 5
DETECT = 25
DETOUR_EXTRA = 4
MARKER_N, MARKER_E = 20, 15
MARKER_ID = 7
MARKER_SIZE = 1.0
W, H, F = 640, 480, 500
KP = 0.5
VMAX = 1.5
ALIGN = 0.7
LAND_ALT = 1.5

dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
if hasattr(cv2.aruco, 'generateImageMarker'):
    base = cv2.aruco.generateImageMarker(dictionary, MARKER_ID, 200)
else:
    base = cv2.aruco.drawMarker(dictionary, MARKER_ID, 200)
if hasattr(cv2.aruco, 'ArucoDetector'):
    detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
    def detect(img):
        return detector.detectMarkers(img)
else:
    params = cv2.aruco.DetectorParameters_create()
    def detect(img):
        return cv2.aruco.detectMarkers(img, dictionary, parameters=params)

def render(pos, alt):
    img = np.full((H, W), 180.0) + np.random.normal(0, 4, (H, W))
    img = np.clip(img, 0, 255).astype(np.uint8)
    s = int(F * MARKER_SIZE / alt)
    if s < 20:
        return img
    b = max(int(s * 0.15), 3)
    tile = cv2.resize(base, (s, s), interpolation=cv2.INTER_NEAREST)
    tile = cv2.copyMakeBorder(tile, b, b, b, b, cv2.BORDER_CONSTANT, value=255)
    size = s + 2 * b
    cx = W / 2 + F * (MARKER_E - pos[1]) / alt
    cy = H / 2 - F * (MARKER_N - pos[0]) / alt
    x0 = int(round(cx - size / 2))
    y0 = int(round(cy - size / 2))
    ax0, ay0 = max(x0, 0), max(y0, 0)
    ax1, ay1 = min(x0 + size, W), min(y0 + size, H)
    if ax1 > ax0 and ay1 > ay0:
        img[ay0:ay1, ax0:ax1] = tile[ay0 - y0:ay1 - y0, ax0 - x0:ax1 - x0]
    return img

def find_marker(img, alt):
    corners, ids, _ = detect(img)
    if ids is None:
        return None
    for c, i in zip(corners, ids.flatten()):
        if int(i) == MARKER_ID:
            pts = c[0]
            cx, cy = pts[:, 0].mean(), pts[:, 1].mean()
            return (-(cy - H / 2) * alt / F, (cx - W / 2) * alt / F)
    return None

def clip(x, limit):
    return max(-limit, min(limit, x))

print("Connecting...")
vehicle = connect('127.0.0.1:14550', wait_ready=True)
while not vehicle.is_armable:
    time.sleep(1)
home = vehicle.location.global_relative_frame

def to_local(loc):
    n = (loc.lat - home.lat) * 111320.0
    e = (loc.lon - home.lon) * 111320.0 * math.cos(math.radians(home.lat))
    return (n, e)

def to_global(n, e):
    return LocationGlobalRelative(home.lat + n / 111320.0,
                                  home.lon + e / (111320.0 * math.cos(math.radians(home.lat))), ALT)

def send_vel(vn, ve, vd):
    msg = vehicle.message_factory.set_position_target_local_ned_encode(
        0, 0, 0, mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0b0000111111000111,
        0, 0, 0, vn, ve, vd, 0, 0, 0, 0, 0)
    vehicle.send_mavlink(msg)

def seg_dist(p, a, b):
    abn, abe = b[0] - a[0], b[1] - a[1]
    l2 = abn * abn + abe * abe
    t = 0 if l2 == 0 else max(0, min(1, ((p[0] - a[0]) * abn + (p[1] - a[1]) * abe) / l2))
    return math.hypot(p[0] - (a[0] + t * abn), p[1] - (a[1] + t * abe))

def clearance(pos):
    return min(math.hypot(pos[0] - o[0], pos[1] - o[1]) - o[2] for o in OBSTACLES)

def detour_point(pos, tgt, ob):
    dn, de = tgt[0] - pos[0], tgt[1] - pos[1]
    length = math.hypot(dn, de)
    dn, de = dn / length, de / length
    pn, pe = -de, dn
    s = pn * (ob[0] - pos[0]) + pe * (ob[1] - pos[1])
    sign = -1 if s > 0 else 1
    k = ob[2] + SAFE + DETOUR_EXTRA
    return (ob[0] + sign * pn * k, ob[1] + sign * pe * k)

avoided = set()

def check(pos, tgt):
    for i, o in enumerate(OBSTACLES):
        if i in avoided:
            continue
        if math.hypot(pos[0] - o[0], pos[1] - o[1]) < DETECT and seg_dist((o[0], o[1]), pos, tgt) < o[2] + SAFE:
            return i
    return None

log = open('full_flight_log.csv', 'w', newline='')
w = csv.writer(log)
w.writerow(['time_s', 'phase', 'north_m', 'east_m', 'alt_m', 'speed_ms', 'battery_v', 'mode', 'obstacle_clearance_m'])
t0 = time.time()
trail, times, alts, volts = [], [], [], []
min_clear = [999.0]

def record(phase):
    loc = vehicle.location.global_relative_frame
    pos = to_local(loc)
    c = clearance(pos)
    min_clear[0] = min(min_clear[0], c)
    t = time.time() - t0
    trail.append((pos[0], pos[1], phase))
    times.append(t)
    alts.append(loc.alt)
    volts.append(vehicle.battery.voltage)
    w.writerow([round(t, 1), phase, round(pos[0], 2), round(pos[1], 2), loc.alt,
                vehicle.groundspeed, vehicle.battery.voltage, vehicle.mode.name, round(c, 2)])
    return pos

def fly_to(target, phase):
    path = [(target[0], target[1], False)]
    while path:
        n, e, is_detour = path[0]
        vehicle.simple_goto(to_global(n, e))
        while True:
            pos = record(phase)
            if math.hypot(n - pos[0], e - pos[1]) <= 2:
                path.pop(0)
                break
            if not is_detour:
                hit = check(pos, (n, e))
                if hit is not None:
                    dp = detour_point(pos, (n, e), OBSTACLES[hit])
                    print("OBSTACLE AHEAD. Detouring via", round(dp[0], 1), round(dp[1], 1))
                    avoided.add(hit)
                    path.insert(0, (dp[0], dp[1], True))
                    break
            time.sleep(1)

vehicle.mode = VehicleMode("GUIDED")
vehicle.armed = True
while not vehicle.armed:
    time.sleep(1)
print("PHASE 1: Takeoff to", ALT, "m")
vehicle.simple_takeoff(ALT)
while vehicle.location.global_relative_frame.alt < ALT * 0.95:
    record('takeoff')
    time.sleep(1)

print("PHASE 2: Square route with obstacle avoidance")
for i, tgt in enumerate([(SIDE, 0), (SIDE, SIDE), (0, SIDE), (0, 0)], 1):
    print("Going to waypoint", i)
    fly_to(tgt, 'square')
    print(" Reached waypoint", i)

print("PHASE 3: Transit to marker area")
fly_to((MARKER_N - 3, MARKER_E - 4), 'transit')

print("PHASE 4: Vision landing")
errs = []
start = time.time()
count = 0
while time.time() - start < 150:
    pos = record('vision')
    alt = max(vehicle.location.global_relative_frame.alt, 0.5)
    est = find_marker(render(pos, alt), alt)
    count += 1
    if est is not None:
        err = math.hypot(est[0], est[1])
        errs.append((times[-1], err))
        if count % 5 == 0:
            print(" alt", round(alt, 1), "m, error", round(err, 2), "m")
        if alt <= LAND_ALT and err < 0.5:
            break
        vd = 0.6 if (err < ALIGN and alt > LAND_ALT) else 0
        send_vel(clip(KP * est[0], VMAX), clip(KP * est[1], VMAX), vd)
    else:
        send_vel(0, 0, -0.5 if alt < ALT else 0)
    time.sleep(0.2)

print("PHASE 5: Landing")
vehicle.mode = VehicleMode("LAND")
while vehicle.armed:
    record('landing')
    time.sleep(1)
pos = to_local(vehicle.location.global_relative_frame)
final = math.hypot(MARKER_N - pos[0], MARKER_E - pos[1])
log.close()
vehicle.close()

dist = sum(math.hypot(trail[i][0] - trail[i - 1][0], trail[i][1] - trail[i - 1][1]) for i in range(1, len(trail)))
v = [x for x in volts if x]
print("---- Flight summary ----")
print("Total time:", round(time.time() - t0), "s")
print("Distance flown:", round(dist), "m")
print("Closest approach to obstacle surface:", round(min_clear[0], 1), "m")
if v:
    print("Battery:", round(v[0], 2), "V to", round(v[-1], 2), "V")
print("Landing distance from marker centre:", round(final, 2), "m")

fig, (a1, a2) = plt.subplots(1, 2, figsize=(12, 5.5))
for ph in ['takeoff', 'square', 'transit', 'vision', 'landing']:
    pts = [(p[1], p[0]) for p in trail if p[2] == ph]
    if len(pts) > 1:
        a1.plot([p[0] for p in pts], [p[1] for p in pts], linewidth=2, label=ph)
for o in OBSTACLES:
    a1.add_patch(plt.Circle((o[1], o[0]), o[2], color='r', alpha=0.6))
    a1.add_patch(plt.Circle((o[1], o[0]), o[2] + SAFE, fill=False, linestyle='--', color='r'))
a1.add_patch(plt.Rectangle((MARKER_E - 0.5, MARKER_N - 0.5), 1, 1, color='k'))
a1.plot(0, 0, 'go', markersize=10)
a1.set_title('Full mission path (top view)')
a1.set_xlabel('East (m)')
a1.set_ylabel('North (m)')
a1.set_aspect('equal')
a1.grid(True)
a1.legend()
a2.plot(times, alts, 'r-', linewidth=2)
a2.set_title('Altitude vs time')
a2.set_xlabel('Time (s)')
a2.set_ylabel('Altitude (m)')
a2.grid(True)
plt.tight_layout()
plt.savefig('full_flight_plot.png', dpi=150)
print('Saved full_flight_log.csv and full_flight_plot.png')

