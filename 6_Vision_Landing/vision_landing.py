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
MARKER_N, MARKER_E = 20, 15   # marker position, m from home
MARKER_ID = 7
MARKER_SIZE = 1.0             # marker side, m
W, H, F = 640, 480, 500       # camera width, height, focal length (pixels)
KP = 0.5                      # steering gain
VMAX = 1.5                    # max sideways speed, m/s
ALIGN = 0.7                   # descend only when this close, m
LAND_ALT = 1.5                # switch to LAND below this, m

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
        return None, corners, ids
    for c, i in zip(corners, ids.flatten()):
        if int(i) == MARKER_ID:
            pts = c[0]
            cx, cy = pts[:, 0].mean(), pts[:, 1].mean()
            dn = -(cy - H / 2) * alt / F
            de = (cx - W / 2) * alt / F
            return (dn, de), corners, ids
    return None, corners, ids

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

vehicle.mode = VehicleMode("GUIDED")
vehicle.armed = True
while not vehicle.armed:
    time.sleep(1)
print("Taking off to", ALT, "m")
vehicle.simple_takeoff(ALT)
while vehicle.location.global_relative_frame.alt < ALT * 0.95:
    time.sleep(1)

start = (MARKER_N - 3, MARKER_E - 4)
print("Flying to approximate marker area")
vehicle.simple_goto(to_global(start[0], start[1]))
while math.hypot(start[0] - to_local(vehicle.location.global_relative_frame)[0],
                 start[1] - to_local(vehicle.location.global_relative_frame)[1]) > 2:
    time.sleep(1)
print("Arrived. Starting vision landing")

log = open('landing_log.csv', 'w', newline='')
w = csv.writer(log)
w.writerow(['time_s', 'north_m', 'east_m', 'alt_m', 'marker_found', 'error_m'])
t0 = time.time()
track, errs = [], []
first_img = last_img = None
count = 0
while time.time() - t0 < 150:
    pos = to_local(vehicle.location.global_relative_frame)
    alt = max(vehicle.location.global_relative_frame.alt, 0.5)
    track.append(pos)
    img = render(pos, alt)
    est, corners, ids = find_marker(img, alt)
    count += 1
    if est is not None:
        err = math.hypot(est[0], est[1])
        errs.append((time.time() - t0, err))
        w.writerow([round(time.time() - t0, 1), round(pos[0], 2), round(pos[1], 2), round(alt, 2), 1, round(err, 2)])
        out = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        cv2.aruco.drawDetectedMarkers(out, corners, ids)
        if first_img is None:
            first_img = out
        last_img = out
        if count % 5 == 0:
            print("alt", round(alt, 1), "m, error", round(err, 2), "m")
        if alt <= LAND_ALT and err < 0.5:
            break
        vd = 0.6 if (err < ALIGN and alt > LAND_ALT) else 0
        send_vel(clip(KP * est[0], VMAX), clip(KP * est[1], VMAX), vd)
    else:
        w.writerow([round(time.time() - t0, 1), round(pos[0], 2), round(pos[1], 2), round(alt, 2), 0, ''])
        send_vel(0, 0, -0.5 if alt < ALT else 0)
    time.sleep(0.2)

print("Landing")
vehicle.mode = VehicleMode("LAND")
while vehicle.armed:
    time.sleep(1)
pos = to_local(vehicle.location.global_relative_frame)
final = math.hypot(MARKER_N - pos[0], MARKER_E - pos[1])
print("Landed. Distance from marker centre:", round(final, 2), "m")
log.close()
vehicle.close()

if first_img is not None:
    cv2.imwrite('first_frame.png', first_img)
    cv2.imwrite('last_frame.png', last_img)
fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 5))
a1.plot([p[1] for p in track], [p[0] for p in track], 'b-', linewidth=2, label='Drone path')
a1.add_patch(plt.Rectangle((MARKER_E - 0.5, MARKER_N - 0.5), 1, 1, color='r', label='Marker'))
a1.plot(0, 0, 'go', label='Home')
a1.set_title('Vision landing (top view)')
a1.set_xlabel('East (m)')
a1.set_ylabel('North (m)')
a1.set_aspect('equal')
a1.grid(True)
a1.legend()
a2.plot([e[0] for e in errs], [e[1] for e in errs], 'r-', linewidth=2)
a2.set_title('Distance from marker vs time')
a2.set_xlabel('Time (s)')
a2.set_ylabel('Error (m)')
a2.grid(True)
plt.tight_layout()
plt.savefig('landing_result.png', dpi=150)
print('Saved landing_result.png, first_frame.png, last_frame.png')
