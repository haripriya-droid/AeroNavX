import collections, collections.abc
collections.MutableMapping = collections.abc.MutableMapping
import math, time, csv
from pymavlink import mavutil
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from dronekit import connect, VehicleMode, LocationGlobalRelative

ALT = 10
TARGET_N = 130     # sent beyond the 100 m fence, m north
FENCE_R = 100

print("Connecting...")
vehicle = connect('127.0.0.1:14550', wait_ready=True)
while not vehicle.is_armable:
    time.sleep(1)
home = vehicle.location.global_relative_frame

def to_local(loc):
    n = (loc.lat - home.lat) * 111320.0
    e = (loc.lon - home.lon) * 111320.0 * math.cos(math.radians(home.lat))
    return (n, e)

vehicle.mode = VehicleMode("GUIDED")
vehicle.armed = True
while not vehicle.armed:
    time.sleep(1)
print("Taking off to", ALT, "m")
vehicle.simple_takeoff(ALT)
while vehicle.location.global_relative_frame.alt < ALT * 0.95:
    time.sleep(1)

print("Sending drone", TARGET_N, "m north, past the", FENCE_R, "m fence")
print("Flying north with velocity commands")

log = open('fence_test_log.csv', 'w', newline='')
w = csv.writer(log)
w.writerow(['time_s', 'distance_m', 'alt_m', 'mode'])
t0 = time.time()
times, dists, modes = [], [], []
breach = None
while time.time() - t0 < 200:
    n, e = to_local(vehicle.location.global_relative_frame)
    d = math.hypot(n, e)
    mode = vehicle.mode.name
    t = time.time() - t0
    times.append(t)
    dists.append(d)
    modes.append(mode)
    w.writerow([round(t, 1), round(d, 1), vehicle.location.global_relative_frame.alt, mode])
    if breach is None and mode in ('RTL', 'LAND'):
        breach = (t, d, mode)
        print("FENCE BREACH: mode changed to", mode, "at", round(d, 1), "m from home")
    if breach is not None and not vehicle.armed:
        break
    if breach is None:
        vehicle.send_mavlink(vehicle.message_factory.set_position_target_local_ned_encode(0, 0, 0, mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0b0000111111000111, 0, 0, 0, 5, 0, 0, 0, 0, 0, 0, 0))
    time.sleep(0.5)

max_d = max(dists)
log.close()
vehicle.close()
print("---- Fence test summary ----")
print("Fence radius:", FENCE_R, "m")
print("Furthest distance reached:", round(max_d, 1), "m")
if breach:
    print("Fence triggered", breach[2], "at", round(breach[1], 1), "m")
else:
    print("Fence did NOT trigger")

fig, ax = plt.subplots(figsize=(8, 5))
ax.plot(times, dists, 'b-', linewidth=2, label='Distance from home')
ax.axhline(FENCE_R, color='r', linestyle='--', label='Fence limit (100 m)')
if breach:
    ax.plot(breach[0], breach[1], 'ko', markersize=9, label='Breach detected')
ax.set_title('Geo-fence test')
ax.set_xlabel('Time (s)')
ax.set_ylabel('Distance from home (m)')
ax.grid(True)
ax.legend()
plt.savefig('fence_test.png', dpi=150)
print('Saved fence_test.png and fence_test_log.csv')
