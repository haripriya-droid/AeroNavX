import collections, collections.abc
collections.MutableMapping = collections.abc.MutableMapping
import math, time, csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from dronekit import connect, VehicleMode, LocationGlobalRelative

ALT = 10
SIDE = 30
OBSTACLES = [(30, 15, 3)]   # north m, east m, radius m (simulated)
SAFE = 5                    # extra clearance around obstacle, m
DETECT = 15                 # sensor range, m
DETOUR_EXTRA = 4            # how far past the keep-out circle to detour, m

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
    lat = home.lat + n / 111320.0
    lon = home.lon + e / (111320.0 * math.cos(math.radians(home.lat)))
    return LocationGlobalRelative(lat, lon, ALT)

def seg_dist(p, a, b):
    abn = b[0] - a[0]
    abe = b[1] - a[1]
    l2 = abn * abn + abe * abe
    t = 0 if l2 == 0 else max(0, min(1, ((p[0] - a[0]) * abn + (p[1] - a[1]) * abe) / l2))
    return math.hypot(p[0] - (a[0] + t * abn), p[1] - (a[1] + t * abe))

def clearance(pos):
    return min(math.hypot(pos[0] - o[0], pos[1] - o[1]) - o[2] for o in OBSTACLES)

def detour_point(pos, tgt, ob):
    dn = tgt[0] - pos[0]
    de = tgt[1] - pos[1]
    length = math.hypot(dn, de)
    dn /= length
    de /= length
    pn, pe = -de, dn
    s = pn * (ob[0] - pos[0]) + pe * (ob[1] - pos[1])
    sign = -1 if s > 0 else 1
    k = ob[2] + SAFE + DETOUR_EXTRA
    return (ob[0] + sign * pn * k, ob[1] + sign * pe * k)

def check(pos, tgt):
    for i, o in enumerate(OBSTACLES):
        if i in avoided:
            continue
        if math.hypot(pos[0] - o[0], pos[1] - o[1]) < DETECT and seg_dist((o[0], o[1]), pos, tgt) < o[2] + SAFE:
            return i
    return None

log = open('avoid_log.csv', 'w', newline='')
w = csv.writer(log)
w.writerow(['time_s', 'north_m', 'east_m', 'alt_m', 'speed_ms', 'battery_v', 'mode', 'obstacle_clearance_m'])
t0 = time.time()
trail = []
min_clear = [999.0]
avoided = set()

def record():
    pos = to_local(vehicle.location.global_relative_frame)
    c = clearance(pos)
    min_clear[0] = min(min_clear[0], c)
    trail.append(pos)
    w.writerow([round(time.time() - t0, 1), round(pos[0], 2), round(pos[1], 2),
                vehicle.location.global_relative_frame.alt, vehicle.groundspeed,
                vehicle.battery.voltage, vehicle.mode.name, round(c, 2)])
    return pos

def fly_to(target):
    path = [(target[0], target[1], False)]
    while path:
        n, e, is_detour = path[0]
        vehicle.simple_goto(to_global(n, e))
        while True:
            pos = record()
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
print("Taking off to", ALT, "m")
vehicle.simple_takeoff(ALT)
while vehicle.location.global_relative_frame.alt < ALT * 0.95:
    record()
    time.sleep(1)

for i, tgt in enumerate([(SIDE, 0), (SIDE, SIDE), (0, SIDE), (0, 0)], 1):
    print("Going to waypoint", i)
    fly_to(tgt)
    print(" Reached waypoint", i)

print("Returning to launch")
vehicle.mode = VehicleMode("RTL")
while vehicle.armed:
    record()
    time.sleep(1)

print("Landed. Closest approach to obstacle surface:", round(min_clear[0], 1), "m")
log.close()
vehicle.close()

fig, ax = plt.subplots(figsize=(6, 6))
ax.plot([p[1] for p in trail], [p[0] for p in trail], 'b-', linewidth=2, label='Flight path')
ax.plot(0, 0, 'go', markersize=10, label='Home')
for o in OBSTACLES:
    ax.add_patch(plt.Circle((o[1], o[0]), o[2], color='r', alpha=0.6, label='Obstacle'))
    ax.add_patch(plt.Circle((o[1], o[0]), o[2] + SAFE, fill=False, linestyle='--', color='r', label='Keep-out zone'))
ax.set_title('Obstacle avoidance (top view)')
ax.set_xlabel('East (m)')
ax.set_ylabel('North (m)')
ax.set_aspect('equal')
ax.grid(True)
ax.legend()
plt.savefig('avoid_path.png', dpi=150)
print('Saved avoid_path.png')
