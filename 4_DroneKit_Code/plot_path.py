import csv, math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

t, lat, lon, alt = [], [], [], []
with open('flight_log.csv') as f:
    for r in csv.DictReader(f):
        t.append(float(r['time_s']))
        lat.append(float(r['lat']))
        lon.append(float(r['lon']))
        alt.append(float(r['alt_m']))

north = [(a - lat[0]) * 111320.0 for a in lat]
east = [(b - lon[0]) * 111320.0 * math.cos(math.radians(lat[0])) for b in lon]

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 5))
ax1.plot(east, north, 'b-', linewidth=2)
ax1.plot(east[0], north[0], 'go', markersize=10, label='Home')
ax1.set_title('Flight path (top view)')
ax1.set_xlabel('East (m)')
ax1.set_ylabel('North (m)')
ax1.axis('equal')
ax1.grid(True)
ax1.legend()
ax2.plot(t, alt, 'r-', linewidth=2)
ax2.set_title('Altitude vs time')
ax2.set_xlabel('Time (s)')
ax2.set_ylabel('Altitude (m)')
ax2.grid(True)
plt.tight_layout()
plt.savefig('flight_path.png', dpi=150)
print('Saved flight_path.png')
