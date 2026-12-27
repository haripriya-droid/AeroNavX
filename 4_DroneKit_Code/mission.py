import collections, collections.abc
collections.MutableMapping = collections.abc.MutableMapping
import math, time, csv
from dronekit import connect, VehicleMode, LocationGlobalRelative

ALT = 10
SIDE = 30

def offset(loc, north, east):
    dlat = north / 111320.0
    dlon = east / (111320.0 * math.cos(math.radians(loc.lat)))
    return LocationGlobalRelative(loc.lat + dlat, loc.lon + dlon, ALT)

def dist(a, b):
    dlat = (b.lat - a.lat) * 111320.0
    dlon = (b.lon - a.lon) * 111320.0 * math.cos(math.radians(a.lat))
    return math.hypot(dlat, dlon)

print("Connecting...")
vehicle = connect('127.0.0.1:14550', wait_ready=True)
log = open('flight_log.csv', 'w', newline='')
w = csv.writer(log)
w.writerow(['time_s', 'lat', 'lon', 'alt_m', 'speed_ms', 'battery_v', 'mode'])
t0 = time.time()

def record():
    loc = vehicle.location.global_relative_frame
    w.writerow([round(time.time() - t0, 1), loc.lat, loc.lon, loc.alt,
                vehicle.groundspeed, vehicle.battery.voltage, vehicle.mode.name])

def wait(seconds):
    end = time.time() + seconds
    while time.time() < end:
        record()
        time.sleep(1)

print("Waiting for vehicle to be armable...")
while not vehicle.is_armable:
    time.sleep(1)

home = vehicle.location.global_relative_frame
vehicle.mode = VehicleMode("GUIDED")
vehicle.armed = True
while not vehicle.armed:
    time.sleep(1)

print("Taking off to", ALT, "m")
vehicle.simple_takeoff(ALT)
while vehicle.location.global_relative_frame.alt < ALT * 0.95:
    record()
    print(" Altitude:", round(vehicle.location.global_relative_frame.alt, 1))
    time.sleep(1)

corners = [offset(home, SIDE, 0), offset(home, SIDE, SIDE),
           offset(home, 0, SIDE), offset(home, 0, 0)]
for i, wp in enumerate(corners, 1):
    print("Going to waypoint", i)
    vehicle.simple_goto(wp)
    while dist(vehicle.location.global_relative_frame, wp) > 2:
        record()
        time.sleep(1)
    print(" Reached waypoint", i)
    wait(2)

print("Returning to launch")
vehicle.mode = VehicleMode("RTL")
while vehicle.armed:
    record()
    time.sleep(1)

print("Landed and disarmed. Log saved to flight_log.csv")
log.close()
vehicle.close()
