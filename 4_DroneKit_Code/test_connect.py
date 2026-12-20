import collections, collections.abc
collections.MutableMapping = collections.abc.MutableMapping
from dronekit import connect

vehicle = connect('127.0.0.1:14550', wait_ready=True)
print("Connected!")
print("Altitude:", vehicle.location.global_relative_frame.alt)
print("Mode:", vehicle.mode.name)
print("Battery:", vehicle.battery.level)
vehicle.close()
