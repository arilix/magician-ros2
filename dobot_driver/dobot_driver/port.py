"""Which serial port the Dobot Magician is on (no side effects: safe to import anywhere).

The driver used to open /dev/ttyUSB0 only. The CP2102 adapter of the robot gets another number when it is plugged in again
while something still holds the old one (a USB glitch during a run, a cable moved, the robot switched off and on):
the robot then shows up as /dev/ttyUSB1 and the stack cannot reach it.

Order:
  1. the environment variable DOBOT_PORT, when set (use this when the robot and another USB serial device, for example a lidar,
     are plugged in at the same time);
  2. /dev/ttyUSB0, when it exists (unchanged behaviour);
  3. the only /dev/ttyUSB* device, when exactly one exists;
  4. /dev/ttyUSB0 anyway (nothing found, or several and no way to tell which one: the driver then reports that the robot is
     not connected, and DOBOT_PORT says which port to use).
"""
import glob
import os

DEFAULT_PORT = '/dev/ttyUSB0'


def resolve_port():
    configured = os.environ.get('DOBOT_PORT', '').strip()
    if configured:
        return configured
    if os.path.exists(DEFAULT_PORT):
        return DEFAULT_PORT
    devices = sorted(glob.glob('/dev/ttyUSB*'))
    if len(devices) == 1:
        return devices[0]
    return DEFAULT_PORT
