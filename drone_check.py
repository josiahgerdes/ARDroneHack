#!/usr/bin/env python3
"""AR.Drone 1.0 connection check: reads the battery and blinks the LEDs.

Never sends a takeoff or motor command. Usage: python3 drone_check.py [drone_ip]
"""
import socket
import struct
import sys
import time

IP = sys.argv[1] if len(sys.argv) > 1 else "192.168.1.1"
NAV_PORT, AT_PORT = 5554, 5556
FLYING, BOOTSTRAP, WATCHDOG = 1 << 0, 1 << 11, 1 << 30

seq = 0


def at(sock, name, args=""):
    """Send one AT command with the next sequence number."""
    global seq
    seq += 1
    text = "AT*%s=%d%s\r" % (name, seq, "," + args if args else "")
    sock.sendto(text.encode(), (IP, AT_PORT))


def parse(data):
    """Return (state, battery or None), or None if this isn't navdata."""
    if len(data) < 16 or struct.unpack_from("<I", data)[0] != 0x55667788:
        return None
    state, pos = struct.unpack_from("<I", data, 4)[0], 16
    while pos + 4 <= len(data):
        tag, size = struct.unpack_from("<HH", data, pos)
        if size < 4:
            break
        if tag == 0 and pos + 12 <= len(data):
            return state, struct.unpack_from("<I", data, pos + 8)[0]
        pos += size
    return state, None


def main():
    nav = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    nav.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    nav.bind(("", NAV_PORT))
    nav.settimeout(0.3)
    cmd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    print("Looking for the drone at %s ..." % IP)
    heard, battery = False, None
    end = time.time() + 10
    while time.time() < end and battery is None:
        try:
            nav.sendto(b"\x01\x00\x00\x00", (IP, NAV_PORT))
            data, addr = nav.recvfrom(4096)
        except socket.timeout:
            continue
        except OSError as err:
            print("Network error: %s" % err)
            time.sleep(1)
            continue
        result = parse(data) if addr[0] == IP else None
        if result is None:
            continue
        state, battery = result
        if not heard:
            print("Connected: the drone is answering.")
            heard = True
        if state & FLYING:
            sys.exit("The drone reports it is flying. Stopping here.")
        if state & WATCHDOG:
            at(cmd, "COMWDG")
        if state & BOOTSTRAP or battery is None:
            at(cmd, "CONFIG", '"general:navdata_demo","TRUE"')
            at(cmd, "CTRL", "0,0")

    if not heard:
        sys.exit("No answer. Check the drone's WiFi, turn off mobile data, "
                 "close other drone apps, and try again.")
    print("Battery: %s" % ("unknown" if battery is None else "%d%%" % battery))

    print("Blinking the LEDs for 3 seconds - watch the drone.")
    # Animation 0 (green/red blink) at 2 Hz; floats travel as their raw int bits.
    hz = struct.unpack("<i", struct.pack("<f", 2.0))[0]
    at(cmd, "LED", "0,%d,3" % hz)
    for _ in range(30):
        time.sleep(0.1)
        at(cmd, "COMWDG")
    print("Done. Did the LEDs blink?")


if __name__ == "__main__":
    main()
