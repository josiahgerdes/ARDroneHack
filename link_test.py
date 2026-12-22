#!/usr/bin/env python3
"""Check the WiFi link to an AR.Drone 1.0 on the ground. Never starts the rotors.

Uses the same connection code as hover.py, which must be in the same folder.
Usage: python3 link_test.py [seconds]
"""
import socket
import sys
import time

from hover import BOOTSTRAP, Drone

LIMIT = 0.7  # hover.py lands after this many seconds without flight data


def network_error(ip):
    """The phone's own error when sending, or None. Tells 'left WiFi' from 'no reply'."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        try:
            sock.sendto(b"\x01\x00\x00\x00", (ip, 5554))
        except OSError as err:
            return str(err)
    return None


def main():
    seconds = int(sys.argv[1]) if len(sys.argv) > 1 else 90
    d = Drone("192.168.1.1")

    def keep_alive():
        if d.state is not None and (d.state & BOOTSTRAP or d.battery is None):
            d.at("CONFIG", '"general:navdata_demo","TRUE"')
            d.at("CTRL", "0,0")
        else:
            d.at("COMWDG")

    if not d.wait(lambda: d.battery is not None, 15, keep_alive):
        sys.exit("No answer from the drone. Phone error: %s" % network_error(d.ip))
    print("Connected, battery %d%%. Testing for %d s. Rotors stay off." % (d.battery, seconds))

    start = shown = time.time()
    last, worst, drops, lost, error = d.nav_time, 0.0, 0, False, None
    while time.time() - start < seconds:
        keep_alive()
        d.tick()
        now = time.time()
        gap = now - last
        worst = max(worst, gap)
        if d.nav_time > last:
            if lost:
                print("  %3d s: back after %.1f s" % (now - start, gap))
            last, lost = d.nav_time, False
        elif gap > LIMIT and not lost:
            lost, drops = True, drops + 1
            error = network_error(d.ip)
            print("  %3d s: LOST. Phone error: %s" % (now - start, error))
        if now - shown > 15:
            shown = now
            print("  %3d s: longest gap so far %.2f s" % (now - start, worst))

    print("Drops: %d   Longest gap: %.2f s   Battery: %d%%" % (drops, worst, d.battery))
    print("RESULT: " + ("FAIL - don't fly on this connection." if drops else
                        "PASS - the link held on the ground."))


if __name__ == "__main__":
    main()
