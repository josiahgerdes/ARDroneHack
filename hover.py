#!/usr/bin/env python3
"""Take off, hover about 1 foot up, then land an AR.Drone 1.0.

Parrot's flight software does the balancing; this steers the height using the
ultrasonic sensor. A guard program on the drone lands it if this script goes
quiet. Needs slow_spin.py in the same folder.

Usage: python3 hover.py [--seconds 3-30] [--height 25-80] [--ip IP]
"""
import argparse
import base64
import ftplib
import io
import signal
import socket
import struct
import sys
import threading
import time
import zlib

try:
    from slow_spin import Shell, limited
except ImportError:
    sys.exit("slow_spin.py must be in the same folder as hover.py.")

# hoverguard.c compiled for the drone. Rebuild with build.sh.
PROGRAM = """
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
"""

LAND, TAKEOFF, CUT = 290717696, 290717696 | 1 << 9, 290717696 | 1 << 8
FLYING, BOOTSTRAP, WATCHDOG, EMERGENCY = 1 << 0, 1 << 11, 1 << 30, 1 << 31
MIN_BATTERY = 30     # percent
MAX_TILT = 20        # degrees
MAX_HEIGHT = 1500    # mm
MIN_READING = 150    # mm; the sensor can't measure much lower


class Abort(Exception):
    """A reason to land now."""


class Drone:
    def __init__(self, ip):
        self.ip, self.seq, self.nav_seq = ip, 0, -1
        self.state = self.battery = self.mode = None
        self.height = self.tilt = 0
        self.nav_time = self.guard_time = self.ask_time = 0.0
        self.nav = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.nav.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.nav.bind(("", 5554))
        self.cmd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.guard = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.nav.setblocking(False)
        self.guard.setblocking(False)

    @staticmethod
    def send(sock, data, addr):
        try:
            sock.sendto(data, addr)
        except OSError:
            pass  # link is down; the timeouts and the guard deal with it

    def at(self, name, args=""):
        self.seq += 1
        text = "AT*%s=%d%s\r" % (name, self.seq, "," + args if args else "")
        self.send(self.cmd, text.encode(), (self.ip, 5556))

    def ref(self, value):
        self.at("REF", str(value))

    def climb(self, speed):
        """Vertical speed from -1 to 1; 0 means hold position."""
        bits = struct.unpack("<i", struct.pack("<f", speed))[0]
        self.at("PCMD", "%d,0,0,%d,0" % (speed != 0, bits))

    def tell_guard(self, text):
        self.send(self.guard, text.encode(), (self.ip, 5600))

    def tick(self):
        """Wait 30 ms, then read everything the drone and guard have sent."""
        time.sleep(0.03)
        now = time.time()
        for sock in (self.nav, self.guard):
            while True:
                try:
                    data, addr = sock.recvfrom(4096)
                except OSError:
                    break
                if addr[0] != self.ip:
                    continue
                if sock is self.guard:
                    self.guard_time = now
                else:
                    self.parse(data, now)
        if now - self.nav_time > 0.3 and now - self.ask_time > 0.2:
            self.ask_time = now
            self.send(self.nav, b"\x01\x00\x00\x00", (self.ip, 5554))
        if self.state is not None and self.state & WATCHDOG:
            self.at("COMWDG")

    def parse(self, data, now):
        if len(data) < 16:
            return
        magic, state, seq, _ = struct.unpack_from("<IIII", data)
        if magic != 0x55667788 or (seq <= self.nav_seq and seq > 1):
            return
        self.nav_seq, self.state = seq, state
        pos = 16
        while pos + 4 <= len(data):
            tag, size = struct.unpack_from("<HH", data, pos)
            if size < 4:
                break
            if tag == 0 and pos + 28 <= len(data):
                mode, self.battery, pitch, roll, _, self.height = struct.unpack_from(
                    "<IIfffi", data, pos + 4)
                self.mode = mode >> 16
                self.tilt = max(abs(pitch), abs(roll)) / 1000
                self.nav_time = now
            pos += size

    def wait(self, test, seconds, each=lambda: None):
        end = time.time() + seconds
        while time.time() < end:
            each()
            self.tick()
            if test():
                return True
        return False


def install_guard(ip, limit):
    with ftplib.FTP(ip, timeout=10) as ftp:
        ftp.login()
        ftp.storbinary("STOR hoverguard", io.BytesIO(zlib.decompress(base64.b64decode(PROGRAM))))
    shell = Shell(ip)
    shell.run("killall hoverguard", 5)
    if shell.run("cd /data/video && chmod 755 hoverguard && ./hoverguard %d" % limit, 10, show=True):
        sys.exit("The fail-safe didn't start. Not flying.")
    shell.run("rm -f hoverguard", 5)


def preflight(d, limit):
    """Everything here happens on the ground. Exits if anything is wrong."""
    def configure():
        if d.state is not None and (d.state & BOOTSTRAP or d.battery is None):
            d.at("CONFIG", '"general:navdata_demo","TRUE"')
            d.at("CTRL", "0,0")
    if not d.wait(lambda: d.battery is not None, 10, configure):
        sys.exit("No flight data. Replug the battery, wait a minute, rejoin the WiFi, try again.")
    if d.state & FLYING:
        sys.exit("The drone reports it is already flying. Stopping here.")
    if d.state & EMERGENCY:
        sys.exit("The drone is in emergency mode. Replug the battery and try again.")
    print("Battery: %d%%" % d.battery)
    if d.battery < MIN_BATTERY:
        sys.exit("Charge it to at least %d%% first." % MIN_BATTERY)

    print("Installing the fail-safe on the drone...")
    install_guard(d.ip, limit)
    if not d.wait(lambda: d.guard_time > 0, 3, lambda: d.tell_guard("P")):
        sys.exit("The fail-safe isn't answering. Not flying.")
    print("Fail-safe test: watch the LEDs.")
    d.seq += 1
    d.tell_guard("L%d" % d.seq)
    d.wait(lambda: False, 3.5)
    if input("Did the LEDs blink RED just now? (y/n): ").strip().lower() not in ("y", "yes"):
        d.tell_guard("D")
        sys.exit("Then the fail-safe can't control the drone. Not flying.")


def fly(d, target, seconds, stop):
    def check(airborne=True):
        now = time.time()
        d.tell_guard("H")
        if stop.is_set():
            raise Abort("you asked it to")
        if d.state & EMERGENCY:
            raise Abort("the drone cut its motors (emergency)")
        if now - d.nav_time > 0.7:
            raise Abort("flight data stopped")
        if now - d.guard_time > 0.8:
            raise Abort("the fail-safe stopped answering")
        if d.tilt > MAX_TILT:
            raise Abort("it tilted too far")
        if d.height > MAX_HEIGHT:
            raise Abort("it went too high")
        if airborne and not d.state & FLYING:
            raise Abort("it is no longer flying")

    # Fresh data and a live guard are required before the rotors may start.
    d.nav_time = d.guard_time = 0
    if not d.wait(lambda: d.nav_time and d.guard_time, 3, lambda: d.tell_guard("P")):
        raise Abort("the drone stopped answering before takeoff")
    d.at("FTRIM")
    for _ in range(10):
        check(airborne=False)
        d.ref(LAND)
        d.tick()

    print("Taking off. It rises higher than 1 foot first, then comes down.")
    start = time.time()
    while True:
        check(airborne=time.time() - start > 5)
        d.ref(TAKEOFF)
        d.climb(0)
        d.tick()
        elapsed = time.time() - start
        if d.state & FLYING and (d.mode == 4 and elapsed > 2 or elapsed > 7):
            break
    # Also catches a sensor that reports in unexpected units.
    if d.height < 200:
        raise Abort("the height reading makes no sense after takeoff (%d mm)" % d.height)

    print("Height %d cm. Moving to %d cm." % (d.height / 10, target / 10))
    begin = shown = good = time.time()
    reached, moving = None, False
    while reached is None or time.time() - reached < seconds:
        check()
        now, error = time.time(), target - d.height
        if d.height >= MIN_READING:
            good = now
        elif now - good > 0.7:
            raise Abort("no usable height reading")
        # Correct beyond 6 cm, stop correcting within 2.5 cm.
        moving = abs(error) > (25 if moving else 60)
        if d.height < MIN_READING:
            speed = 0  # never climb on a reading we don't trust
        else:
            speed = max(-0.3, min(0.15, error / 1000)) if moving else 0
        d.ref(TAKEOFF)
        d.climb(speed)
        d.tick()
        if reached is None:
            if abs(error) <= 80:
                reached = now
                print("Holding for %d s." % seconds)
            elif now - begin > 10:
                raise Abort("it couldn't reach the target height")
        if now - shown > 1:
            shown = now
            print("  height %d cm, battery %d%%" % (d.height / 10, d.battery))


def land(d, cut):
    """Command a landing until the drone confirms it. True if confirmed."""
    end = time.time() + 15
    since = None
    while time.time() < end:
        d.tell_guard("H" if time.time() - d.nav_time < 0.7 else "P")
        d.ref(CUT if cut.is_set() and not d.state & EMERGENCY else LAND)
        d.tick()
        down = time.time() - d.nav_time < 0.5 and not d.state & FLYING
        since = (since or time.time()) if down else None
        if since and time.time() - since > 1:
            d.wait(lambda: False, 0.3, lambda: d.tell_guard("D"))
            return True
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=limited(3, 30), default=5)
    ap.add_argument("--height", type=limited(25, 80), default=30, help="centimetres")
    ap.add_argument("--ip", default="192.168.1.1")
    a = ap.parse_args()

    d = Drone(a.ip)
    preflight(d, a.seconds + 40)
    print("\nThis will FLY the drone: %d cm high for %d seconds." % (a.height, a.seconds))
    print("Flat floor, 2 m clear all round, nobody near, nothing tied to the drone?")
    print("In the air: Enter or Ctrl+C lands. Ctrl+C twice cuts the motors (it drops).")
    if input("Type FLY to take off: ").strip() != "FLY":
        d.tell_guard("D")
        sys.exit("Cancelled.")

    stop, cut = threading.Event(), threading.Event()

    def on_ctrl_c(*_):
        (cut if stop.is_set() else stop).set()

    def on_enter():
        sys.stdin.readline()
        stop.set()

    signal.signal(signal.SIGINT, on_ctrl_c)
    threading.Thread(target=on_enter, daemon=True).start()
    try:
        fly(d, a.height * 10, a.seconds, stop)
        print("Time's up. Landing.")
    except Abort as why:
        print("Landing: %s." % why)
    except Exception as err:  # a bug must still end in a landing
        print("Landing: unexpected error: %r" % err)
    stop.set()
    if land(d, cut):
        print("Landed.")
    else:
        print("Landing NOT confirmed. The fail-safe on the drone should land it.")
        print("Stay clear until the rotors stop, then unplug the battery.")
        sys.exit(1)


if __name__ == "__main__":
    try:
        main()
    except (OSError, EOFError, ftplib.Error) as err:
        sys.exit("Connection problem: %s" % err)
    except KeyboardInterrupt:
        sys.exit("\nCancelled.")
