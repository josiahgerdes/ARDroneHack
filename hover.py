#!/usr/bin/env python3
"""Take off, hover about 1 foot up, then land an AR.Drone 1.0.

Parrot's flight software does the balancing; this steers the height using the
ultrasonic sensor. All the automatic landings run here, on the phone: if the
phone or WiFi fails in the air, nothing on the drone is known to land it.

Usage: python3 hover.py [--seconds 3-30] [--height 25-80] [--spin [1-3]] [--ip IP]
"""
import argparse
import signal
import socket
import struct
import sys
import threading
import time

LAND, TAKEOFF, CUT = 290717696, 290717696 | 1 << 9, 290717696 | 1 << 8
FLYING, BOOTSTRAP, WATCHDOG, EMERGENCY = 1 << 0, 1 << 11, 1 << 30, 1 << 31
MIN_BATTERY = 30     # percent
MAX_TILT = 20        # degrees
MAX_HEIGHT = 1500    # mm
DATA_LIMIT = 1.5     # seconds without flight data before landing
TURN_SPEED = 0.3     # fraction of the drone's maximum
MIN_READING = 150    # mm; the sensor can't measure much lower


class Abort(Exception):
    """A reason to land now."""


class NoTakeoff(Exception):
    """A reason to give up while still on the ground."""


class Drone:
    def __init__(self, ip):
        self.ip, self.seq, self.nav_seq = ip, 0, -1
        self.state = self.battery = self.mode = None
        self.height = self.tilt = 0
        self.yaw, self.turned = None, 0.0  # degrees; turned adds up across +/-180
        self.nav_time = 0.0      # last full flight data
        self.contact_time = 0.0  # last packet of any kind
        self.ask_time = 0.0
        self.nav = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.nav.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.nav.bind(("", 5554))
        self.cmd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.nav.setblocking(False)

    @staticmethod
    def send(sock, data, addr):
        try:
            sock.sendto(data, addr)
        except OSError:
            pass  # link is down; the timeouts deal with it

    def at(self, name, args=""):
        self.seq += 1
        text = "AT*%s=%d%s\r" % (name, self.seq, "," + args if args else "")
        self.send(self.cmd, text.encode(), (self.ip, 5556))

    def ref(self, value):
        self.at("REF", str(value))

    def move(self, climb=0, turn=0):
        """Climb and turn speeds from -1 to 1; both 0 means hold position."""
        bits = struct.unpack("<ii", struct.pack("<ff", climb, turn))
        self.at("PCMD", "%d,0,0,%d,%d" % ((climb != 0 or turn != 0,) + bits))

    def tick(self):
        """Wait 30 ms, then read everything the drone has sent."""
        time.sleep(0.03)
        now = time.time()
        while True:
            try:
                data, addr = self.nav.recvfrom(4096)
            except OSError:
                break
            if addr[0] == self.ip:
                self.parse(data, now)
        if now - self.ask_time > 0.3:
            if now - self.contact_time > 0.5:
                # Silence: ask for the stream. This restarts it, so never ask while
                # packets are arriving.
                self.ask_time = now
                self.send(self.nav, b"\x01\x00\x00\x00", (self.ip, 5554))
            elif self.state & BOOTSTRAP or now - self.nav_time > 0.3:
                # A restarted stream carries no height until it is set up again.
                self.ask_time = now
                self.at("CONFIG", '"general:navdata_demo","TRUE"')
                self.at("CTRL", "0,0")
        if self.state is not None and self.state & WATCHDOG:
            self.at("COMWDG")

    def parse(self, data, now):
        if len(data) < 16:
            return
        magic, state, seq, _ = struct.unpack_from("<IIII", data)
        # Skip late packets, but accept a restarted stream, which counts from 1 again.
        if magic != 0x55667788 or 0 <= self.nav_seq - seq < 5 and seq > 1:
            return
        self.nav_seq, self.state, self.contact_time = seq, state, now
        pos = 16
        while pos + 4 <= len(data):
            tag, size = struct.unpack_from("<HH", data, pos)
            if size < 4:
                break
            if tag == 0 and pos + 28 <= len(data):
                mode, self.battery, pitch, roll, yaw, self.height = struct.unpack_from(
                    "<IIfffi", data, pos + 4)
                self.mode = mode >> 16
                if self.yaw is not None:
                    self.turned += (yaw / 1000 - self.yaw + 180) % 360 - 180
                self.yaw = yaw / 1000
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


def ask_user(d, prompt):
    """input(), but keeps the drone's connection alive while the person types."""
    answer = []

    def read():
        try:
            answer.append(input(prompt))
        except EOFError:
            answer.append("")
    thread = threading.Thread(target=read, daemon=True)
    thread.start()
    while thread.is_alive():
        d.at("COMWDG")
        d.tick()
    return answer[0]


def limited(low, high):
    def check(text):
        value = int(text)
        if not low <= value <= high:
            raise argparse.ArgumentTypeError("must be %d to %d" % (low, high))
        return value
    return check


def preflight(d):
    """Everything here happens on the ground. Exits if anything is wrong."""
    if not d.wait(lambda: d.battery is not None, 10):
        sys.exit("No flight data. Replug the battery, wait a minute, rejoin the WiFi, try again.")
    if d.state & FLYING:
        sys.exit("The drone reports it is already flying. Stopping here.")
    if d.state & EMERGENCY:
        sys.exit("The drone is in emergency mode. Replug the battery and try again.")
    print("Battery: %d%%" % d.battery)
    if d.battery < MIN_BATTERY:
        sys.exit("Charge it to at least %d%% first." % MIN_BATTERY)


def fly(d, target, seconds, turns, stop):
    def check(airborne=True):
        now = time.time()
        if stop.is_set():
            raise Abort("you asked it to")
        if d.state & EMERGENCY:
            raise Abort("the drone cut its motors (emergency)")
        if now - d.nav_time > DATA_LIMIT:
            raise Abort("flight data stopped")
        if d.tilt > MAX_TILT:
            raise Abort("it tilted too far")
        if d.height > MAX_HEIGHT:
            raise Abort("it went too high")
        if airborne and not d.state & FLYING:
            raise Abort("it is no longer flying")

    # On the ground: calibrate level, then insist on a second of steady data.
    d.at("FTRIM")
    begin = steady = time.time()
    while time.time() - steady < 1:
        now = time.time()
        if stop.is_set():
            raise NoTakeoff("you asked it to stop")
        if now - begin > 8:
            raise NoTakeoff("flight data isn't steady (last packet %.1f s ago, last height "
                            "data %.1f s ago, state %08x)"
                            % (now - d.contact_time, now - d.nav_time, d.state))
        if d.state & EMERGENCY:
            raise NoTakeoff("the drone is in emergency mode; replug the battery")
        if now - d.nav_time > 0.3:
            steady = now
        d.ref(LAND)
        d.tick()

    print("Taking off. It rises higher than 1 foot first, then comes down.")
    start = time.time()
    while True:
        check(airborne=time.time() - start > 5)
        d.ref(TAKEOFF)
        d.move()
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
    # Turn in quarters with a pause after each: the drone only corrects sideways
    # drift while it isn't being told to move.
    quarters, done, resume, turning = turns * 4, 0, 0.0, None
    while reached is None or done < quarters or time.time() - reached < seconds:
        check()
        now, error = time.time(), target - d.height
        if d.height >= MIN_READING:
            good = now
        elif now - good > 0.7:
            raise Abort("no usable height reading")
        # Correct beyond 6 cm, stop correcting within 2.5 cm.
        moving = abs(error) > (25 if moving else 60)
        if d.height < MIN_READING or now - d.nav_time > 0.3:
            speed = 0  # hold still rather than act on a missing or old reading
        else:
            speed = max(-0.3, min(0.15, error / 1000)) if moving else 0
        d.ref(TAKEOFF)
        turn = 0
        if reached and done < quarters and now >= resume:
            if turning is None:
                turning = now
                if done == 0:
                    first = d.turned
                    print("Spinning.")
            if abs(d.turned - first) >= 90 * (done + 1) - 5:
                done, turning, resume = done + 1, None, now + 1
                print("  turned %d degrees" % abs(d.turned - first))
                if done == quarters:
                    reached = now
                    print("Holding for %d s." % seconds)
            elif now - turning > 10:
                raise Abort("it isn't turning as expected")
            elif now - d.nav_time < 0.3:
                turn = TURN_SPEED
        d.move(speed, turn)
        d.tick()
        if reached is None:
            if abs(error) <= 80:
                reached, resume = now, now + 1.5
                print("Steadying before the spin." if quarters else "Holding for %d s." % seconds)
            elif now - begin > 10:
                raise Abort("it couldn't reach the target height")
        if now - shown > 1:
            shown = now
            print("  height %d cm, battery %d%%" % (d.height / 10, d.battery))


def land(d, cut):
    """Command a landing until the drone confirms it. True if confirmed."""
    # Keep trying for a minute, so it lands if a lost connection comes back.
    end = time.time() + 60
    since, warned = None, False
    while time.time() < end:
        d.ref(CUT if cut.is_set() and not d.state & EMERGENCY else LAND)
        d.tick()
        down = time.time() - d.contact_time < 0.5 and not d.state & FLYING
        since = (since or time.time()) if down else None
        if since and time.time() - since > 1:
            return True
        if not warned and time.time() - d.contact_time > 2:
            warned = True
            print("NO CONTACT with the drone. Still sending the landing command.")
            print("Stay clear and check your phone is on the drone's WiFi.")
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=limited(3, 30), default=5)
    ap.add_argument("--height", type=limited(25, 80), default=30, help="centimetres")
    ap.add_argument("--spin", type=limited(1, 3), nargs="?", const=1, default=0,
                    metavar="TURNS", help="full turns to make while hovering")
    ap.add_argument("--ip", default="192.168.1.1")
    a = ap.parse_args()

    d = Drone(a.ip)
    preflight(d)
    print("\nThis will FLY the drone: %d cm high for %d seconds." % (a.height, a.seconds))
    if a.spin:
        print("It will first spin %d full turn%s, taking about %d s."
              % (a.spin, "s" if a.spin > 1 else "", a.spin * 16))
    print("Flat floor, 2 m clear all round, nobody near, nothing tied to the drone?")
    print("In the air: Enter or Ctrl+C lands. Ctrl+C twice cuts the motors (it drops).")
    print("There is no fail-safe on the drone: if the WiFi drops, it may stay in the air.")
    if ask_user(d, "Type FLY to take off: ").strip() != "FLY":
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
        fly(d, a.height * 10, a.seconds, a.spin, stop)
        print("Time's up. Landing.")
    except NoTakeoff as why:
        for _ in range(10):
            d.ref(LAND)
            d.tick()
        sys.exit("Not taking off: %s." % why)
    except Abort as why:
        print("Landing: %s." % why)
    except Exception as err:  # a bug must still end in a landing
        print("Landing: unexpected error: %r" % err)
    stop.set()
    if land(d, cut):
        print("Landed.")
    else:
        print("Landing NOT confirmed.")
        print("Stay clear until the rotors stop, then unplug the battery.")
        sys.exit(1)


if __name__ == "__main__":
    try:
        main()
    except (OSError, EOFError) as err:
        sys.exit("Connection problem: %s" % err)
    except KeyboardInterrupt:
        sys.exit("\nCancelled.")
