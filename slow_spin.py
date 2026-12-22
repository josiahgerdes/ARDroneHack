#!/usr/bin/env python3
"""Turn an AR.Drone 1.0's rotors slowly for a few seconds.

Remove the propellers or strap the drone down first. This stops the drone's
flight program, so it can't stabilise itself until the battery is replugged.

Usage: python3 slow_spin.py [--power 1-120] [--seconds 1-10] [--kick]
                            [--motor 1|2|3|4|each] [--ip IP]

Motors: 1 front left, 2 front right, 3 rear right, 4 rear left.
"""
import argparse
import base64
import ftplib
import io
import re
import socket
import sys
import time
import zlib

# slowspin.c compiled for the drone. Rebuild with build.sh.
PROGRAM = """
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
vQ/5kuLDeHhN0Gbh7zTyrfiIfP8PyOqRUg==
"""


NAMES = {1: "front left", 2: "front right", 3: "rear right", 4: "rear left"}


def limited(low, high):
    def check(text):
        value = int(text)
        if not low <= value <= high:
            raise argparse.ArgumentTypeError("must be %d to %d" % (low, high))
        return value
    return check


def is_flying(ip):
    """True or False from the drone's status, or None if it doesn't answer."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("", 5554))
    sock.settimeout(0.5)
    try:
        for _ in range(6):
            try:
                sock.sendto(b"\x01\x00\x00\x00", (ip, 5554))
                data, addr = sock.recvfrom(4096)
            except socket.timeout:
                continue
            if addr[0] == ip and data[:4] == b"\x88\x77\x66\x55" and len(data) >= 8:
                return bool(data[4] & 1)
        return None
    finally:
        sock.close()


class Shell:
    """Just enough telnet for the drone's password-free shell."""

    def __init__(self, ip):
        self.sock = socket.create_connection((ip, 23), 5)
        self.sock.settimeout(0.5)
        self.count = 0

    def run(self, command, timeout, show=False):
        self.count += 1
        # The quotes keep the echoed command line from matching the marker.
        mark = "END%d:" % self.count
        self.sock.sendall(("%s; echo 'END'%d:$?\n" % (command, self.count)).encode())
        raw, shown, end = b"", 0, time.time() + timeout
        while time.time() < end:
            try:
                chunk = self.sock.recv(4096)
            except socket.timeout:
                continue
            if not chunk:
                raise OSError("the drone closed the connection")
            raw += chunk
            clean = re.sub(rb"\xff[\xfb-\xfe].", b"", raw, flags=re.S)
            lines = clean.decode("latin-1").replace("\r", "").split("\n")
            for line in lines[shown:-1]:
                shown += 1
                found = re.search(re.escape(mark) + r"(\d+)", line)
                if found:
                    return int(found.group(1))
                if show and "echo 'END'" not in line:
                    print("  drone: " + line)
        raise OSError("the drone's shell did not answer in time")

    def interrupt(self):
        self.sock.sendall(b"\x03")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--power", type=limited(1, 120), default=80)
    ap.add_argument("--seconds", type=limited(1, 10), default=3)
    ap.add_argument("--kick", action="store_true",
                    help="start with a 0.2 s half-throttle pulse, if the motors only twitch")
    ap.add_argument("--motor", choices=["1", "2", "3", "4", "each"],
                    help="spin one motor, or each in turn (default: all together)")
    ap.add_argument("--ip", default="192.168.1.1")
    a = ap.parse_args()

    if a.motor == "each":
        motors = [1, 2, 3, 4]
        print("This will spin each rotor in turn for %d seconds." % a.seconds)
    elif a.motor:
        motors = [int(a.motor)]
        print("This will spin the %s rotor for %d seconds." % (NAMES[motors[0]], a.seconds))
    else:
        motors = [0]
        print("This will spin ALL FOUR rotors for %d seconds." % a.seconds)
    if a.kick:
        print("--kick: they start with a short, much STRONGER pulse.")
    print("Propellers off or drone strapped down? People and pets clear?")
    print("Can you reach the battery plug?")
    if input("Type SPIN to start: ").strip() != "SPIN":
        sys.exit("Cancelled. Nothing was sent.")

    flying = is_flying(a.ip)
    if flying:
        sys.exit("The drone reports it is flying. Stopping here.")
    if flying is None:
        print("No flight status (normal if you already ran this since plugging in).")

    print("Copying the motor program to the drone...")
    with ftplib.FTP(a.ip, timeout=10) as ftp:
        ftp.login()
        ftp.storbinary("STOR slowspin", io.BytesIO(zlib.decompress(base64.b64decode(PROGRAM))))

    shell = Shell(a.ip)
    if shell.run("cd /data/video && chmod 755 slowspin", 10):
        sys.exit("Couldn't find the uploaded program. Motors were not started.")
    print("Stopping the flight program...")
    shell.run("killall program.elf.respawner.sh; killall program.elf; sleep 1; "
              "killall -9 program.elf; sleep 1", 15)

    print("Starting. Press Ctrl+C to stop early.")
    for motor in motors:
        if len(motors) > 1:
            input("Press Enter to spin motor %d (%s): " % (motor, NAMES[motor]))
        command = "./slowspin %d %d %d %d" % (a.power, a.seconds, a.kick, motor)
        try:
            code = shell.run(command, a.seconds + 20, show=True)
        except KeyboardInterrupt:
            shell.interrupt()
            print("\nStop sent. If anything is still turning, unplug the battery.")
            time.sleep(1.5)
            sys.exit(1)
        if code:
            print("The motor program reported a problem (code %d)." % code)
            break
    shell.run("rm -f slowspin", 5)
    print("Done.")
    print("Unplug and replug the battery before flying again.")


if __name__ == "__main__":
    try:
        main()
    except (OSError, EOFError, ftplib.Error) as err:
        sys.exit("Connection problem: %s\nIf the rotors are turning, unplug the battery." % err)
    except KeyboardInterrupt:
        sys.exit("\nCancelled.")
