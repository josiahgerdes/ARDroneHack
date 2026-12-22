#!/usr/bin/env python3
"""Turn an AR.Drone 1.0's rotors slowly for a few seconds.

Remove the propellers or strap the drone down first. This stops the drone's
flight program, so it can't stabilise itself until the battery is replugged.

Usage: python3 slow_spin.py [--power 1-120] [--seconds 1-10] [--kick] [--ip IP]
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
PomHV3htFv4s5Fv+Kfn+P352djA=
"""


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
    ap.add_argument("--ip", default="192.168.1.1")
    a = ap.parse_args()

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
    command = "./slowspin %d %d %d" % (a.power, a.seconds, a.kick)
    try:
        code = shell.run(command, a.seconds + 20, show=True)
    except KeyboardInterrupt:
        shell.interrupt()
        print("\nStop sent. If anything is still turning, unplug the battery.")
        time.sleep(1.5)
        sys.exit(1)
    shell.run("rm -f slowspin", 5)
    print("Done." if code == 0 else "The motor program reported a problem (code %d)." % code)
    print("Unplug and replug the battery before flying again.")


if __name__ == "__main__":
    try:
        main()
    except (OSError, EOFError, ftplib.Error) as err:
        sys.exit("Connection problem: %s\nIf the rotors are turning, unplug the battery." % err)
    except KeyboardInterrupt:
        sys.exit("\nCancelled.")
