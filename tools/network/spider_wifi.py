#!/usr/bin/env python3
"""Jetson Nano standalone test network. Run on the Jetson over USB with
sudo python3 spider_wifi.py [wifi_device]. Requires NetworkManager and dnsmasq-base.
Leave external uplinks disconnected. NetworkManager shared mode supplies DHCP
and can forward traffic to any active upstream connection.
"""
import os
from pathlib import Path
import re
import secrets
import shutil
import subprocess
import sys
import time

NAME = "SpiderRobot"
ADDRESS = "10.42.0.1"
PROFILE = Path("/etc/NetworkManager/system-connections/SpiderRobot.nmconnection")
PROFILE_ID = "22248be1-fb71-4c21-9653-7a610adbc4d7"  # Stable ID for this one local profile.
os.environ["LC_ALL"] = "C"


def run(*args):
    return subprocess.check_output(args, universal_newlines=True).strip()


def stop(reason):
    raise SystemExit(reason)


def get_wifi(requested):
    for _ in range(10):
        devices = {}
        rows = run("nmcli", "-t", "-f", "DEVICE,TYPE,STATE", "device", "status")
        for row in rows.splitlines():
            dev, kind, state = row.split(":", 2)
            if kind == "wifi":
                devices[dev] = state
        if any(state != "unavailable" for state in devices.values()):
            break
        time.sleep(0.5)
    if not devices:
        stop("No available Wi-Fi adapter. Check nmcli device status, rfkill list and lspci -nnk over USB.")
    if not requested and len(devices) > 1:
        stop("Choose the Intel adapter and run sudo python3 spider_wifi.py DEVICE. Found " + ", ".join(devices))
    dev = requested or next(iter(devices))
    if dev not in devices or not re.fullmatch(r"[A-Za-z0-9_.-]+", dev):
        stop("Select a Wi-Fi interface from nmcli device status.")
    if devices[dev] == "unavailable":
        stop(dev + " is unavailable. Check rfkill list and nmcli device status.")
    if devices[dev] == "unmanaged":
        stop(dev + " is unmanaged. Check NetworkManager before continuing.")
    props = run("nmcli", "-t", "-f", "WIFI-PROPERTIES", "device", "show", dev)
    fields = dict(line.split(":", 1) for line in props.splitlines() if ":" in line)
    # nmcli reports WPA2 on this Jetson. Keep RSN as an alternate field name.
    wpa2 = fields.get("WIFI-PROPERTIES.WPA2", fields.get("WIFI-PROPERTIES.RSN"))
    if fields.get("WIFI-PROPERTIES.AP") != "yes" or wpa2 != "yes":
        stop("Cannot confirm access point and WPA2 support on " + dev + ".\n" + props)
    return dev


def create_profile(dev):
    # NetworkManager reads only root-owned, private system keyfiles.
    # Never pass the password to a command or record it in shell history.
    uid = PROFILE_ID
    password = secrets.token_hex(10)
    config = f"""# Created by spider_wifi.py
[connection]
id={NAME}
uuid={uid}
type=wifi
interface-name={dev}
autoconnect=false
autoconnect-priority=100

[wifi]
mode=ap
band=bg
ssid={NAME}

[wifi-security]
key-mgmt=wpa-psk
proto=rsn;
psk={password}

[ipv4]
address1={ADDRESS}/24
method=shared

[ipv6]
method=ignore
"""
    with PROFILE.open("x") as out:
        out.write(config)
    try:
        run("nmcli", "connection", "load", str(PROFILE))
    except subprocess.CalledProcessError:
        # Remove only the file created by this invocation, if still unchanged.
        if PROFILE.exists() and PROFILE.read_text() == config:
            PROFILE.unlink()
        raise
    return uid, password


def setup(dev):
    # Reuse our own profile on a second run. Never replace another profile.
    entries = run("nmcli", "-t", "-f", "UUID,NAME", "connection", "show")
    matches = [line.split(":", 1)[0] for line in entries.splitlines()
               if line.partition(":")[2] == NAME]
    if PROFILE.is_symlink():
        stop("The profile path is a symbolic link. No profile changed.")
    if PROFILE.exists():
        meta = PROFILE.stat()
        if meta.st_uid or meta.st_mode & 0o077:
            stop("The existing Wi-Fi file is not private to root. No profile changed.")
        data = PROFILE.read_text()
        fields = dict(line.split("=", 1) for line in data.splitlines() if "=" in line)
        if (fields.get("uuid") != PROFILE_ID or fields.get("interface-name") != dev
                or fields.get("mode") != "ap" or fields.get("ssid") != NAME
                or fields.get("key-mgmt") != "wpa-psk" or not re.fullmatch("[0-9a-f]{20}", fields.get("psk", ""))
                or matches != [fields.get("uuid")]):
            stop("A SpiderRobot profile already exists. Check nmcli connection show SpiderRobot over USB. Nothing was overwritten.")
        uid, password = fields["uuid"], fields["psk"]
    elif matches or any(row.startswith(PROFILE_ID + ":") for row in entries.splitlines()):
        stop("SpiderRobot already exists. Check nmcli connection show SpiderRobot over USB. Nothing was overwritten.")
    else:
        uid, password = create_profile(dev)
    print("Starting the 2.4 GHz access point on " + dev + " ...", flush=True)
    active = run("nmcli", "-t", "-f", "UUID", "connection", "show", "--active")
    if uid not in active.splitlines():
        run("nmcli", "--wait", "40", "connection", "up", "uuid", uid, "ifname", dev)
    actual = run("ip", "-4", "-o", "address", "show", "dev", dev)
    if ADDRESS + "/24" not in actual.split():
        stop("Check the adapter address over USB. Expected " + ADDRESS + "/24 on " + dev)
    print("\nWi-Fi ready on " + dev + " at " + ADDRESS)
    print("Network        " + NAME)
    print("Wi-Fi password " + password + "   (keep private)")
    key = "/etc/ssh/ssh_host_ed25519_key.pub"
    if Path(key).is_file() and shutil.which("ssh-keygen"):
        print("SSH host key   " + run("ssh-keygen", "-lf", key))
    print("\nJoin SpiderRobot in Windows. Open another PowerShell window and run")
    login = os.environ.get("SUDO_USER", "")
    if not re.fullmatch(r"[a-z_][a-z0-9_-]*", login) or login == "root":
        print("Replace JETSON_USER with the Jetson login.")
        login = "JETSON_USER"
    print("ssh " + login + "@" + ADDRESS)
    print("After the wireless login works, enable startup in that session with")
    print("sudo nmcli connection modify SpiderRobot connection.autoconnect yes")
    print("To stop automatic startup and the hotspot, use USB and run")
    print("sudo nmcli connection modify SpiderRobot connection.autoconnect no")
    print("sudo nmcli connection down SpiderRobot")


def main():
    if os.geteuid() != 0 or len(sys.argv) > 2:
        stop("Run sudo python3 spider_wifi.py [wifi_device] on the Jetson over USB.")
    os.umask(0o077)
    if not shutil.which("nmcli") or not shutil.which("ip"):
        stop("Run this on the Jetson host with NetworkManager and iproute2 installed, outside Docker.")
    if not shutil.which("dnsmasq"):
        stop("Install dnsmasq-base over USB with sudo apt-get install dnsmasq-base, disconnect the laptop from campus Wi-Fi, then retry.")
    if run("nmcli", "radio", "wifi") != "enabled":
        run("nmcli", "radio", "wifi", "on")
    dev = get_wifi(sys.argv[1] if len(sys.argv) > 1 else None)
    routes = run("ip", "-4", "route", "show", "10.42.0.0/24")
    for route in routes.splitlines():
        if "dev " + dev + " " not in route + " ":
            stop("The 10.42.0.0/24 network is in use on another interface. No profile changed.")
    setup(dev)


if __name__ == "__main__":
    try:
        main()
    except subprocess.CalledProcessError as error:
        stop("Command failed. Check the message above. Keep USB connected.\n" + " ".join(error.cmd))
    except OSError as error:
        stop(str(error))
