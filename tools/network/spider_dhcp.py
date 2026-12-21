#!/usr/bin/env python3
"""One-minute DHCPv4 check for the SpiderRobot Jetson and its Windows laptop.
Use the USB terminal on the Jetson and supply the client Wi-Fi MAC with --client-mac.
Reads local status and prints DHCP event names. No files or network settings change.
"""
import argparse
import os
import re
import shutil
import socket
import struct
import subprocess
import time

IFACE = "wlan0"
NAMES = {1: "DISCOVER", 2: "OFFER", 3: "REQUEST", 4: "DECLINE",
         5: "ACK", 6: "NAK", 7: "RELEASE", 8: "INFORM"}


def output(*args):
    if not shutil.which(args[0]):
        return None
    result = subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                            universal_newlines=True, timeout=6)
    return result.stdout if result.returncode == 0 else None


def client_address(text):
    compact = text.strip().replace(":", "").replace("-", "")
    if not re.fullmatch(r"[0-9a-fA-F]{12}", compact):
        raise argparse.ArgumentTypeError("Use the six-byte Wi-Fi address of the client.")
    return bytes.fromhex(compact)


def check_local(client):
    addresses = output("ip", "-4", "address", "show", "dev", IFACE)
    if addresses is not None and "10.42.0.1/24" not in addresses.split():
        raise SystemExit("wlan0 does not have 10.42.0.1/24. Check that SpiderRobot is active.")
    detail = output("iw", "dev", IFACE, "info")
    if detail:
        match = re.search(r"^\s*ssid (.+)$", detail, re.M)
        if match and match.group(1).strip() != "SpiderRobot":
            raise SystemExit("The Wi-Fi adapter is on a different network. Start SpiderRobot first.")
    listeners = output("ss", "-H", "-ulnp", "sport = :67")
    if listeners is not None:
        print("Local DHCP server sockets (UDP port 67)")
        print(listeners.rstrip() or "No UDP 67 listener found.")
    peers = output("iw", "dev", IFACE, "station", "dump")
    if peers is not None:
        addr = ":".join("%02x" % byte for byte in client)
        if addr not in peers.lower():
            print("The selected laptop Wi-Fi address is not listed. Check the SpiderRobot connection.")
        else:
            print("The Jetson sees the laptop on wlan0.")


def event(packet, client):
    # Linux SOCK_DGRAM on AF_PACKET removes the link-layer header.
    if len(packet) < 271 or packet[0] >> 4 != 4 or packet[9] != 17:
        return
    offset = 4 * (packet[0] & 15)
    if offset < 20 or offset + 251 > len(packet):
        return
    src, dst, length = struct.unpack_from("!HHH", packet, offset)
    if (src, dst) not in ((68, 67), (67, 68)) or length < 251:
        return
    data = packet[offset+8:offset+length]
    if data[28:34] != client or data[236:240] != b"\x63\x82\x53\x63":
        return
    i = 240
    while i < len(data):
        code = data[i]
        i += 1
        if code == 0:
            continue
        if code == 255 or i >= len(data):
            return
        size = data[i]
        i += 1
        if i + size > len(data):
            return
        if code == 53 and size == 1 and data[i] in NAMES:
            name = NAMES[data[i]]
            who = "Laptop" if src == 68 else "Server"
            addr = socket.inet_ntoa(data[16:20]) if name in ("OFFER", "ACK") else ""
            return who, name, addr
        i += size


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--client-mac", required=True, type=client_address,
                        help="Client Wi-Fi MAC, with colons, hyphens or no separators")
    args = parser.parse_args()
    if os.geteuid() != 0:
        raise SystemExit("Run via sudo in the Jetson USB terminal with --client-mac.")
    check_local(args.client_mac)
    seen = []
    # Bind to wlan0 only. Protocol 3 lets Linux report outbound replies as well.
    # Use normal interface mode throughout. No packets are sent or saved.
    with socket.socket(socket.AF_PACKET, socket.SOCK_DGRAM, 0) as s:
        s.bind((IFACE, 3))
        s.settimeout(1)
        print('READY. In Windows PowerShell run  ipconfig /renew "Wi-Fi"', flush=True)
        start = time.monotonic()
        try:
            while time.monotonic() - start < 60:
                try:
                    p, meta = s.recvfrom(2048)
                except socket.timeout:
                    continue
                if meta[1] != 0x0800:
                    continue
                item = event(p, args.client_mac)
                if item:
                    who, name, addr = item
                    print("%4.1fs  %-7s  %-9s %s" % (time.monotonic()-start, who, name, addr), flush=True)
                    seen.append(name)
        except KeyboardInterrupt:
            pass
    print("Done.")
    if not seen:
        print("No DHCP messages for this laptop were seen on wlan0.")
    elif seen[-1] == "DECLINE":
        print("The laptop declined the assigned address.")
    elif seen[-1] == "NAK":
        print("The server rejected the requested address.")
    elif "ACK" in seen:
        print("An acknowledgment was seen. Check ipconfig on Windows for a 10.42.0.x address.")
    elif "OFFER" in seen:
        print("An offer was seen, but no acknowledgment.")
    else:
        print("No address offer or acknowledgment was seen.")


if __name__ == "__main__":
    try:
        main()
    except (OSError, subprocess.TimeoutExpired) as error:
        raise SystemExit("Could not finish the check. " + str(error))
