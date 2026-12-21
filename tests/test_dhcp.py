"""No network access. Check that only the specified Wi-Fi client is reported."""
import argparse
import struct
import unittest
import spider_dhcp as dhcp


class ClientSelection(unittest.TestCase):
    def test_separators(self):
        for text in ("02:00:00:00:00:ab", "02-00-00-00-00-AB", "0200000000ab"):
            self.assertEqual(dhcp.client_address(text), bytes.fromhex("0200000000ab"))

    def test_invalid_input(self):
        for text in ("", "123456", "not-a-mac", "02:00:00:00:00:gg"):
            with self.assertRaises(argparse.ArgumentTypeError):
                dhcp.client_address(text)

    def test_dhcp_client_filter(self):
        client = dhcp.client_address("02:00:00:00:00:ab")
        packet = bytearray(271)
        packet[0], packet[9] = 0x45, 17
        struct.pack_into("!HHH", packet, 20, 68, 67, 251)
        packet[56:62] = client
        packet[264:] = bytes.fromhex("63825363350101")
        self.assertEqual(dhcp.event(packet, client), ("Laptop", "DISCOVER", ""))
        self.assertIsNone(dhcp.event(packet, dhcp.client_address("02:00:00:00:00:ac")))
