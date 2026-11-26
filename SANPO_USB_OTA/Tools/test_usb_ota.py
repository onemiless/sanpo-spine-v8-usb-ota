import os
from pathlib import Path
import pty
import select
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]


def read_until(fd, expected, timeout=3.0):
    data = bytearray()
    while expected not in data:
        ready, _, _ = select.select([fd], [], [], timeout)
        if not ready:
            raise TimeoutError(bytes(data))
        data.extend(os.read(fd, 256))
    return bytes(data)


class UsbOtaCliTests(unittest.TestCase):
    def test_verifies_management_port_before_ota(self):
        master, slave = pty.openpty()
        path = os.ttyname(slave)
        os.close(slave)
        proc = subprocess.Popen([sys.executable, str(ROOT / 'Tools/usb_ota.py'), path],
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            self.assertEqual(read_until(master, b'AT+VER\r\n'), b'AT+VER\r\n')
            os.write(master, b'V83\r\n')
            self.assertEqual(read_until(master, b'AT+OTA\r\n'), b'AT+OTA\r\n')
            os.write(master, b'OTA\r\n')
            stdout, stderr = proc.communicate(timeout=4.0)
            self.assertEqual(proc.returncode, 0, stderr)
            self.assertIn('OTA ACK', stdout)
        finally:
            if proc.poll() is None:
                proc.kill()
            os.close(master)

    def test_rejects_non_v83_port(self):
        master, slave = pty.openpty()
        path = os.ttyname(slave)
        os.close(slave)
        proc = subprocess.Popen([sys.executable, str(ROOT / 'Tools/usb_ota.py'), path],
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            self.assertEqual(read_until(master, b'AT+VER\r\n'), b'AT+VER\r\n')
            os.write(master, b'UNKNOWN\r\n')
            _, stderr = proc.communicate(timeout=4.0)
            self.assertNotEqual(proc.returncode, 0)
            self.assertIn('Expected', stderr)
        finally:
            if proc.poll() is None:
                proc.kill()
            os.close(master)


if __name__ == '__main__':
    unittest.main()
