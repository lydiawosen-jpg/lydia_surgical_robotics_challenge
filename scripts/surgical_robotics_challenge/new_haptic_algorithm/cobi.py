#!/usr/bin/env python3
"""
Connection to COBI Studio, which records the fNIRS data.

This computer acts as a TCP server. COBI Studio (on the fNIRS laptop) connects
to it, and each task event is sent as a single byte "marker" that COBI stores
alongside the fNIRS recording.

Used by ring_wire_task.py. Run it on its own to test the link:

    python3 cobi.py            # waits for COBI, then sends test markers 1, 2, 3
    python3 cobi.py --host 10.162.34.171 --port 6400
"""

import socket
import threading
import time
from argparse import ArgumentParser

DEFAULT_HOST = "10.162.34.171"  # IP address of the Linux desktop running the task
DEFAULT_PORT = 6400             # COBI Studio default port


class CobiConnection:
    """
    Waits for COBI Studio in the background, so the task and haptics keep
    running while nobody is connected. Markers sent before COBI connects are
    skipped (with a printed warning), not queued.
    """

    def __init__(self, host=DEFAULT_HOST, port=DEFAULT_PORT):
        self.host = host
        self.port = port
        self.server_socket = None
        self.client_socket = None
        self._thread = threading.Thread(target=self._wait_for_cobi, daemon=True)
        self._thread.start()

    @property
    def connected(self):
        return self.client_socket is not None

    def _wait_for_cobi(self):
        try:
            self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            # lets the port be reused right away if the script is restarted
            self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.server_socket.bind((self.host, self.port))
            self.server_socket.listen(1)
            print(f"[COBI] Waiting for COBI Studio on {self.host}:{self.port} ...", flush=True)
            self.client_socket, address = self.server_socket.accept()
            print(f"[COBI] Connected to COBI Studio at {address}", flush=True)
        except OSError as error:
            print(f"[COBI] Could not open the connection: {error}", flush=True)

    def send(self, marker):
        """Send one marker value (0-255). Returns True if it was sent."""
        if not 0 <= marker <= 255:
            raise ValueError("COBI markers must be between 0 and 255")
        if not self.connected:
            print(f"[COBI] Not connected - marker {marker} not sent", flush=True)
            return False
        try:
            self.client_socket.sendall(bytes([marker]))
            return True
        except OSError as error:
            print(f"[COBI] Failed to send marker {marker}: {error}", flush=True)
            return False

    def close(self):
        for s in (self.client_socket, self.server_socket):
            if s is not None:
                try:
                    s.close()
                except OSError:
                    pass


def main():
    parser = ArgumentParser(description="Test the COBI Studio marker connection.")
    parser.add_argument('--host', default=DEFAULT_HOST)
    parser.add_argument('--port', type=int, default=DEFAULT_PORT)
    args = parser.parse_args()

    cobi = CobiConnection(args.host, args.port)
    try:
        while not cobi.connected:
            time.sleep(0.1)
        time.sleep(2)  # let the connection settle
        for marker in (1, 2, 3):
            if cobi.send(marker):
                print(f"Sent test marker {marker}")
            time.sleep(3)
        time.sleep(2)  # give COBI time to process before closing
    except KeyboardInterrupt:
        pass
    finally:
        cobi.close()
        print("Connection closed.")


if __name__ == '__main__':
    main()
