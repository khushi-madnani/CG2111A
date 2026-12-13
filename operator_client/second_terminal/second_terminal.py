#!/usr/bin/env python3
"""
second_terminal.py - Operator 2 arm control client for Alex.

Connects to the relay on the Raspberry Pi over TCP with TLS (via Tailscale),
shows every TPacket the robot sends back, and sends arm commands.

Set PI_HOST to the Pi's Tailscale IP and put the Pi's server.crt in certs/.
Packet constants live in packets.py and must match arduino/alex/packets.h.

Commands
--------
  b <deg>   base         s <deg>   shoulder
  e <deg>   elbow        g <deg>   gripper
  v <n>     arm speed (degrees per step = n / 10)
  x         software E-Stop
  q         quit

Usage
-----
    cd operator_client
    python3 -m second_terminal.second_terminal

Press Ctrl+C to exit.
"""

import select
import ssl
import struct
import sys
import threading
from pathlib import Path

# Run as a module (python3 -m second_terminal.second_terminal) so this
# relative import resolves.
from .net_utils import TCPClient, sendTPacketFrame, recvTPacketFrame


# ---------------------------------------------------------------------------
# Connection settings
# ---------------------------------------------------------------------------
# Change PI_HOST to the Pi's Tailscale IP address or verified hostname when
# running this client from WebTop or another remote machine.
PI_HOST = '100.105.203.38'
PI_PORT = 65432
TLS_ENABLED = True
TLS_CERT_PATH = Path("certs/server.crt")

# Readable payload carried by E-Stop packets, used to confirm in a packet
# capture that TLS hides the contents.
TCPDUMP_DEMO_TEXT = b'secret information'


# ---------------------------------------------------------------------------
# TPacket constants
# ---------------------------------------------------------------------------
# IMPORTANT: keep these in sync with your pi_sensor.py and the Arduino sketch.

from .packets import *

# ---------------------------------------------------------------------------
# TPacket helpers
# ---------------------------------------------------------------------------

def _computeChecksum(data: bytes) -> int:
    result = 0
    for b in data:
        result ^= b
    return result


def _packFrame(packetType, command, data=b'', params=None):
    """Pack a TPacket into a 103-byte framed byte string."""
    if params is None:
        params = [0] * PARAMS_COUNT
    data_padded  = (data + b'\x00' * MAX_STR_LEN)[:MAX_STR_LEN]
    packet_bytes = struct.pack(TPACKET_FMT, packetType, command,
                               data_padded, *params)
    return MAGIC + packet_bytes + bytes([_computeChecksum(packet_bytes)])


def _unpackFrame(frame: bytes):
    """Validate checksum and unpack a 103-byte frame.  Returns None if corrupt."""
    if len(frame) != FRAME_SIZE or frame[:2] != MAGIC:
        return None
    raw = frame[2:2 + TPACKET_SIZE]
    if frame[-1] != _computeChecksum(raw):
        return None
    fields = struct.unpack(TPACKET_FMT, raw)
    return {
        'packetType': fields[0],
        'command':    fields[1],
        'data':       fields[2],
        'params':     list(fields[3:]),
    }


# ---------------------------------------------------------------------------
# Packet display
# ---------------------------------------------------------------------------

_estop_active = False
_shutdown = threading.Event()


def _printPacket(pkt):
    """Pretty-print a TPacket forwarded from the robot."""
    global _estop_active

    ptype = pkt['packetType']
    cmd   = pkt['command']

    if ptype == PACKET_TYPE_RESPONSE:
        if cmd == RESP_OK:
            print("[robot] OK")
        elif cmd == RESP_STATUS:
            state         = pkt['params'][0]
            _estop_active = (state == STATE_STOPPED)
            print(f"[robot] Status: {'STOPPED' if _estop_active else 'RUNNING'}")
        else:
            print(f"[robot] Response: unknown command {cmd}")
        # Print any debug string embedded in the data field.
        debug = pkt['data'].rstrip(b'\x00').decode('ascii', errors='replace')
        if debug:
            print(f"[robot] Debug: {debug}")

    elif ptype == PACKET_TYPE_MESSAGE:
        msg = pkt['data'].rstrip(b'\x00').decode('ascii', errors='replace')
        print(f"[robot] Message: {msg}")

    else:
        print(f"[robot] Packet: type={ptype}, cmd={cmd}")


# ---------------------------------------------------------------------------
# Input handling
# ---------------------------------------------------------------------------

# def _handleInput(line: str, client: TCPClient):
#     """Handle one line of keyboard input."""
#     line = line.strip().lower()
#     if not line:
#         return

#     if line == 'e':
#         frame = _packFrame(PACKET_TYPE_COMMAND, COMMAND_ESTOP,
#                            data=TCPDUMP_DEMO_TEXT)
#         sendTPacketFrame(client.sock, frame)
#         print("[second_terminal] Sent: E-STOP with demo text 'secret information'")

#     elif line == 'q':
#         print("[second_terminal] Quitting.")
#         raise KeyboardInterrupt

#     else:
#         print(f"[second_terminal] Unknown: '{line}'.  Valid: e (E-Stop)  q (quit)")

def _handleInput(line: str, client: TCPClient):
    """Handle keyboard input for E-Stop and Arm control."""
    parts = line.strip().lower().split()
    if not parts:
        return

    cmd_char = parts[0]

    # Existing E-Stop Logic
    if cmd_char == 'x':
        frame = _packFrame(PACKET_TYPE_COMMAND, COMMAND_ESTOP, data=TCPDUMP_DEMO_TEXT)
        sendTPacketFrame(client.sock, frame)
        print("[second_terminal] Sent: E-STOP")

    # Arm Control Logic: Syntax <joint> <angle> (e.g., "b 90" or "v 20")
    elif cmd_char in ['b', 's', 'e', 'g', 'v']:
        if len(parts) < 2:
            print(f"[second_terminal] Missing value! Usage: {cmd_char} <angle/speed>")
            return
        
        try:
            val = int(parts[1])
            # params[0] = ASCII of the joint, params[1] = the value
            params = [0] * PARAMS_COUNT
            params[0] = ord(cmd_char.upper()) 
            params[1] = val
            
            frame = _packFrame(PACKET_TYPE_COMMAND, COMMAND_ARM, params=params)
            sendTPacketFrame(client.sock, frame)
            print(f"[second_terminal] Sent Arm Command: {cmd_char.upper()} to {val}")
        except ValueError:
            print("[second_terminal] Invalid number!")

    elif cmd_char == 'q':
        print("[second_terminal] Quitting.")
        raise KeyboardInterrupt

    else:
        print(f"[second_terminal] Unknown: '{cmd_char}'. Valid: e, q, b, s, e, g, v")
# ---------------------------------------------------------------------------
# Main loop
# ---------------------------------------------------------------------------

def _receiver_loop(client: TCPClient):
    while not _shutdown.is_set():
        frame = recvTPacketFrame(client.sock)
        if frame is None:
            if not _shutdown.is_set():
                print("[second_terminal] Connection to the relay closed.")
            _shutdown.set()
            break

        pkt = _unpackFrame(frame)
        if pkt:
            _printPacket(pkt)


def _make_client_ssl_context():
    if not TLS_CERT_PATH.is_file():
        print(f"[second_terminal] ERROR: TLS certificate not found at '{TLS_CERT_PATH}'.")
        print("  From operator_client/, create certs/ and copy the Pi's server.crt into it.")
        sys.exit(1)

    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    ctx.minimum_version = ssl.TLSVersion.TLSv1_2
    ctx.load_verify_locations(str(TLS_CERT_PATH))
    ctx.check_hostname = True
    ctx.verify_mode = ssl.CERT_REQUIRED
    return ctx


def run():
    _shutdown.clear()
    ssl_ctx = _make_client_ssl_context() if TLS_ENABLED else None
    client = TCPClient(
        host=PI_HOST,
        port=PI_PORT,
        ssl_context=ssl_ctx,
        server_hostname=PI_HOST,
    )
    print(f"[second_terminal] Connecting to the relay at {PI_HOST}:{PI_PORT}...")

    if not client.connect(timeout=60.0):
        print("[second_terminal] Could not connect.")
        print("  Make sure pi_sensor.py is running and that its relay is"
              " waiting for a second terminal connection.")
        sys.exit(1)

    print("[second_terminal] Connected!")
    print("[second_terminal] Commands:  b/s/e/g <deg> = base/shoulder/elbow/gripper   v <n> = arm speed   x = E-Stop   q = quit")
    print("[second_terminal] Incoming robot packets will be printed below.\n")

    rx_thread = threading.Thread(target=_receiver_loop, args=(client,), daemon=True)
    rx_thread.start()

    try:
        while not _shutdown.is_set():
            # Check for keyboard input without blocking the receive thread.
            rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
            if rlist:
                line = sys.stdin.readline()
                if not line:
                    continue
                _handleInput(line, client)

    except KeyboardInterrupt:
        print("\n[second_terminal] Exiting.")
    finally:
        _shutdown.set()
        client.close()
        rx_thread.join(timeout=1.0)


if __name__ == '__main__':
    run()
