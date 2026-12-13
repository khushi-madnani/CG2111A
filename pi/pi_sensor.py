#!/usr/bin/env python3
"""
Studio 13: Sensor Mini-Project
Raspberry Pi Sensor Interface — pi_sensor.py

Extends the communication framework from Studio 12 with:
  - Magic number + checksum framing for reliable packet delivery
  - A command-line interface that reads user commands while displaying
    live Arduino data

Packet framing format (103 bytes total):
  MAGIC (2 B) | TPacket (100 B) | CHECKSUM (1 B)

Usage:
  source env/bin/activate
  python3 pi_sensor.py
"""

import struct
import serial
import time
import sys
import select
from lidar.alex_lidar import lidarConnect, lidarDisconnect, lidarStatus, performSingleScan
from lidar_example_cli_plot import convert_to_cartesian, points_to_grid, render_to_cli
from alex_camera import cameraOpen, cameraClose, captureGreyscaleFrame, renderGreyscaleFrame

#For Studio 16
from packets import *
from second_terminal import relay

# ----------------------------------------------------------------
# SERIAL PORT SETUP
# ----------------------------------------------------------------

PORT     = "/dev/ttyACM0"
BAUDRATE = 9600

_ser = None


def openSerial():
    """Open the serial port and wait for the Arduino to boot."""
    global _ser
    _ser = serial.Serial(PORT, BAUDRATE, timeout=5)
    print(f"Opened {PORT} at {BAUDRATE} baud. Waiting for Arduino...")
    time.sleep(2)
    print("Ready.\n")


def closeSerial():
    """Close the serial port."""
    global _ser
    if _ser and _ser.is_open:
        _ser.close()


# ----------------------------------------------------------------
# RELIABLE FRAMING: magic number + XOR checksum
# ----------------------------------------------------------------



def computeChecksum(data: bytes) -> int:
    """Return the XOR of all bytes in data."""
    result = 0
    for b in data:
        result ^= b
    return result


def packFrame(packetType, command, data=b'', params=None):
    """
    Build a framed packet: MAGIC | TPacket bytes | checksum.

    Args:
        packetType: integer packet type constant
        command:    integer command / response constant
        data:       bytes for the data field (padded/truncated to MAX_STR_LEN)
        params:     list of PARAMS_COUNT uint32 values (default: all zeros)

    Returns:
        bytes of length FRAME_SIZE (103)
    """
    if params is None:
        params = [0] * PARAMS_COUNT
    data_padded = (data + b'\x00' * MAX_STR_LEN)[:MAX_STR_LEN]
    packet_bytes = struct.pack(TPACKET_FMT, packetType, command,
                               data_padded, *params)
    checksum = computeChecksum(packet_bytes)
    return MAGIC + packet_bytes + bytes([checksum])


def unpackTPacket(raw):
    """Deserialise a 100-byte TPacket into a dict."""
    fields = struct.unpack(TPACKET_FMT, raw)
    return {
        'packetType': fields[0],
        'command':    fields[1],
        'data':       fields[2],
        'params':     list(fields[3:]),
    }


def receiveFrame():
    """
    Read bytes from the serial port until a valid framed packet is found.

    Synchronises to the magic number, reads the TPacket body, then
    validates the checksum.  Discards corrupt or out-of-sync bytes.

    Returns:
        A packet dict (see unpackTPacket), or None on timeout / error.
    """
    MAGIC_HI = MAGIC[0]
    MAGIC_LO = MAGIC[1]

    while True:
        # Read and discard bytes until we see the first magic byte.
        b = _ser.read(1)
        if not b:
            return None          # timeout
        if b[0] != MAGIC_HI:
            continue

        # Read the second magic byte.
        b = _ser.read(1)
        if not b:
            return None
        if b[0] != MAGIC_LO:
            # Not the magic number; keep searching (don't skip the byte
            # we just read in case it is the first byte of another frame).
            continue

        # Magic matched; now read the TPacket body.
        raw = b''
        while len(raw) < TPACKET_SIZE:
            chunk = _ser.read(TPACKET_SIZE - len(raw))
            if not chunk:
                return None
            raw += chunk

        # Read and verify the checksum.
        cs_byte = _ser.read(1)
        if not cs_byte:
            return None
        expected = computeChecksum(raw)
        if cs_byte[0] != expected:
            # Checksum mismatch: corrupted packet, try to resync.
            continue

        return unpackTPacket(raw)


def sendCommand(commandType, data=b'', params=None):
    """Send a framed COMMAND packet to the Arduino."""
    frame = packFrame(PACKET_TYPE_COMMAND, commandType, data=data, params=params)
    _ser.write(frame)


# ----------------------------------------------------------------
# E-STOP STATE
# ----------------------------------------------------------------

_estop_state = STATE_RUNNING


def isEstopActive():
    """Return True if the E-Stop is currently active (system stopped)."""
    return _estop_state == STATE_STOPPED


# ----------------------------------------------------------------
# PACKET DISPLAY
# ----------------------------------------------------------------

def printPacket(pkt):
    """Print a received TPacket in human-readable form.

    The 'data' field carries an optional debug string from the Arduino.
    When non-empty, it is printed automatically so you can embed debug
    messages in any outgoing TPacket on the Arduino side (set pkt.data to
    a null-terminated string up to 31 characters before calling sendFrame).
    This works like Serial.print(), but sends output to the Pi terminal.
    """
    global _estop_state
    ptype = pkt['packetType']
    cmd   = pkt['command']

    if ptype == PACKET_TYPE_RESPONSE:
        if cmd == RESP_OK:
            print("Response: OK")
        elif cmd == RESP_STATUS:
            state = pkt['params'][0]
            _estop_state = state
            if state == STATE_RUNNING:
                print("Status: RUNNING")
            else:
                print("Status: STOPPED")
        elif cmd == RESP_COLOR:
            # The Arduino puts R in params[0], G in params[1], B in params[2]
            r_hz = pkt['params'][0]
            g_hz = pkt['params'][1]
            b_hz = pkt['params'][2]

            print("=" * 30)
            print(f"  COLOR SENSOR READING")
            print(f"  Red:   {r_hz} Hz")
            print(f"  Green: {g_hz} Hz")
            print(f"  Blue:  {b_hz} Hz")
            print("=" * 30)
        else:
            # TODO (Activity 2): add an elif branch here to handle your color
            # response.  Display the three channel frequencies in Hz, e.g.:
            #   R: <params[0]> Hz, G: <params[1]> Hz, B: <params[2]> Hz
            print(f"Response: unknown command {cmd}")
        # Print the optional debug string from the data field.
        # On the Arduino side, fill pkt.data before calling sendFrame() to
        # send debug messages to this terminal (similar to Serial.print()).
        debug = pkt['data'].rstrip(b'\x00').decode('ascii', errors='replace')
        if debug:
            print(f"Arduino debug: {debug}")

    elif ptype == PACKET_TYPE_MESSAGE:
        msg = pkt['data'].rstrip(b'\x00').decode('ascii', errors='replace')
        print(f"Arduino: {msg}")
    else:
        print(f"Packet: type={ptype}, cmd={cmd}")


# ----------------------------------------------------------------
# ACTIVITY 2: COLOR SENSOR
# ----------------------------------------------------------------

def handleColorCommand():

    if isEstopActive():
        print("Refused: E-Stop is Active")
        return
    print("Sending color command...")
    sendCommand(COMMAND_COLOR)
    """
    TODO (Activity 2): request a color reading from the Arduino and display it.

    Check the E-Stop state first; if stopped, refuse with a clear message.
    Otherwise, send your color command to the Arduino.
    """
    # TODO
    


# ----------------------------------------------------------------
# ACTIVITY 3: CAMERA
# ----------------------------------------------------------------

# TODO (Activity 3): import the camera library provided (alex_camera.py).

_camera = cameraOpen()         # TODO (Activity 3): open the camera (cameraOpen()) before first use.
_frames_remaining = 15   # frames remaining before further captures are refused


def handleCameraCommand():

    """
    TODO (Activity 3): capture and display a greyscale frame.

    Gate on E-Stop state and the remaining frame count.
    Use captureGreyscaleFrame() and renderGreyscaleFrame() from alex_camera.
    """
    global _frames_remaining, _camera
    if isEstopActive():
        print("Refused: E-stop is active")
        return
    # Frames remaining check SECOND
    if _frames_remaining <= 0:
        print("Refused: No frames remaining")
        return

    # Capture and display
    frame = captureGreyscaleFrame(_camera)
    renderGreyscaleFrame(frame)

    # Update counter
    _frames_remaining -= 1
    print(f"Frames remaining: {_frames_remaining}/15")
    


# ----------------------------------------------------------------
# ACTIVITY 4: LIDAR
# ----------------------------------------------------------------

# TODO (Activity 4): import from lidar.alex_lidar and lidar_example_cli_plot
#   (lidar_example_cli_plot.py is in the same folder; alex_lidar.py is in lidar/).


def handleLidarCommand():
    global lidar
    """Perform a single LIDAR scan and render it."""

    if isEstopActive():
        print("Refused: E-stop is Active")
        return
    
    try:
        status = lidarStatus(lidar, verbose=False)
        print("Scanning...")
        scan_data = performSingleScan(lidar, status['typical_scan_mode'])
        xs, ys = convert_to_cartesian(scan_data[0], scan_data[1])
        grid = points_to_grid(xs, ys)
        print(render_to_cli(grid))
    finally:
        print("Scan complete.")

#for activity 16
def handleWCommand():

    if isEstopActive():
        print("Refused: E-Stop is Active")
        return
    print("Sending W command...")
    sendCommand(COMMAND_BOT_FORWARD)

def handleSCommand():

    if isEstopActive():
        print("Refused: E-Stop is Active")
        return
    print("Sending S command...")
    sendCommand(COMMAND_BOT_BACKWARD)

def handleACommand():

    if isEstopActive():
        print("Refused: E-Stop is Active")
        return
    print("Sending A command...")
    sendCommand(COMMAND_BOT_LEFT)

def handleDCommand():

    if isEstopActive():
        print("Refused: E-Stop is Active")
        return
    print("Sending D command...")
    sendCommand(COMMAND_BOT_RIGHT)

def handlePLUSCommand():

    if isEstopActive():
        print("Refused: E-Stop is Active")
        return
    print("Sending + command...")
    sendCommand(COMMAND_CHANGE_MOTOR_SPEED_INCREASE)

def handleMINUSCommand():

    if isEstopActive():
        print("Refused: E-Stop is Active")
        return
    print("Sending - command...")
    sendCommand(COMMAND_CHANGE_MOTOR_SPEED_DECREASE)




# ----------------------------------------------------------------
# COMMAND-LINE INTERFACE
# ----------------------------------------------------------------

# User input -> action mapping:
#   e  send a software E-Stop command to the Arduino (pre-wired)
#   c  request color reading from the Arduino        (Activity 2 - implement yourself)
#   p  capture and display a camera frame            (Activity 3 - implement yourself)
#   l  perform a single LIDAR scan                   (Activity 4 - implement yourself)


def handleUserInput(line):
    """
    Dispatch a single line of user input.

    The 'e' case is pre-wired to send a software E-Stop command.
    TODO (Activities 2, 3 & 4): add 'c' (color), 'p' (camera) and 'l' (LIDAR).
    """
    if line == 'p':
        handleCameraCommand()
        time.sleep(0.3)
    elif line == "l":
        handleLidarCommand()
    elif line == "c":
        handleColorCommand()
    elif line == "w":
        handleWCommand()
    elif line == "s":
        handleSCommand()
    elif line == "a":
        handleACommand()
    elif line == "d":
        handleDCommand()
    elif line == "+":
        handlePLUSCommand()
    elif line == "-":
        handleMINUSCommand()
    elif line == 'e':
        print("Sending E-Stop command...")
        sendCommand(COMMAND_ESTOP, data=b'This is a debug message')
    # TODO (Activity 2): add an elif branch for 'c' (color sensor) that calls handleColorCommand().
    # TODO (Activities 3 & 4): add elif branches for 'p' (camera) and 'l' (LIDAR).
    else:
        print(f"Unknown input: '{line}'. Valid: e, c, p, l")

#continuos key acceptance
import termios
import tty

def getKey():
    """Reads a single keypress from stdin without needing the Enter key."""
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(sys.stdin.fileno())
        # Use select to check if there is a key waiting so we don't block
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = None
    finally:
        # This restores the terminal to normal mode
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    return key

def runCommandInterface():
    """
    Main command loop.

    Uses select.select() to simultaneously receive packets from the Arduino
    and read typed user input from stdin without either blocking the other.
    """

    # Tracking variables for the auto-stop
    last_move_time = 0
    is_moving = False
    MOVE_TIMEOUT = 0.15  # Seconds before robot stops automatically

    print("Sensor interface ready. Type e / c / p / l and press Enter.")
    print("Press Ctrl+C to exit.\n")

    while True:
        if _ser.in_waiting >= FRAME_SIZE:
            pkt = receiveFrame()
            if pkt:
                printPacket(pkt)
                relay.onPacketReceived(packFrame(pkt['packetType'], pkt['command'], pkt['data'], pkt['params']))

        # this is for non conitnuos acceptance
        # rlist, _, _ = select.select([sys.stdin], [], [], 0)
        # if rlist:
        #     line = sys.stdin.readline().strip().lower()
        #     if not line:
        #         time.sleep(0.05)
        #         continue
        #     handleUserInput(line)

        # --- 1. Read Keyboard (Instantly) ---
        key = getKey()

        if key:
            char = key.lower()
            if char == '\x03': break  # Handles Ctrl+C to exit
            
            handleUserInput(char)
            
            # If the user pressed a movement key, reset the timer
            if char in ['w', 'a', 's', 'd']:
                is_moving = True
                last_move_time = time.time()

        # --- 2. The Dead Man's Switch logic ---
        # If we were moving, but haven't seen a key recently, stop the robot.
        if is_moving and (time.time() - last_move_time > MOVE_TIMEOUT):
            sendCommand(COMMAND_STOP)
            is_moving = False
            print("Released - Motors Stopped.")

        relay.checkSecondTerminal(_ser)
        time.sleep(0.01)
# ----------------------------------------------------------------
# MAIN
# ----------------------------------------------------------------

if __name__ == '__main__' :
    openSerial()
    relay.start()
    try:
        lidar = lidarConnect()
        time.sleep(1)
    except:
        print("LiDAR NOT CONNECTED. 'l' WONT WORK")
        lidar = None
    

    try:
        runCommandInterface()
    except KeyboardInterrupt:
        print("\nExiting.")
    finally:
        if _camera is not None:
            cameraClose(_camera)
        if lidar is not None:
            lidarDisconnect(lidar)
        # TODO (Activities 3 & 4): close the camera and disconnect the LIDAR here if you opened them.
        relay.shutdown()
        closeSerial()
