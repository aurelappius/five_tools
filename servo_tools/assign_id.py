#!/usr/bin/env python
"""
Assign a new ID to a daisy-chained FTServo (HLS/STS/SMS).

Usage:
    pipenv run python assign_id.py <new_id>

Connect ONLY ONE servo to the bus before running.
The script uses the broadcast ID so it works regardless of the current ID.
"""

import sys
import os

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "FTServo_Python"))

from scservo_sdk import PortHandler, hls, COMM_SUCCESS, BROADCAST_ID

SERIAL_PORT = "/dev/cu.usbmodem5B140288021"
BAUD_RATE   = 1_000_000

HLS_ID   = 5
HLS_LOCK = 55


def main():
    if len(sys.argv) < 2:
        print("Usage: python assign_id.py <new_id>")
        sys.exit(1)

    try:
        new_id = int(sys.argv[1])
    except ValueError:
        print(f"Error: '{sys.argv[1]}' is not a valid integer ID")
        sys.exit(1)

    if not (1 <= new_id <= 252):
        print(f"Error: ID must be between 1 and 252 (got {new_id})")
        sys.exit(1)

    answer = input(f"Assign ID {new_id} to the connected servo? [y/N] ").strip().lower()
    if answer != "y":
        print("Aborted.")
        sys.exit(0)

    port    = PortHandler(SERIAL_PORT)
    handler = hls(port)

    if not port.openPort():
        print(f"Error: cannot open {SERIAL_PORT}")
        sys.exit(1)

    if not port.setBaudRate(BAUD_RATE):
        print(f"Error: cannot set baud rate {BAUD_RATE}")
        port.closePort()
        sys.exit(1)

    print(f"Port open at {BAUD_RATE} baud")
    print(f"Assigning ID {new_id} via broadcast...")

    # Unlock EPROM (broadcast so we don't need to know the current ID)
    result, error = handler.write1ByteTxRx(BROADCAST_ID, HLS_LOCK, 0)
    if result != COMM_SUCCESS:
        print(f"Warning: EPROM unlock returned comm error: {handler.getTxRxResult(result)}")

    # Write new ID
    result, error = handler.write1ByteTxRx(BROADCAST_ID, HLS_ID, new_id)
    if result != COMM_SUCCESS:
        print(f"Error: ID write failed: {handler.getTxRxResult(result)}")
        port.closePort()
        sys.exit(1)
    elif error:
        print(f"Error: servo error during ID write: {handler.getRxPacketError(error)}")
        port.closePort()
        sys.exit(1)

    # Lock EPROM using the new ID
    handler.write1ByteTxRx(new_id, HLS_LOCK, 1)

    # Verify by pinging the new ID
    model, result, error = handler.read1ByteTxRx(new_id, 3)
    if result == COMM_SUCCESS:
        print(f"Success: servo now responds at ID {new_id}")
    else:
        print(f"Warning: ID written but servo did not respond to ping at ID {new_id}")
        print("Try power-cycling the servo.")

    port.closePort()


if __name__ == "__main__":
    main()
