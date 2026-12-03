#!/usr/bin/env python3
"""Stress test for LED_FEB Modbus: interleave traffic to other slave IDs
with requests to the LED_FEB and count how often the LED_FEB fails to answer.

Reproduces the "board sometimes does not respond when there is traffic to
other slaves" problem. Run before and after a firmware change and compare.

Examples:
  # direct RS-485 adapter
  python3 modbus_stress.py --serial /dev/ttyUSB0 --id 20 --n 500
  # through the Modbus TCP gateway (as x_feb.py does)
  python3 modbus_stress.py --tcp localhost:502 --id 20 --n 500

Each cycle:
  1. a burst of --burst FC3 reads of --other-count registers to each ID in
     --others (IDs that do not exist simply time out; that's expected),
  2. one FC4 read of 30001..30008 from the LED_FEB, which MUST answer.
At the end it prints the LED_FEB failure count and its own error registers
30007 (MB_SLAVE_ERR) and 30008 (MB_GLOBAL_ERR).
"""
import argparse
import inspect
import time

from pymodbus.client import ModbusSerialClient, ModbusTcpClient
from pymodbus import ModbusException

INPR_BASE = 30001
N_INPR = 8


def make_client(args):
    if args.serial:
        return ModbusSerialClient(args.serial, baudrate=115200, bytesize=8,
                                  parity="N", stopbits=1,
                                  timeout=args.timeout, retries=0)
    host, _, port = args.tcp.partition(":")
    return ModbusTcpClient(host, port=int(port or 502),
                           timeout=args.timeout, retries=0)


def id_kw(client):
    """pymodbus renamed slave= to device_id= in 3.10"""
    params = inspect.signature(client.read_input_registers).parameters
    return "device_id" if "device_id" in params else "slave"


def call(fn, kw, unit, *a, **k):
    """Returns the response or None on timeout / exception."""
    try:
        rr = fn(*a, **{kw: unit}, **k)
    except ModbusException:
        return None
    if rr is None or rr.isError():
        return None
    return rr


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--serial", help="serial port, e.g. /dev/ttyUSB0")
    g.add_argument("--tcp", help="gateway host[:port]")
    p.add_argument("--id", type=int, default=20, help="LED_FEB slave id (default 20)")
    p.add_argument("--others", type=lambda s: [int(x) for x in s.split(",")],
                   default=[21, 99], help="other slave ids, comma separated (default 21,99)")
    p.add_argument("--other-count", type=int, default=32,
                   help="registers per FC3 read to other ids (default 32, >16 hit the old buffer)")
    p.add_argument("--burst", type=int, default=3, help="requests per other id per cycle")
    p.add_argument("--n", type=int, default=200, help="cycles")
    p.add_argument("--timeout", type=float, default=0.2, help="per-request timeout [s]")
    p.add_argument("--gap", type=float, default=0.0,
                   help="pause between requests [s]; 0 = back-to-back (worst case)")
    p.add_argument("--reset-errors", action="store_true",
                   help="write coil 5 (RESET_ERROR_COUNT) before starting")
    args = p.parse_args()

    client = make_client(args)
    if not client.connect():
        raise SystemExit("cannot connect")
    kw = id_kw(client)

    rr = call(client.read_input_registers, kw, args.id, INPR_BASE, count=N_INPR)
    if rr is None:
        raise SystemExit(f"LED_FEB id {args.id} does not answer even without load")
    print(f"LED_FEB id {args.id} FW 0x{rr.registers[0]:04x}, "
          f"MB_SLAVE_ERR={rr.registers[6]} MB_GLOBAL_ERR={rr.registers[7]}")
    if args.reset_errors:
        call(client.write_coil, kw, args.id, 5, True)

    fails = 0
    consecutive = max_consecutive = 0
    other_answers = 0
    t0 = time.time()
    for cycle in range(args.n):
        for other in args.others:
            for _ in range(args.burst):
                if call(client.read_holding_registers, kw, other,
                        40001, count=args.other_count) is not None:
                    other_answers += 1
                if args.gap:
                    time.sleep(args.gap)
        rr = call(client.read_input_registers, kw, args.id, INPR_BASE, count=N_INPR)
        if rr is None:
            fails += 1
            consecutive += 1
            max_consecutive = max(max_consecutive, consecutive)
        else:
            consecutive = 0
        if args.gap:
            time.sleep(args.gap)
        if (cycle + 1) % 50 == 0:
            print(f"  cycle {cycle + 1}/{args.n}: LED_FEB failures so far {fails}")

    dt = time.time() - t0
    print(f"\n{args.n} cycles in {dt:.1f} s")
    print(f"LED_FEB failures: {fails}/{args.n} ({100.0 * fails / args.n:.1f} %), "
          f"longest run of consecutive failures: {max_consecutive}")
    print(f"answers from other ids: {other_answers}")
    if max_consecutive >= 5:
        print("NOTE: long runs of failures = UART stuck after overrun (no ErrorCallback)")

    # give the bus a moment, then read the error registers
    time.sleep(0.1)
    rr = call(client.read_input_registers, kw, args.id, INPR_BASE, count=N_INPR)
    if rr is None:
        print("LED_FEB does not answer at the end of the test (stuck?)")
    else:
        print(f"MB_SLAVE_ERR (30007) = {rr.registers[6]}, "
              f"MB_GLOBAL_ERR (30008) = {rr.registers[7]}")
    client.close()


if __name__ == "__main__":
    main()
