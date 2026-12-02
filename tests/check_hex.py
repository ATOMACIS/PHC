"""Reject a firmware HEX that writes either persistent parameter page."""
from pathlib import Path
import sys

path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[1] / "Objects/Project.hex"
base = 0
addresses = []
eof = False
for line_number, line in enumerate(path.read_text(encoding="ascii").splitlines(), 1):
    if not line:
        continue
    if not line.startswith(":") or eof:
        raise SystemExit(f"Invalid HEX structure at line {line_number}")
    record = bytes.fromhex(line[1:])
    if len(record) != record[0] + 5 or sum(record) & 0xff:
        raise SystemExit(f"Invalid HEX length/checksum at line {line_number}")
    count, offset, kind = record[0], int.from_bytes(record[1:3], "big"), record[3]
    if kind == 0:
        for address in range(base + offset, base + offset + count):
            if not 0x08000000 <= address < 0x0800F800:
                raise SystemExit(f"Unsafe firmware address 0x{address:08X}: parameter pages must be preserved")
            addresses.append(address)
    elif kind == 1:
        eof = True
    elif kind == 2:
        base = int.from_bytes(record[4:6], "big") << 4
    elif kind == 4:
        base = int.from_bytes(record[4:6], "big") << 16
    elif kind not in (3, 5):
        raise SystemExit(f"Unsupported HEX record type {kind}")
if not addresses or not eof:
    raise SystemExit("HEX contains no firmware bytes or no end-of-file record")
print(f"PASS: firmware range 0x{min(addresses):08X}-0x{max(addresses):08X}; {len(addresses)} data bytes")
print("No writes at/above 0x0800F800; tune/calibration pages are excluded.")
