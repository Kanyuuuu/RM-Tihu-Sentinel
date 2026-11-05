"""Read-only VOFA JustFloat capture. Does not transmit serial data or touch SWD."""
import argparse
import csv
from datetime import datetime, timezone, timedelta
import json
import math
from pathlib import Path
import struct
import sys
import time

ROOT = Path(__file__).parent
sys.path.insert(0, str(ROOT / 'deps'))
import serial

ap = argparse.ArgumentParser()
ap.add_argument('--port', default='COM16')
ap.add_argument('--seconds', type=float, default=60)
ap.add_argument('--name', default='motor2_20rpm')
args = ap.parse_args()
ser = serial.Serial(port=None, baudrate=115200, timeout=.025)
ser.dtr = False
ser.rts = False
ser.port = args.port
ser.open()
ser.set_buffer_size(rx_size=65536)
tail = b'\x00\x00\x80\x7f'
count = skipped = invalid = 0
buffer = bytearray()
fields = ['frame_index','nominal_s','host_read_s','command_raw','rotor_rpm','output_rpm','current_raw','temperature_c','target_rpm']
started_at = datetime.now(timezone(timedelta(hours=8))).isoformat()
try:
    # Allow the USB-UART baud setting to settle, then remove stale buffered bytes.
    until = time.perf_counter() + .5
    while time.perf_counter() < until:
        ser.read(ser.in_waiting or 1)
    ser.reset_input_buffer()
    start = time.perf_counter()
    with (ROOT / f'{args.name}.csv').open('w',newline='') as cf, (ROOT / f'{args.name}.bin').open('wb') as bf:
        writer = csv.writer(cf)
        writer.writerow(fields)
        while time.perf_counter() - start < args.seconds:
            chunk = ser.read(ser.in_waiting or 1)
            host_time = time.perf_counter() - start
            if not chunk:
                continue
            bf.write(chunk)
            buffer.extend(chunk)
            while True:
                marker = buffer.find(tail)
                if marker < 0:
                    if len(buffer) > 65536:
                        raise RuntimeError('No JustFloat frame delimiter')
                    break
                if marker < 24:
                    skipped += marker + 4
                    del buffer[:marker + 4]
                    continue
                values = struct.unpack_from('<6f',buffer,marker-24)
                valid = (all(math.isfinite(v) for v in values)
                         and abs(values[0]) <= 16384 and abs(values[1]) <= 20000
                         and abs(values[2] - values[1] * 187 / 3591) < .002
                         and abs(values[3]) <= 32768 and 0 <= values[4] <= 125
                         and abs(values[5]) < 2000)
                if valid:
                    writer.writerow([count,count*.005,host_time,*values])
                    count += 1
                    skipped += marker - 24
                else:
                    invalid += 1
                del buffer[:marker + 4]
    elapsed = time.perf_counter() - start
finally:
    ser.close()
meta = {'port':args.port,'baud':115200,'channels':6,'bytes_per_frame':28,
        'perf_start':start,
        'start_shanghai':started_at,'duration_s':elapsed,'valid_frames':count,
        'observed_hz':count/elapsed,'nominal_period_s':.005,
        'skipped_bytes':skipped,'invalid_frames':invalid,'trailing_bytes':len(buffer),
        'method':'Serial receive only. DTR/RTS false. No SWD connection, target writes, or serial writes.'}
(ROOT/f'{args.name}_meta.json').write_text(json.dumps(meta,indent=2),encoding='utf-8')
print(json.dumps(meta),flush=True)
