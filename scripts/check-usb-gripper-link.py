#!/usr/bin/env python3
"""Bounded read-only USB gripper link check; never reset, activate, move or stop."""
import argparse
from dataclasses import asdict
from datetime import datetime
import json
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from real.robotiq_modbus import RobotiqModbusGripper

class ReadOnlyGripper(RobotiqModbusGripper):
    def _write(self, *args, **kwargs):
        raise PermissionError('Diagnostic allows status reads only')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_AB0MLQCE-if00-port0')
    parser.add_argument('--seconds', type=float, default=60.)
    parser.add_argument('--interval', type=float, default=.1)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 1 <= args.seconds <= 300:
        parser.error('--seconds must be in [1,300]')
    if not math.isfinite(args.interval) or not .05 <= args.interval <= .2:
        parser.error('--interval must be in [0.05,0.2]')
    directory = ROOT/'.runtime/collection'
    directory.mkdir(parents=True, exist_ok=True)
    log = directory/('usb-link-'+datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.jsonl')
    g = ReadOnlyGripper(args.port)
    report = dict(port=args.port, baudrate=115200, framing='8N1', slave_id=9,
                  interval_s=args.interval, requested_duration_s=args.seconds,
                  samples=0, successes=0, crc_errors=0, other_errors=0, not_ready=0,
                  action_register_writes=0, completed=False, log=str(log))
    start = time.monotonic()
    last_print = start
    try:
        with log.open('x') as stream:
            g.connect()
            start = time.monotonic()
            deadline, next_sample = start+args.seconds, start
            while time.monotonic() < deadline:
                sample_start = time.monotonic()
                record = dict(observed_unix=time.time())
                report['samples'] += 1
                try:
                    status = g.read_status()
                    record.update(ok=True, status=asdict(status), ready=status.ready)
                    report['successes'] += 1
                    report['not_ready'] += int(not status.ready)
                except Exception as exc:
                    record.update(ok=False, error_type=type(exc).__name__, error=str(exc))
                    report['crc_errors' if 'Checksum error' in str(exc) else 'other_errors'] += 1
                record['read_duration_s'] = time.monotonic()-sample_start
                stream.write(json.dumps(record)+'\n')
                stream.flush()
                now = time.monotonic()
                if now-last_print >= 10:
                    print(json.dumps(dict(elapsed_s=round(now-start,1), **report)), flush=True)
                    last_print = now
                next_sample = max(next_sample+args.interval, now)
                if next_sample < deadline:
                    time.sleep(max(0., next_sample-time.monotonic()))
            report['completed'] = True
    except Exception as exc:
        report['startup_or_run_error'] = f'{type(exc).__name__}: {exc}'
    finally:
        g.disconnect()
        report['duration_s'] = time.monotonic()-start
        report['transport'] = dict(g.communication_stats)
        report['passed'] = (report['completed'] and report['samples'] > 0
                            and report['crc_errors'] == report['other_errors'] == report['not_ready'] == 0
                            and report['transport']['crc_errors'] == 0)
        log.with_suffix('.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
