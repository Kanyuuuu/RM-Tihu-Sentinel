"""RAM-only, bounded 10 rpm PID experiments via the existing pyOCD server.

Requires explicit human motion authorization. No reset, flash, or breakpoint.
An RSP connection initially halts the core; code identity is checked before writes.
stdin commands: {"op":"capture"|"trial", "name":..., "seconds":..., "kp":...,
                 "ki":..., "kd":..., "limit":...}, {"op":"quit"}.
The firmware must retain its own feedback timeout and zero commands to other motors.
"""
import argparse
import csv
import hashlib
import json
import math
import re
import socket
import statistics
import struct
import sys
import time
from pathlib import Path
from elftools.elf.elffile import ELFFile


class RSP:
    def __init__(self, port):
        self.sock = socket.create_connection(("127.0.0.1", port), timeout=4)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.buf = bytearray()

    def byte(self):
        if not self.buf:
            data = self.sock.recv(65536)
            if not data:
                raise ConnectionError("pyOCD disconnected")
            self.buf.extend(data)
        b = self.buf[0]
        del self.buf[0]
        return b

    def request(self, command):
        data = command.encode("ascii")
        self.sock.sendall(b"$" + data + b"#" + f"{sum(data) & 255:02x}".encode())
        while True:
            marker = self.byte()
            if marker == ord("-"):
                raise RuntimeError("RSP packet rejected")
            if marker not in (ord("$"), ord("%")):
                continue
            payload = bytearray()
            while True:
                b = self.byte()
                if b == ord("#"):
                    break
                payload.append(b)
            checksum = bytes([self.byte(), self.byte()])
            if (sum(payload) & 255) != int(checksum, 16):
                raise RuntimeError("RSP checksum mismatch")
            if marker == ord("$"):
                self.sock.sendall(b"+")
            if marker == ord("%"):
                raise RuntimeError(f"Unexpected target stop notification: {payload!r}")
            if payload.startswith(b"E") and len(payload) == 3:
                raise RuntimeError(f"RSP {command[:40]} failed: {payload!r}")
            return bytes(payload).decode("ascii")

    def read(self, address, length):
        data = bytearray()
        for offset in range(0, length, 512):
            count = min(512, length - offset)
            output = self.monitor(f"read8 0x{address + offset:x} {count}")
            part = bytearray()
            for line in output.splitlines():
                match = re.match(r"^[0-9a-fA-F]{8}:\s+([^|]+)", line)
                if match:
                    part.extend(bytes.fromhex(match.group(1)))
            if len(part) != count:
                raise RuntimeError("Short target memory read")
            data.extend(part)
        return bytes(data)

    def write(self, address, data):
        if len(data) != 4 or address % 4 or not 0x20000000 <= address < 0x20020000:
            raise ValueError("Only aligned SRAM word writes are permitted")
        word = struct.unpack("<I", data)[0]
        result = self.monitor(f"write32 0x{address:x} 0x{word:08x}").strip()
        if result != "OK":
            raise RuntimeError(f"Memory write not acknowledged: {result}")

    def monitor(self, command):
        output = bytes.fromhex(self.request("qRcmd," + command.encode().hex())).decode()
        if "Error:" in output or "failed:" in output or "Unexpected error:" in output:
            raise RuntimeError(output)
        return output

    def f32(self, address, value):
        if not math.isfinite(value):
            raise ValueError("Non-finite parameter")
        self.write(address, struct.pack("<f", value))


def emit(obj):
    print(json.dumps(obj, ensure_ascii=False, allow_nan=False), flush=True)


class SWD:
    """Direct attach preserves execution; bypasses stale IDE GDB sessions."""
    def __init__(self, uid):
        from pyocd.core.helpers import ConnectHelper
        self.session = ConnectHelper.session_with_chosen_probe(
            unique_id=uid, target_override='stm32f407ig', blocking=False,
            options={'connect_mode':'attach', 'frequency':1000000,
                     'resume_on_disconnect':False, 'auto_unlock':False})
        if self.session is None:
            raise RuntimeError('Probe not found')
        self.session.open()
        self.target = self.session.target
        self.sock = self

    def read(self, address, length):
        return bytes(self.target.read_memory_block8(address,length))

    def write(self, address, data):
        if len(data) != 4 or address % 4 or not 0x20000000 <= address < 0x20020000:
            raise ValueError('Only SRAM word writes permitted')
        self.target.write32(address,struct.unpack('<I',data)[0])
        self.target.flush()

    f32 = RSP.f32

    def monitor(self, command):
        if command == 'go':
            self.target.resume()
            return 'OK'
        raise ValueError(command)

    def request(self, command):
        if command != 'D':
            raise ValueError(command)
        return 'OK'

    def close(self):
        self.session.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--elf", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--port", type=int, default=50000)
    ap.add_argument("--direct-probe")
    ap.add_argument("--motion-authorized", action="store_true", required=True)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    with args.elf.open("rb") as stream:
        elf = ELFFile(stream)
        syms = {s.name: s for s in elf.get_section_by_name(".symtab").iter_symbols()}
        sections = list(elf.iter_sections())
        pid = syms["_ZL9speed_pid"]["st_value"]
        motor = syms["_ZL6motor1"]["st_value"]
        cmd = syms["_ZL17current_cmd_debug"]["st_value"]
        tick = syms["uwTick"]["st_value"]
        feedback_tick = syms["_ZZL16motorControlStepvE16last_feedback_ms"]["st_value"]
        assert syms["_ZL9speed_pid"]["st_size"] == 28
        assert syms["_ZL6motor1"]["st_size"] == 12
        checks = []
        vector = elf.get_section_by_name(".isr_vector")
        checks.append((vector["sh_addr"], vector.data()[:256]))
        for name in ("_ZL16motorControlStepv", "_ZN3PID6updateEfff", "StartPidTask"):
            sym = syms[name]
            addr, size = sym["st_value"] & ~1, sym["st_size"]
            sec = next(s for s in sections if s["sh_addr"] <= addr < s["sh_addr"] + s["sh_size"])
            offset = addr - sec["sh_addr"]
            checks.append((addr, sec.data()[offset:offset + size]))
    rsp = SWD(args.direct_probe) if args.direct_probe else RSP(args.port)
    verified = False
    resumed = False
    try:
        for addr, expected in checks:
            actual = rsp.read(addr, len(expected))
            if actual != expected:
                raise RuntimeError(f"Firmware mismatch at 0x{addr:08x}; no RAM writes allowed")
        verified = True
        gains = struct.unpack("<4f", rsp.read(pid, 16))
        emit({"event": "verified", "elf_sha256": hashlib.sha256(args.elf.read_bytes()).hexdigest(),
              "pid_address": hex(pid), "original_gains": gains})
        if not (args.out / "original.json").exists():
            (args.out / "original.json").write_text(json.dumps({"gains": gains, "pid_address": hex(pid),
                "elf": str(args.elf), "time": time.strftime("%Y-%m-%d %H:%M:%S")}, indent=2))
        # Disable startup current before resuming, then explicitly start each trial.
        rsp.f32(pid + 12, 0.0)
        rsp.monitor("go")
        resumed = True
        time.sleep(0.15)
        first_tick = struct.unpack("<I", rsp.read(tick, 4))[0]
        time.sleep(0.05)
        if struct.unpack("<I", rsp.read(tick, 4))[0] == first_tick:
            raise RuntimeError("MCU tick is not advancing")
        emit({"event": "ready", "state": "zero current, core running"})
        base, end = min(pid, cmd, motor, feedback_tick), max(pid + 28, cmd + 2, motor + 12, feedback_tick + 4)

        def sample(start):
            raw = rsp.read(base, end - base)
            now = struct.unpack("<I", rsp.read(tick, 4))[0]
            rotor = struct.unpack_from("<h", raw, motor + 6 - base)[0]
            return {"host_s": time.perf_counter() - start, "tick_ms": now,
                    "rpm": rotor * 187.0 / 3591.0, "rotor_rpm": rotor,
                    "command_raw": struct.unpack_from("<h", raw, cmd - base)[0],
                    "current_raw": struct.unpack_from("<h", raw, motor + 8 - base)[0],
                    "angle_raw": struct.unpack_from("<H", raw, motor + 4 - base)[0],
                    "temperature_c": raw[motor + 10 - base],
                    "feedback_age_ms": (now - struct.unpack_from("<I", raw, feedback_tick - base)[0]) & 0xffffffff,
                    "integral_raw": struct.unpack_from("<f", raw, pid + 16 - base)[0]}

        for line in sys.stdin:
            q = json.loads(line)
            if q["op"] == "quit":
                break
            if q["op"] not in ("trial", "capture"):
                raise ValueError("Unknown operation")
            p, i, d = [float(q.get(k, v)) for k, v in zip(("kp", "ki", "kd"), gains[:3])]
            limit = float(q.get("limit", 3000))
            duration = float(q.get("seconds", 20))
            if not (0 <= p <= 1200 and 0 <= i <= 2000 and 0 <= d <= 2 and 0 < limit <= 3000 and 1 <= duration <= 60):
                raise ValueError("Experiment outside approved bounds")
            rsp.f32(pid + 12, 0)
            time.sleep(2)
            for offset, value in zip((0, 4, 8), (p, i, d)):
                rsp.f32(pid + offset, value)
            name = str(q.get("name", f"p{p}_i{i}_d{d}"))
            if not name.replace("_", "").replace("-", "").replace(".", "").isalnum():
                raise ValueError("Invalid trial name")
            rows = []
            start = time.perf_counter()
            rsp.f32(pid + 12, limit)
            try:
                with (args.out / f"{name}.csv").open("w", newline="") as f:
                    writer = None
                    deadline = start
                    while time.perf_counter() - start < duration:
                        row = sample(start)
                        rows.append(row)
                        if writer is None:
                            writer = csv.DictWriter(f, fieldnames=list(row))
                            writer.writeheader()
                        writer.writerow(row)
                        if abs(row["rpm"]) > 60 or row["temperature_c"] > 55 or row["feedback_age_ms"] > 50:
                            raise RuntimeError(f"Experiment stopped by guard: {row}")
                        deadline += .01
                        if deadline < time.perf_counter():
                            deadline = time.perf_counter()
                        time.sleep(max(0, deadline - time.perf_counter()))
            finally:
                rsp.f32(pid + 12, 0)
            steady = [r for r in rows if r["host_s"] >= max(3, duration / 2)]
            if not steady:
                steady = rows
            speeds = [r["rpm"] for r in steady]
            errors = [s - 10 for s in speeds]
            result = {"name": name, "kp": p, "ki": i, "kd": d, "limit": limit,
                      "samples": len(rows), "sample_hz": len(rows) / duration,
                      "mean_rpm": statistics.mean(speeds), "std_rpm": statistics.pstdev(speeds),
                      "rmse_rpm": math.sqrt(statistics.mean(e*e for e in errors)),
                      "min_rpm": min(speeds), "max_rpm": max(speeds),
                      "max_command_raw": max(abs(r["command_raw"]) for r in rows),
                      "final_temperature_c": rows[-1]["temperature_c"],
                      "current_std_raw": statistics.pstdev(r["current_raw"] for r in steady),
                      "command_std_raw": statistics.pstdev(r["command_raw"] for r in steady)}
            with (args.out / "results.jsonl").open("a") as f:
                f.write(json.dumps(result) + "\n")
            emit({"event": "trial_complete", **result})
        rsp.f32(pid + 12, 0)
        time.sleep(.1)
        emit({"event": "stopped", "snapshot": sample(time.perf_counter())})
    finally:
        if verified:
            try:
                rsp.f32(pid + 12, 0)
                emit({"event": "cleanup", "output_limit": 0, "core_resumed": resumed})
            except Exception as exc:
                emit({"event": "cleanup_failed", "error": str(exc), "action": "manual power off required"})
        try:
            rsp.request("D")
        finally:
            rsp.sock.close()


if __name__ == "__main__":
    main()
