"""Running-target, read-only encoder capture through pyOCD attach."""
import csv
import hashlib
import json
from pathlib import Path
import struct
import time
from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
from pyocd.core.target import Target

root = Path(__file__).parent
elf_path = Path('build/Debug/shaobing-chassis.elf')
with elf_path.open('rb') as stream:
    elf = ELFFile(stream)
    syms = {s.name:s for s in elf.get_section_by_name('.symtab').iter_symbols()}
    checks = []
    vector = elf.get_section_by_name('.isr_vector')
    checks.append((vector['sh_addr'],vector.data()[:256]))
    for name in ['_ZL16motorControlStepv','_ZN3PID6updateEfff']:
        sym = syms[name]
        addr,size = sym['st_value']&~1,sym['st_size']
        section = elf.get_section(sym['st_shndx'])
        offset = addr-section['sh_addr']
        checks.append((addr,section.data()[offset:offset+size]))
    pid = syms['_ZL9speed_pid']['st_value']
    motor = syms['_ZL6motor1']['st_value']
    cmd = syms['_ZL17current_cmd_debug']['st_value']
    feedback_tick = syms['_ZZL16motorControlStepvE16last_feedback_ms']['st_value']
    tick = syms['uwTick']['st_value']
    assert syms['_ZL9speed_pid']['st_size']==28 and syms['_ZL6motor1']['st_size']==12
session = ConnectHelper.session_with_chosen_probe(unique_id='ad170b69',target_override='stm32f407ig',blocking=False,
    options={'connect_mode':'attach','frequency':1000000,'resume_on_disconnect':False,'auto_unlock':False})
if session is None:
    raise RuntimeError('Probe unavailable')
rows=[]
try:
    session.open()
    target=session.target
    before=target.get_state()
    if before != Target.State.RUNNING:
        raise RuntimeError(f'Target is {before}; no resume or reset will be issued')
    for addr,expected in checks:
        if bytes(target.read_memory_block8(addr,len(expected))) != expected:
            raise RuntimeError(f'ELF mismatch at {addr:08x}')
    initial_gains=struct.unpack('<4f',bytes(target.read_memory_block8(pid,16)))
    initial_id=target.read8(motor)
    print(json.dumps({'event':'verified_running','gains':initial_gains,'motor_id':initial_id}),flush=True)
    start=time.perf_counter()
    deadline=start
    base,end=min(pid,motor,cmd,feedback_tick),max(pid+28,motor+12,cmd+2,feedback_tick+4)
    with (root/'motor2_swd.csv').open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['host_abs_s','host_s','read_duration_s','tick_ms','angle_raw','rotor_rpm','command_raw','current_raw','temperature_c','feedback_age_ms','integral_raw'])
        while time.perf_counter()-start<40:
            a=time.perf_counter()
            data=bytes(target.read_memory_block8(base,end-base))
            now=target.read32(tick)
            b=time.perf_counter()
            row=[(a+b)/2,(a+b)/2-start,b-a,now,
                struct.unpack_from('<H',data,motor+4-base)[0],
                struct.unpack_from('<h',data,motor+6-base)[0],
                struct.unpack_from('<h',data,cmd-base)[0],
                struct.unpack_from('<h',data,motor+8-base)[0],data[motor+10-base],
                (now-struct.unpack_from('<I',data,feedback_tick-base)[0])&0xffffffff,
                struct.unpack_from('<f',data,pid+16-base)[0]]
            writer.writerow(row)
            rows.append(row)
            deadline+=.01
            deadline=max(deadline,time.perf_counter())
            time.sleep(max(0,deadline-time.perf_counter()))
    after=target.get_state()
    final_gains=struct.unpack('<4f',bytes(target.read_memory_block8(pid,16)))
    meta={'samples':len(rows),'perf_start':start,'initial_state':str(before),'final_state':str(after),
          'initial_gains':initial_gains,'final_gains':final_gains,'motor_id':initial_id,
          'elf_sha256':hashlib.sha256(elf_path.read_bytes()).hexdigest(),
          'method':'connect_mode attach. No halt, resume, reset, flash, RAM parameter write, or serial write.'}
    (root/'motor2_swd_meta.json').write_text(json.dumps(meta,indent=2))
    print(json.dumps(meta),flush=True)
finally:
    session.close()
