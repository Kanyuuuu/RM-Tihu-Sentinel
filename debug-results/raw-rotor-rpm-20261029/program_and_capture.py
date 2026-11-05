"""Authorized raw-RPM unit migration: zero current, flash, bounded run, stop."""
import csv
import hashlib
import json
import math
from pathlib import Path
import struct
import sys
import time
from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
from pyocd.core.target import Target
from pyocd.flash.file_programmer import FileProgrammer

root=Path(__file__).parent
sys.path.insert(0,str(root.parents[1]/'build/serial_diag_20261029/deps'))
import serial

def emit(x):
    print(json.dumps(x,ensure_ascii=False),flush=True)

def elf_info(path):
    with path.open('rb') as f:
        elf=ELFFile(f)
        syms={s.name:s for s in elf.get_section_by_name('.symtab').iter_symbols()}
        checks=[]
        for name in ['_ZL16motorControlStepv','_ZN3PID6updateEfff']:
            sym=syms[name];addr=sym['st_value']&~1
            sec=elf.get_section(sym['st_shndx']);off=addr-sec['sh_addr']
            checks.append((addr,sec.data()[off:off+sym['st_size']]))
        return {'pid':syms['_ZL9speed_pid']['st_value'],
                'motor':syms['_ZL6motor1']['st_value'],
                'command':syms['_ZL17current_cmd_debug']['st_value'],
                'main':syms['main']['st_value']&~1,'checks':checks}

class Stream:
    def __init__(self):
        self.port=serial.Serial(port=None,baudrate=115200,timeout=.025)
        self.port.dtr=False;self.port.rts=False;self.port.port='COM16'
        self.port.open();self.port.set_buffer_size(rx_size=65536)
        self.buf=bytearray();self.invalid=0
        start=time.perf_counter()
        while time.perf_counter()-start<.5:
            self.port.read(self.port.in_waiting or 1)
        self.port.reset_input_buffer()

    def read(self):
        self.buf.extend(self.port.read(self.port.in_waiting or 1))
        host=time.perf_counter();out=[]
        while True:
            ix=self.buf.find(b'\x00\x00\x80\x7f')
            if ix<0:
                if len(self.buf)>65536:raise RuntimeError('No frame delimiter')
                return out
            if ix>=24:
                v=struct.unpack_from('<6f',self.buf,ix-24)
                if all(math.isfinite(x) for x in v) and abs(v[2]-v[1]*187/3591)<.002:
                    out.append((host,*v))
                else:self.invalid+=1
            del self.buf[:ix+4]

def main():
    old_path=root/'before.elf'
    new_path=Path('build/Debug/shaobing-chassis.elf')
    old,new=elf_info(old_path),elf_info(new_path)
    session=ConnectHelper.session_with_chosen_probe(unique_id='ad170b69',target_override='stm32f407ig',blocking=False,
        options={'connect_mode':'attach','frequency':1000000,'resume_on_disconnect':False,'auto_unlock':False,
                 'hide_programming_progress':True})
    if session is None:raise RuntimeError('Probe unavailable')
    target=None;stream=None;new_ready=False;old_stopped=False;rows=[];stop_rows=[]
    try:
        session.open();target=session.target
        initial_state=target.get_state()
        if initial_state not in (Target.State.RUNNING,Target.State.HALTED,Target.State.LOCKUP):
            raise RuntimeError(f'Target state not suitable for programming: {initial_state}')
        for addr,expected in old['checks']:
            if bytes(target.read_memory_block8(addr,len(expected)))!=expected:
                raise RuntimeError('Running firmware does not match backed-up ELF')
        initial=struct.unpack('<4f',bytes(target.read_memory_block8(old['pid'],16)))
        if target.read8(old['motor'])!=2:
            raise RuntimeError('Unexpected motor ID')
        emit({'event':'old_verified','gains':initial,'motor_id':2,'state':str(initial_state)})
        target.write32(old['pid']+12,0);target.flush()
        if initial_state==Target.State.RUNNING:time.sleep(.15)
        old_stopped=True
        target.reset_and_halt(Target.ResetType.SYSRESETREQ)
        target.write_core_register('primask',1)
        FileProgrammer(session,chip_erase='sector',smart_flash=True,trust_crc=False,keep_unwritten=True).program(str(new_path))
        for addr,expected in new['checks']:
            if bytes(target.read_memory_block8(addr,len(expected)))!=expected:
                raise RuntimeError('New flash readback mismatch')
        target.reset_and_halt(Target.ResetType.SYSRESETREQ)
        if not target.set_breakpoint(new['main'],Target.BreakpointType.HW):
            raise RuntimeError('Could not set main breakpoint')
        target.resume()
        deadline=time.perf_counter()+3
        while time.perf_counter()<deadline and target.get_state()!=Target.State.HALTED:
            time.sleep(.005)
        if target.get_state()!=Target.State.HALTED:
            target.halt();raise RuntimeError('Did not reach main in time')
        pc=target.read_core_register('pc')&~1
        if pc!=new['main']:
            raise RuntimeError(f'Halted unexpectedly at {pc:08x}')
        gains=struct.unpack('<4f',bytes(target.read_memory_block8(new['pid'],16)))
        if not (abs(gains[0]-250/(3591/187))<.001 and abs(gains[1]-1600/(3591/187))<.001):
            raise RuntimeError(f'Unexpected initialized gains: {gains}')
        target.write32(new['pid']+12,0);target.flush();new_ready=True
        target.remove_breakpoint(new['main']);target.resume()
        time.sleep(.2)
        emit({'event':'new_booted_zero_current','gains':gains,'core_state':str(target.get_state())})
        stream=Stream()
        valid=0;deadline=time.perf_counter()+2
        while time.perf_counter()<deadline and valid<20:
            for row in stream.read():
                if abs(row[-1]-384.06418)<.01 and abs(row[1])<1:valid+=1
        if valid<20:raise RuntimeError('No zero-current telemetry with raw-RPM target')
        target.write32(new['pid']+12,struct.unpack('<I',struct.pack('<f',3000))[0]);target.flush()
        start=time.perf_counter();last_frame=start
        fields=['frame_index','nominal_s','host_read_s','command_raw','rotor_rpm','output_rpm','current_raw','temperature_c','target_rotor_rpm']
        emit({'event':'run_started','target_rotor_rpm':384.06418,'seconds':40,'limit':3000})
        with (root/'raw_units_384rpm.csv').open('w',newline='') as f:
            w=csv.writer(f);w.writerow(fields)
            while time.perf_counter()-start<40:
                for host,cmd,rotor,out_rpm,current,temp,goal in stream.read():
                    row=[len(rows),len(rows)*.005,host-start,cmd,rotor,out_rpm,current,temp,goal]
                    w.writerow(row);rows.append(row);last_frame=host
                    if abs(out_rpm)>60 or temp>55 or abs(goal-384.06418)>.01 or abs(cmd)>3001:
                        raise RuntimeError(f'Run guard: {row}')
                if time.perf_counter()-last_frame>.15:raise RuntimeError('Serial feedback missing')
        emit({'event':'capture_complete','samples':len(rows),'invalid_frames':stream.invalid})
    finally:
        if target is not None and new_ready:
            try:
                target.write32(new['pid']+12,0);target.flush()
                if stream is not None:
                    begin=time.perf_counter()
                    with (root/'stop.csv').open('w',newline='') as f:
                        w=csv.writer(f);w.writerow(['host_s','command_raw','rotor_rpm','output_rpm','current_raw','temperature_c','target_rotor_rpm'])
                        while time.perf_counter()-begin<3:
                            for row in stream.read():
                                saved=[row[0]-begin,*row[1:]];w.writerow(saved);stop_rows.append(saved)
                final={'gains_and_limit':struct.unpack('<4f',bytes(target.read_memory_block8(new['pid'],16))),
                       'command_raw':struct.unpack('<h',bytes(target.read_memory_block8(new['command'],2)))[0],
                       'rotor_rpm':struct.unpack_from('<h',bytes(target.read_memory_block8(new['motor'],12)),6)[0],
                       'core_state':str(target.get_state()),'samples':len(rows),
                       'elf_sha256':hashlib.sha256(new_path.read_bytes()).hexdigest()}
                (root/'final_state.json').write_text(json.dumps(final,indent=2))
                emit({'event':'stopped',**final})
            except Exception as exc:
                emit({'event':'stop_failed','error':str(exc),'action':'onsite power off required'})
        elif old_stopped:
            emit({'event':'not_started','message':'Old command was set to zero before programming; new motion not released'})
        if stream is not None:stream.port.close()
        session.close()

if __name__=='__main__':main()
