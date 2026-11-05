"""Live RAM gain changes, serial telemetry, fixed existing target 20 rpm.

Requires the already-authorized suspended-wheel experiment. No reset or flash.
Between trials holds the existing target. On quit/error, sets output_limit=0.
"""
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics
import struct
import sys
import time
from elftools.elf.elffile import ELFFile

root=Path(__file__).parent
sys.path.insert(0,str(root/'deps'))
sys.path.insert(0,str(root.parent/'pid_10rpm_20261028'))
import serial
from pid_probe import SWD

def emit(x):
    print(json.dumps(x,ensure_ascii=False),flush=True)

class Stream:
    def __init__(self):
        self.port=serial.Serial(port=None,baudrate=115200,timeout=.03)
        self.port.dtr=False
        self.port.rts=False
        self.port.port='COM16'
        self.port.open()
        self.port.set_buffer_size(rx_size=65536)
        self.buffer=bytearray()
        self.invalid=0
        self.skipped=0
        end=time.perf_counter()+.5
        while time.perf_counter()<end:
            self.port.read(self.port.in_waiting or 1)
        self.port.reset_input_buffer()

    def read(self):
        self.buffer.extend(self.port.read(self.port.in_waiting or 1))
        host=time.perf_counter()
        rows=[]
        while True:
            ix=self.buffer.find(b'\x00\x00\x80\x7f')
            if ix<0:
                if len(self.buffer)>65536:
                    raise RuntimeError('No JustFloat framing')
                break
            if ix<24:
                self.skipped+=ix+4
                del self.buffer[:ix+4]
                continue
            v=struct.unpack_from('<6f',self.buffer,ix-24)
            valid=(all(math.isfinite(x) for x in v) and abs(v[0])<=16384 and abs(v[1])<20000
                   and abs(v[2]-v[1]*187/3591)<.002 and abs(v[3])<=32768 and 0<=v[4]<=125)
            if valid:
                rows.append((host,*v))
                self.skipped+=ix-24
            else:
                self.invalid+=1
            del self.buffer[:ix+4]
        return rows

    def flush(self):
        self.port.reset_input_buffer()
        self.buffer.clear()

def main():
    elf_path=Path('build/Debug/shaobing-chassis.elf')
    with elf_path.open('rb') as f:
        elf=ELFFile(f)
        symbols={s.name:s for s in elf.get_section_by_name('.symtab').iter_symbols()}
        pid=symbols['_ZL9speed_pid']['st_value']
        motor=symbols['_ZL6motor1']['st_value']
        tick=symbols['uwTick']['st_value']
        checks=[]
        for name in ['_ZL16motorControlStepv','_ZN3PID6updateEfff']:
            sym=symbols[name];addr=sym['st_value']&~1
            sec=elf.get_section(sym['st_shndx']);off=addr-sec['sh_addr']
            checks.append((addr,sec.data()[off:off+sym['st_size']]))
        assert symbols['_ZL9speed_pid']['st_size']==28
    probe=SWD('ad170b69')
    stream=None
    verified=False
    try:
        from pyocd.core.target import Target
        if probe.target.get_state()!=Target.State.RUNNING:
            raise RuntimeError('Target not running; will not resume automatically')
        for addr,expected in checks:
            if probe.read(addr,len(expected))!=expected:
                raise RuntimeError('ELF does not match target')
        initial=struct.unpack('<4f',probe.read(pid,16))
        motor_id=probe.target.read8(motor)
        if motor_id!=2 or initial[3]!=3000:
            raise RuntimeError(f'Unexpected motor or output limit: {motor_id}, {initial}')
        verified=True
        stream=Stream()
        emit({'event':'ready','motor_id':motor_id,'gains':initial,'target_rpm':20,'state':'running; no parameters changed yet'})
        (root/'tuning_initial.json').write_text(json.dumps({'gains':initial,'motor_id':motor_id,
            'elf_sha256':hashlib.sha256(elf_path.read_bytes()).hexdigest(),'time':time.strftime('%Y-%m-%d %H:%M:%S')},indent=2))
        for line in sys.stdin:
            q=json.loads(line)
            if q['op']=='quit':
                break
            if q['op']!='trial':
                raise ValueError(q)
            p,i,d=[float(q[k]) for k in ['kp','ki','kd']]
            duration=float(q.get('seconds',25))
            name=q['name']
            if not (0<=p<=800 and 0<=i<=3000 and 0<=d<=.2 and 10<=duration<=60):
                raise ValueError('Outside bounded trial limits')
            if not name.replace('_','').replace('.','').replace('-','').isalnum():
                raise ValueError('Bad trial name')
            stream.flush()
            # Keep integral state for a gentle transition at the existing target.
            for offset,value in [(4,i),(8,d),(0,p)]:
                probe.f32(pid+offset,value)
            if struct.unpack('<4f',probe.read(pid,16))!=(p,i,d,3000.0):
                raise RuntimeError('Gain readback mismatch')
            start=time.perf_counter()
            last_frame=start
            rows=[]
            with (root/f'{name}.csv').open('w',newline='') as f:
                w=csv.writer(f)
                w.writerow(['frame_index','nominal_s','host_read_s','command_raw','rotor_rpm','output_rpm','current_raw','temperature_c','target_rpm'])
                while time.perf_counter()-start<duration:
                    for frame in stream.read():
                        host,cmd,rotor,rpm,current,temp,target=frame
                        row=[len(rows),len(rows)*.005,host-start,cmd,rotor,rpm,current,temp,target]
                        w.writerow(row);rows.append(row);last_frame=host
                        if abs(rpm)>60 or temp>55 or abs(target-20)>.01 or abs(cmd)>3001:
                            raise RuntimeError(f'Trial guard: {row}')
                    if time.perf_counter()-last_frame>.15:
                        raise RuntimeError('Serial feedback missing for 150 ms')
            steady=[r for r in rows if r[1]>=5]
            v=[r[5] for r in steady]
            error=[x-20 for x in v]
            result={'name':name,'kp':p,'ki':i,'kd':d,'duration_s':duration,'samples':len(rows),
                'mean_rpm':statistics.mean(v),'std_rpm':statistics.pstdev(v),
                'rmse_rpm':math.sqrt(statistics.mean(x*x for x in error)),
                'min_rpm':min(v),'max_rpm':max(v),
                'outside_3rpm_percent':100*sum(abs(x)>3 for x in error)/len(error),
                'outside_5rpm_percent':100*sum(abs(x)>5 for x in error)/len(error),
                'max_command_raw':max(abs(r[3]) for r in rows),
                'command_std_raw':statistics.pstdev(r[3] for r in steady),
                'current_std_raw':statistics.pstdev(r[6] for r in steady),
                'temperature_c':rows[-1][7],'invalid_frames_total':stream.invalid,
                'state':'continues at 20 rpm until next trial or quit'}
            with (root/'tuning_results.jsonl').open('a') as f:
                f.write(json.dumps(result)+'\n')
            emit({'event':'trial_complete',**result})
    finally:
        if verified:
            try:
                probe.f32(pid+12,0)
                time.sleep(.1)
                state={'gains_and_limit':struct.unpack('<4f',probe.read(pid,16)),
                       'rotor_rpm':struct.unpack_from('<h',probe.read(motor,12),6)[0],
                       'target_current_raw':struct.unpack_from('<h',probe.read(motor,12),2)[0]}
                (root/'tuning_final_state.json').write_text(json.dumps(state,indent=2))
                emit({'event':'zero_current_cleanup',**state})
            except Exception as e:
                emit({'event':'STOP_WRITE_FAILED','error':str(e),'action':'onsite power off needed'})
        if stream is not None:
            stream.port.close()
        probe.close()

if __name__=='__main__':
    main()
