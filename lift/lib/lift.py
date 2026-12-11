"""Lift controller library: Modbus RTU + driver register API + height wrapper."""
import struct,time
from enum import IntEnum
from dataclasses import dataclass
import serial

def crc16(d):
    c=0xffff
    for b in d:
        c^=b
        for _ in range(8): c=(c>>1)^0xa001 if c&1 else c>>1
    return c

def pack_i32(v):
    v&=0xffffffff; return struct.pack('>HH',v&0xffff,v>>16)
def unpack_i32(r):
    v=r[0]|r[1]<<16; return v-0x100000000 if v&0x80000000 else v
class ModbusError(Exception): pass
class ModbusRTU:
    """Minimal Modbus RTU master. 32-bit values use low register first."""
    def __init__(self,port='/dev/ttyUSB0',baudrate=115200,slave_id=1,timeout=.2): self.port,self.baudrate,self.slave_id,self.timeout,self.s=port,baudrate,slave_id,timeout,None
    def open(self):
        if self.s is None or not self.s.is_open: self.s=serial.Serial(self.port,self.baudrate,8,serial.PARITY_NONE,1,timeout=self.timeout,write_timeout=self.timeout)
    def close(self):
        if self.s: self.s.close()
    def __enter__(self): self.open(); return self
    def __exit__(self,*a): self.close()
    def _x(self,pdu,fn,n=None):
        self.open(); f=bytes([self.slave_id])+pdu; c=crc16(f); f+=bytes([c&255,c>>8]); self.s.reset_input_buffer(); self.s.write(f); self.s.flush(); h=self.s.read(2)
        if len(h)!=2: raise ModbusError('response timeout')
        if h[0]!=self.slave_id: raise ModbusError('slave id mismatch')
        if h[1]&128: raise ModbusError('device exception '+self.s.read(1).hex())
        if h[1]!=fn: raise ModbusError('function mismatch')
        if fn==3: b=self.s.read(1); r=h+b+self.s.read(b[0]+2)
        else: r=h+self.s.read(6)
        if len(r)<4 or crc16(r[:-2])!=(r[-2]|r[-1]<<8): raise ModbusError('crc error')
        if fn==3 and n is not None and r[2]!=n: raise ModbusError('byte count mismatch')
        return r
    def read(self,a,n=1):
        r=self._x(struct.pack('>BHH',3,a,n),3,2*n); return list(struct.unpack('>'+('H'*n),r[3:-2]))
    def write(self,a,v): self._x(struct.pack('>BHH',6,a,v&65535),6)
    def read_i32(self,a): return unpack_i32(self.read(a,2))
    def write_i32(self,a,v): self._x(struct.pack('>BHHB',16,a,2,4)+pack_i32(v),16)
class Direction(IntEnum): CW=0; CCW=1
class MotorDriver:
    POS=4; STATUS=6; LIMIT=0x9b; STOP=0xc8; JOG=0xca; TARGET=0xd0; ZERO=0xd2; SPEED=0xd8
    def __init__(self,bus,negative_limit_bit=0): self.bus,self.bit=bus,negative_limit_bit
    def position(self): return self.bus.read_i32(self.POS)
    def negative_limit(self): return bool(self.bus.read(self.STATUS,2)[0]&(1<<self.bit))
    def set_speed(self,rpm):
        if rpm<=0: raise ValueError('speed must be positive')
        self.bus.write_i32(self.SPEED,round(rpm*100))
    def set_absolute_position(self,p): self.bus.write_i32(self.TARGET,p)
    def set_zero(self): self.bus.write_i32(self.ZERO,0)
    def direct_speed(self,direction,rpm,run=True): self.bus.write(self.JOG,(int(direction)<<15)|(round(rpm)<<6)|int(run))
    def stop(self,immediate=False): self.bus.write(self.STOP,0x100 if immediate else 0)
    def wait_stopped(self,timeout=5):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            if ((self.bus.read(self.STATUS,2)[0]>>8)&3)==0:return
            time.sleep(.05)
        raise TimeoutError('stop timeout')
@dataclass
class LiftConfig:
    negative_limit_bit:int=0
    retract_direction:Direction=Direction.CCW
    extend_direction:Direction=Direction.CW
    counts_per_mm:float=1.0
    zero_height_mm:float=0.0
    max_height_mm:float|None=None
class Lift:
    """Power-on homing to negative limit, then absolute height control."""
    def __init__(self,driver,config=LiftConfig()): self.driver,self.config,self.homed=driver,config,False
    def set_speed(self,rpm): self.driver.set_speed(rpm)
    def reset(self,approach_rpm=10,release_rpm=10,timeout=30):
        self.homed=False; t=time.monotonic()
        if self.driver.negative_limit():
            self.driver.direct_speed(self.config.extend_direction,release_rpm)
            while self.driver.negative_limit():
                if time.monotonic()-t>5:self.driver.stop(True);raise TimeoutError('limit release timeout')
                time.sleep(.05)
            self.driver.stop(); self.driver.wait_stopped()
        self.driver.direct_speed(self.config.retract_direction,approach_rpm)
        try:
            while not self.driver.negative_limit():
                if time.monotonic()-t>timeout:raise TimeoutError('homing timeout')
                time.sleep(.05)
        finally:self.driver.stop()
        self.driver.wait_stopped(2); time.sleep(.1); self.driver.set_zero()
        if self.driver.position()!=0: raise RuntimeError('zero verification failed')
        self.homed=True
    def move_height(self,h,wait=False,timeout=30):
        if not self.homed: raise RuntimeError('homing required')
        if h<self.config.zero_height_mm or (self.config.max_height_mm is not None and h>self.config.max_height_mm): raise ValueError('height out of range')
        p=round((h-self.config.zero_height_mm)*self.config.counts_per_mm); self.driver.set_absolute_position(p)
        if wait:self.driver.wait_stopped(timeout)
        return p
    def stop(self,immediate=False): self.driver.stop(immediate)
