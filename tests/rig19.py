from pathlib import Path
import struct
import math
import imu_calibrate13 as level
import walk19 as w

def setup(self, raw, clock):
    self.clock=clock
    self.imu_addr=a=getattr(self,'address',0x68)
    raw.data[a,0x75]=getattr(self,'who',0x70)
    raw.data[a,0x6b]=getattr(self,'power',0)
    self.level=self.root/'imu_level13.json'
    rows=[]
    v=math.sin(math.radians(6))
    z=math.cos(math.radians(6))
    for name,mean in zip(['level','left','right','front','rear','level'],[(0,0,1.),(0,v,z),(0,-v,z),(v,0,z),(-v,0,z),(0,0,1.)]):
        rows.append(dict(pose=name,range_g=2,range_dps=250,mean_g=mean))
    if not self.level.exists():
        level.write_profile(self.level,dict(bus=1,address=a,who_am_i=getattr(self,'profile_id',0x70),accel_config=0,gyro_config=0,config=0,sample_div=0),rows)
    self.gyro=lambda time:0.
    self.fault=None
    self.reads=0
    self.readlog=[]
    old=raw.read_i2c_block_data
    def read(addr,reg,n):
        if addr!=a:
            return old(addr,reg,n)
        assert (reg,n)==(0x3b,14) and raw.data[a,0x6b]&64==0
        self.reads+=1
        t=clock.t
        clock.t+=.0006
        self.readlog.append(t)
        if self.fault=='timeout': clock.t+=.022
        if self.fault=='error': raise OSError('injected IMU error')
        if self.fault=='short': return [0]*13
        if self.fault=='gap': clock.t+=.060
        if self.fault=='empty':return [0]*14
        # +/- 1 count noise on each fast axis, constant z rate bias of 1 deg/s
        k=self.reads%3-1 if self.fault!='frozen' else 0
        values=[k,-k,17445,0,28+k,-19,131+round(self.gyro(t)*131)]
        if self.fault=='clipped': values[6]=32767
        if self.fault=='accelclip': values[1]=-32768
        if self.fault=='badmag':values[2]=30000
        if self.fault=='tilt': values[1]=950
        if self.fault=='spin': values[6]=4000
        return list(struct.pack('>7h',*values))
    raw.read_i2c_block_data=read
