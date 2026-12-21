"""Optional Jetson bench logger. Reads only the MPU-6050. No actuator I/O.
Use a known I2C bus. --wake may clear the IMU sleep bit temporarily.
"""
import argparse
import struct
import time
from contextlib import contextmanager
from statics import require,number
from attitude11 import Raw,write_raw


def unpack14(data,t,ar,gr):
    require(len(data)==14,'Incomplete sensor burst')
    x,y,z,temp,p,q,r=struct.unpack('>7h',bytes(data))
    return Raw(t,(x,y,z),(p,q,r),ar,gr)


@contextmanager
def opened(bus,address,hz,wake=False):
    require(address in (0x68,0x69),'Choose an MPU-6050 address')
    read=lambda reg:bus.read_byte_data(address,reg)
    require(read(0x75)==0x68,'Unexpected WHO_AM_I. No sensor configuration changed.')
    original=read(0x6b)
    require(not original&0xa0 and (original&7)<6 and not read(0x6c)&0x3f,
            'Unexpected clock, cycle mode or disabled axes')
    sleeping=bool(original&0x40)
    require(not sleeping or wake,'Asleep. Use --wake to temporarily clear the sleep bit.')
    ar,gr=read(0x1c),read(0x1b)
    require(not (ar|gr)&0xe0,'Self-test bits set')
    cfg=read(0x1a)&7
    require(cfg!=7,'Reserved DLPF mode')
    rate=(8000. if cfg==0 else 1000.)/(1+read(0x19))
    require(0.<number(hz,'poll Hz')<=min(1000.,rate),'Requested polling exceeds configured sample rate')
    try:
        if sleeping:
            bus.write_byte_data(address,0x6b,original&~0x40)
            time.sleep(.25)
            require(not read(0x6b)&0x40,'IMU did not wake')
        yield (2,4,8,16)[(ar>>3)&3],(250,500,1000,2000)[(gr>>3)&3]
    finally:
        if sleeping:
            bus.write_byte_data(address,0x6b,original)


def poll(bus,address,ar,gr,hz,duration):
    """Timestamp a coherent burst at its host midpoint. Skip missed polls."""
    first=None
    start=time.monotonic()
    deadline=start
    while True:
        wait=deadline-time.monotonic()
        if wait>0.:
            time.sleep(wait)
        a=time.monotonic()
        block=bus.read_i2c_block_data(address,0x3b,14)
        b=time.monotonic()
        now=.5*(a+b)
        if first is None:
            first=now
        yield unpack14(block,now-first,ar,gr)
        if now-first>=duration:
            break
        deadline+=1./hz
        if deadline<b:
            deadline=b+1./hz


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('output',help='New raw CSV path')
    p.add_argument('--bus',type=int,required=True,help='Known Linux I2C bus number')
    p.add_argument('--address',type=lambda x:int(x,0),choices=[0x68,0x69],default=0x68)
    p.add_argument('--hz',type=float,default=100.)
    p.add_argument('--seconds',type=float,default=10.)
    p.add_argument('--wake',action='store_true',help='If asleep, wake this IMU and restore sleep on exit')
    args=p.parse_args()
    try:
        require(args.bus>=0 and number(args.seconds,'duration')>0.,'Check bus and recording length')
        try:
            from smbus2 import SMBus
        except ImportError:
            from smbus import SMBus
        bus=SMBus(args.bus)
        try:
            with opened(bus,args.address,args.hz,args.wake) as (ar,gr):
                print('Recording. Keep still during the calibration window. Ranges +/-{} g and +/-{} deg/s'.format(ar,gr))
                with open(args.output,'x',encoding='utf-8',newline='') as out:
                    write_raw(out,poll(bus,args.address,ar,gr,args.hz,args.seconds))
        finally:
            bus.close()
    except ImportError:
        p.error('The optional I2C logger requires smbus2 or smbus.')
    except (ValueError,OSError) as e:
        p.error(str(e))
    return 0


if __name__=='__main__':
    raise SystemExit(main())
