"""Step 13 | Measure and validate a supported two-joint leg. Defaults to an offline path."""
import argparse
import csv
import sys
import os
from calibration13 import (read_samples,show_fit,export_records,write_map,make_samples,
                           from_links,angles_from_grid,finite)
from path13 import path,report,save,sheet,score
from leg_frames import LEGS
from statics import require
from servo12 import load
from bench13 import raw_channels,inspect_board,powered,bus_open


def parser():
    p=argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    sub=p.add_subparsers(dest='mode')
    def command(label,description):
        return sub.add_parser(label,help=description,description=description,allow_abbrev=False)
    def wiring(g,channels=True):
        g.add_argument('--address',type=lambda x:int(x,0),default=0x40)
        if channels:
            g.add_argument('--channels',type=int,nargs=2,metavar=('K','A'),required=True)
    def motion(g):
        g.add_argument('--device',help='Wired USB DualSense event node')
        g.add_argument('--right-axes',nargs=2,choices=['ABS_RX','ABS_RY','ABS_Z','ABS_RZ'],default=['ABS_RX','ABS_RY'])
        g.add_argument('--bus',type=int)
        g.add_argument('--supported',action='store_true',help='Confirm support, neutral pose, verified setup and cutoff')
        g.add_argument('--write-pwm',action='store_true',help='Permit attended powered output with L1')
    def leg(g):
        g.add_argument('--leg',choices=LEGS,default='RM',help='Physical leg label. Default RM is an example.')
    command('test','Run Step 13 offline tests')
    g=command('template','Create a new blank observation sheet')
    g.add_argument('file')
    g=command('measure','Compute whiteboard joint angles from a side view')
    m=g.add_mutually_exclusive_group(required=True)
    m.add_argument('--grid',type=float,nargs=4,metavar=('XA','ZA','XEE','ZEE'),help='mm relative to K')
    m.add_argument('--links',type=float,nargs=2,metavar=('K','LEAN'),help='degrees above outward and from down toward outward')
    g=command('read','Inspect the two programmed pulse widths. No writes')
    wiring(g)
    g.add_argument('--bus',type=int,required=True)
    g=command('fit','Compute calibration and check holdouts. Export only when --out is requested.')
    g.add_argument('--ankle-address',type=lambda x:int(x,0),
                   help='Ankle PCA. Assembled robot uses --address 0x40 --ankle-address 0x41.')
    g.add_argument('samples')
    leg(g)
    g.add_argument('--out')
    g.add_argument('--channels',nargs=2,type=int,metavar=('K','A'))
    g.add_argument('--address',type=lambda x:int(x,0),default=0x40)
    g.add_argument('--prescale',type=int)
    g.add_argument('--speed',type=float,nargs=2,metavar=('K','A'),help='guarded command caps, deg/s')
    g.add_argument('--accel',type=float,nargs=2,metavar=('K','A'),help='guarded command caps, deg/s^2')
    g.add_argument('--tol',type=float,help='acceptance tolerance in degrees for independent checks and repeat spread')
    g=command('jog','One tick at a time from verified starts. Defaults to configuration preview.')
    g.add_argument('--ankle-address',type=lambda x:int(x,0),
                   help='Ankle PCA. Assembled robot uses --address 0x40 --ankle-address 0x41.')
    wiring(g)
    motion(g)
    leg(g)
    g.add_argument('--prescale',type=int,required=True)
    g.add_argument('--joint',choices=['k','a'],required=True)
    g.add_argument('--at',type=int,nargs=2,metavar=('K','A'),required=True,help='verified starting widths')
    g.add_argument('--window',type=int,nargs=2,metavar=('LO','HI'),required=True,help='approved ticks of active joint')
    g=command('path','Preview or run the validation route')
    leg(g)
    wiring(g,False)
    motion(g)
    g.add_argument('--up',type=float,default=5.)
    g.add_argument('--outward',type=float,default=5.)
    g.add_argument('--travel',type=float,default=2.)
    g.add_argument('--hold',type=float,default=3.)
    g.add_argument('--cal',help='Measured Step 12 bench map for this leg')
    g.add_argument('--csv',help='New planned position log')
    g.add_argument('--sheet',help='New worksheet for independent measurements')
    command('score','Score actual K-relative measured positions in mm').add_argument('file')
    return p


def main(argv=None):
    args=sys.argv[1:] if argv is None else argv
    a=parser().parse_args(args or ['path'])
    try:
        if a.mode=='test':
            from test_step13 import run
            run()
        elif a.mode=='template':
            make_samples(a.file)
        elif a.mode=='measure':
            if a.grid:
                k,d,l1,l2=angles_from_grid(*a.grid)
                print('Projected lengths KA {:.3f}, A-EE {:.3f} mm'.format(l1,l2))
            else:
                k,d=from_links(*a.links)
            print('k {:+.5f} deg   a {:+.5f} deg'.format(k,d))
        elif a.mode=='fit':
            curves=show_fit(read_samples(a.samples))
            if a.out:
                require(all(x is not None for x in (a.channels,a.prescale,a.speed,a.accel,a.tol)),
                        'Export requires --channels --prescale --speed --accel --tol')
                rec=export_records(curves,a.leg,a.address,a.channels,a.prescale,a.speed,a.accel,a.tol,a.ankle_address)
                write_map(a.out,rec)
                load(a.out,a.leg)
                print('Checked two Step 12 rows in '+a.out)
        elif a.mode=='read':
            require(0x40<=a.address<=0x67 and len(set(a.channels))==2 and all(0<=i<16 for i in a.channels),
                    'Check board address and channels')
            b=bus_open(a.bus)
            try:
                inspect_board(b,a.address,a.channels)
            finally:
                b.close()
        elif a.mode=='jog':
            cal,start=raw_channels(a.joint,a.leg,a.address,a.channels,a.prescale,a.at,a.window,a.ankle_address)
            print('Joint {}, starts {}, allowed ticks {}. No automatic sweep.'.format(a.joint,a.at,a.window))
            if a.write_pwm:
                powered(a,cal,start=start)
            else:
                print('Offline preview only.')
        elif a.mode=='path':
            require(not a.write_pwm or a.cal,'A measured bench calibration is required for output')
            cal=load(a.cal,a.leg) if a.cal else None
            frames,ctrl=path(a.leg,cal,a.up,a.outward,a.travel,a.hold)
            report(frames,ctrl)
            for target in [a.csv,a.sheet]:
                require(not target or not os.path.lexists(target),'Use new output paths')
            if a.csv and a.sheet:
                require(os.path.abspath(a.csv)!=os.path.abspath(a.sheet),'Use two different files')
            if a.csv:
                save(frames,ctrl,a.csv)
            if a.sheet:
                sheet(frames,a.sheet)
            if a.write_pwm:
                powered(a,cal,frames=frames)
            else:
                print('Offline preview. No devices opened.')
        elif a.mode=='score':
            score(a.file)
        return 0
    except KeyboardInterrupt:
        print('Operator stop.',file=sys.stderr)
        return 130
    except (OSError,ValueError,ImportError,csv.Error,ArithmeticError,TypeError,AttributeError) as exc:
        print('Stopped. '+str(exc),file=sys.stderr)
        return 2


if __name__=='__main__':
    raise SystemExit(main())
