from test18 import *
def timed(r,g,v,taps,n=4):
    s=w.Walker(w.Check(r),g,False,quiet)
    s.boost(taps)
    cmd=w.command(*v)
    f=0; start=None
    while s.cycles[g]<n+1:
        fr=s.step(cmd)
        f+=1
        if fr and not s.active and s.cycles[g]==1 and s.completed==0:
            start=f+s.pause
    return round((math.hypot(*cmd[:2])+abs(w.deg(cmd[2])))/((f+s.pause-start)*w.DT/n),3)
if __name__=='__main__':
 tst=Math18()
 try:
    tst.setUp()
    print(w.MIN_SLOT, w.MAX_TAPS, w.TAP**w.MAX_TAPS)
    for g in GAITS:
        for name,xyz in [('F',(0,-1,0)),('R',(1,0,0)),('T',(0,0,1))]:
            rates=[timed(tst.robot,g,xyz,k,3) for k in (0,1,2,3,4,6,8,10,12,14)]
            print(g,name,rates,flush=True)
 finally:tst.doCleanups()
