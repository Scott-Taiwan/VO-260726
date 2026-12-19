import replay
from types import SimpleNamespace
import vo_fc as fc
class Sink:
    def gps_input_send(self,*args): self.last=args
    def param_set_send(self,*args): pass
def sender():
    c=SimpleNamespace(message_hooks=[],target_system=1,target_component=1,mav=SimpleNamespace(srcSystem=1),write=lambda b:None)
    s=fc.FcGpsSender(c,'nav')
    s.mav=Sink()
    return s
def tick(s,t,h=()):
    s._send(t,s.p,s.v,s.path_m,s.n_fill_row,s.n_good,s.in_air,h,s.v_step)
    s._params_tick(t)
s=sender()
for i in range(7):
    s.update(25,121,10,100+i,0,reset=i==0,anchor_locked=False)
    tick(s,100+i)
print('ground nav, GPS2 fix',s.nav_on,s.mav.last[5])
for i in range(7):
    s.update(25,121,13,110+i,3,reset=i==0,takeoff=i==0,good=i!=0,anchor_locked=i==6)
    tick(s,110+i)
    if i==5: print('before lock nav',s.nav_on)
print('after lock nav, confirmed',s.nav_on,s.confirmed)
for i in range(1,4):
    s.update(25,121,13,116+i,3,good=False,filled=True)
    tick(s,116+i)
tick(s,121.4)
print('5.4s after last valid image step nav, fix',s.nav_on,s.mav.last[5])
for i in range(12):tick(s,122+i)
print('no ACK fallback nav, dropped, pending, confirmed',s.nav_on,s.nav_dropped,s.pending,s.confirmed)
for i in range(7):
    s.update(25,121,13,140+i,3,anchor_locked=True)
    tick(s,140+i)
print('after recovery nav, fix',s.nav_on,s.mav.last[5])
s=sender()
for ref,cur,v in [(14,17,14),(0,0,16),(0,0,15)]:
    h=[(100,25,121,ref,0),(101,25,121,cur,0)] if ref else []
    s._send(101.2,(25,121,13,100.5),(0,0),0,0,0,False,h,(v,0,100))
    print('history',bool(h),'step',v,'sent',s.mav.last[11])
