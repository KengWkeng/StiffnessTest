#!/usr/bin/env python3
"""真实双进程故障注入；只启动--fake，不访问总线。"""
import json, os, pathlib, select, socket, struct, subprocess, sys, tempfile, time, unittest
EXE, CONFIG = sys.argv[1:3]
sys.argv=sys.argv[:1]
MAGIC=0x32525453
HELLO,RENEW,MOVE,STOP,RESET,QUERY,GOODBYE,REPLY,STATUS=1,2,3,4,5,6,7,100,101
OK,INVALID,SESSION,SEQUENCE,EXPIRED,BUSY,FULL,NOLEASE,FAULT,LEASEEXPIRED=range(10)
def bits(x):return struct.unpack('<Q',struct.pack('<d',x))[0]
def number(x):return struct.unpack('<d',struct.pack('<Q',x))[0]
def pack(op,session=0,generation=1,sequence=1,stamp=None,progress=0,a=0,b=0):
    return struct.pack('<IIII10Q',MAGIC,2,96,op,session,generation,sequence,stamp or time.monotonic_ns(),progress,a,b,0,0,0)
def receive(s,timeout=1):
    s.settimeout(timeout);data=s.recv(512)
    if len(data)!=96:raise AssertionError(f'bad frame: {len(data)}')
    h=struct.unpack('<IIII10Q',data);assert h[:3]==(MAGIC,2,96);return h
class ProcessTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.path=self.tmp.name+'/runtime.sock'
        self.p=subprocess.Popen([EXE,'--fake',CONFIG,'--socket',self.path],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
        self.assertTrue(select.select([self.p.stdout],[],[],5)[0], 'service startup timeout')
        self.assertIn('FAKE_ONLY',self.p.stdout.readline());self.s=self.connect();self.seq=1;self.progress=0
    def connect(self):
        s=socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET);s.connect(self.path);s.send(pack(HELLO))
        while True:
            m=receive(s)
            if m[3]==REPLY and m[6]==1:break
        self.session,self.generation=m[4:6];return s
    def tearDown(self):
        self.s.close();self.p.terminate()
        try:self.p.communicate(timeout=4)
        except subprocess.TimeoutExpired:self.p.kill();self.p.communicate();self.fail('service failed to exit')
        self.tmp.cleanup()
    def send(self,op,**kw):
        self.seq+=1;self.s.send(pack(op,self.session,self.generation,self.seq,**kw));return self.seq
    def wait(self,predicate,timeout=2):
        until=time.monotonic()+timeout
        while time.monotonic()<until:
            m=receive(self.s,max(.01,until-time.monotonic()))
            if predicate(m):return m
        self.fail('predicate not observed')
    def ack(self,seq):return self.wait(lambda m:m[3]==REPLY and m[6]==seq)
    def renew(self):
        self.progress+=1;seq=self.send(RENEW,progress=self.progress);self.assertEqual(self.ack(seq)[9],OK)
    def state(self):
        seq=self.send(QUERY);return self.wait(lambda m:m[3]==STATUS and m[6]==seq)
    def test_no_lease_refused(self):
        seq=self.send(MOVE,a=bits(.003));self.assertEqual(self.ack(seq)[9],NOLEASE)
    def test_renew_and_move_complete(self):
        self.renew();seq=self.send(MOVE,a=bits(.003));self.assertEqual(self.ack(seq)[9],OK)
        deadline=time.monotonic()+4;done=False
        while time.monotonic()<deadline:
            self.renew();m=self.state()
            if m[9]==3 and abs(number(m[11])-.003)<1e-8:done=True;break
            time.sleep(.03)
        self.assertTrue(done,'fake reference did not complete')
    def test_expired_heartbeat_not_revived(self):
        seq=self.send(RENEW,progress=1,stamp=time.monotonic_ns()-1_000_000_000);self.assertEqual(self.ack(seq)[9],EXPIRED)
    def test_future_heartbeat_rejected(self):
        seq=self.send(RENEW,progress=1,stamp=time.monotonic_ns()+10_000_000_000);self.assertEqual(self.ack(seq)[9],EXPIRED)
    def test_same_gui_progress_cannot_renew(self):
        self.renew();seq=self.send(RENEW,progress=self.progress);self.assertEqual(self.ack(seq)[9],SEQUENCE)
    def test_wrong_session(self):
        self.seq+=1;self.s.send(pack(RENEW,self.session+1,self.generation,self.seq,progress=1));self.assertEqual(self.ack(self.seq)[9],SESSION)
    def test_lease_expiry_stops_and_latches(self):
        self.renew();seq=self.send(MOVE,a=bits(.009));self.assertEqual(self.ack(seq)[9],OK)
        self.wait(lambda m:m[3]==STATUS and m[9]==4,3)
        m=self.state();self.assertEqual(m[10],LEASEEXPIRED);self.assertEqual(number(m[12]),0)
        self.renew();seq=self.send(MOVE,a=bits(0));self.assertEqual(self.ack(seq)[9],NOLEASE)
        seq=self.send(RESET);self.assertEqual(self.ack(seq)[9],OK)
    def test_disconnect_reconnect_no_automatic_resume(self):
        self.renew();seq=self.send(MOVE,a=bits(.009));self.assertEqual(self.ack(seq)[9],OK)
        self.s.close();time.sleep(.1);self.s=self.connect();self.seq=1
        self.wait(lambda m:m[3]==STATUS and m[9]==4,3)
        self.renew();seq=self.send(MOVE,a=bits(0));self.assertEqual(self.ack(seq)[9],NOLEASE)
    def test_stop_not_ordinary_queue(self):
        self.renew();seq=self.send(MOVE,a=bits(.009));self.assertEqual(self.ack(seq)[9],OK)
        seq=self.send(STOP);self.assertEqual(self.ack(seq)[9],OK)
        self.wait(lambda m:m[3]==STATUS and m[9] in (3,4),2)
    def test_invalid_axis_target_and_protocol(self):
        self.renew()
        for val,axis in [(float('nan'),0),(.002,1),(50,0)]:
            seq=self.send(MOVE,a=bits(val),b=axis);self.assertEqual(self.ack(seq)[9],INVALID)
    def test_second_instance_does_not_remove_active_socket(self):
        p=subprocess.run([EXE,'--fake',CONFIG,'--socket',self.path],capture_output=True,timeout=3)
        self.assertNotEqual(p.returncode,0);self.assertTrue(pathlib.Path(self.path).exists());self.renew()
    def test_logs_truthful(self):
        self.renew();self.state();time.sleep(.04)
        text=pathlib.Path(self.path+'.csv').read_text();self.assertIn('hardware_feedback_valid',text);self.assertIn('FAKE,',text);self.assertIn(',false,',text)
if __name__=='__main__':unittest.main(verbosity=2)
