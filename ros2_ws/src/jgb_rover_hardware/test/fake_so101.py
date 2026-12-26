"""Six simulated STS3215 servos on a pseudo terminal, for tests without the arm.

Servos move towards Goal_Position only while torque is on. `log` keeps (time, id, address, data) of every write.
Run it directly to try the ROS launch without hardware:  python3 fake_so101.py CALIBRATION.json
"""
import json
import os
import pty
import sys
import threading
import time
import tty

READ, WRITE, SYNC_READ, SYNC_WRITE = 0x02, 0x03, 0x82, 0x83


def sign_encode(v, bit):
    return (abs(v) | 1 << bit) if v < 0 else v


class FakeServo:
    SPEED = 3000.0                          # ticks/s

    def __init__(self, sid, cal, position):
        self.id, self.reg, self.pos = sid, bytearray(128), float(position)
        self.set16(9, cal['range_min'])
        self.set16(11, cal['range_max'])
        self.set16(31, sign_encode(cal['homing_offset'], 11))
        self.reg[62], self.reg[63] = 121, 30
        self.set16(42, 0)                   # a stale goal far away: torque on before setting it would jump
        self.t = time.monotonic()

    def set16(self, a, v):
        self.reg[a], self.reg[a + 1] = v & 0xFF, v >> 8 & 0xFF

    def get16(self, a):
        return self.reg[a] | self.reg[a + 1] << 8

    def step(self):
        now = time.monotonic()
        dt, self.t = now - self.t, now
        v = 0.0
        if self.reg[40]:
            err = self.get16(42) - self.pos
            move = max(-self.SPEED * dt, min(self.SPEED * dt, err))
            self.pos += move
            v = move / dt if dt > 1e-5 else 0.0
        self.set16(56, int(round(self.pos)))
        self.set16(58, sign_encode(int(v), 15))


class FakeSo101:
    def __init__(self, calibration, positions=None):
        self.servos = {}
        for i, (name, cal) in enumerate(calibration.items()):
            mid = (cal['range_min'] + cal['range_max']) // 2
            self.servos[cal['id']] = FakeServo(cal['id'], cal, positions[i] if positions else mid)
        self.master, slave = pty.openpty()
        tty.setraw(self.master)
        tty.setraw(slave)
        self.port, self._slave = os.ttyname(slave), slave
        self.log, self.silent, self.corrupt, self.running = [], False, 0, True
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def stop(self):
        self.running = False

    def answer(self, sid, data=b''):
        body = bytes([sid, len(data) + 2, 0]) + bytes(data)
        check = ~sum(body) & 0xFF
        if self.corrupt > 0:
            self.corrupt -= 1
            check ^= 0x55
        os.write(self.master, b'\xff\xff' + body + bytes([check]))

    def handle(self, sid, ins, p):
        for s in self.servos.values():
            s.step()
        if self.silent:
            return
        if ins == READ and sid in self.servos:
            self.answer(sid, self.servos[sid].reg[p[0]:p[0] + p[1]])
        elif ins == WRITE and sid in self.servos:
            self.store(sid, p[0], p[1:])
            self.answer(sid)
        elif ins == SYNC_READ:
            for i in p[2:]:
                if i in self.servos:
                    self.answer(i, self.servos[i].reg[p[0]:p[0] + p[1]])
        elif ins == SYNC_WRITE:
            n = p[1] + 1
            for k in range(2, len(p), n):
                self.store(p[k], p[0], p[k + 1:k + n])

    def store(self, sid, address, data):
        self.log.append((time.monotonic(), sid, address, bytes(data)))
        self.servos[sid].reg[address:address + len(data)] = data

    def run(self):
        buf = b''
        while self.running:
            try:
                buf += os.read(self.master, 512)
            except OSError:
                return
            while True:
                i = buf.find(b'\xff\xff')
                if i < 0 or len(buf) < i + 4 or len(buf) < i + 4 + buf[i + 3]:
                    break
                body, buf = buf[i + 2:i + 4 + buf[i + 3]], buf[i + 4 + buf[i + 3]:]
                if ~sum(body[:-1]) & 0xFF == body[-1]:
                    self.handle(body[0], body[2], body[3:-1])


if __name__ == '__main__':
    arm = FakeSo101(json.load(open(sys.argv[1])))
    print(arm.port, flush=True)
    last = None
    while True:
        torque = [s.reg[40] for s in arm.servos.values()]
        if torque != last:
            print('torque', torque, 'ticks', [round(s.pos) for s in arm.servos.values()], flush=True)
        last = torque
        time.sleep(0.05)
