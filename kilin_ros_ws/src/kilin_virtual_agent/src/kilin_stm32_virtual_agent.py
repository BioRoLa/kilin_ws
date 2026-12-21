#!/usr/bin/env python3
"""Loopback-only STM32 Ethernet v15 simulator."""

import math
import select
import socket
import struct
import time

COMMAND = struct.Struct('<4I')
LIMB = struct.Struct('<Bf3HhBfB4s')
HEADER = struct.Struct('<6IQIIBBHI')
POWER = struct.Struct('<4B2H24h')
MOTOR = struct.Struct('<2BH3f')
HUB = struct.Struct('<2BHi2f')
CLOCK = struct.Struct('<4IQ')
STATUS = struct.Struct('<11I')
READY = 4 | 16 | 32
ENABLED = 1
REST_PENDING = 2
MASK = 0xffffffff


def newer(seq, previous):
    return 0 < ((seq - previous) & MASK) < 0x80000000


class Limb:
    def __init__(self):
        self.hip = self.steer = self.hub = 0
        self.hub_mode = 0

    def update(self, cmd, dt):
        hip, angle, _, _, _, torque, steer, steering, mode, target = cmd
        if hip == 4:
            self.hip = angle
        elif hip == 2:
            self.hip = 0
        if steer == 4:
            self.steer = steering
        elif steer == 2:
            self.steer = 0

        # Hold REST pending for one feedback tick before acknowledging a mode change.
        pending = self.hub_mode != 0 and mode == 0
        self.hub_mode = mode
        speed = effort = 0.0
        if mode == 4:
            self.hub = struct.unpack('<i', target)[0]
        elif mode == 5:
            speed = struct.unpack('<f', target)[0]
            self.hub += math.degrees(speed * dt) * 100
        elif mode in (6, 7):
            effort = struct.unpack('<f', target)[0]
        position = ((round(self.hub) + 2**31) & MASK) - 2**31
        flags = READY | (ENABLED if mode else 0) | (REST_PENDING if pending else 0)
        return (
            MOTOR.pack(hip, READY | (hip == 4), 0, self.hip, 0, torque / 1000 if hip == 4 else 0)
            + struct.pack('<f', 0)
            + MOTOR.pack(steer, READY | (steer == 4), 0, self.steer, 0, 0)
            + HUB.pack(mode, flags, 0, position, speed, effort)
        )


class Agent:
    def __init__(self):
        self.peer = None
        self.session = self.seq = self.tx = self.gaps = 0
        self.last_rx = self.last_tick = 0.0
        self.limbs = [Limb() for _ in range(4)]

    def receive(self, data, peer, now):
        if len(data) == CLOCK.size:
            magic, session, seq, action, utc = CLOCK.unpack(data)
            if (magic == 0x31474C4B and peer == self.peer and session == self.session
                    and action == 0 and now - self.last_rx < 0.1):
                return STATUS.pack(0x31534C4B, session, seq, 1, 0, 0, 0, bool(utc), 0, 0, 0)
            return
        if len(data) != 108:
            return
        magic, session, seq, rails = COMMAND.unpack_from(data)
        if magic != 0x46434C4B or not session or rails & ~0x23:
            return
        commands = list(LIMB.iter_unpack(data[16:]))
        for hip, angle, _, _, _, _, steer, steering, hub, target in commands:
            if hip not in (0, 2, 3, 4) or steer not in (0, 2, 3, 4) or hub not in (0, 4, 5, 6, 7):
                return
            if not math.isfinite(angle) or not math.isfinite(steering):
                return
            if steer == 4 and not 0 <= steering <= 6.2831854820251465:
                return
            if hub in (5, 6, 7):
                value = struct.unpack('<f', target)[0]
                if not math.isfinite(value) or (hub == 7 and value < 0):
                    return
        if session != self.session:
            if self.peer and now - self.last_rx <= 0.1:
                return
            if rails or any(c[0] or c[6] or c[8] for c in commands):
                return
            self.peer, self.session = peer, session
            self.tx = self.gaps = 0
            self.last_tick = now
        else:
            if peer != self.peer or not newer(seq, self.seq):
                return
            self.gaps = (self.gaps + seq - self.seq - 1) & MASK
        self.seq, self.rails, self.commands, self.last_rx = seq, rails, commands, now

    def feedback(self, now):
        if not self.peer or now - self.last_rx >= 0.1:
            return
        dt = now - self.last_tick
        self.last_tick = now
        self.tx = (self.tx + 1) & MASK
        header = HEADER.pack(0x46464C4B, self.session, self.tx, self.seq, self.seq,
                             self.tx, int(now * 1e6), self.gaps, 0, 0, 0, 0, 0)
        # Deterministic ADC samples in cA/cV, independent of the requested rails.
        samples = [x for i in range(12) for x in (10 + i, 1200 + i)]
        power = POWER.pack(self.rails, 10 if self.rails else 26, 0, 24, 0, 0, *samples)
        return header + power + b''.join(
            limb.update(cmd, dt) for limb, cmd in zip(self.limbs, self.commands))


def serve(sock):
    agent = Agent()
    deadline = time.monotonic()
    while True:
        readable, _, _ = select.select([sock], [], [], max(0, deadline - time.monotonic()))
        if readable:
            data, peer = sock.recvfrom(109)
            reply = agent.receive(data, peer, time.monotonic())
            if reply:
                sock.sendto(reply, peer)
        now = time.monotonic()
        if now >= deadline:
            packet = agent.feedback(now)
            if packet:
                sock.sendto(packet, agent.peer)
            deadline += (1 + int((now - deadline) * 1000)) / 1000


if __name__ == '__main__':
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as server:
        server.bind(('127.0.0.1', 46001))
        try:
            serve(server)
        except KeyboardInterrupt:
            pass
