"""Run the scripted radar or read standard (5-byte) RPLIDAR SCAN nodes."""
import argparse
from contextlib import ExitStack
from math import radians, sin, cos
from time import monotonic, sleep

from control import Controller, STOP


def decode(data):
    flags, lo, hi, dl, dh = data
    if flags & 3 not in (1, 2) or not lo & 1:
        raise ValueError("Lost SCAN framing")
    angle = ((hi << 8 | lo) >> 1) / 64
    if angle >= 360:
        raise ValueError("Invalid SCAN angle")
    return angle, (dh << 8 | dl) / 4 if flags >> 2 else 0


def connect(stack, port):
    from serial import Serial
    link = stack.enter_context(Serial(port, 460800, timeout=2, write_timeout=.2))
    link.write(b'\xa5\x25')
    sleep(.1)
    link.reset_input_buffer()
    stack.callback(link.write, b'\xa5\x25')
    link.write(b'\xa5\x20')
    if link.read(7) != b'\xa5\x5a\x05\x00\x00\x40\x81':
        raise RuntimeError("Expected standard SCAN descriptor. Check C1 mode.")
    link.timeout = 0
    return link


class Bridge:
    def __init__(self, stack, a, b, e):
        from gpiozero import DigitalOutputDevice, PWMOutputDevice
        self.enable = stack.enter_context(PWMOutputDevice(e, initial_value=0))
        self.a = stack.enter_context(DigitalOutputDevice(a))
        self.b = stack.enter_context(DigitalOutputDevice(b))
        stack.callback(self.stop)

    def stop(self):
        self.enable.off()
        self.a.off()
        self.b.off()

    def set_speed(self, value):
        self.a.value = value > 0
        self.b.value = value < 0
        self.enable.value = abs(value)


def motors(stack):
    return [Bridge(stack, 17, 27, 12), Bridge(stack, 22, 23, 13)]


def radar(pg, screen, font, model, now, cmd):
    screen.fill("#091623")
    for d in (220, 420, model.warn):
        pg.draw.circle(screen, "#42617a", (320, 320), int(d*.20), 1)
    for a in (-25, 25):
        pg.draw.line(screen, "#42617a", (320, 320),
                     (320+300*sin(radians(a)), 320-300*cos(radians(a))))
    for a, (t, d) in model.points.items():
        if now-t < .16:
            p = (320+.20*d*sin(radians(a)), 320-.20*d*cos(radians(a)))
            color = "#ff795f" if d < 420 else "#ffc867" if d < model.warn else "#65e3c6"
            pg.draw.circle(screen, color, p, 3)
    screen.blit(font.render("%s    L %+.2f    R %+.2f" % cmd, True, "white"), (15, 12))
    pg.display.flip()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port")
    parser.add_argument("--offset", type=float, default=0)
    parser.add_argument("--warn", type=float, default=700)
    parser.add_argument("--drive", action="store_true")
    parser.add_argument("--radar", action="store_true")
    args = parser.parse_args()
    if args.drive and (not args.port or args.radar):
        parser.error("--drive requires --port and a headless loop")
    model = Controller(args.warn)
    with ExitStack() as stack:
        if args.radar:
            import pygame as pg
            pg.init()
            stack.callback(pg.quit)
            screen = pg.display.set_mode((640, 640))
            font = pg.font.Font(None, 28)
        link = connect(stack, args.port) if args.port else None
        pair = motors(stack) if args.drive else []
        buf = bytearray()
        start = previous = monotonic()
        last = STOP
        frame = sample = 0
        while True:
            now = monotonic()
            if pair and now - previous > .05:
                raise RuntimeError("Control loop stalled")
            previous = now
            if link:
                buf.extend(link.read(link.in_waiting))
                if len(buf) > 500:
                    raise RuntimeError("Serial backlog")
                while len(buf) >= 5:
                    angle, distance = decode(buf[:5])
                    del buf[:5]
                    model.point(now, angle - args.offset, distance)
            elif now >= sample:
                sample = now + .1
                stage = int(now-start) % 5
                if not args.radar and now-start >= 5:
                    return
                for a in range(-180, 180):
                    distance = (1200, 550, 350, 180, 1200)[stage] if abs(a) < 12 else 1100
                    model.point(now, a, distance)
            cmd = model.command(now)
            if cmd != last:
                for motor in pair:
                    motor.stop()
                for motor, value in zip(pair, cmd[1:]):
                    motor.set_speed(value)
                if not pair:
                    print(cmd)
                last = cmd
            if args.radar and now >= frame:
                if any(event.type == pg.QUIT for event in pg.event.get()):
                    return
                radar(pg, screen, font, model, now, cmd)
                frame = now + 1/30
            sleep(.002)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
