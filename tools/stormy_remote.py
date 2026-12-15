#!/usr/bin/env python3
"""Drive Stormy from a laptop over Wi-Fi.

Sends STRMY1 packets to the StormyLidar app on the Cruzr head (UDP 9750).
On the head: turn on "Enable drive" and "Allow remote", then read the pairing
code it shows.

    python stormy_remote.py HEAD_IP CODE            # gamepad if found, else keyboard
    python stormy_remote.py HEAD_IP CODE --keyboard

Gamepad: hold the dead-man button (default: button 0 / A) and use the left
stick (up = forward, left = turn left). Let go and Stormy stops.
Keyboard: hold W/S and A/D in the window; Space or Esc stops. Q quits.

Needs pygame for gamepad/keyboard:  pip install pygame
"""
import argparse
import socket
import sys
import time

PORT = 9750
RATE_HZ = 20
DEAD_ZONE = 0.08


def make_packet(code, seq, lin, ang, deadman):
    return ("STRMY1 %s %d %.3f %.3f %d" % (code, seq, lin, ang, 1 if deadman else 0)).encode("ascii")


def shape(v):
    v = max(-1.0, min(1.0, v))
    return 0.0 if abs(v) < DEAD_ZONE else v


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("head_ip")
    ap.add_argument("code")
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--keyboard", action="store_true")
    ap.add_argument("--deadman-button", type=int, default=0)
    ap.add_argument("--lin-axis", type=int, default=1)
    ap.add_argument("--ang-axis", type=int, default=0)
    args = ap.parse_args()

    import pygame
    pygame.init()
    pygame.joystick.init()
    screen = pygame.display.set_mode((420, 140))
    pygame.display.set_caption("Stormy remote")
    font = pygame.font.SysFont(None, 24)

    pad = None
    if not args.keyboard and pygame.joystick.get_count() > 0:
        pad = pygame.joystick.Joystick(0)
        pad.init()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setblocking(False)
    dest = (args.head_ip, args.port)
    seq = int(time.time() * 1000)   # monotonic across restarts
    state, last_ack = "no reply yet", 0.0
    period = 1.0 / RATE_HZ

    try:
        while True:
            for e in pygame.event.get():
                if e.type == pygame.QUIT or (e.type == pygame.KEYDOWN and e.key == pygame.K_q):
                    raise KeyboardInterrupt

            if pad is not None:
                deadman = bool(pad.get_button(args.deadman_button))
                lin = shape(-pad.get_axis(args.lin_axis))
                ang = shape(-pad.get_axis(args.ang_axis))
                src = "gamepad: " + pad.get_name()
            else:
                k = pygame.key.get_pressed()
                lin = (1.0 if k[pygame.K_w] else 0.0) - (1.0 if k[pygame.K_s] else 0.0)
                ang = (1.0 if k[pygame.K_a] else 0.0) - (1.0 if k[pygame.K_d] else 0.0)
                deadman = (lin != 0 or ang != 0) and not (k[pygame.K_SPACE] or k[pygame.K_ESCAPE])
                src = "keyboard (W/S/A/D)"

            seq += 1
            sock.sendto(make_packet(args.code, seq, lin, ang, deadman), dest)

            try:
                while True:
                    data, _ = sock.recvfrom(256)
                    f = data.decode("ascii", "replace").split()
                    if len(f) == 4 and f[1] == "ACK":
                        state, last_ack = f[3], time.time()
            except OSError:   # no data yet, or Windows ICMP reset
                pass
            link = state if time.time() - last_ack < 1.0 else "NO LINK"

            screen.fill((20, 20, 20))
            for i, s in enumerate([src,
                                   "dead-man %s   lin %+.2f   ang %+.2f" % ("ON " if deadman else "off", lin, ang),
                                   "Stormy: " + link]):
                screen.blit(font.render(s, True, (230, 230, 230)), (12, 12 + 36 * i))
            pygame.display.flip()
            time.sleep(period)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            seq += 1
            sock.sendto(make_packet(args.code, seq, 0, 0, False), dest)
            time.sleep(0.02)
        pygame.quit()


if __name__ == "__main__":
    sys.exit(main())
