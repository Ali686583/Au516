#!/usr/bin/env python3
"""Pilotage manuel au clavier -> /cmd_vel (à lancer sur le Pi dans un terminal SSH : ssh -t).

  z / flèche haut   : accélérer (marche avant)     s / flèche bas : ralentir / marche arrière
  q / flèche gauche : braquer à gauche             d / flèche droite : braquer à droite
  espace            : arrêt (vitesse et braquage à 0)
  x ou Ctrl+C       : quitter (envoie un arrêt)

La navigation autonome doit être désactivée (/nav/enable false, cas par défaut au démarrage),
sinon local_navigator publie aussi sur /cmd_vel.
"""
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist

V_STEP, V_MAX = 0.05, 0.30          # m/s
W_STEP, W_MAX = 0.25, 1.0           # rad/s (ω = v·tan(δ)/L : sans vitesse, pas de braquage)


def main():
    rclpy.init()
    node = rclpy.create_node('teleop_kb')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    v = w = 0.0
    old = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    print(__doc__)
    try:
        while True:
            r, _, _ = select.select([sys.stdin], [], [], 0.1)   # 10 Hz (pico_bridge coupe après 0,3 s sans message)
            if r:
                c = sys.stdin.read(1)
                if c == '\x1b':                                 # flèches : ESC [ A/B/C/D
                    c = {'A': 'z', 'B': 's', 'D': 'q', 'C': 'd'}.get(sys.stdin.read(2)[-1:], '')
                c = c.lower()
                if c in ('z', 'w'):
                    v = min(V_MAX, v + V_STEP)
                elif c == 's':
                    v = max(-V_MAX, v - V_STEP)
                elif c in ('q', 'a'):
                    w = min(W_MAX, w + W_STEP)
                elif c == 'd':
                    w = max(-W_MAX, w - W_STEP)
                elif c == ' ':
                    v = w = 0.0
                elif c == 'x':
                    break
                print(f'\rv = {v:+.2f} m/s   w = {w:+.2f} rad/s   ', end='', flush=True)
            m = Twist()
            m.linear.x = float(v)
            m.angular.z = float(w)
            pub.publish(m)
    except KeyboardInterrupt:
        pass
    finally:
        pub.publish(Twist())
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        print('\narrêt')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
