"""Simulador com a mesma interface da classe Rover: quadro(), mover(v, w), parar()."""
import math

import cv2
import numpy as np

F, LARG, ALT, DT, ATRASO = 300.0, 320, 240, 1 / 20, 3
CORES = {"vermelho": (0, 0, 255), "azul": (255, 0, 0), "verde": (0, 200, 0)}


class Objeto:
    def __init__(self, dist, ang, forma="circulo", cor="vermelho", tam=0.10):
        """dist em m; ang em rad a partir da frente do robô (> 0 = esquerda)."""
        self.x, self.y = dist * math.cos(ang), dist * math.sin(ang)
        self.forma, self.cor, self.tam, self.visivel = forma, cor, tam, True


class Mundo:
    def __init__(self, objetos, roteiro=None):
        self.objetos, self.roteiro = objetos, roteiro
        self.x = self.y = self.th = self.v = self.w = self.t = 0.0
        self.fila = []

    def relativo(self, o):
        """(distância, ângulo) do objeto visto pelo robô."""
        dx, dy = o.x - self.x, o.y - self.y
        ang = math.atan2(dy, dx) - self.th
        return math.hypot(dx, dy), math.atan2(math.sin(ang), math.cos(ang))

    def quadro(self):
        self.t += DT
        self.th += self.w * DT
        self.x += self.v * math.cos(self.th) * DT
        self.y += self.v * math.sin(self.th) * DT
        if self.roteiro:
            self.roteiro(self)
        img = np.full((ALT, LARG, 3), 128, np.uint8)
        for o in sorted(self.objetos, key=lambda o: -self.relativo(o)[0]):   # longe primeiro
            dist, ang = self.relativo(o)
            if not o.visivel or abs(ang) > 0.7 or dist < 0.1:
                continue
            u = int(LARG / 2 - F * math.tan(ang))
            r = max(1, int(F * o.tam / (dist * math.cos(ang)) / 2))
            c, m = CORES[o.cor], ALT // 2
            if o.forma == "circulo":
                cv2.circle(img, (u, m), r, c, -1)
            elif o.forma == "quadrado":
                cv2.rectangle(img, (u - r, m - r), (u + r, m + r), c, -1)
            else:
                cv2.fillPoly(img, [np.array([(u, m - r), (u - r, m + r), (u + r, m + r)])], c)
        self.fila.append(img)
        if len(self.fila) > ATRASO + 1:
            self.fila.pop(0)
        return self.fila[0].copy()

    def mover(self, v, w):
        self.v, self.w = max(-0.4, min(0.4, v)), max(-3.0, min(3.0, w))

    def parar(self):
        self.mover(0.0, 0.0)

    fechar = parar
