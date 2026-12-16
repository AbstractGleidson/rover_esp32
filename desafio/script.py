"""SUA SOLUÇÃO. Complete os TODO; não mude os nomes nem os parâmetros.

Dicas: detector = Aulas 2 e 3; PID = Apostila de Controle PID cap. 4; laço = cap. 6; Kalman = Aula 4.

O programa repete, a cada quadro da câmera:
    detectar o alvo  ->  Controlador.passo()  ->  comando (v, w) para o rover
"""
import math

import cv2
import numpy as np

# ============================ CALIBRAÇÃO ============================
CONFIG = dict(
    # alvo
    cor="vermelho",
    forma="circulo",                 # circulo | quadrado | triangulo
    hsv={"vermelho": [((0, 70, 60), (8, 255, 255)), ((170, 70, 60), (180, 255, 255))],
         "azul": [((100, 120, 60), (130, 255, 255))],
         "verde": [((40, 80, 60), (85, 255, 255))]},
    area_min=0.0008,                 # menor mancha aceita, em fração da imagem
    h_parada=0.25,                   # altura do alvo / altura da imagem, a 50 cm
    # controle
    giro=dict(kp=0.3, ki=0.0, kd=0.0, limite=1.0, tau_d=0.1),     # saída em rad/s
    avanco=dict(kp=0.1, ki=0.0, kd=0.0, limite=0.2, tau_d=0.1),    # saída em m/s
    zona_e=0.06,                     # erro de giro pequeno demais para corrigir
    zona_z=0.07,                     # erro de distância pequeno demais para corrigir
    # alvo perdido
    w_busca=0.6,                     # rad/s
    t_espera=2.0,                    # s parado, esperando uma oclusão passar
    t_busca=16.0,                    # s até desistir
)
# ====================================================================


# ---------------------------- detector ------------------------------
def detectar(quadro_bgr, cfg):
    """Devolve {"u", "v", "h", "w", "area"} do alvo (cor E forma certas), ou None."""
    # TODO 1: máscara HSV da cor cfg["cor"]
    # TODO 2: abertura e fechamento
    # TODO 3: contornos; ficar só com os da forma cfg["forma"]; escolher o maior
    return None


# ------------------------------- PID --------------------------------
class PID:
    """Apostila de Controle PID, capítulo 4."""

    def __init__(self, kp, ki=0.0, kd=0.0, limite=None, tau_d=0.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.limite, self.tau_d = limite, tau_d
        self.reiniciar()

    def reiniciar(self):
        self.integral = 0.0
        self.derivada = 0.0
        self.medida_anterior = None

    def atualizar(self, referencia, medida, dt):
        # TODO: P, D (sobre a medida, com filtro), I (com anti-windup) e saturação
        return 0.0


# ---------------------------- controlador ---------------------------
class Controlador:
    """passo(deteccao, largura, altura, dt) -> (v em m/s, w em rad/s; w > 0 = esquerda)."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.pid_giro = PID(**cfg["giro"])
        self.pid_avanco = PID(**cfg["avanco"])

    def passo(self, deteccao, largura, altura, dt):
        if deteccao is None:
            return 0.0, self.buscar(dt)
        # TODO: erro_giro (-1 a +1) e distancia_relativa (cfg["h_parada"] * altura / h)
        erro_giro, distancia_relativa = 0.0, 1.0
        return self.avancar(distancia_relativa, erro_giro, dt), self.girar(erro_giro, dt)

    def buscar(self, dt):
        """Alvo sumiu: o que fazer? Devolve w."""
        return 0.0              # TODO

    def girar(self, erro_giro, dt):
        return 0.0              # TODO: PID do giro

    def avancar(self, distancia_relativa, erro_giro, dt):
        return 0.0              # TODO: PID do avanço (primeiro gira, depois anda)
