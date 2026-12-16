"""Os dois tipos de rover, com a mesma interface: quadro(), mover(v, w), parar(), fechar()."""
import json
import os
import sys
import threading
import time
import urllib.request

import cv2
import numpy as np

_HTTP = urllib.request.build_opener(urllib.request.ProxyHandler({}))     # rede local: sem proxy


def esp32(robo_id, camera=None, cerebro=None):
    """A classe Rover dos ESP32 (rover_esp32/src/server/rover.py)."""
    aqui = os.path.dirname(os.path.abspath(__file__))
    if not os.path.isdir(os.path.join(aqui, "server")):    # usa ../src/server deste repositório
        sys.path.insert(0, os.path.join(aqui, "..", "src"))
    from server import Rover
    return Rover(robo_id, ip_camera=camera, ip_cerebro=cerebro)


class RoverPi:
    """Rover Raspberry, pelo servidor rover_pi/servidor.py (na Pi, --motores para andar)."""

    VALIDADE = 0.5      # s sem mover(): para de repetir o comando

    def __init__(self, host, porta=8000):
        self.url = f"http://{host}:{porta}"
        self._quadro, self._numero, self._entregue = None, 0, 0
        self._comando, self._instante = (0.0, 0.0), 0.0
        self._ativo, self._avisou = True, False
        self.erro = None
        threading.Thread(target=self._ler_video, daemon=True).start()
        threading.Thread(target=self._repetir_comando, daemon=True).start()

    # ---- vídeo: guarda só o quadro mais novo ----
    def _ler_video(self):
        while self._ativo:
            try:
                with _HTTP.open(self.url + "/stream", timeout=3) as resposta:
                    self._separar_jpegs(resposta)
            except OSError as erro:
                self.erro = erro
                time.sleep(0.5)

    def _separar_jpegs(self, resposta):
        dados = b""
        while self._ativo:
            pedaco = resposta.read1(65536)
            if not pedaco:
                return
            dados += pedaco
            fim = dados.rfind(b"\xff\xd9")                  # marca de fim de um JPEG
            if fim < 0:
                continue
            inicio = dados.rfind(b"\xff\xd8", 0, fim)        # marca de início
            jpeg = dados[inicio:fim + 2] if inicio >= 0 else b""
            dados = dados[fim + 2:]
            if jpeg:
                imagem = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                if imagem is not None:
                    self._quadro, self._numero = imagem, self._numero + 1

    def quadro(self, espera=1.0):
        """Próxima imagem BGR ainda não entregue, ou None depois de `espera` segundos."""
        limite = time.time() + espera
        while time.time() < limite:
            if self._numero != self._entregue:
                self._entregue = self._numero
                return self._quadro.copy()
            time.sleep(0.003)
        return None

    # ---- motores ----
    def _enviar(self, v, w):
        try:
            with _HTTP.open(f"{self.url}/cmd?v={v:.3f}&w={w:.3f}", timeout=0.5) as resposta:
                ligados = json.load(resposta)["motores"]
        except (OSError, ValueError, KeyError) as erro:
            self.erro, ligados = erro, False
        if not ligados and (v or w) and not self._avisou:
            self._avisou = True
            print("o rover não está aceitando comandos (servidor sem --motores?)")

    def _repetir_comando(self):
        """O servidor para sozinho sem comando novo; por isso repetimos."""
        while self._ativo:
            if time.time() - self._instante < self.VALIDADE and self._comando != (0.0, 0.0):
                self._enviar(*self._comando)
            time.sleep(0.1)

    def mover(self, v, w):
        """Avanço v (m/s, > 0 = frente) e giro w (rad/s, > 0 = esquerda)."""
        parando = (v, w) == (0.0, 0.0) and self._comando != (0.0, 0.0)
        self._comando, self._instante = (v, w), time.time()
        if parando:
            self._enviar(0.0, 0.0)

    def parar(self):
        self._comando = (0.0, 0.0)
        self._enviar(0.0, 0.0)

    def fechar(self):
        self.parar()
        self._ativo = False
