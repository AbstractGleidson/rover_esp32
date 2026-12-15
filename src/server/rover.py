"""
rover.py — a classe Rover: tudo o que o PC precisa para conversar com o robô.

    from server import Rover

    with Rover(robo_id=1) as rover:              # acha a câmera e o cérebro sozinho (anúncios UDP)
        quadro = rover.quadro()                   # imagem BGR mais nova (numpy), ou None
        rover.mover(0.10, 0.5)                    # avanço v (m/s) e giro w (rad/s, w > 0 = esquerda)
        print(rover.giro())                       # giro medido pelo giroscópio (rad/s)
        rover.configurar_camera(resolucao="QVGA", brilho=1)
        rover.parar()

Protocolo (o mesmo dos firmwares em src/controller_firmware e src/vision_firmware):
    anúncios   UDP 4211  "ROVER,<id>,CAMERA,<ip>,81"  e  "ROVER,<id>,CEREBRO,<ip>,4210"
    comandos   UDP 4210  "C,v,w"            (cérebro; sem comando por 300 ms, ele para)
    telemetria UDP 4212  "T,ms,w_medido,w_pedido,v,pwmE,pwmD"   (50 vezes por segundo)
    vídeo      HTTP 81   /stream  (MJPEG)
    ajustes    HTTP 80   /status  e  /control?var=NOME&val=NUMERO  (câmera)
"""
import json
import math
import socket
import threading
import time
import urllib.parse
import urllib.request

import cv2
import numpy as np

PORTA_COMANDO = 4210
PORTA_ANUNCIO = 4211
PORTA_TELEMETRIA = 4212

# tamanhos de quadro da ESP32-CAM (framesize_t do esp32-camera)
RESOLUCOES = {
    "96X96": 0, "QQVGA": 1, "QCIF": 2, "HQVGA": 3, "240X240": 4, "QVGA": 5, "CIF": 6,
    "HVGA": 7, "VGA": 8, "SVGA": 9, "XGA": 10, "HD": 11, "SXGA": 12, "UXGA": 13,
}

# nomes em português -> nomes do firmware (os nomes em inglês também funcionam)
AJUSTES = {
    "resolucao": "framesize", "qualidade": "quality", "brilho": "brightness", "contraste": "contrast",
    "saturacao": "saturation", "nitidez": "sharpness", "efeito": "special_effect",
    "balanco_branco": "awb", "modo_branco": "wb_mode", "ganho_branco": "awb_gain",
    "exposicao_auto": "aec", "exposicao_dsp": "aec2", "nivel_exposicao": "ae_level", "exposicao": "aec_value",
    "ganho_auto": "agc", "ganho": "agc_gain", "teto_ganho": "gainceiling",
    "espelhar": "hmirror", "virar": "vflip", "flash": "led",
}

_SEM_PROXY = urllib.request.build_opener(urllib.request.ProxyHandler({}))   # rede local: nunca usar proxy


def _socket_udp(porta, broadcast=False):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        except OSError:
            pass
    if broadcast:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    s.bind(("", porta))
    s.settimeout(0.2)
    return s

def procurar_rovers(tempo=3.0, porta=PORTA_ANUNCIO):
    """Escuta os anúncios por `tempo` segundos. Devolve {id: {"camera": "ip:porta", "cerebro": "ip:porta"}}."""
    achados = {}
    s = _socket_udp(porta)
    fim = time.time() + tempo
    try:
        while time.time() < fim:
            try:
                dados, _ = s.recvfrom(256)
            except socket.timeout:
                continue
            partes = dados.decode(errors="ignore").strip().split(",")
            if len(partes) == 5 and partes[0] == "ROVER":
                try:
                    rid = int(partes[1])
                except ValueError:
                    continue
                achados.setdefault(rid, {})[partes[2].lower()] = f"{partes[3]}:{partes[4]}"
    finally:
        s.close()
    return achados

class Rover:
    """Um Rover na rede: câmera (vídeo e ajustes), motores e giroscópio.

    robo_id      número do robô (ROBO_ID nos firmwares)
    ip_camera    "192.168.0.23" ou "192.168.0.23:81"; None = achar pelos anúncios
    ip_cerebro   "192.168.0.24" ou "192.168.0.24:4210"; None = achar pelos anúncios
    espera       segundos esperando os anúncios
    video        False para não abrir o vídeo (só motores e giroscópio)
    """

    def __init__(self, robo_id=1, ip_camera=None, ip_cerebro=None, espera=5.0, video=True):
        self.robo_id = robo_id
        self.camera = self._com_porta(ip_camera, 81) if ip_camera else None
        self.cerebro = self._com_porta(ip_cerebro, PORTA_COMANDO) if ip_cerebro else None
        if self.camera is None or self.cerebro is None:
            self._descobrir(espera, precisa_camera=video)

        self._ativo = True
        self._trava = threading.Lock()

        # vídeo
        self._quadro, self._num_quadro, self._instante = None, 0, 0.0
        self._fps, self._contagem, self._t_fps = 0.0, 0, time.time()
        self._thread_video = None
        if video and self.camera:
            self._thread_video = threading.Thread(target=self._ler_video, daemon=True)
            self._thread_video.start()

        # motores
        self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._cmd = (0.0, 0.0)
        self._t_cmd = 0.0
        self.validade_comando = 0.5      # s: sem mover() por mais que isso, o Rover para sozinho
        self.v_max, self.w_max = 0.4, 3.0

        # giroscópio / telemetria
        self._tele = None
        self._t_tele = 0.0
        self._angulo = 0.0
        self._ms_anterior = None
        self._thread_tele = threading.Thread(target=self._ler_telemetria, daemon=True)
        self._thread_tele.start()
        self._thread_cmd = threading.Thread(target=self._manter_comando, daemon=True)
        self._thread_cmd.start()

        self.mover(0.0, 0.0)             # o cérebro passa a mandar a telemetria para este PC

    # conexão
    @staticmethod
    def _com_porta(endereco, porta):
        return endereco if ":" in endereco else f"{endereco}:{porta}"

    def _descobrir(self, espera, precisa_camera):
        fim = time.time() + espera
        while time.time() < fim:
            achado = procurar_rovers(min(1.5, max(0.2, fim - time.time()))).get(self.robo_id, {})
            self.camera = self.camera or achado.get("camera")
            self.cerebro = self.cerebro or achado.get("cerebro")
            if self.cerebro and (self.camera or not precisa_camera):
                return
        falta = [n for n, e in (("cérebro", self.cerebro), ("câmera", self.camera if precisa_camera else 1)) if not e]
        raise ConnectionError(
            f"Rover {self.robo_id}: não achei {' nem '.join(falta)} em {espera:g} s. "
            "O PC está na mesma rede do robô? A rede isola os aparelhos (rede da universidade)? "
            "O OLED da câmera mostra os IPs: dá para passar ip_camera=... e ip_cerebro=... direto.")

    def fechar(self):
        """Para os motores e encerra as conexões."""
        if not self._ativo:
            return
        self.parar()
        time.sleep(0.05)
        self._ativo = False
        self._udp.close()

    def __enter__(self):
        return self

    def __exit__(self, *erro):
        self.fechar()

    def __del__(self):
        try:
            self.fechar()
        except Exception:
            pass

    def __repr__(self):
        return f"Rover({self.robo_id}, camera={self.camera}, cerebro={self.cerebro})"

    # câmera: quadros
    def _ler_video(self):
        url = f"http://{self.camera}/stream"
        while self._ativo:
            try:
                with _SEM_PROXY.open(url, timeout=3) as resposta:
                    dados = b""
                    while self._ativo:
                        pedaco = resposta.read1(65536)          # o que já chegou, sem esperar encher
                        if not pedaco:
                            break
                        dados += pedaco
                        fim = dados.rfind(b"\xff\xd9")
                        if fim < 0:
                            continue
                        inicio = dados.rfind(b"\xff\xd8", 0, fim)
                        jpeg, dados = (dados[inicio:fim + 2] if inicio >= 0 else None), dados[fim + 2:]
                        if jpeg is None:
                            continue
                        img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                        if img is not None:
                            self._guardar(img)
                        if len(dados) > 2_000_000:
                            dados = b""
            except (OSError, ValueError):
                pass
            if self._ativo:
                time.sleep(0.5)                                   # caiu: tenta de novo

    def _guardar(self, img):
        agora = time.time()
        with self._trava:
            self._quadro, self._instante = img, agora
            self._num_quadro += 1
            self._contagem += 1
            if agora - self._t_fps >= 1.0:
                self._fps = self._contagem / (agora - self._t_fps)
                self._contagem, self._t_fps = 0, agora

    def quadro(self, novo=True, espera=1.0):
        """Imagem BGR (numpy) mais nova da câmera, ou None se nada chegou em `espera` s.

        novo=True espera um quadro que ainda não tenha sido entregue (bom para o laço de controle:
        cada volta processa uma imagem diferente). novo=False devolve o último na hora.
        """
        limite = time.time() + espera
        while True:
            with self._trava:
                if self._quadro is not None and (not novo or self._num_quadro != getattr(self, "_entregue", -1)):
                    self._entregue = self._num_quadro
                    return self._quadro.copy()
            if time.time() >= limite:
                return None
            time.sleep(0.003)

    def ler(self):
        """Igual ao cv2.VideoCapture.read(): devolve (ok, quadro)."""
        q = self.quadro()
        return q is not None, q

    @property
    def fps(self):
        """Quadros por segundo que estão chegando ao PC."""
        return self._fps

    @property
    def idade_quadro(self):
        """Segundos desde que o último quadro chegou (cresce se o vídeo travar)."""
        return time.time() - self._instante if self._instante else float("inf")

    # câmera: ajustes
    def _get(self, caminho, timeout=2.0):
        host = self.camera.split(":")[0]
        with _SEM_PROXY.open(f"http://{host}/{caminho}", timeout=timeout) as r:
            return r.read().decode()

    def status_camera(self):
        """Ajustes atuais da câmera (dict), lidos do firmware."""
        return json.loads(self._get("status"))

    def configurar_camera(self, **ajustes):
        """Muda ajustes da câmera. Nomes em português ou os do firmware, por exemplo:

            rover.configurar_camera(resolucao="QVGA", qualidade=12, brilho=1, saturacao=0)
            rover.configurar_camera(balanco_branco=0, exposicao_auto=0, exposicao=300)
            rover.configurar_camera(flash=1)

        resolucao: nome (QQVGA, QVGA, CIF, VGA, ...) ou número; qualidade: 10 (melhor) a 63;
        brilho, contraste, saturacao, nitidez, nivel_exposicao: -2 a 2;
        balanco_branco, exposicao_auto, ganho_auto, espelhar, virar, flash: 0 ou 1;
        exposicao: 0 a 1200 (com exposicao_auto=0); ganho: 0 a 30 (com ganho_auto=0).
        """
        for nome, valor in ajustes.items():
            var = AJUSTES.get(nome, nome)
            if var == "framesize" and isinstance(valor, str):
                valor = RESOLUCOES[valor.upper()]
            if isinstance(valor, bool):
                valor = int(valor)
            consulta = urllib.parse.urlencode({"var": var, "val": int(valor)})
            try:
                self._get(f"control?{consulta}")
            except urllib.error.HTTPError as e:
                raise ValueError(f"a câmera recusou {nome}={valor}") from e

    def flash(self, ligado=True):
        """Liga ou desliga o LED branco da ESP32-CAM."""
        self.configurar_camera(flash=int(bool(ligado)))

    # motores
    def mover(self, v, w):
        """Avanço v (m/s, > 0 = frente) e giro w (rad/s, > 0 = esquerda).

        O comando é repetido sozinho (o cérebro para se ficar 300 ms sem ouvir nada),
        mas só por `validade_comando` segundos: se o seu programa travar, o Rover para.
        """
        v = max(-self.v_max, min(self.v_max, float(v)))
        w = max(-self.w_max, min(self.w_max, float(w)))
        with self._trava:
            self._cmd, self._t_cmd = (v, w), time.time()
        self._enviar(v, w)

    def mover_por(self, v, w, segundos):
        """Anda com (v, w) por `segundos` e para. Bloqueia até terminar (bom para testes rápidos)."""
        fim = time.time() + segundos
        while time.time() < fim:
            self.mover(v, w)
            time.sleep(min(0.05, max(0.0, fim - time.time())))
        self.parar()

    def parar(self):
        """Para os dois motores na hora."""
        with self._trava:
            self._cmd, self._t_cmd = (0.0, 0.0), time.time()
        self._enviar(0.0, 0.0)

    def _enviar(self, v, w):
        if not self.cerebro:
            return
        host, porta = self.cerebro.split(":")
        try:
            self._udp.sendto(f"C,{v:.3f},{w:.3f}".encode(), (host, int(porta)))
        except OSError:
            pass

    def _manter_comando(self):
        while self._ativo:
            time.sleep(0.1)
            with self._trava:
                (v, w), t = self._cmd, self._t_cmd
            if time.time() - t > self.validade_comando:
                v = w = 0.0
            if self._ativo:
                self._enviar(v, w)

    # giroscópio
    def _ler_telemetria(self):
        try:
            s = _socket_udp(PORTA_TELEMETRIA)
        except OSError:
            return
        host_cerebro = self.cerebro.split(":")[0] if self.cerebro else None
        while self._ativo:
            try:
                dados, (ip, _) = s.recvfrom(256)
            except socket.timeout:
                continue
            except OSError:
                break
            if host_cerebro and ip != host_cerebro:
                continue                                   # telemetria de outro robô
            p = dados.decode(errors="ignore").strip().split(",")
            if len(p) != 7 or p[0] != "T":
                continue
            try:
                ms, w_med, w_ped, v = int(p[1]), float(p[2]), float(p[3]), float(p[4])
                pwm_e, pwm_d = int(p[5]), int(p[6])
            except ValueError:
                continue
            with self._trava:
                if self._ms_anterior is not None and 0 < ms - self._ms_anterior < 500:
                    self._angulo += w_med * (ms - self._ms_anterior) / 1000.0
                self._ms_anterior = ms
                self._tele = dict(ms=ms, w_medido=w_med, w_pedido=w_ped, v=v, pwm_esq=pwm_e, pwm_dir=pwm_d)
                self._t_tele = time.time()
        s.close()

    def giroscopio(self):
        """Última telemetria do cérebro (dict) ou None:
        ms, w_medido (rad/s), w_pedido (rad/s), v (m/s), pwm_esq, pwm_dir (-255 a 255), idade (s), angulo (rad).
        """
        
        with self._trava:
            if self._tele is None:
                return None
            return dict(self._tele, idade=time.time() - self._t_tele, angulo=self._angulo)

    def giro(self):
        """Giro medido pelo giroscópio, em rad/s (> 0 = girando para a esquerda). None sem telemetria."""
        t = self.giroscopio()
        return None if t is None or t["idade"] > 0.5 else t["w_medido"]

    def angulo(self, graus=False):
        """Quanto o Rover girou desde zerar_angulo(), integrando o giroscópio (deriva devagar)."""
        with self._trava:
            a = self._angulo
        return math.degrees(a) if graus else a

    def zerar_angulo(self):
        with self._trava:
            self._angulo = 0.0
