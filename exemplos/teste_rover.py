"""
teste_rover.py — confere tudo do Rover de uma vez: vídeo, motores, giroscópio e ajustes da câmera.

    python exemplos/teste_rover.py              # acha o Rover 1 sozinho
    python exemplos/teste_rover.py --id 2
    python exemplos/teste_rover.py --camera 192.168.0.23 --cerebro 192.168.0.24

Teclas (com a janela do vídeo selecionada):
    W/S  frente/ré        A/D  gira esquerda/direita       espaço  parar
    1/2/3  resolução QQVGA / QVGA / VGA                    +/-  brilho
    F  flash               Z  zera o ângulo                 Q ou Esc  sair
"""
import argparse
import os
import sys

import cv2

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))   # roda sem instalar o pacote
from server import Rover

ap = argparse.ArgumentParser()
ap.add_argument("--id", type=int, default=1)
ap.add_argument("--camera")
ap.add_argument("--cerebro")
args = ap.parse_args()

V, W = 0.15, 1.2
with Rover(args.id, ip_camera=args.camera, ip_cerebro=args.cerebro) as rover:
    print(rover)
    try:
        print("câmera:", rover.status_camera())
    except Exception as e:
        print("não consegui ler os ajustes da câmera (firmware antigo, sem a porta 80?):", e)
    brilho, flash = 0, False
    v = w = 0.0
    while True:
        quadro = rover.quadro()
        if quadro is None:
            print("sem vídeo há 1 s...")
            continue
        g = rover.giroscopio()
        linhas = [f"{quadro.shape[1]}x{quadro.shape[0]}  {rover.fps:4.1f} q/s",
                  f"pedido  v={v:+.2f} m/s  w={w:+.2f} rad/s"]
        if g:
            linhas.append(f"giro medido {g['w_medido']:+.2f} rad/s  angulo {rover.angulo(graus=True):+6.1f} graus")
            linhas.append(f"pwm E {g['pwm_esq']:+4d}  D {g['pwm_dir']:+4d}")
        else:
            linhas.append("sem telemetria do cerebro")
        for i, txt in enumerate(linhas):
            cv2.putText(quadro, txt, (6, 16 + 16 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1, cv2.LINE_AA)
        cv2.imshow("Rover", quadro)

        tecla = cv2.waitKey(1) & 0xFF
        if tecla in (ord("q"), 27):
            break
        elif tecla == ord("w"): v, w = V, 0.0
        elif tecla == ord("s"): v, w = -V, 0.0
        elif tecla == ord("a"): v, w = 0.0, W
        elif tecla == ord("d"): v, w = 0.0, -W
        elif tecla == ord(" "): v, w = 0.0, 0.0
        elif tecla in (ord("1"), ord("2"), ord("3")):
            rover.configurar_camera(resolucao={"1": "QQVGA", "2": "QVGA", "3": "VGA"}[chr(tecla)])
        elif tecla in (ord("+"), ord("=")): brilho = min(2, brilho + 1); rover.configurar_camera(brilho=brilho)
        elif tecla == ord("-"): brilho = max(-2, brilho - 1); rover.configurar_camera(brilho=brilho)
        elif tecla == ord("f"): flash = not flash; rover.flash(flash)
        elif tecla == ord("z"): rover.zerar_angulo()
        rover.mover(v, w)            # repete o comando a cada volta: se o programa travar, o Rover para
cv2.destroyAllWindows()
