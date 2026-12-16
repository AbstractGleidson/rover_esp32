"""Roda a sua solução num rover de verdade.

    python executar.py script pi --host <IP> --modo ver
    python executar.py script esp32 --camera <IP> --cerebro <IP> --modo giro

Modos: ver (não move), giro (só gira), completo (gira e anda).
Os motores começam DESLIGADOS: espaço liga/desliga, Q sai.
"""
import argparse
import importlib
import time

import cv2

import rovers


def ler_argumentos():
    ap = argparse.ArgumentParser()
    ap.add_argument("solucao", help="nome do seu arquivo: script")
    ap.add_argument("rover", choices=["esp32", "pi"])
    ap.add_argument("--modo", choices=["ver", "giro", "completo"], default="ver")
    ap.add_argument("--h-parada", type=float, help="substitui CONFIG['h_parada'] neste rover")
    ap.add_argument("--kp-giro", type=float, help="ganho P do giro deste rover")
    ap.add_argument("--host", help="IP do Raspberry (obrigatório com pi)")
    ap.add_argument("--id", type=int, default=1, help="número do rover ESP32")
    ap.add_argument("--camera", help="IP da ESP32-CAM (necessário em outra sub-rede)")
    ap.add_argument("--cerebro", help="IP do cérebro ESP32")
    args = ap.parse_args()
    if args.rover == "pi" and not args.host:
        ap.error("informe --host <IP do Raspberry>")
    return args


def desenhar(quadro, deteccao, ligado, v, w):
    """Mostra o que o programa está vendo e decidindo."""
    texto = f"{'LIGADO' if ligado else 'parado'} v={v:+.2f} w={w:+.2f}"
    if deteccao:
        x = int(deteccao["u"] - deteccao["w"] / 2)
        y = int(deteccao["v"] - deteccao["h"] / 2)
        canto = (x + int(deteccao["w"]), y + int(deteccao["h"]))
        cv2.rectangle(quadro, (x, y), canto, (0, 255, 0), 2)
        texto += f" h/alt={deteccao['h'] / quadro.shape[0]:.2f}"
    cv2.putText(quadro, texto, (5, 20), 0, 0.6, (0, 255, 255), 2)
    cv2.imshow("rover", quadro)


def main():
    args = ler_argumentos()
    solucao = importlib.import_module(args.solucao.removesuffix(".py"))
    cfg = solucao.CONFIG
    if args.h_parada:
        cfg["h_parada"] = args.h_parada
    if args.kp_giro:
        cfg["giro"]["kp"] = args.kp_giro
    if args.rover == "esp32":
        rover = rovers.esp32(args.id, args.camera, args.cerebro)
    else:
        rover = rovers.RoverPi(args.host)

    controlador = solucao.Controlador(cfg)
    ligado, instante_anterior, ultimo_registro = False, None, 0.0
    try:
        while True:
            quadro = rover.quadro()
            if quadro is None:                       # sem vídeo: nunca andar às cegas
                rover.parar()
                instante_anterior = None
                print("sem vídeo")
                continue
            agora = time.perf_counter()
            dt = 0.0 if instante_anterior is None else agora - instante_anterior
            instante_anterior = agora

            altura, largura = quadro.shape[:2]
            deteccao = solucao.detectar(quadro, cfg)
            v, w = controlador.passo(deteccao, largura, altura, dt)
            if args.modo == "giro":
                v = 0.0
            if ligado:
                rover.mover(v, w)
            desenhar(quadro, deteccao, ligado, v, w)
            if agora - ultimo_registro >= 1.0:       # uma linha por segundo no terminal
                ultimo_registro = agora
                onde = "sem alvo" if deteccao is None else f"erro {(deteccao['u'] - largura / 2) / (largura / 2):+.2f}"
                print(f"{'LIGADO' if ligado else 'parado'} {onde} v={v:+.2f} w={w:+.2f}", flush=True)

            tecla = cv2.waitKey(1) & 0xFF
            if tecla == ord("q"):
                break
            if tecla == ord(" ") and args.modo != "ver":
                ligado = not ligado
                controlador = solucao.Controlador(cfg)   # recomeça sem memória
                rover.parar()
    finally:
        rover.fechar()


if __name__ == "__main__":
    main()
