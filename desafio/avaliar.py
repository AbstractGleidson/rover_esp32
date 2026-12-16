"""Juiz automático, no estilo LeetCode.

    python avaliar.py script            # todos os desafios
    python avaliar.py script -n 3 -v    # só o 3, mostrando a janela
"""
import argparse
import copy
import importlib
import math

import cv2
import numpy as np

from mundo import ALT, DT, LARG, Mundo, Objeto


def simular(sol, mundo, segundos, ver=False):
    """Roda o laço da solução; devolve a lista de (t, distância, ângulo, v, w) do alvo (objeto 0)."""
    cfg = copy.deepcopy(sol.CONFIG)
    cfg.update(cor="vermelho", forma="circulo", h_parada=0.25)
    ctrl, hist = sol.Controlador(cfg), []
    while mundo.t < segundos:
        img = mundo.quadro()
        v, w = ctrl.passo(sol.detectar(img, cfg), LARG, ALT, DT)
        mundo.mover(v, w)
        hist.append((mundo.t, *mundo.relativo(mundo.objetos[0]), mundo.v, mundo.w))
        if ver:
            cv2.imshow("simulador", img)
            cv2.waitKey(int(DT * 1000))
    return hist


def final(hist, segundos=2.0):
    return [h for h in hist if h[0] > hist[-1][0] - segundos]


def funcoes(sol, ver):
    cfg = copy.deepcopy(sol.CONFIG)
    casos = []
    formas = ("circulo", "quadrado", "triangulo")
    for alvo in formas:
        cfg.update(cor="vermelho", forma=alvo)
        certo = all((sol.detectar(Mundo([Objeto(0.6, 0.1, f)]).quadro(), cfg) is not None) == (f == alvo)
                    for f in formas)
        casos.append((f"detecta só {alvo}", certo))
    p = sol.PID(2.0)
    casos.append(("PID: termo P", abs(p.atualizar(1.0, 0.5, 0.1) - 1.0) < 1e-6))
    casos.append(("PID: saturação", abs(sol.PID(10, limite=1.0).atualizar(1, 0, 0.1) - 1.0) < 1e-6))
    p = sol.PID(0, ki=1.0, limite=0.5)
    for _ in range(100):
        p.atualizar(1, 0, 0.1)
    casos.append(("PID: integral com anti-windup", 0 < p.integral < 1.0))
    p = sol.PID(0, kd=1.0)
    p.atualizar(0, 0, 0.1)
    sem_chute = abs(p.atualizar(5, 0, 0.1)) < 1e-6
    casos.append(("PID: D sobre a medida", sem_chute and abs(p.atualizar(5, 1, 0.1) + 10) < 1e-6))
    return casos


def n1(sol, ver):
    casos = []
    for ang in (2.0, -2.0, 3.0):
        h = simular(sol, Mundo([Objeto(1.0, ang)]), 14, ver)
        casos.append((f"acha alvo a {math.degrees(ang):+.0f} graus", any(abs(x[2]) < 0.3 for x in h)))
    return casos


def n2(sol, ver):
    casos = []
    for ang in (0.45, -0.45, 0.2):
        h = simular(sol, Mundo([Objeto(1.0, ang)]), 7, ver)
        casos.append((f"centraliza de {math.degrees(ang):+.0f} graus", all(abs(x[2]) < 0.055 for x in final(h))))
    return casos


def parou_em_50(h):
    return all(abs(x[1] - 0.5) <= 0.05 and abs(x[3]) < 0.02 for x in final(h))


def n3(sol, ver):
    return [(f"para a 50 cm partindo de {d} m", parou_em_50(simular(sol, Mundo([Objeto(d, a)]), 20, ver)))
            for d, a in ((1.2, 0.0), (1.5, 0.3), (0.3, -0.2))]


def n4(sol, ver):
    casos = []
    for forma, lado in (("quadrado", 1), ("triangulo", -1)):
        m = Mundo([Objeto(1.2, -0.25 * lado), Objeto(0.8, 0.25 * lado, forma, tam=0.14)])
        casos.append((f"ignora {forma} maior", parou_em_50(simular(sol, m, 20, ver))))
    return casos


def n5(sol, ver):
    def roteiro(m):
        o = m.objetos[0]
        if 3 < m.t < 16:
            o.y += 0.08 * DT                                 # anda de lado e se afasta
            o.x += 0.03 * DT
        o.visivel = not 9 < m.t < 11                        # 2 s atrás de uma caixa
    h = simular(sol, Mundo([Objeto(0.7, 0.0)], roteiro), 24, ver)
    dentro = np.mean([abs(x[2]) < 0.35 and abs(x[1] - 0.5) < 0.2 for x in h if x[0] > 3])
    return [("acompanha em 80% do tempo", dentro >= 0.8),
            ("alvo centrado no fim", all(abs(x[2]) < 0.35 for x in final(h)))]


DESAFIOS = [("0. Funções", funcoes, 0), ("1. Achar", n1, 10), ("2. Centralizar", n2, 20),
            ("3. Aproximar", n3, 25), ("4. Impostor", n4, 25), ("5. Seguir", n5, 20)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("solucao", help="nome do seu arquivo: script")
    ap.add_argument("-n", type=int, help="número do desafio")
    ap.add_argument("-v", action="store_true", help="mostrar o simulador")
    a = ap.parse_args()
    sol = importlib.import_module(a.solucao.removesuffix(".py"))
    total = maximo = 0
    for i, (nome, teste, pontos) in enumerate(DESAFIOS):
        if a.n is not None and i != a.n:
            continue
        try:
            casos = teste(sol, a.v)
        except Exception as e:
            casos = [(f"erro: {type(e).__name__}: {e}", False)]
        ok = sum(c[1] for c in casos)
        nota = round(pontos * ok / len(casos))
        total, maximo = total + nota, maximo + pontos
        print(f"\n{nome}  [{ok}/{len(casos)}]" + (f"  {nota}/{pontos} pts" if pontos else ""))
        for desc, passou in casos:
            print(f"   {'ok ' if passou else 'X  '} {desc}")
    print(f"\nTOTAL: {total}/{maximo}")


if __name__ == "__main__":
    main()
