# Desafio final: seguir um objeto com visão e PID

Minicurso de Visão Computacional (LARA, UFPI). Rode os comandos dentro desta pasta, `desafio/`.
A classe `Rover` dos ESP32 é a de `../src/server/`.

0. Instale: `pip install -r requirements.txt`
1. Complete os TODO de `script.py`.
2. Teste no simulador: `python avaliar.py script` (`-n 3 -v` roda um desafio com janela).
3. No rover: `python executar.py script pi --host <IP> --modo ver`, depois `giro` e `completo`.

| # | Desafio | Alvo | Pontos |
|---|---|---|---|
| 0 | Funções (detector e PID) | - | treino |
| 1 | Achar | parado, fora da vista | 10 |
| 2 | Centralizar | parado | 20 |
| 3 | Aproximar até a distância de parada | parado | 25 |
| 4 | Ignorar o impostor maior | parado | 25 |
| 5 | Seguir, com oclusão de 2 s | em movimento | 20 |

## Calibração (no rover, com o alvo parado)

1. Faixas HSV em `CONFIG`, com a luz da sala.
2. `h_parada`: ponha o alvo na distância de parada (50 cm; 60 cm no Raspberry, com o alvo no chão), rode `--modo ver` e copie o `h/alt` da tela.
3. Zona morta (`zona_e`, `zona_z`) e ganhos: `giro` primeiro, `completo` depois.

O avaliador usa o próprio `h_parada` do simulador: calibrar para o rover não muda a sua nota.

## Na pista

| # | Montagem | Passa se |
|---|---|---|
| 1 | Alvo a 1 m, atrás do rover | encontra em uma volta |
| 2 | Alvo a 1 m, ~25 graus para o lado | centraliza e fica 2 s |
| 3 | Alvo a 1,5 m, à frente | para na distância de calibração do rover (50 ou 60 cm), +/- 5 cm |
| 4 | Alvo e um quadrado vermelho maior | vai até o alvo |
| 5 | Alvo andando, some por 2 s | recupera e continua |

## Rede

O notebook precisa alcançar o rover. Raspberry: `--host <IP>` (o professor informa). ESP32: `--camera <IP> --cerebro <IP>`.
