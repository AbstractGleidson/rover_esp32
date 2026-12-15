# Rover ESP32

Robô do Minicurso de Visão Computacional para Robótica (LARA · VipLab · UFPI).

Duas placas no robô e um programa em Python no PC:

| Parte | Pasta | O que faz |
| --- | --- | --- |
| Câmera (ESP32-CAM) | `src/vision_firmware` | vídeo MJPEG na porta 81, ajustes da câmera na porta 80, OLED com os IPs |
| Cérebro (ESP32 DevKit) | `src/controller_firmware` | motores (L298N), giroscópio (MPU-6050), laço interno de giro a 200 Hz, página de controle |
| PC | `src/server` | classe `Rover`: quadros da câmera, motores, giroscópio e ajustes da câmera |

## Instalar no PC

```bash
pip install -r requeriments.txt
pip install -e .            # opcional: permite "from server import Rover" de qualquer pasta
```

O PC precisa estar na **mesma rede Wi-Fi** do robô (2,4 GHz). Redes que isolam os aparelhos (como a da universidade) não funcionam: use um roteador próprio ou o hotspot do celular.

## Teste rápido

```bash
python exemplos/teste_rover.py          # W/A/S/D anda, espaço para, 1/2/3 muda a resolução, Q sai
```

## A classe Rover

```python
from server import Rover

with Rover(robo_id=1) as rover:                  # acha a câmera e o cérebro pelos anúncios
    quadro = rover.quadro()                       # imagem BGR (numpy) mais nova, ou None
    rover.mover(0.10, 0.5)                        # v em m/s (> 0 frente), w em rad/s (> 0 esquerda)
    print(rover.giro())                           # giro medido pelo giroscópio, rad/s
    rover.configurar_camera(resolucao="QVGA", brilho=1)
# ao sair do "with", o Rover para
```

Se a descoberta automática falhar, use os IPs que aparecem no OLED: `Rover(1, ip_camera="192.168.0.23", ip_cerebro="192.168.0.24")`.

### Câmera

| Método | O que faz |
| --- | --- |
| `quadro(novo=True, espera=1.0)` | imagem BGR mais nova; com `novo=True` espera um quadro ainda não entregue |
| `ler()` | igual ao `cv2.VideoCapture.read()`: `(ok, quadro)` |
| `fps`, `idade_quadro` | quadros por segundo chegando e há quanto tempo chegou o último |
| `configurar_camera(**ajustes)` | muda ajustes (tabela abaixo) |
| `status_camera()` | ajustes atuais (dict) |
| `flash(ligado=True)` | LED branco da ESP32-CAM |

| Ajuste | Valores |
| --- | --- |
| `resolucao` | `"QQVGA"` (160×120), `"QVGA"` (320×240), `"CIF"` (400×296), `"VGA"` (640×480), ... |
| `qualidade` | 10 (melhor) a 63 (menor e mais rápido) |
| `brilho`, `contraste`, `saturacao`, `nitidez`, `nivel_exposicao` | -2 a 2 |
| `balanco_branco`, `exposicao_auto`, `ganho_auto`, `espelhar`, `virar`, `flash` | 0 ou 1 |
| `exposicao` | 0 a 1200, com `exposicao_auto=0` |
| `ganho` | 0 a 30, com `ganho_auto=0` |

Para a segmentação por cor ficar estável, fixe o balanço de branco e a exposição depois de ajustar a imagem: `configurar_camera(balanco_branco=0, exposicao_auto=0, exposicao=300)`.

### Motores

| Método | O que faz |
| --- | --- |
| `mover(v, w)` | avanço (m/s) e giro (rad/s); limitado a `v_max` = 0,4 e `w_max` = 3,0 |
| `mover_por(v, w, segundos)` | anda por um tempo e para (bloqueia) |
| `parar()` | para na hora |

Segurança: o comando é repetido sozinho, mas só por `validade_comando` = 0,5 s depois do último `mover()`. Num laço de controle, chame `mover()` a cada quadro; se o programa travar, o Rover para.

### Giroscópio

| Método | O que faz |
| --- | --- |
| `giro()` | giro medido, em rad/s (> 0 = esquerda); `None` sem telemetria recente |
| `giroscopio()` | dict: `w_medido`, `w_pedido`, `v`, `pwm_esq`, `pwm_dir`, `ms`, `idade`, `angulo` |
| `angulo(graus=False)`, `zerar_angulo()` | quanto o Rover girou, integrando o giroscópio (deriva devagar) |

## Protocolo

| Canal | Porta | Mensagem |
| --- | --- | --- |
| anúncios (broadcast) | UDP 4211 | `ROVER,<id>,CAMERA,<ip>,81` e `ROVER,<id>,CEREBRO,<ip>,4210` |
| comandos | UDP 4210 | `C,v,w` (o cérebro para se ficar 300 ms sem comando) |
| telemetria | UDP 4212 | `T,ms,w_medido,w_pedido,v,pwmE,pwmD`, 50 vezes por segundo |
| vídeo | HTTP 81 | `/stream` (MJPEG) |
| ajustes da câmera | HTTP 80 | `/status` e `/control?var=NOME&val=NUMERO` |

## Firmwares

Antes de gravar, troque `WIFI_SSID`, `WIFI_SENHA` e `ROBO_ID` no topo dos dois `.ino`. O `ROBO_ID` deve ser o mesmo na câmera e no cérebro do mesmo robô.

- Câmera: placa "AI Thinker ESP32-CAM", Partition Scheme "Huge APP", bibliotecas "Adafruit SSD1306" e "Adafruit GFX Library".
- Cérebro: placa "ESP32 Dev Module", sem bibliotecas extras.
