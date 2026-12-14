"""
===============================================================================
 ESP32 SECUNDÁRIO - Leitura de consumo da rede e luminosidade (geração solar)
===============================================================================
 Projeto : Protótipo de usina hidrelétrica reversível (TCC)
 Placa   : ESP32 DevKit (ESP32-WROOM-32)
 Firmware: MicroPython
 IDE     : Thonny

 DESCRIÇÃO
 ---------
 Este código roda no ESP32 secundário. Ele:
   1. Lê 5 chaves digitais que representam as cargas do "Consumo Rede".
   2. Lê a luminosidade (lux) do sensor BH1750, que representa a
      "Geração Solar".
   3. Conecta-se como cliente (modo STA) ao Access Point do ESP32 principal.
   4. Envia as leituras ao ESP principal a cada 1 segundo, por HTTP GET.
   5. Acende o LED interno quando está conectado à rede da usina.

 O ESP principal recebe os dados na rota /consumo, guarda os valores e os
 disponibiliza ao dashboard pela rota /rede.

 LIGAÇÕES (conforme o esquemático)
 ---------------------------------
   Chave 1 -> GPIO35      Chave 4 -> GPIO18
   Chave 2 -> GPIO34      Chave 5 -> GPIO32
   Chave 3 -> GPIO19
     * Cada chave liga 3V3 ao pino. Um resistor de 330 ohms em série com um
       LED leva o pino ao GND, funcionando como pull-down.
     * Lógica ATIVA EM ALTO: chave fechada = 1, chave aberta = 0.
     * Os GPIO34 e GPIO35 são só de entrada e não possuem pull interno, por
       isso o pull-down externo do esquemático é necessário.

   BH1750 (I2C): SDA -> GPIO21, SCL -> GPIO22, VCC -> 3V3, GND -> GND,
                 ADDR -> GND (endereço 0x23).

   LED interno: GPIO2 (na maioria das placas ESP32 DevKit).

 PROTOCOLO DE COMUNICAÇÃO
 ------------------------
   GET /consumo?c=10110&w=60&lux=123.4

     c   : estado das 5 cargas, um dígito por carga (1 = ligada, 0 = desligada)
     w   : consumo total, somando a potência das cargas ligadas
     lux : luminosidade em lux (-1 se a leitura do sensor falhar)
===============================================================================
"""

from machine import Pin, I2C
import network
import socket
import time


# =============================================================================
# 1) CONFIGURAÇÕES (ajuste aqui, sem precisar mexer no resto do código)
# =============================================================================

# --- Rede (Access Point do ESP principal) ---
SSID = "UsinaReversivel"      # Nome da rede criada pelo ESP principal
SENHA = "12345678"                    # Senha do AP ("" se a rede for aberta)
SERVIDOR = "192.168.4.1"      # IP padrão de um ESP32 em modo Access Point
PORTA = 80                    # Porta HTTP do servidor do ESP principal

# --- Cargas de consumo ---
# Cada item: (pino do GPIO, potência da carga).
# A potência está na mesma escala do protótipo (ex.: MW) e é somada quando
# a chave está ligada. A ordem define a posição do dígito no campo "c".
CARGAS = [
    (35, 20),   # Carga 1
    (34, 20),   # Carga 2
    (19, 20),   # Carga 3
    (18, 20),   # Carga 4
    (32, 20),   # Carga 5
]

# --- Sensor BH1750 (I2C) ---
PINO_SDA = 21
PINO_SCL = 22
ENDERECO_BH1750 = 0x23        # ADDR em GND = 0x23 | ADDR em 3V3 = 0x5C

# --- LED interno (indicador de conexão) ---
PINO_LED = 2

# --- Temporização ---
INTERVALO_ENVIO_MS = 1000     # Período entre envios ao ESP principal
TIMEOUT_WIFI_MS = 10000       # Tempo máximo esperando a conexão Wi-Fi
TIMEOUT_SOCKET_S = 3          # Tempo máximo de uma requisição HTTP
FALHAS_PARA_REINICIAR_WIFI = 5  # Falhas seguidas de envio antes de reconectar

# --- Mensagens no Shell do Thonny (coloque False para silenciar) ---
DEBUG = True


# =============================================================================
# 2) INICIALIZAÇÃO DO HARDWARE
# =============================================================================

# LED interno: começa apagado e só acende quando a rede estiver conectada.
led = Pin(PINO_LED, Pin.OUT)
led.value(0)

# Entradas digitais das cargas. Sem pull interno: o pull-down é externo
# (resistor de 330 ohms + LED para o GND, conforme o esquemático).
entradas = [(Pin(pino, Pin.IN), potencia) for pino, potencia in CARGAS]

# Barramento I2C 0 a 100 kHz (velocidade padrão e estável para o BH1750).
i2c = I2C(0, scl=Pin(PINO_SCL), sda=Pin(PINO_SDA), freq=100000)

# Interface Wi-Fi em modo estação (cliente).
wlan = network.WLAN(network.STA_IF)
wlan.active(True)
try:
    # Desliga a economia de energia do Wi-Fi para a conexão ficar mais estável.
    wlan.config(pm=network.WLAN.PM_NONE)
except Exception:
    pass  # Algumas versões de firmware não têm esta opção


# =============================================================================
# 3) FUNÇÕES AUXILIARES
# =============================================================================

def log(*args):
    """Imprime no Shell somente se DEBUG estiver ativo."""
    if DEBUG:
        print(*args)


# ---------------------------- Sensor BH1750 ----------------------------------

def bh1750_iniciar():
    """
    Liga o BH1750 e o coloca em medição contínua de alta resolução.
    Retorna True se o sensor respondeu, False caso contrário.

    Comandos do BH1750:
      0x01 = Power On
      0x10 = Continuous High Resolution Mode (resolução de 1 lx, ~120 ms)
    """
    try:
        i2c.writeto(ENDERECO_BH1750, b'\x01')
        i2c.writeto(ENDERECO_BH1750, b'\x10')
        time.sleep_ms(180)  # Tempo da primeira medição ficar pronta
        return True
    except OSError:
        return False


def bh1750_ler_lux():
    """
    Lê a luminosidade em lux.
    Retorna -1 se houver falha na comunicação com o sensor.

    O sensor devolve 2 bytes (valor bruto). Conforme o datasheet, o valor
    em lux é o valor bruto dividido por 1,2.
    """
    try:
        dados = i2c.readfrom(ENDERECO_BH1750, 2)
        bruto = (dados[0] << 8) | dados[1]
        return bruto / 1.2
    except OSError:
        return -1


# ------------------------------ Cargas ---------------------------------------

def ler_cargas():
    """
    Lê as 5 chaves e retorna (estados, consumo_total):
      estados       -> string com um dígito por carga, ex.: "10110"
      consumo_total -> soma da potência das cargas ligadas
    """
    estados = ""
    consumo_total = 0
    for pino, potencia in entradas:
        if pino.value():
            estados += "1"
            consumo_total += potencia
        else:
            estados += "0"
    return estados, consumo_total


# ------------------------------- Wi-Fi ---------------------------------------

def conectar_wifi():
    """
    Garante que o ESP está conectado ao Access Point do ESP principal.
    Enquanto tenta conectar, o LED interno pisca. Depois de conectado, fica
    aceso. Se a conexão cair, o LED apaga e uma nova tentativa é feita.
    Retorna True se está conectado.
    """
    if wlan.isconnected():
        led.value(1)
        return True

    log("Conectando ao Wi-Fi:", SSID)
    led.value(0)
    wlan.connect(SSID, SENHA)

    inicio = time.ticks_ms()
    while not wlan.isconnected():
        if time.ticks_diff(time.ticks_ms(), inicio) > TIMEOUT_WIFI_MS:
            log("Tempo esgotado ao conectar.")
            led.value(0)
            return False
        led.value(not led.value())   # Pisca enquanto tenta conectar
        time.sleep_ms(200)

    led.value(1)
    log("Conectado. IP:", wlan.ifconfig()[0])
    return True


def reiniciar_wifi():
    """Derruba e refaz a interface Wi-Fi quando há falhas seguidas."""
    log("Reiniciando Wi-Fi....")
    led.value(0)
    try:
        wlan.disconnect()
    except Exception:
        pass
    wlan.active(False)
    time.sleep_ms(500)
    wlan.active(True)


# ------------------------------- Envio ---------------------------------------

def enviar_dados(estados, consumo, lux):
    """
    Envia as leituras ao ESP principal por HTTP GET usando socket puro
    (não depende de bibliotecas externas como urequests).

    Retorna True se o ESP principal respondeu com sucesso (HTTP 200).
    """
    caminho = "/consumo?c={}&w={}&lux={:.1f}".format(estados, consumo, lux)
    pedido = "GET {} HTTP/1.0\r\nHost: {}\r\n\r\n".format(caminho, SERVIDOR)

    s = None
    try:
        endereco = socket.getaddrinfo(SERVIDOR, PORTA)[0][-1]
        s = socket.socket()
        s.settimeout(TIMEOUT_SOCKET_S)
        s.connect(endereco)
        s.send(pedido.encode())

        # Lê só o começo da resposta, que contém o código de status HTTP.
        resposta = s.recv(64)
        return b"200" in resposta
    except OSError as erro:
        log("Falha ao enviar:", erro)
        return False
    finally:
        # Sempre fecha o socket para não esgotar os recursos do ESP.
        if s is not None:
            s.close()


# =============================================================================
# 4) TESTE INICIAL (aparece no Shell do Thonny ao ligar)
# =============================================================================

log("=== ESP secundário: consumo + BH1750 ===")

dispositivos = i2c.scan()
log("Dispositivos I2C encontrados:", [hex(d) for d in dispositivos])

sensor_ok = ENDERECO_BH1750 in dispositivos and bh1750_iniciar()
if sensor_ok:
    log("BH1750 OK")
else:
    log("BH1750 NAO encontrado. Confira SDA, SCL, VCC, GND e ADDR.")

log("Cargas:", ler_cargas())
log("=========================================")


# =============================================================================
# 5) LOOP PRINCIPAL
# =============================================================================

falhas_seguidas = 0
proximo_envio = time.ticks_ms()

while True:
    # Aguarda o momento do próximo envio sem travar com sleep longo.
    if time.ticks_diff(time.ticks_ms(), proximo_envio) < 0:
        time.sleep_ms(20)
        continue
    proximo_envio = time.ticks_add(time.ticks_ms(), INTERVALO_ENVIO_MS)

    # 5.1) Garante a conexão com o Access Point (e atualiza o LED).
    if not conectar_wifi():
        continue

    # 5.2) Lê as chaves de consumo.
    estados, consumo = ler_cargas()

    # 5.3) Lê o sensor de luz. Se ele falhou, tenta reiniciá-lo.
    if not sensor_ok:
        sensor_ok = bh1750_iniciar()
    lux = bh1750_ler_lux() if sensor_ok else -1
    if lux < 0:
        sensor_ok = False  # Força nova inicialização no próximo ciclo

    # 5.4) Envia ao ESP principal.
    if enviar_dados(estados, consumo, lux):
        falhas_seguidas = 0
        log("OK  c={} w={} lux={:.1f}".format(estados, consumo, lux))
    else:
        falhas_seguidas += 1
        log("Falha de envio ({} seguidas)".format(falhas_seguidas))
        if falhas_seguidas >= FALHAS_PARA_REINICIAR_WIFI:
            reiniciar_wifi()
            falhas_seguidas = 0
