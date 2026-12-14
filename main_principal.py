"""
Usina hidrelétrica reversível - firmware do ESP32 principal (MicroPython)
=========================================================================

Protótipo de usina hidrelétrica reversível desenvolvido como Trabalho de Conclusão
de Curso (TCC). Quando há sobra de geração solar, uma bomba leva a água do
reservatório inferior ao superior (armazenamento de energia). Quando o consumo supera
a geração solar, a água do reservatório superior é liberada pelas comportas
(válvulas solenoides) e move os geradores, com uma bomba de pressão reforçando o fluxo.

Arquitetura
-----------
* ESP32 principal (este arquivo): lê sensores e tensões, decide e aciona as saídas,
  cria a rede WiFi "UsinaReversivel" (Access Point) e serve o dashboard web.
* ESP32 secundário: lê 5 chaves (cargas) e o sensor de luminosidade BH1750 e envia os
  dados ao principal por HTTP GET (rota /consumo) a cada 1 s.
* Dashboard (index.html): página armazenada na memória flash da placa. Consulta /data
  e /rede a cada 1 s e envia comandos por /cmd.

Modos de operação
-----------------
* Manual: cada saída (bomba, comportas, bomba de pressão) é ligada por tempo limitado
  (TEMPO_MAX_MANUAL_S), sem considerar o consumo. As leituras continuam ativas.
* Automático: as saídas são decididas a partir da luminosidade, das chaves de consumo
  e dos sensores de nível, conforme as regras abaixo.
O sistema sempre inicia em modo manual, com todas as saídas desligadas.

Regras do modo automático (unidade: MW)
---------------------------------------
* Geração solar G = lux / lux de referência x 100 MW (limitada a 100 MW).
* Consumo C = 20 MW por chave ligada. A bomba principal consome 10 MW.
* Bombeamento: liga se G > C + 10 MW e o reservatório superior não está cheio
  (estados QUASE VAZIO ou INTERMEDIARIO). Cheio, o bombeamento para.
* Geração hidrelétrica: ocorre quando C > G e há água no reservatório superior. Abre
  as comportas dos geradores habilitados no dashboard e liga a bomba de pressão, que
  só funciona com ao menos uma comporta aberta. Com os dois geradores habilitados, a
  comporta 1 abre primeiro e a 2 só abre quando o déficit (C - G) supera o limite
  configurado.
* Paradas de segurança: ESP secundário sem dados, sensor de luminosidade sem leitura
  ou sensores de nível incoerentes desligam todas as saídas.
* A bomba principal e as comportas nunca ficam acionadas ao mesmo tempo.

Potência dos geradores (informativa)
------------------------------------
Cada gerador converte a tensão lida em potência de forma linear: 12 V = 5 MW. A
potência hidrelétrica total é a soma dos dois geradores. Exemplo: 6,6 V + 4,5 V
resultam em 2,75 MW + 1,875 MW = 4,625 MW. Esse valor é apenas exibido; não altera
as decisões da automação.

Rotas HTTP
----------
/                         dashboard (index.html)
/data                     estado completo do sistema (JSON)
/cmd?cmd=...              comandos do dashboard (modo, geradores, ajustes e modo manual)
/rede                     últimos dados do ESP secundário (JSON: c, w, lux, online)
/consumo?c=..&w=..&lux=.. envio dos dados pelo ESP secundário

Mapa de pinos (GPIO)
--------------------
19  sensor de nível cheio           4   sensor de nível quase vazio
33  tensão do painel solar (ADC1)   34  tensão do gerador 1 (ADC1)
35  tensão do gerador 2 (ADC1)      25  relé 1 da bomba principal
26  relé 2 da bomba principal       5   comporta 1 (solenoide)
18  comporta 2 (solenoide)          32  bomba de pressão
2   LED embutido (Access Point no ar)

Arquivos associados
-------------------
index.html   dashboard servido pela placa
config.json  configurações ajustáveis pelo dashboard (gerado em tempo de execução)
boot.py      opcional: coloca as saídas em estado seguro logo após o reset
"""
import network  # WiFi (Access Point)
import socket  # servidor HTTP sobre sockets TCP
import json  # respostas do servidor e arquivo de configuração
import os  # sistema de arquivos (index.html)
import time  # temporização (ticks) e pausas
from machine import Pin, ADC  # entradas/saídas digitais e conversor analógico-digital

# ---------------------------------------------------------------------------
# CONFIGURAÇÃO DE REDE E ARQUIVOS
# ---------------------------------------------------------------------------
AP_SSID      = "UsinaReversivel"  # nome da rede WiFi criada pelo ESP32
AP_SENHA     = "12345678"  # senha da rede (mínimo de 8 caracteres)
ARQUIVO_HTML = "index.html"  # dashboard servido pela placa (memória flash)
ARQUIVO_CFG  = "config.json"  # ajustes feitos no dashboard, mantidos após reiniciar

# ---------------------------------------------------------------------------
# MAPEAMENTO DE PINOS (GPIO)
# ---------------------------------------------------------------------------
PINO_SENSOR_CHEIO       = 19  # sensor de nível cheio: contato ao GND; aberto = água passou do nível
PINO_SENSOR_QUASE_VAZIO = 4  # sensor de nível quase vazio: mesma lógica do sensor cheio
PINO_ADC_PAINEL   = 33  # tensão do painel solar (ADC1, funciona com o WiFi ligado)
PINO_ADC_GERADOR1 = 34  # tensão do gerador 1 (ADC1)
PINO_ADC_GERADOR2 = 35  # tensão do gerador 2 (ADC1)
PINO_RELE_1        = 25  # relé 1 da bomba principal (via optoacoplador, ativo em nível baixo)
PINO_RELE_2        = 26  # relé 2, em série com o primeiro como proteção (ativo em nível baixo)
PINO_COMPORTA_1    = 5  # MOSFET do solenoide da comporta 1: nível alto abre a válvula
PINO_COMPORTA_2    = 18  # MOSFET do solenoide da comporta 2: nível alto abre a válvula
PINO_BOMBA_PRESSAO = 32  # MOSFET da bomba de pressão: nível alto liga
PINO_LED           = 2  # LED embutido: aceso quando o Access Point está no ar

# ---------------------------------------------------------------------------
# DIVISORES DE TENSÃO E CALIBRAÇÃO
# As tensões medidas passam por divisores resistivos para caber na faixa do ADC (até
# 3,3 V). Tensão no pino = tensão real x R_baixo / (R_cima + R_baixo); o fator de
# divisão (R_cima + R_baixo) / R_baixo restaura o valor real.
# ---------------------------------------------------------------------------
R_CIMA          = 10000  # resistor superior (ligado à tensão medida), em ohms
R_BAIXO_PAINEL  = 2200  # painel: 12 V resultam em cerca de 2,2 V no pino
R_BAIXO_GERADOR = 3700  # geradores: leitura linear até cerca de 9 V
FATOR_PAINEL  = (R_CIMA + R_BAIXO_PAINEL) / R_BAIXO_PAINEL  # tensão real = tensão no pino x fator
FATOR_GERADOR = (R_CIMA + R_BAIXO_GERADOR) / R_BAIXO_GERADOR
# Fatores de calibração (1.0 = sem correção), obtidos comparando a leitura do
# dashboard com um multímetro: fator = valor do multímetro / valor lido.
CAL_PAINEL   = 1.0
CAL_GERADOR1 = 1.0
CAL_GERADOR2 = 1.0

# ---------------------------------------------------------------------------
# PARÂMETROS DA AUTOMAÇÃO (modo automático)
# ---------------------------------------------------------------------------
POTENCIA_SOLAR_MAX_MW       = 100.0  # geração solar (MW) quando o lux atinge o valor de referência
CONSUMO_POR_CHAVE_MW        = 20.0  # consumo atribuído a cada chave ligada (MW)
CUSTO_BOMBA_MW              = 10.0  # consumo da bomba principal (MW)
HISTERESE_BOMBA_MW          = 5.0  # a bomba só desliga se a sobra cair abaixo de (custo - histerese)
MARGEM_LIGAR_HIDRO_MW       = 5.0  # déficit mínimo (MW) para iniciar a geração hidrelétrica
HISTERESE_2A_MW             = 10.0  # a 2ª comporta fecha quando o déficit cai abaixo de (limite - histerese)
TENSAO_MAX_GERADOR_V        = 12.0  # tensão máxima de cada gerador (V) ...
POTENCIA_MAX_GERADOR_MW     = 5.0  # ... equivalente a esta potência (conversão linear)
ZONA_MORTA_GERADOR_V        = 0.2  # abaixo disto a leitura é ruído (gerador parado = 0 MW)
TEMPO_MIN_BOMBA_LIGADA_S    = 10  # tempo mínimo ligada (protege os relés e evita oscilações)
TEMPO_MIN_BOMBA_DESLIGADA_S = 10  # tempo mínimo desligada
TEMPO_MAX_BOMBA_S           = 300  # funcionamento contínuo máximo sem encher o reservatório
TEMPO_DESCANSO_BOMBA_S      = 60  # descanso obrigatório após atingir o tempo máximo
TEMPO_MIN_HIDRO_S           = 5  # tempo mínimo em cada estado da geração hidrelétrica

# ---------------------------------------------------------------------------
# SEGURANÇA, MODO MANUAL E COMUNICAÇÃO
# ---------------------------------------------------------------------------
TEMPO_MAX_MANUAL_S     = 180  # duração máxima de cada acionamento manual (3 min)
TEMPO_SEM_CLIENTE_S    = 15  # modo manual: sem contato do dashboard por este tempo, desliga as saídas
TEMPO_ESTAVEL_SENSOR_S = 1  # filtro dos sensores de nível: a mudança só vale se persistir
TEMPO_ONLINE_REDE_S    = 5  # ESP secundário é considerado online se enviou dados neste intervalo
N_CARGAS = 5  # número de chaves (cargas) monitoradas pelo ESP secundário
ATRASO_ENTRE_RELES_MS     = 200  # intervalo entre o acionamento dos dois relés em série
ATRASO_COMPORTAS_BOMBA_MS = 500  # intervalo entre fechar as comportas e ligar a bomba (e vice-versa)

# Nomes das saídas usados nas mensagens do console.
NOMES = {"pump": "Bomba", "v1": "Comporta 1", "v2": "Comporta 2", "boost": "Bomba de pressao"}

# ---------------------------------------------------------------------------
# SAÍDAS
# As saídas são criadas já em estado seguro (tudo desligado).
# ---------------------------------------------------------------------------
rele1 = Pin(PINO_RELE_1, Pin.OUT, value=1)  # nível alto = relé desligado
rele2 = Pin(PINO_RELE_2, Pin.OUT, value=1)  # nível alto = relé desligado
comporta1 = Pin(PINO_COMPORTA_1, Pin.OUT, value=0)  # nível baixo = válvula fechada
comporta2 = Pin(PINO_COMPORTA_2, Pin.OUT, value=0)  # nível baixo = válvula fechada
bomba_pressao = Pin(PINO_BOMBA_PRESSAO, Pin.OUT, value=0)  # nível baixo = bomba desligada
led = Pin(PINO_LED, Pin.OUT, value=0)  # apagado até o Access Point ficar disponível
# Estado lógico de cada saída: "pump" = bomba principal, "v1"/"v2" = comportas 1 e 2,
# "boost" = bomba de pressão. "fim_ms" guarda o instante em que termina o acionamento
# manual de cada saída.
est    = {"pump": False, "v1": False, "v2": False, "boost": False}
fim_ms = {"pump": 0, "v1": 0, "v2": 0, "boost": 0}

# ---------------------------------------------------------------------------
# ESTADO GERAL
# ---------------------------------------------------------------------------
# Parâmetros ajustáveis pelo dashboard (salvos em config.json):
#   lux100   - lux que corresponde a 100 MW de geração solar
#   deficit2 - déficit (MW) acima do qual a 2ª comporta também abre
#   hab1/2   - geradores habilitados no modo automático
cfg = {"lux100": 10000.0, "deficit2": 40.0, "hab1": True, "hab2": False}
# Estado interno da automação:
#   t_pump/t_hid - instante da última mudança da bomba / da geração hidrelétrica
#   bloq         - fim do descanso forçado da bomba
#   why          - motivo da decisão atual (exibido no dashboard)
#   G/C          - última geração e último consumo calculados (MW)
A = {"t_pump": 0, "t_hid": 0, "bloq": None, "why": "Modo manual", "G": None, "C": None}
# Último pacote recebido do ESP secundário: c = estado das chaves (ex.: "10110"),
# w = watts medidos, lux = luminosidade (-1 se a leitura falhou), t = instante do recebimento.
rede = {"c": "0" * N_CARGAS, "w": 0.0, "lux": -1.0, "t": None}
modo_auto = False  # True = automático, False = manual
nivel = "?"  # reservatório superior: CHEIO, INTERMEDIARIO, QUASE VAZIO ou ERRO
foi_cheio = False  # indica que o reservatório já esteve cheio neste ciclo
ciclos = 0  # ciclo completo = reservatório vai de cheio a quase vazio
aviso_txt = ""  # última mensagem de aviso exibida no dashboard
aviso_t = 0
ultimo_contato = time.ticks_ms()  # último pedido do dashboard (watchdog do modo manual)
t_inicio = time.ticks_ms()  # base do tempo de operação


# ---------------------------------------------------------------------------
# ENTRADAS: SENSORES DE NÍVEL
# ---------------------------------------------------------------------------
class SensorNivel:
    """Sensor de nível do tipo contato (boia/reed) ligado ao GND.

    Com o pull-up interno, o contato fechado lê 0 e o contato aberto lê 1. Contato
    ABERTO significa que a água passou do nível do sensor. Um filtro de estabilidade
    aceita a mudança de estado somente se a leitura persistir por TEMPO_ESTAVEL_SENSOR_S,
    evitando falsas transições causadas pela ondulação da água.
    """
    def __init__(self, gpio):
        self.pin = Pin(gpio, Pin.IN, Pin.PULL_UP)  # pull-up interno
        time.sleep_ms(50)
        self.estado = bool(self.pin.value())  # estado aceito (filtrado): True = contato aberto
        self.candidato = self.estado  # última leitura bruta
        self.t_cand = time.ticks_ms()  # instante em que a leitura bruta mudou

    def atualizar(self):
        """Lê o pino e atualiza o estado filtrado (chamado a cada volta do laço principal)."""
        leitura = bool(self.pin.value())
        agora = time.ticks_ms()
        if leitura != self.candidato:
            self.candidato = leitura
            self.t_cand = agora
        # Leitura diferente do estado aceito: só muda após persistir pelo tempo de estabilidade.
        elif leitura != self.estado and \
                time.ticks_diff(agora, self.t_cand) >= TEMPO_ESTAVEL_SENSOR_S * 1000:
            self.estado = leitura


s_cheio = SensorNivel(PINO_SENSOR_CHEIO)  # sensor de nível cheio
s_baixo = SensorNivel(PINO_SENSOR_QUASE_VAZIO)  # sensor de nível quase vazio


# ---------------------------------------------------------------------------
# ENTRADAS ANALÓGICAS (tensões do painel e dos geradores)
# ---------------------------------------------------------------------------
def criar_adc(gpio):
    """Configura um canal do ADC: atenuação de 11 dB (faixa de cerca de 0 a 3,3 V) e resolução de 12 bits."""
    adc = ADC(Pin(gpio))
    adc.atten(ADC.ATTN_11DB)
    adc.width(ADC.WIDTH_12BIT)
    return adc


adc_painel   = criar_adc(PINO_ADC_PAINEL)  # canais ADC1, que funcionam com o WiFi ligado
adc_gerador1 = criar_adc(PINO_ADC_GERADOR1)
adc_gerador2 = criar_adc(PINO_ADC_GERADOR2)
USA_READ_UV  = hasattr(ADC, "read_uv")  # read_uv() usa a calibração de fábrica do ESP32 (mais preciso), quando o firmware a oferece
leit = {"panel": 0.0, "g1": 0.0, "g2": 0.0, "mv": [0, 0, 0]}  # últimas leituras: tensões reais (V) e tensões nos pinos (mV)


def ler_canal(adc, fator, cal, amostras=16):
    """Lê um canal analógico e retorna (tensão real em V, tensão no pino em mV).

    A média de várias amostras reduz o ruído. A tensão real é a tensão no pino
    multiplicada pelo fator do divisor e pelo fator de calibração.
    """
    soma = 0
    for _ in range(amostras):
        soma += adc.read_uv() / 1000 if USA_READ_UV else adc.read() * 3300 / 4095
    mv = soma / amostras
    return mv / 1000 * fator * cal, mv


def atualizar_leituras():
    """Atualiza as tensões do painel e dos geradores (e os valores crus em mV usados no diagnóstico)."""
    vp, mp = ler_canal(adc_painel, FATOR_PAINEL, CAL_PAINEL)
    v1, m1 = ler_canal(adc_gerador1, FATOR_GERADOR, CAL_GERADOR1)
    v2, m2 = ler_canal(adc_gerador2, FATOR_GERADOR, CAL_GERADOR2)
    leit["panel"], leit["g1"], leit["g2"] = vp, v1, v2
    leit["mv"] = [int(mp), int(m1), int(m2)]


# ---------------------------------------------------------------------------
# AVISOS
# ---------------------------------------------------------------------------
def aviso(txt):
    """Registra uma mensagem de aviso: aparece no console e no dashboard por 10 s."""
    global aviso_txt, aviso_t
    aviso_txt = txt
    aviso_t = time.ticks_ms()
    print("AVISO:", txt)


# ---------------------------------------------------------------------------
# SAÍDAS: ACIONAMENTO
# ---------------------------------------------------------------------------
def aplicar(o, ligado):
    """Liga ou desliga uma saída ("pump", "v1", "v2" ou "boost") e registra o estado.

    A bomba principal usa dois relés em série (proteção), acionados em sequência, com
    um pequeno intervalo entre eles.
    """
    if o == "pump":
        if ligado:
            rele1.value(0)
            time.sleep_ms(ATRASO_ENTRE_RELES_MS)
            rele2.value(0)
        else:
            rele2.value(1)
            rele1.value(1)
    elif o == "v1":
        comporta1.value(1 if ligado else 0)
    elif o == "v2":
        comporta2.value(1 if ligado else 0)
    elif o == "boost":
        bomba_pressao.value(1 if ligado else 0)
    est[o] = ligado  # registra o novo estado lógico


def desligar(o):
    """Desliga uma saída, se estiver ligada, e registra o evento no console."""
    if est[o]:
        aplicar(o, False)
        print("  {} DESLIGADA".format(NOMES[o]))


def desligar_tudo():
    """Desliga todas as saídas.

    A bomba de pressão é desligada primeiro, para não pressurizar comportas já fechadas.
    Os pinos também são levados ao nível de repouso, mesmo que o estado lógico divirja.
    """
    for k in ("boost", "pump", "v1", "v2"):
        desligar(k)
    rele2.value(1)
    rele1.value(1)
    comporta1.value(0)
    comporta2.value(0)
    bomba_pressao.value(0)


# ---------------------------------------------------------------------------
# ESP32 SECUNDÁRIO (consumo das chaves e luminosidade)
# ---------------------------------------------------------------------------
def receber_consumo(q):
    """Valida e guarda os dados enviados pelo ESP secundário em /consumo.

    Parâmetros: c = uma letra 0/1 por chave, w = consumo em watts, lux = luminosidade
    (-1 se a leitura do sensor falhou). Retorna True se os dados eram válidos.
    """
    c = q.get("c", "")
    if len(c) != N_CARGAS:
        return False
    for ch in c:
        if ch not in "01":
            return False
    try:
        w = float(q.get("w", ""))
        lux = float(q.get("lux", ""))
    except ValueError:
        return False
    rede["c"] = c
    rede["w"] = w
    rede["lux"] = lux
    rede["t"] = time.ticks_ms()  # marca o recebimento (base do status online)
    return True


def rede_online():
    """Indica se o ESP secundário enviou dados nos últimos TEMPO_ONLINE_REDE_S segundos."""
    return rede["t"] is not None and \
        time.ticks_diff(time.ticks_ms(), rede["t"]) < TEMPO_ONLINE_REDE_S * 1000


def status_rede():
    """Dados do ESP secundário no formato da rota /rede."""
    return {"c": rede["c"], "w": rede["w"], "lux": rede["lux"], "online": rede_online()}


# ---------------------------------------------------------------------------
# LÓGICA AUTOMÁTICA
# ---------------------------------------------------------------------------
def nivel_txt():
    """Estado do reservatório superior a partir dos dois sensores (aberto = água passou):

      cheio aberto  | quase vazio aberto | estado
      --------------+--------------------+--------------
      sim           | sim                | CHEIO
      não           | sim                | INTERMEDIARIO
      não           | não                | QUASE VAZIO
      sim           | não                | ERRO (combinação impossível)
    """
    c, b = s_cheio.estado, s_baixo.estado
    if c and b:
        return "CHEIO"
    if b:
        return "INTERMEDIARIO"
    if not c:
        return "QUASE VAZIO"
    return "ERRO"


def decidir_auto():
    """Decide as saídas do modo automático. Retorna (bomba, comporta 1, comporta 2, motivo).

    A bomba de pressão não é decidida aqui: ela acompanha as comportas em aplicar_auto().
    """
    agora = time.ticks_ms()
    # Sem dados válidos não há decisão: G e C ficam indefinidos e tudo permanece desligado.
    A["G"] = A["C"] = None
    if nivel == "ERRO":
        return False, False, False, "Sensores de nível incoerentes — verifique a fiação"
    if not rede_online():
        return False, False, False, "Sem dados do ESP de consumo — sistema parado"
    if rede["lux"] < 0:
        return False, False, False, "Sensor de luminosidade sem leitura — sistema parado"

    # Conversão para MW: G cresce linearmente com o lux até 100 MW (lux de referência);
    # C soma o consumo de cada chave ligada.
    G = min(POTENCIA_SOLAR_MAX_MW, rede["lux"] / cfg["lux100"] * POTENCIA_SOLAR_MAX_MW)
    C = CONSUMO_POR_CHAVE_MW * rede["c"].count("1")
    A["G"], A["C"] = G, C
    sobra = G - C  # positivo = sobra de geração solar
    deficit = C - G  # positivo = consumo maior que a geração solar

    # --- Bombeamento ---
    # Liga se G > C + custo da bomba e o reservatório não está cheio. Depois de ligada, a
    # histerese e o tempo mínimo evitam liga/desliga; o tempo máximo protege a bomba.
    t_p = time.ticks_diff(agora, A["t_pump"]) / 1000
    if est["pump"]:
        if nivel == "CHEIO":  # reservatório cheio: desliga imediatamente
            quer_bomba = False
        elif t_p >= TEMPO_MAX_BOMBA_S:  # tempo máximo atingido: para e entra em descanso
            quer_bomba = False
            A["bloq"] = time.ticks_add(agora, TEMPO_DESCANSO_BOMBA_S * 1000)
        elif t_p < TEMPO_MIN_BOMBA_LIGADA_S:  # ainda dentro do tempo mínimo ligada
            quer_bomba = True
        else:
            quer_bomba = sobra > CUSTO_BOMBA_MW - HISTERESE_BOMBA_MW  # mantém ligada enquanto a sobra superar (custo - histerese)
    else:
        # Bomba desligada: só liga fora do descanso, com o reservatório em QUASE VAZIO ou
        # INTERMEDIARIO, após o tempo mínimo desligada e com sobra acima do custo da bomba.
        bloqueada = A["bloq"] is not None and time.ticks_diff(A["bloq"], agora) > 0
        quer_bomba = (not bloqueada) and nivel in ("QUASE VAZIO", "INTERMEDIARIO") \
            and t_p >= TEMPO_MIN_BOMBA_DESLIGADA_S and sobra > CUSTO_BOMBA_MW
    if quer_bomba:
        return True, False, False, "Sobra solar (geração {} MW > consumo {} MW + bomba) — bombeando".format(
            int(G), int(C))

    # --- Geração hidrelétrica ---
    # Necessária quando o consumo supera a geração solar (déficit) e há água. Atuam somente
    # os geradores habilitados: com um habilitado, abre a sua comporta; com os dois, a
    # comporta 1 abre primeiro e a 2 apenas quando o déficit passa do limite configurado.
    hab = [n for n in (1, 2) if cfg["hab%d" % n]]
    lig1 = lig2 = False
    if hab and nivel != "QUASE VAZIO":
        t_h = time.ticks_diff(agora, A["t_hid"]) / 1000
        if est["v1"] or est["v2"]:
            lig1 = deficit > 0 or t_h < TEMPO_MIN_HIDRO_S  # já gerando: continua enquanto houver déficit (ou durante o tempo mínimo)
        else:
            lig1 = deficit > MARGEM_LIGAR_HIDRO_MW and t_h >= TEMPO_MIN_HIDRO_S  # parada: só inicia com déficit acima da margem
        if lig1 and len(hab) == 2:
            limite = cfg["deficit2"] - (HISTERESE_2A_MW if (est["v1"] and est["v2"]) else 0)  # a histerese evita abrir/fechar a 2ª comporta sobre o limite
            lig2 = deficit > limite
    if lig1:
        if len(hab) == 2:
            v1, v2 = True, lig2
        else:
            v1, v2 = hab[0] == 1, hab[0] == 2
        n = (1 if v1 else 0) + (1 if v2 else 0)
        return False, v1, v2, "Consumo ({} MW) maior que a geração ({} MW) — geração hidrelétrica ({} comporta{})".format(
            int(C), int(G), n, "s" if n > 1 else "")

    # Nenhuma ação necessária: define o motivo exibido no dashboard.
    if nivel == "CHEIO" and sobra > CUSTO_BOMBA_MW:
        why = "Reservatório cheio — bombeamento parado"
    elif sobra > CUSTO_BOMBA_MW and nivel != "CHEIO":
        why = "Sobra solar — aguardando tempo mínimo/descanso da bomba"
    elif deficit > 0 and not hab:
        why = "Consumo acima da geração, mas nenhum gerador habilitado"
    elif deficit > 0 and nivel == "QUASE VAZIO":
        why = "Reservatório quase vazio — sem água para gerar"
    elif deficit > 0:
        why = "Consumo ligeiramente acima da geração — aguardando margem"
    else:
        why = "Geração solar cobre o consumo"
    return False, False, False, why


def aplicar_auto(pump, v1, v2):
    """Leva as saídas ao estado decidido, na ordem segura.

    Primeiro desliga o que não deve continuar ligado (pressão, bomba, comportas); depois
    liga o que foi pedido. No bombeamento, as comportas já estão fechadas; na geração, a
    bomba parou antes de abrir as comportas, e a bomba de pressão liga por último.
    """
    boost = v1 or v2  # a bomba de pressão acompanha as comportas: só liga com ao menos uma aberta
    pump_antes = est["pump"]
    hid_antes = est["v1"] or est["v2"]
    fechou = False
    # Desligamentos primeiro.
    for o, quer in (("boost", boost), ("pump", pump), ("v1", v1), ("v2", v2)):
        if est[o] and not quer:
            aplicar(o, False)
            fechou = True
    # Bombeamento: intervalo de segurança depois de fechar as comportas e antes de ligar a bomba.
    if pump:
        if not est["pump"]:
            if fechou:
                time.sleep_ms(ATRASO_COMPORTAS_BOMBA_MS)
            aplicar("pump", True)
    else:
        # Geração: intervalo depois de a bomba desligar e antes de abrir as comportas.
        if pump_antes and (v1 or v2):
            time.sleep_ms(ATRASO_COMPORTAS_BOMBA_MS)
        for o, quer in (("v1", v1), ("v2", v2), ("boost", boost)):
            if quer and not est[o]:
                aplicar(o, True)
    agora = time.ticks_ms()
    if est["pump"] != pump_antes:
        A["t_pump"] = agora
    if (est["v1"] or est["v2"]) != hid_antes:
        A["t_hid"] = agora


def executar_auto():
    """Executa um ciclo da automação: decide e aplica as saídas, guardando o motivo da decisão."""
    pump, v1, v2, A["why"] = decidir_auto()
    aplicar_auto(pump, v1, v2)


# ---------------------------------------------------------------------------
# MODO MANUAL
# ---------------------------------------------------------------------------
def comando(o, segundos):
    """Aciona uma saída por "segundos" (limitado a TEMPO_MAX_MANUAL_S); 0 desliga.
    O comando "all" desliga todas as saídas. Um novo comando sobre uma saída já ligada
    renova o tempo.
    """
    if o == "all":
        desligar_tudo()
        return
    if o not in est:
        return
    if segundos <= 0:
        desligar(o)
        return
    segundos = min(segundos, TEMPO_MAX_MANUAL_S)  # limita ao máximo permitido
    # Intertravamentos: a bomba não liga com o reservatório cheio e a bomba de pressão exige comporta aberta.
    if o == "pump" and s_cheio.estado:
        aviso("Bomba bloqueada: sensor CHEIO aberto (reservatório cheio)")
        return
    if o == "boost" and not (est["v1"] or est["v2"]):
        aviso("Bomba de pressão bloqueada: abra ao menos uma comporta")
        return
    fim_ms[o] = time.ticks_add(time.ticks_ms(), segundos * 1000)  # instante em que o acionamento termina
    if not est[o]:
        aplicar(o, True)
        print("  {} LIGADA por {} s".format(NOMES[o], segundos))


def verificar_timers():
    """Desliga as saídas manuais cujo tempo terminou e aplica os intertravamentos de segurança."""
    agora = time.ticks_ms()
    for k in est:
        if not est[k]:
            continue
        if k == "boost" and not (est["v1"] or est["v2"]):  # bomba de pressão sem comporta aberta é desligada
            desligar(k)
            aviso("Bomba de pressão desligada: nenhuma comporta aberta")
            continue
        if k == "pump" and s_cheio.estado:  # reservatório cheio interrompe o bombeamento
            desligar(k)
            aviso("Bomba desligada: sensor CHEIO abriu")
        elif time.ticks_diff(fim_ms[k], agora) <= 0:  # fim do tempo programado
            desligar(k)


# ---------------------------------------------------------------------------
# CONFIGURAÇÃO E MODO DE OPERAÇÃO
# ---------------------------------------------------------------------------
def salvar_cfg():
    """Grava os parâmetros ajustáveis em config.json (a falha de gravação não interrompe o sistema)."""
    try:
        with open(ARQUIVO_CFG, "w") as f:
            json.dump(cfg, f)
    except OSError as e:
        print("Nao salvou a configuracao:", e)


def carregar_cfg():
    """Carrega os parâmetros salvos; se o arquivo não existir ou estiver inválido, mantém os valores padrão."""
    try:
        with open(ARQUIVO_CFG) as f:
            d = json.load(f)
        for k in cfg:
            if k in d:
                cfg[k] = d[k]
    except (OSError, ValueError):
        pass


def definir_modo(auto):
    """Troca entre automático (True) e manual (False).

    A troca sempre parte de todas as saídas desligadas, e os tempos mínimos da automação
    são liberados para que ela possa decidir imediatamente.
    """
    global modo_auto
    desligar_tudo()
    modo_auto = auto
    base = time.ticks_add(time.ticks_ms(), -60000)
    A["t_pump"] = A["t_hid"] = base
    A["bloq"] = None
    A["why"] = "Aguardando decisão da automação" if auto else "Modo manual"
    print("MODO:", "AUTOMATICO" if auto else "MANUAL")


def tratar_cmd(q):
    """Interpreta os comandos recebidos em /cmd?cmd=...&value=...&s=...

      modo      value=auto|manual  troca o modo de operação
      hab1/2    value=1|0          habilita ou desabilita o gerador (comporta) 1 ou 2
      lux100    value=<lux>        lux que corresponde a 100 MW de geração solar
      deficit2  value=<MW>         déficit (1 a 100 MW) para abrir a 2ª comporta
      pump|v1|v2|boost|all         (apenas no modo manual) s=<segundos> liga pelo tempo
                                   informado; s=0 desliga
    """
    cmd = q.get("cmd", "")
    val = q.get("value", "")
    if cmd == "modo":
        definir_modo(val == "auto")
    elif cmd in ("hab1", "hab2"):
        cfg[cmd] = val in ("1", "true")
        salvar_cfg()
    elif cmd in ("lux100", "deficit2"):
        try:
            v = float(val)
        except ValueError:
            return
        if (cmd == "lux100" and v > 0) or (cmd == "deficit2" and 1 <= v <= 100):
            cfg[cmd] = v
            salvar_cfg()
    elif modo_auto:
        aviso("Comandos manuais só funcionam no modo Manual")
    else:
        try:
            segundos = int(q.get("s", "0"))
        except ValueError:
            segundos = 0
        comando(cmd, segundos)


# ---------------------------------------------------------------------------
# STATUS PARA O DASHBOARD
# ---------------------------------------------------------------------------
def potencia_gerador_mw(v):
    """Converte a tensão lida em um gerador na potência produzida (MW).

    Conversão linear: 12 V = 5 MW. Abaixo da zona morta a leitura é ruído e vale 0.
    Exemplo: 6,6 V = 2,75 MW. Com as duas comportas abertas, as potências dos geradores
    são somadas (ver status()).
    """
    if v < ZONA_MORTA_GERADOR_V:
        return 0.0
    return min(v, TENSAO_MAX_GERADOR_V) / TENSAO_MAX_GERADOR_V * POTENCIA_MAX_GERADOR_MW


def status():
    """Monta o estado completo do sistema (JSON da rota /data) consumido pelo dashboard:
    saídas, tensões, sensores, modo, motivo da decisão, geração/consumo em MW e
    potência hidrelétrica.
    """
    agora = time.ticks_ms()
    cheio, baixo = s_cheio.estado, s_baixo.estado
    # Modo exibido no dashboard: erro (sensores incoerentes), bombeando, gerando ou aguardando.
    if cheio and not baixo:
        modo = "erro"
    elif est["pump"]:
        modo = "bombeando"
    elif est["v1"] or est["v2"]:
        modo = "gerando"
    else:
        modo = "aguardando"
    # Segundos restantes do acionamento manual de cada saída.
    left = {}
    for k in est:
        r = (time.ticks_diff(fim_ms[k], agora) + 999) // 1000 if est[k] else 0
        left[k] = r if r > 0 else 0
    G, C = A["G"], A["C"]
    return {
        "mode": modo,
        "panelV": round(leit["panel"], 2),
        "pump": est["pump"],
        "valve1": est["v1"],
        "valve2": est["v2"],
        "boost": est["boost"],
        "gen1V": round(leit["g1"], 2),
        "gen2V": round(leit["g2"], 2),
        "fullSensorOpen": cheio,  # contato aberto = água passou do nível
        "lowSensorOpen": baixo,
        "uptime": time.ticks_diff(agora, t_inicio) // 1000,  # segundos desde a partida
        "cycles": ciclos,
        "auto": modo_auto,
        "why": A["why"] if modo_auto else "",
        "genMW": None if G is None else round(G, 1),
        "consMW": None if C is None else round(C, 1),
        "gen1MW": round(potencia_gerador_mw(leit["g1"]), 2),
        "gen2MW": round(potencia_gerador_mw(leit["g2"]), 2),
        "hidMW": round(potencia_gerador_mw(leit["g1"]) + potencia_gerador_mw(leit["g2"]), 2),  # soma dos dois geradores (informativa)
        "luxRef": cfg["lux100"],
        "deficit2": cfg["deficit2"],
        "hab1": cfg["hab1"],
        "hab2": cfg["hab2"],
        "left": left,
        "mv": leit["mv"],  # tensões cruas nos pinos ADC (diagnóstico)
        "pins": {"panel": PINO_ADC_PAINEL, "g1": PINO_ADC_GERADOR1, "g2": PINO_ADC_GERADOR2,
                 "full": PINO_SENSOR_CHEIO, "low": PINO_SENSOR_QUASE_VAZIO},
        "msg": aviso_txt if time.ticks_diff(agora, aviso_t) < 10000 else "",  # último aviso, exibido por 10 s
    }


# ---------------------------------------------------------------------------
# SERVIDOR HTTP
# ---------------------------------------------------------------------------
def responder(cl, codigo, tipo, corpo):
    """Envia uma resposta HTTP completa (cabeçalhos e corpo) e informa o tamanho do conteúdo."""
    cl.sendall("HTTP/1.1 {}\r\nContent-Type: {}\r\nCache-Control: no-store\r\n"
               "Connection: close\r\nContent-Length: {}\r\n\r\n".format(
                   codigo, tipo, len(corpo)).encode())
    cl.sendall(corpo)


def enviar_html(cl):
    """Envia o dashboard armazenado na memória flash; responde 404 se o arquivo não existir."""
    try:
        tamanho = os.stat(ARQUIVO_HTML)[6]
        f = open(ARQUIVO_HTML, "rb")
    except OSError:
        responder(cl, "404 Not Found", "text/plain",
                  b"index.html nao encontrado na placa. Salve-o no ESP32 (Dispositivo MicroPython).")
        return
    cl.sendall("HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n"
               "Cache-Control: no-store\r\nConnection: close\r\nContent-Length: {}\r\n\r\n".format(
                   tamanho).encode())
    while True:
        bloco = f.read(1024)  # envio em blocos de 1 KB, sem carregar o arquivo inteiro na RAM
        if not bloco:
            break
        cl.sendall(bloco)
    f.close()


def parse_query(q):
    """Converte a query string ("a=1&b=2") em dicionário."""
    d = {}
    for par in q.split("&"):
        if "=" in par:
            k, v = par.split("=", 1)
            d[k] = v
    return d


def ler_requisicao(cl):
    """Lê o pedido HTTP até o fim dos cabeçalhos.

    O ESP secundário envia o pedido em vários pedaços. Responder e fechar o socket antes
    de ler tudo faria o TCP reiniciar a conexão (ECONNRESET) para o cliente.
    """
    req = b""
    while b"\r\n\r\n" not in req and len(req) < 1024:
        parte = cl.recv(512)
        if not parte:
            break
        req += parte
    return req


def atender():
    """Atende, no máximo, uma conexão pendente sem bloquear o laço de controle.

    O accept() não bloqueante retorna imediatamente quando não há cliente, e os tempos
    limite curtos impedem que uma conexão lenta ou vazia atrase as comportas e a automação.
    """
    global ultimo_contato
    try:
        # Sem conexão pendente, o accept() não bloqueante levanta OSError e a função retorna.
        cl, _ = srv.accept()
    except OSError:
        return
    try:
        cl.settimeout(0.3)  # tempo para o pedido completo chegar
        req = ler_requisicao(cl)
        if not req:
            return
        cl.settimeout(2)  # tempo para enviar a resposta (ex.: o dashboard)
        linha = req.split(b"\r\n", 1)[0].decode()
        partes = linha.split(" ")
        if len(partes) < 2:
            return
        caminho, _, query = partes[1].partition("?")

        # Somente pedidos do dashboard renovam o contato usado pelo watchdog do modo manual;
        # os envios periódicos do ESP secundário não contam.
        if caminho != "/consumo":
            ultimo_contato = time.ticks_ms()

        # Roteamento das rotas HTTP.
        if caminho == "/" or caminho == "/index.html":
            enviar_html(cl)
        elif caminho == "/data":
            responder(cl, "200 OK", "application/json", json.dumps(status()).encode())
        elif caminho == "/cmd":
            tratar_cmd(parse_query(query))
            responder(cl, "200 OK", "application/json", b'{"ok":true}')
        elif caminho == "/rede":
            responder(cl, "200 OK", "application/json", json.dumps(status_rede()).encode())
        elif caminho == "/consumo":
            if receber_consumo(parse_query(query)):
                responder(cl, "200 OK", "text/plain", b"ok")
            else:
                responder(cl, "400 Bad Request", "text/plain", b"erro")
        else:
            responder(cl, "404 Not Found", "text/plain", b"nao encontrado")
    except Exception as e:  # erro em uma conexão não interrompe o sistema
        print("Erro HTTP:", e)
    finally:
        cl.close()  # a conexão é sempre encerrada


# ---------------------------------------------------------------------------
# INICIALIZAÇÃO
# ---------------------------------------------------------------------------
print("=== PASSO 5 - SISTEMA COMPLETO ===")
# Aviso caso o dashboard não esteja armazenado na placa.
if ARQUIVO_HTML not in os.listdir():
    print("ATENCAO: '{}' nao esta na placa. Salve-o no ESP32.".format(ARQUIVO_HTML))
# Restaura os ajustes salvos (valores padrão se não houver arquivo).
carregar_cfg()
print("Config:", cfg)

# Access Point: a placa cria a própria rede WiFi, sem depender de roteador.
ap = network.WLAN(network.AP_IF)
ap.active(True)
ap.config(essid=AP_SSID, password=AP_SENHA, authmode=network.AUTH_WPA_WPA2_PSK)
while not ap.active():
    time.sleep_ms(100)
print("Rede WiFi: {} | senha: {}".format(AP_SSID, AP_SENHA))
print("Abra no navegador: http://{}".format(ap.ifconfig()[0]))
led.value(1)  # LED aceso = Access Point disponível

# Servidor TCP na porta 80. O modo não bloqueante permite atender o dashboard e o ESP
# secundário sem travar o laço de controle.
srv = socket.socket()
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(("0.0.0.0", 80))
srv.listen(4)  # até 4 conexões pendentes
srv.setblocking(False)

definir_modo(False)  # inicia em modo manual, com todas as saídas desligadas
t_leitura = 0  # instante da última leitura analógica
t_print = time.ticks_ms()  # instante do último resumo no console
rede_online_ant = False  # estado anterior do ESP secundário (detecta mudanças)

# ---------------------------------------------------------------------------
# LAÇO PRINCIPAL
# Cada volta executa, em ordem: filtro dos sensores de nível, leituras analógicas,
# estado do reservatório, controle (automático ou manual), acompanhamento do ESP
# secundário, atendimento HTTP e resumo no console.
# ---------------------------------------------------------------------------
try:
    while True:
        # 1) Filtro dos sensores de nível (a cada volta).
        s_cheio.atualizar()
        s_baixo.atualizar()
        agora = time.ticks_ms()

        # 2) Leituras analógicas a cada 200 ms.
        if time.ticks_diff(agora, t_leitura) >= 200:
            atualizar_leituras()
            t_leitura = agora

        # 3) Estado do reservatório e contagem de ciclos (cheio -> quase vazio).
        nivel = nivel_txt()
        if nivel == "CHEIO":
            foi_cheio = True
        elif nivel == "QUASE VAZIO" and foi_cheio:
            ciclos += 1
            foi_cheio = False

        # 4) Controle: no automático a lógica decide as saídas; no manual são verificados os
        # tempos programados e o watchdog.
        if modo_auto:
            executar_auto()
        else:
            verificar_timers()
            # Watchdog: saídas ligadas sem contato do dashboard por TEMPO_SEM_CLIENTE_S são desligadas.
            if (est["pump"] or est["v1"] or est["v2"] or est["boost"]) and \
                    time.ticks_diff(agora, ultimo_contato) > TEMPO_SEM_CLIENTE_S * 1000:
                desligar_tudo()
                aviso("Saídas desligadas: sem contato com o dashboard")

        # 5) Acompanhamento do ESP secundário (mudanças de estado vão para o console).
        on = rede_online()
        if on != rede_online_ant:
            rede_online_ant = on
            print("ESP de consumo:", "ONLINE" if on else "OFFLINE")

        # 6) Até 3 conexões HTTP atendidas por volta, sem bloquear.
        for _ in range(3):
            atender()

        # 7) Resumo periódico no console (a cada 5 s).
        if time.ticks_diff(agora, t_print) >= 5000:
            t_print = agora
            print("[{}] Painel {:5.2f} V | {} | Bomba {} Pressao {} C1 {} C2 {} | G {} C {}".format(
                "AUTO" if modo_auto else "MANUAL", leit["panel"], nivel,
                int(est["pump"]), int(est["boost"]), int(est["v1"]), int(est["v2"]),
                A["G"] if A["G"] is None else int(A["G"]), A["C"] if A["C"] is None else int(A["C"])))

        # Pausa curta entre as voltas.
        time.sleep_ms(20)
# Qualquer encerramento (inclusive interrupção pelo teclado) desliga todas as saídas e libera o socket.
finally:
    desligar_tudo()
    srv.close()
    led.value(0)
    print("Saidas desligadas. Servidor encerrado.")
