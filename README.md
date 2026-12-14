# Solução Híbrida de Armazenamento Energético: Otimização do Excedente Solar por Bombeamento em Usinas Reversíveis

Repositório contendo os códigos-fonte desenvolvidos para o protótipo experimental do Trabalho de Conclusão de Curso (TCC) em Engenharia Elétrica — Centro Universitário FEI (2026).

## Sobre o Projeto

O sistema implementa a automação e o monitoramento em tempo real de um protótipo de **Usina Hidrelétrica Reversível (UHR)** integrada à geração solar fotovoltaica. O objetivo é gerenciar o excedente energético solar para bombeamento de água entre dois reservatórios (inferior e superior) e controlar a geração hidrelétrica conforme a demanda simulada da rede elétrica.

### Arquitetura de Controle Distribuído

O protótipo utiliza dois microcontroladores **ESP32** comunicando-se via rede local (Wi-Fi / HTTP):

1. **ESP32 Principal (Controle, Atuação e Dashboard):**
   * Gerencia a lógica de operação (modos manual e automático).
   * Controla os atuadores do sistema: bombas hidráulicas (recalque e pressurização) e comportas de geração (Comporta 1 e Comporta 2).
   * Realiza a leitura de tensão/geração através das entradas analógicas (ADC).
   * Hospeda um **Dashboard Web (HTML/CSS/JS)** embarcado para supervisão em tempo real, gráficos de leitura ADC, diagnósticos do sistema e acionamento remoto.

2. **ESP32 Auxiliar (Aquisição Ambiental e Simulação de Carga):**
   * Realiza a leitura contínua de irradiância/luminosidade ambiente por meio do sensor digital **BH1750** (protocolo I²C), simulando a disponibilidade de geração solar fotovoltaica.
   * Monitora o estado de **5 chaves seletoras** físicas que representam diferentes patamares de demanda de carga da rede elétrica.
   * Envia os parâmetros lidos para o ESP32 Principal tomar as decisões de despacho energético.

---

## Hardware e Tecnologias Utilizadas

* **Microcontroladores:** 2× ESP32 DevKit V1
* **Sensor de Luminosidade:** Módulo GY-302 (BH1750FVI — interface I²C)
* **Atuadores e Potência:** Módulos Relé, bombas d'água, válvulas/comportas motorizadas e fonte de alimentação CC/CA
* **Interface de Entrada:** 5× chaves seletoras (simulação de degraus de carga)
* **Linguagem e Firmware:** MicroPython
* **Ambiente de Desenvolvimento:** Thonny IDE
* **Interface Supervisória:** HTML5, CSS3 e JavaScript puro (embarcado no ESP32)

---

## Estrutura do Repositório

* `main_principal.py` — Firmware do ESP32 Principal (lógica de controle, servidor web e gerenciamento dos atuadores).
* `main_auxiliar.py` — Firmware do ESP32 Auxiliar (leitura I²C do BH1750, leitura das 5 chaves e envio de telemetria).
* `index.html` — Interface gráfica do dashboard de supervisão e controle (caso separado do script principal).

---

## 🚀 Como Executar

### 1. Preparação do Ambiente
1. Instale o firmware **MicroPython** atualizado em ambas as placas ESP32.
2. Abra os arquivos utilizando a **Thonny IDE** e selecione o interpretador *MicroPython (ESP32)*.

### 2. Configuração de Rede
Antes de gravar os códigos nas placas, edite as credenciais de rede Wi-Fi no início dos scripts:
```python
SSID = "NOME_DA_SUA_REDE_WIFI"
PASSWORD = "SENHA_DA_SUA_REDE_WIFI"
