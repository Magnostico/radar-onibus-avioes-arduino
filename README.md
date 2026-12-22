# 🚌✈️ Radar de Ônibus (Linha 371 RJ) + Aviões (ADS-B) com Arduino Uno

Sistema completo de telemetria urbana e aérea em tempo real (**1 Hz**) que integra um **Arduino Uno R3** (com display OLED 0.96", LED vermelho e buzzer) a um motor de alta precisão em **Python + Flask + Leaflet**, rastreando simultaneamente:

- **Ônibus da Linha 371 (Rio de Janeiro — GTFS-RT)** com *map-matching* nas duas pistas reais da Av. Dom Hélder Câmara, compensação dinâmica de atraso de GPS, contagem de veículos que passam no ponto de referência e alertas progressivos no hardware.
- **Aeronaves sobrevoando o Rio de Janeiro (ADS-B — corredores GIG / SDU)** com identificação de voo, modelo da aeronave, companhia aérea, rota origem → destino, altitude, direção da bússola e ângulo de elevação para localizar o avião no céu olhando da janela.

---

## 📑 Sumário

1. [Arquitetura do Sistema](#-arquitetura-do-sistema)
2. [Lista de Materiais (Hardware)](#-lista-de-materiais-hardware)
3. [Desenho Eletrônico e Montagem na Protoboard](#-desenho-eletrônico-e-montagem-na-protoboard)
4. [Telas do Display OLED e Padrões de Alerta](#-telas-do-display-oled-e-padrões-de-alerta)
5. [Explicações Técnicas Aprofundadas](#-explicações-técnicas-aprofundadas)
   - [Motor 1 Hz de Alta Precisão (GTFS-RT + Map-Matching)](#51-motor-1-hz-de-alta-precisão-gtfs-rt--map-matching)
   - [Radar Aéreo 3D (ADS-B + Enriquecimento)](#52-radar-aéreo-3d-ads-b--enriquecimento)
   - [Protocolo de Comunicação Serial USB](#53-protocolo-de-comunicação-serial-usb-115200-baud)
   - [Otimização de Memória SRAM no ATmega328P](#54-otimização-de-memória-sram-no-atmega328p)
6. [API REST do Painel Web](#-api-rest-do-painel-web)
7. [Estrutura do Projeto](#-estrutura-do-projeto)
8. [Instalação e Como Executar](#-instalação-e-como-executar)
9. [Personalização e Privacidade](#-personalização-e-privacidade)
10. [Solução de Problemas (Troubleshooting)](#-solução-de-problemas-troubleshooting)

---

## 🏗️ Arquitetura do Sistema

![Arquitetura do Sistema](docs/arquitetura_sistema.svg)

O sistema opera de forma **100% assíncrona** utilizando threads independentes no PC/Notebook para que nenhum atraso de rede trave a atualização de 1 Hz do mapa ou os alertas sonoros no Arduino:

```mermaid
flowchart LR
    subgraph CLOUD["APIs Públicas em Tempo Real"]
        GTFS["GTFS-RT Prefeitura do Rio\n(Protobuf • ETag 3s)"]
        ADSB["OpenSky Network +\nadsb.lol (ADS-B)"]
        DB["api.adsbdb.com\n(Modelo / Rota / Cia)"]
    end

    subgraph PC["Motor Python 1 Hz (radar_371.py + voos_rio.py)"]
        CORR["CorridorMap\nMap-Matching 2 Pistas\n(rotas_371.json)"]
        BUS["RadarEngine\nComp. Lag GPS (95%)\n+ Predição 1 Hz"]
        AIR["FlightTracker\nDead-Reckoning 3D\n+ Bússola / Elevação"]
        ARB["Árbitro OLED\n(MISTO / ÔNIBUS / AVIÕES)"]
        SER["ArduinoBridge\nAuto-COM + 115200 bps"]
        WEB["Servidor Flask\nREST + Mapa Leaflet"]
    end

    subgraph HW["Hardware (Arduino Uno R3)"]
        UNO["ATmega328P\n(arduino_radar_371.ino)"]
        OLED["OLED 128×64\nSSD1306 I2C 0x3C"]
        LED["LED Vermelho\nPino D8 + R 220Ω"]
        BUZ["Buzzer 5V\nPino D7"]
    end

    GTFS --> BUS
    CORR --> BUS
    ADSB --> AIR
    DB -.-> AIR
    BUS --> ARB
    AIR --> ARB
    BUS --> WEB
    AIR --> WEB
    ARB --> SER
    SER <==>|"USB Serial\nD|... / A|... / ACK"| UNO
    UNO --> OLED
    UNO --> LED
    UNO --> BUZ
```

---

## 🧰 Lista de Materiais (Hardware)

| Qtd | Componente | Especificação | Observações |
| :-: | :--- | :--- | :--- |
| 1 | **Arduino Uno R3** | ATmega328P (5V / 16 MHz), USB-B | Compatível com placa oficial ou clone CH340 |
| 1 | **Display OLED 0.96"** | Controlador **SSD1306**, 128×64 px, I2C (`0x3C`) | Ideal versão *dual-color* (16 px amarelo + 48 px azul) |
| 1 | **Buzzer 5V** | Passivo (recomendado) ou Ativo | Passivo permite tons distintos para ônibus e avião (`tone()`) |
| 1 | **LED Vermelho** | 5 mm difuso ou alto brilho (~2.0 V) | Indicador visual de alerta sincronizado com o buzzer |
| 1 | **Resistor** | **220 Ω** ou **330 Ω** (1/4 W) | **Obrigatório** em série com o LED vermelho |
| 1 | **Protoboard** | 400 ou 830 pontos | Para interligação sem solda |
| ~10 | **Jumpers** | Macho-Macho | Para conexões entre Arduino e protoboard |
| 1 | **Cabo USB-A para USB-B** | Dados + Alimentação 5V | Alimenta o circuito e transporta a telemetria serial |

---

## ⚡ Desenho Eletrônico e Montagem na Protoboard

### Esquema Eletrônico de Ligações

![Esquema Eletrônico de Ligações](docs/esquema_eletronico.svg)

### Layout Prático na Protoboard

![Layout na Protoboard](docs/protoboard_montagem.svg)

### Tabela de Pinagem (Pinout)

| Componente | Terminal do Componente | Pino no Arduino Uno | Cor Sugerida | Função / Detalhes Elétricos |
| :--- | :--- | :---: | :---: | :--- |
| **Display OLED SSD1306** | `VCC` | `5V` | Vermelho | Alimentação positiva (aceita 3.3V–5V) |
| **Display OLED SSD1306** | `GND` | `GND` | Preto | Terra comum (0V) |
| **Display OLED SSD1306** | `SDA` | `A4` | Azul | Barramento de dados I2C (`Wire`) |
| **Display OLED SSD1306** | `SCL` | `A5` | Amarelo | Barramento de clock I2C (`Wire`) |
| **LED Vermelho 5mm** | `Ânodo (+)` (perna maior) | `D8` *(via Resistor 220Ω–330Ω)* | Laranja | Sinal de alerta visual (pisca conforme nível) |
| **LED Vermelho 5mm** | `Cátodo (-)` (lado chanfrado) | `GND` | Preto | Retorno ao terra comum |
| **Buzzer 5V** | `Positivo (+)` (perna maior) | `D7` | Roxo | Sinal sonoro PWM (`tone()`) ou 5V direto |
| **Buzzer 5V** | `Negativo (-)` (perna menor) | `GND` | Preto | Retorno ao terra comum |

### Notas Elétricas Importantes

1. **Cálculo do Resistor Limitador do LED (Lei de Ohm):**
   Um LED vermelho típico possui queda de tensão direta $V_f \approx 2{,}0\text{ V}$. Como a saída digital `D8` do Arduino Uno opera em $V_{cc} = 5{,}0\text{ V}$:
   $$I = \frac{V_{cc} - V_f}{R}$$
   - Com **220 Ω**: $I = \frac{5{,}0 - 2{,}0}{220} \approx 13{,}6\text{ mA}$ (brilho forte e seguro).
   - Com **330 Ω**: $I = \frac{5{,}0 - 2{,}0}{330} \approx 9{,}1\text{ mA}$ (brilho ótimo e menor consumo).
   - **Nunca ligue o LED diretamente sem resistor**, pois a corrente excederia o limite absoluto de 40 mA do pino do ATmega328P.

2. **Buzzer Passivo vs. Buzzer Ativo:**
   - **Buzzer Passivo** *(recomendado — padrão `buzzer_passivo: true`)*: não possui oscilador interno; o firmware gera ondas quadradas com `tone()` em frequências distintas (**2100 Hz** ônibus perto, **2800 Hz** ônibus urgente, **1350 Hz → 1950 Hz** sonar duplo para avião).
   - **Buzzer Ativo** *(oscilador interno — `buzzer_passivo: false`)*: emite um tom fixo ao receber 5V contínuo. Pode ser alternado em tempo real no painel web sem regravar o Arduino (o servidor envia o comando serial `M|0` ou `M|1`).
   - O buzzer 5V de pequeno porte (consumo típico de 15–30 mA) pode ser ligado diretamente ao pino `D7` sem resistor em série.

3. **Consumo Total de Corrente:**
   Arduino Uno (~45 mA) + OLED SSD1306 (~15–20 mA) + LED (~10–14 mA) + Buzzer em pico (~25 mA) ≈ **95–104 mA máximos** — amplamente abaixo do limite de 500 mA da porta USB do computador.

---

## 🖥️ Telas do Display OLED e Padrões de Alerta

![Modos do Display OLED](docs/telas_oled.svg)

O display SSD1306 128×64 *dual-color* tem os 16 pixels superiores (`y = 0..15`) em **amarelo** e os 48 pixels inferiores (`y = 16..63`) em **azul**. O firmware aproveita essa divisão física invertendo o retângulo da faixa amarela (`fillRect` + texto preto) durante alertas ativos.

### Níveis de Alerta Implementados no Firmware

| Nível | Origem | Condição Padrão | Buzzer (Pino D7) | LED Vermelho (Pino D8) | Faixa Amarela OLED |
| :---: | :--- | :--- | :--- | :--- | :--- |
| **`0`** | Normal | Fora do raio de alerta | Desligado | Desligado | Cabeçalho normal (`371 >CTR` / `VOO ...`) |
| **`1`** | Ônibus 371 | Aproximando a `≤ 600 m` | Beep médio **2100 Hz** (220 ms ON / 380 ms OFF) | Pisca sincronizado | Alterna `! 371 >CTR PERTO !` invertido |
| **`2`** | Ônibus 371 | Urgente a `≤ 250 m` | Beep rápido **2800 Hz** (140 ms ON / 160 ms OFF) | Pisca rápido | Alterna `! 371 >CTR NA PORTA !` (`≤ 80 m`) |
| **`3`** | Ônibus 371 | Alerta silenciado no painel | Desligado (mudo) | Pisca normalmente | Alterna banner invertido |
| **`4`** | Avião ADS-B | Sobrevoo `≤ 10.0 km` (ajustável até `50 km`) e `Alt ≤ 12.0 km` | **Sonar duplo 1350 Hz (110 ms) → 1950 Hz (120 ms)** + pausa 900 ms | Pulso duplo sincronizado | Alterna `AVIAO! OLHE NE 24` invertido |
| **`5`** | Avião ADS-B | Sobrevoo com som desativado | Desligado (mudo) | Pulso suave (260 ms ON / 740 ms OFF) | Alterna banner invertido |

---

## 🔬 Explicações Técnicas Aprofundadas

### 5.1. Motor 1 Hz de Alta Precisão (GTFS-RT + Map-Matching)

O feed público da Prefeitura do Rio (`https://dados.mobilidade.rio/gtfs/realtime/onibus/vehicle-positions`, formato Protocol Buffers GTFS-RT) atualiza a cada **~30 segundos** (`Cache-Control: public, max-age=30`), e cada ônibus transmite sua posição GPS com atraso individual de **15 a 50 segundos**. Sem tratamento matemático, o alerta só dispararia quando o ônibus já estivesse passando na porta.

Para resolver isso com alta precisão, o `RadarEngine` em [radar_371.py](radar_371.py) implementa um pipeline em 5 estágios:

1. **Detecção rápida da virada do feed (`ETag` / `If-None-Match`):**
   Consulta o servidor a cada `3 s` usando cache condicional HTTP. Quando nada mudou, recebe `304 Not Modified` (tráfego mínimo); assim que o feed vira, captura o pacote novo em ~1–2 s.
2. **Calibração automática de relógio (`clock_offset_s`):**
   Compara o cabeçalho HTTP `Date` do servidor com `time.time()` local. Isso elimina erros de atraso caso o relógio do Windows esteja adiantado ou atrasado, garantindo o cálculo exato da idade real de cada pacote GPS (`idade_s`).
3. **Conversão correta de velocidade:**
   No GTFS-RT do Rio, `vehicle.position.speed` vem em **m/s** (não em km/h). O motor converte multiplicando por `3.6` e calcula também a velocidade efetiva observada entre amostras reais consecutivas ao longo da via (`ds / dt_gps`).
4. **Map-Matching nas duas pistas separadas (`CorridorMap` + `rotas_371.json`):**
   As geometrias reais da Av. Dom Hélder Câmara nos dois sentidos (geradas via roteamento viário limpo sobre a avenida, sem loops em ruas laterais) ficam armazenadas em [rotas_371.json](rotas_371.json):
   - **`dir_0` (Vindo do NorteShopping → Centro):** 325 pontos, 9.827 m de extensão.
   - **`dir_1` (Indo p/ NorteShopping → Praça Seca):** 339 pontos, 9.885 m de extensão.
   
   Cada veículo é projetado ortogonalmente sobre os segmentos da pista correspondente, produzindo uma **coordenada curvilínea com sinal `s`** relativa ao ponto de referência (`s < 0` antes de chegar, `s = 0` na frente do ponto, `s > 0` já passou).
5. **Compensação de Lag GPS + Dead-Reckoning a 1 Hz:**
   A cada segundo, o motor avança a posição projetada **ao longo da curva real da pista** compensando a idade do sinal GPS (calibrável de `0%` a `130%`, padrão `95%`), enquanto mantém no mapa a **"Sombra GPS"** (círculo cinza tracejado) mostrando a posição bruta do último pacote para validação visual. Quando um ônibus cruza `s = 0` (`s_anterior < 40 m` → `s_atual ≥ 10 m`), incrementa o contador diário em `estado_radar.json` (com trava de 10 minutos por prefixo para evitar contagem dupla) e entra no modo `PASSOU`, exibindo a distância crescente pós-passagem (`+180 m`) e a distância do próximo 371 (`Prox: 1.2 km`).

---

### 5.2. Radar Aéreo 3D (ADS-B + Enriquecimento)

O módulo [voos_rio.py](voos_rio.py) (`FlightTracker`) acompanha aeronaves em um **raio de até 180 km** no espaço aéreo do Rio de Janeiro (cobrindo os aeroportos **GIG — Galeão**, **SDU — Santos Dumont**, Costa Verde, Região dos Lagos e Serra):

- **Fusão de duas fontes públicas gratuitas (sem chave de API):**
  - **OpenSky Network:** caixa ampliada (`±1.0° lat × ±1.2° lon`, ~220×245 km) sobre o RJ, com *polling* adaptativo que lê o cabeçalho `X-Rate-Limit-Remaining` para gerenciar automaticamente a cota anônima diária sem causar bloqueios `429`.
  - **`adsb.lol`:** receptor comunitário de baixa latência (`dist/100` — 100 NM ≈ 185 km) sem cota diária rígida, fundido ao estado do OpenSky pelo identificador ICAO24.
- **Alcance configurável e seletor instantâneo de modo:**
  - O painel oferece um seletor direto no topo (**`🚌 Só Ônibus`** | **`✈️ Só Aviões`** | **`🔀 Ambos`**) que alterna em 1 clique tanto o mapa/cards quanto o display OLED, LED e buzzer do Arduino.
  - O raio horizontal de alerta aéreo é ajustável de **`1.5 km` até `50.0 km`** (padrão `10.0 km`) e a altitude máxima de alerta de **`1.0 km` até `15.0 km`** (padrão `12.0 km`).
- **Enriquecimento assíncrono em fila (`api.adsbdb.com`):**
  Uma thread dedicada consulta modelo da aeronave (ex.: `B738`, `A320`, `E195`), matrícula, companhia aérea e rota (ex.: `CGH → SDU`, `GRU → GIG`), salvando os metadados em `cache_avioes.json` para não repetir requisições.
- **Dead-Reckoning 3D e Apontamento Visual (1 Hz):**
  Extrapola latitude, longitude (pelo rumo *track* e velocidade de solo) e altitude (pela razão vertical em m/s) a cada segundo. Para ajudar a localizar o avião no céu olhando da janela, calcula:
  - **Direção na bússola** (8 pontos cardeais: `N`, `NE`, `L`, `SE`, `S`, `SO`, `O`, `NO`);
  - **Ângulo de elevação acima do horizonte:**
    $$\theta_{\text{elev}} = \text{atan2}(\text{altitude\_m},\ d_{\text{horizontal\_m}}) \times \frac{180^\circ}{\pi}$$

---

### 5.3. Protocolo de Comunicação Serial USB (`115200 baud`)

A comunicação entre `ArduinoBridge` ([radar_371.py](radar_371.py)) e o firmware ([arduino_radar_371.ino](arduino_radar_371/arduino_radar_371.ino)) utiliza linhas ASCII terminadas em `\n`, com campos separados por `|`.

#### Mensagens PC → Arduino

| Prefixo | Formato | Descrição |
| :---: | :--- | :--- |
| **`P`** | `P` | Handshake de auto-descoberta da porta COM; Arduino responde `PONG\|RADAR371`. |
| **`M`** | `M\|<0 ou 1>` | Seleciona modo do buzzer: `M\|1` (passivo com `tone()`) ou `M\|0` (ativo 5V). |
| **`D`** | `D\|ESTADO\|DIST_M\|VEL_KMH\|ETA_MIN\|PASSARAM\|ALERTA\|PREFIXO\|PROX_M\|ATIVOS\|SENTIDO` | Atualiza telemetria de ônibus no OLED e aciona níveis de alerta `0..3`. |
| **`A`** | `A\|CALLSIGN\|DIST_M\|ALT_M\|VEL_KMH\|PASS_AV\|ALERTA\|MODELO\|ROTA\|DIRECAO\|ELEV_DEG` | Atualiza telemetria aérea no OLED e aciona níveis de alerta `4..5`. |

**Exemplos reais de pacotes trafegados a 1 Hz:**
```text
D|PERTO|240|34|1|24|2|C41402|1210|9|>CTR
A|GLO1044|2611|617|318|7|4|B738|CGH>SDU|N|13
```

#### Mensagens Arduino → PC

| Resposta | Quando ocorre |
| :--- | :--- |
| `READY\|RADAR371` | Enviada uma vez ao final do `setup()` após inicializar o OLED. |
| `PONG\|RADAR371` | Resposta ao ping `P` para confirmar que a porta COM pertence a este projeto. |
| `OK\|BUZZER=PASSIVO` ou `ATIVO` | Confirmação de troca do modo do buzzer. |
| `ACK` | Confirmação de recebimento e parsing de cada pacote `D\|...` ou `A\|...`. |

---

### 5.4. Otimização de Memória SRAM no ATmega328P

O Arduino Uno (ATmega328P) possui apenas **2.048 bytes de SRAM**. A biblioteca `Adafruit_SSD1306` aloca dinamicamente **1.024 bytes** (`128 × 64 / 8`) em tempo de execução para o buffer de vídeo durante `display.begin()`. Se as variáveis globais + strings em RAM ultrapassarem ~850 bytes, o microcontrolador trava silenciosamente ou corrompe a pilha.

Para manter operação estável 24/7, o firmware [arduino_radar_371.ino](arduino_radar_371/arduino_radar_371.ino) foi escrito com:
- **Zero uso da classe `String` do Arduino** (apenas buffers `char[]` de tamanho fixo, evitando fragmentação de *heap*).
- **Strings literais e máscaras `printf` armazenadas na Flash** via `PROGMEM`, macro `F(...)`, `PSTR(...)`, `snprintf_P`, `strcmp_P` e `strlen_P`.
- **Máquina de estados 100% não-bloqueante** usando `millis()` para piscar o LED, gerar os tons do buzzer, redesenhar o OLED (limitado a 10 Hz / 100 ms) e disparar o *watchdog* de desconexão após 25 s sem pacotes.

**Resultado real da compilação (`arduino-cli`, placa `arduino:avr:uno`):**
- **Flash (Programa):** `22.820 bytes` (**70%** de 32.256 bytes)
- **SRAM Estática (Variáveis Globais):** `730 bytes` (**35%** de 2.048 bytes) — deixando **1.318 bytes livres** para o framebuffer de 1.024 bytes do OLED + pilha de execução.

---

## 🌐 API REST do Painel Web

O servidor Flask local (`http://127.0.0.1:5000`) expõe os seguintes endpoints:

| Método | Rota | Função |
| :---: | :--- | :--- |
| `GET` | `/` | Interface web interativa (Mapa Leaflet + espelho do OLED + controles em tempo real) |
| `GET` | `/api/state` | Snapshot completo JSON (ônibus 371, voos ADS-B, status Arduino, contadores e configurações) |
| `GET` | `/api/routes` | Geometrias das duas pistas (`dir_0` / `dir_1`) e marcos de distância no mapa |
| `POST` | `/api/config` | Atualiza e persiste configurações em `config_radar.json` (raio, sentido, lag, buzzer, ponto de referência, modo OLED) |
| `POST` | `/api/test-alert` | Dispara teste de 5 s do alerta de ônibus (LED + buzzer 2800 Hz + OLED) |
| `POST` | `/api/test-flight` | Dispara teste de 5 s do alerta de avião (LED + sonar duplo 1350→1950 Hz + OLED) |
| `POST` | `/api/reset-counter` | Zera o contador diário de ônibus que passaram no ponto |
| `POST` | `/api/reset-flights` | Zera o contador diário de sobrevoos registrados |
| `POST` | `/api/refresh` | Força sincronização imediata das APIs de ônibus e aviões |

---

## 📁 Estrutura do Projeto

```text
radar-onibus-avioes-arduino/
├── arduino_radar_371/
│   └── arduino_radar_371.ino     # Firmware completo do Arduino Uno (OLED + LED + Buzzer)
├── docs/
│   ├── arquitetura_sistema.svg   # Diagrama de arquitetura e fluxo de dados 1 Hz
│   ├── esquema_eletronico.svg    # Esquema eletrônico completo de ligações
│   ├── protoboard_montagem.svg   # Layout visual de montagem na protoboard
│   └── telas_oled.svg            # Prévia dos 4 modos do display OLED 128×64
├── radar_371.py                  # Motor 1 Hz GTFS-RT + CorridorMap + Ponte Serial + Servidor Flask
├── voos_rio.py                   # Módulo ADS-B (OpenSky + adsb.lol + adsbdb) com dead-reckoning 3D
├── rotas_371.json                # Polilinhas das duas pistas da Av. Dom Hélder Câmara (dir_0 e dir_1)
├── config_radar.example.json     # Modelo de configuração (copie para config_radar.json)
├── requirements.txt              # Dependências Python
├── iniciar_radar_371.bat         # Atalho de inicialização rápida no Windows
├── .gitignore                    # Protege config_radar.json pessoal, caches e contadores locais
└── README.md                     # Documentação completa do projeto
```

---

## 🚀 Instalação e Como Executar

### 1. Gravar o Firmware no Arduino Uno

1. Abra [arduino_radar_371/arduino_radar_371.ino](arduino_radar_371/arduino_radar_371.ino) na **Arduino IDE** (ou utilize o `arduino-cli`).
2. Instale as bibliotecas oficiais pelo *Library Manager*:
   - **Adafruit GFX Library**
   - **Adafruit SSD1306**
3. Selecione a placa **Arduino Uno** e a porta **COM** correspondente e clique em **Carregar (Upload)**.
   - Via CLI:
     ```powershell
     arduino-cli compile --fqbn arduino:avr:uno arduino_radar_371
     arduino-cli upload -p COM4 --fqbn arduino:avr:uno arduino_radar_371
     ```
4. Ao finalizar, o LED vermelho piscará 2 vezes e o OLED exibirá `RADAR 371 + AVIOES / Aguardando dados do notebook...`.

> ⚠️ **Importante:** Feche o *Serial Monitor* da Arduino IDE antes de iniciar o script Python, pois apenas um programa por vez pode abrir a porta COM.

### 2. Instalar Dependências Python

Requisitos: **Python 3.10+** (testado em Python 3.13 no Windows).

```powershell
pip install -r requirements.txt
```

### 3. Configurar seu Ponto de Referência

Copie o arquivo de exemplo e ajuste suas coordenadas (ou ajuste diretamente pelo mapa depois de abrir o painel):

```powershell
Copy-Item config_radar.example.json config_radar.json
```

### 4. Iniciar o Servidor

Execute pelo terminal:

```powershell
python radar_371.py
```

Ou dê duplo clique em [iniciar_radar_371.bat](iniciar_radar_371.bat) no Windows.

O painel abrirá automaticamente em **http://127.0.0.1:5000** e o script localizará automaticamente a porta serial do Arduino via handshake `P → PONG|RADAR371`.

---

## 🔒 Personalização, Segurança e Privacidade

- **Coordenadas pessoais protegidas:** o arquivo `config_radar.json` está listado no `.gitignore` para que suas coordenadas residenciais exatas **nunca** sejam enviadas ao repositório. O projeto versionado usa apenas coordenadas aproximadas de **Del Castilho, RJ** (`-22.881, -43.272`) em `config_radar.example.json`.
- **Filtro de segredos na API local:** a função `_config_publica()` em [radar_371.py](radar_371.py) remove automaticamente qualquer chave sensível (`pass`, `password`, `secret`, `token`, `api_key`, `apikey` — como eventuais credenciais opcionais do OpenSky) das respostas JSON de `/api/state` e `/api/config`.
- **Proteção contra requisições cross-origin (CSRF):** o servidor Flask escuta exclusivamente em `127.0.0.1` e bloqueia requisições `POST` vindas de outro `Origin`/`Referer` com HTTP `403`, além de validar e limitar todos os parâmetros numéricos recebidos.
- **Ajuste seguro do ponto no mapa:** para ajustar a posição exata do seu ponto, clique no botão **`🔒 Mover Portaria`** na barra superior do painel web, arraste o pino `🏠` (ou clique no local desejado) e o sistema recalculará automaticamente os marcos das duas pistas e salvará no `config_radar.json` local.
- **Arquivos locais ignorados:** os arquivos de estado diário (`estado_radar.json`, `estado_avioes.json`) e o cache de aeronaves (`cache_avioes.json`) são criados automaticamente na primeira execução e também são ignorados pelo Git.

---

## 🛠️ Solução de Problemas (Troubleshooting)

| Sintoma | Causa Provável | Solução |
| :--- | :--- | :--- |
| **OLED não acende e LED pisca lento (400 ms)** | Falha na inicialização I2C (`0x3C`) | Verifique se `SDA → A4`, `SCL → A5`, `VCC → 5V` e `GND → GND`. Alguns módulos OLED raros usam endereço `0x3D` (ajuste em `display.begin(...)`). |
| **Buzzer faz apenas "cliques" baixos ou som estranho** | Modo passivo/ativo invertido | No painel web, altere **Tipo de Buzzer** entre `Passivo (tone)` e `Ativo (5V fixo)` e clique em **Salvar Ajustes**. |
| **Painel mostra `Arduino: desconectado`** | Porta COM ocupada ou driver CH340 ausente | Feche o Serial Monitor da Arduino IDE; em placas clones, verifique se o driver **CH340** aparece em *Gerenciador de Dispositivos → Portas (COM e LPT)*. |
| **Botão de alerta dispara atrasado ou adiantado** | Diferença no atraso médio do GPS ou posição do pino | Ajuste o slider **Compensação atraso GPS** (padrão `95%`) e confira se o pino `🏠` está exatamente sobre a sua calçada na avenida. |
| **Sem voos exibidos momentaneamente** | Limite temporário de requisições do OpenSky | O `voos_rio.py` reduz o intervalo automaticamente e mantém cobertura pelo fallback **`adsb.lol`** sem intervenção manual. |
