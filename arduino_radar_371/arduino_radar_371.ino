/*
 * RADAR ONIBUS 371 + AVIOES (ADS-B) - ARDUINO UNO + OLED 128x64 + LED + BUZZER
 *
 * Ligacoes no protoboard:
 *   - OLED SSD1306 (0x3C): SDA -> A4 | SCL -> A5 | VCC -> 5V | GND -> GND
 *   - LED Vermelho:        Anodo (+) -> resistor -> Pino 8 | Catodo (-) -> GND
 *   - Buzzer:              Pino (+) -> Pino 7 | Pino (-) -> GND
 *
 * Protocolo USB Serial (115200 baud, enviado a 1 Hz pelo radar_371.py):
 *   Onibus: D|ESTADO|DIST_M|VEL_KMH|ETA_MIN|PASSARAM|ALERTA|PREFIXO|PROX_M|ATIVOS|SENTIDO
 *   Aviao:  A|CALLSIGN|DIST_M|ALT_M|VEL_KMH|PASS_AV|ALERTA|MODELO|ROTA|DIRECAO|ELEV_DEG
 *   Buzzer: M|1 (passivo tone) ou M|0 (ativo 5V)
 *   Ping:   P -> PONG|RADAR371
 *
 * Niveis de alerta:
 *   0 = normal (LED off, buzzer off)
 *   1 = onibus perto (pisca + apita medio)
 *   2 = onibus urgente (pisca + apita rapido)
 *   3 = onibus silencioso (so pisca LED)
 *   4 = aviao sobrevoando (toque duplo sonar distinto + LED duplo)
 *   5 = aviao silencioso (so pulso suave no LED)
 */

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <avr/pgmspace.h>
#include <stdlib.h>
#include <string.h>

#define LARGURA_TELA 128
#define ALTURA_TELA 64
#define OLED_RESET -1
Adafruit_SSD1306 display(LARGURA_TELA, ALTURA_TELA, &Wire, OLED_RESET);

#define PINO_BUZZER   7
#define PINO_LED_VERM 8

const unsigned long TIMEOUT_SERIAL_MS = 25000UL;

// Modo atual do display
bool modoAviao = false;

// Campos compartilhados / Onibus 371
char estadoStr[9] = "WAIT";
long distMetros = -1;
int velKmh = 0;
int etaMin = 0;
int totalPassaram = 0;
uint8_t nivelAlerta = 0;
char prefixoStr[9] = "---";
long proxMetros = -1;
int totalAtivos = 0;
char sentidoStr[6] = "";

// Campos especificos do Modo Aviao
char avCallsign[10] = "---";
char avModelo[8] = "---";
char avRota[9] = "---";
char avDir[4] = "--";
int avAltM = 0;
int avElevDeg = 0;
int avPassaram = 0;

bool buzzerPassivo = true;

bool conectadoPC = false;
unsigned long ultimoPacoteMs = 0;
unsigned long ultimoToggleAlertaMs = 0;
unsigned long ultimoRedrawMs = 0;
uint8_t passoAlarme = 0;
bool bannerInvertido = false;
bool precisaRedesenhar = true;

char rxBuf[78];
uint8_t rxLen = 0;

void pararAlarme() {
  digitalWrite(PINO_LED_VERM, LOW);
  noTone(PINO_BUZZER);
  digitalWrite(PINO_BUZZER, LOW);
  passoAlarme = 0;
  bannerInvertido = false;
}

void acionarBuzzer(bool ligar, unsigned int freqHz) {
  if (!ligar) {
    noTone(PINO_BUZZER);
    digitalWrite(PINO_BUZZER, LOW);
    return;
  }
  if (buzzerPassivo) {
    tone(PINO_BUZZER, freqHz);
  } else {
    noTone(PINO_BUZZER);
    digitalWrite(PINO_BUZZER, HIGH);
  }
}

void formatarDistancia(long metros, bool prefixoMais, char *out, size_t outSize) {
  if (metros < 0) {
    strncpy_P(out, PSTR("---"), outSize - 1);
    out[outSize - 1] = '\0';
    return;
  }
  if (metros < 100) {
    snprintf_P(out, outSize, prefixoMais ? PSTR("+%ld m") : PSTR("%ld m"), metros);
  } else if (metros < 1000) {
    snprintf_P(out, outSize, prefixoMais ? PSTR("+%ldm") : PSTR("%ld m"), metros);
  } else if (metros < 10000) {
    long kmInt = metros / 1000;
    if (prefixoMais) {
      long kmDec1 = (metros % 1000) / 100;
      snprintf_P(out, outSize, PSTR("+%ld.%ldkm"), kmInt, kmDec1);
    } else {
      long kmDec2 = (metros % 1000) / 10;
      snprintf_P(out, outSize, PSTR("%ld.%02ldkm"), kmInt, kmDec2);
    }
  } else {
    long kmInt = metros / 1000;
    long kmDec1 = (metros % 1000) / 100;
    snprintf_P(out, outSize, PSTR("%ld.%ldkm"), kmInt, kmDec1);
  }
}

void desenharCentralizadoRAM(const char *texto, int y, uint8_t tamanho, uint16_t cor) {
  int largura = (int)strlen(texto) * 6 * tamanho;
  int x = (LARGURA_TELA - largura) / 2;
  if (x < 0) x = 0;
  display.setTextSize(tamanho);
  display.setTextColor(cor);
  display.setCursor(x, y);
  display.print(texto);
}

void desenharCentralizadoP(const __FlashStringHelper *texto, int y, uint8_t tamanho, uint16_t cor) {
  int largura = (int)strlen_P((const char *)texto) * 6 * tamanho;
  int x = (LARGURA_TELA - largura) / 2;
  if (x < 0) x = 0;
  display.setTextSize(tamanho);
  display.setTextColor(cor);
  display.setCursor(x, y);
  display.print(texto);
}

void desenharTelaAguardando() {
  display.clearDisplay();
  desenharCentralizadoP(F("RADAR 371 + AVIOES"), 3, 1, SSD1306_WHITE);
  display.drawLine(0, 15, 127, 15, SSD1306_WHITE);
  desenharCentralizadoP(F("Aguardando dados"), 24, 1, SSD1306_WHITE);
  desenharCentralizadoP(F("do notebook..."), 36, 1, SSD1306_WHITE);
  desenharCentralizadoP(F("Del Castilho RJ"), 52, 1, SSD1306_WHITE);
  display.display();
}

void desenharTelaAviao() {
  display.clearDisplay();

  bool emAlerta = (nivelAlerta == 4 || nivelAlerta == 5);
  bool semAviao = (distMetros < 0 || strcmp_P(avCallsign, PSTR("WAIT")) == 0);

  // ================= FAIXA AMARELA (y = 0..15) =================
  if (emAlerta && bannerInvertido) {
    display.fillRect(0, 0, 128, 15, SSD1306_WHITE);
    if (strcmp_P(avCallsign, PSTR("TESTE")) == 0) {
      desenharCentralizadoP(F("!! TESTE AVIAO !!"), 3, 1, SSD1306_BLACK);
    } else {
      char ban[22];
      snprintf_P(ban, sizeof(ban), PSTR("AVIAO! OLHE %s %d"), avDir, avElevDeg);
      desenharCentralizadoRAM(ban, 3, 1, SSD1306_BLACK);
    }
  } else {
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 3);
    if (semAviao) {
      display.print(F("RADAR AVIOES"));
    } else {
      display.print(F("VOO "));
      display.print(avCallsign);
    }

    char vBuf[10];
    snprintf_P(vBuf, sizeof(vBuf), PSTR("V:%d"), avPassaram);
    int xV = 128 - (int)strlen(vBuf) * 6;
    if (xV < 88) xV = 88;
    display.setCursor(xV, 3);
    display.print(vBuf);
    display.drawLine(0, 15, 127, 15, SSD1306_WHITE);
  }

  // ================= FAIXA AZUL (y = 16..63) =================
  if (semAviao) {
    desenharCentralizadoP(F("Ceu livre agora"), 28, 1, SSD1306_WHITE);
    desenharCentralizadoP(F("GIG / SDU - RJ"), 46, 1, SSD1306_WHITE);
    display.display();
    return;
  }

  // Distancia horizontal grande (TextSize 3)
  char distTxt[11];
  formatarDistancia(distMetros, false, distTxt, sizeof(distTxt));
  uint8_t tamDist = (strlen(distTxt) <= 6) ? 3 : 2;
  int yDist = (tamDist == 3) ? 19 : 22;
  desenharCentralizadoRAM(distTxt, yDist, tamDist, SSD1306_WHITE);

  // Linha 2 (y = 44): Modelo + Altitude em metros
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 44);
  display.print(avModelo);

  char altBuf[12];
  snprintf_P(altBuf, sizeof(altBuf), PSTR("Alt:%dm"), avAltM);
  display.setCursor(128 - (int)strlen(altBuf) * 6, 44);
  display.print(altBuf);

  // Rodape (y = 55): Rota (GRU>GIG) + Onde olhar do predio (NE 24°)
  display.setCursor(0, 55);
  display.print(avRota);

  char dirBuf[14];
  snprintf_P(dirBuf, sizeof(dirBuf), PSTR("Olhe:%s %d"), avDir, avElevDeg);
  int xDir = 128 - (int)strlen(dirBuf) * 6 - 6; // espaco para simbolo grau
  if (xDir < 52) xDir = 52;
  display.setCursor(xDir, 55);
  display.print(dirBuf);
  display.print((char)248);

  display.display();
}

void desenharTelaOnibus() {
  display.clearDisplay();

  bool emAlerta = (nivelAlerta >= 1 && nivelAlerta <= 3);
  bool acabouDePassar = (strcmp_P(estadoStr, PSTR("PASSOU")) == 0);
  bool ehTeste = (strcmp_P(estadoStr, PSTR("TESTE")) == 0);
  bool semOnibus = (distMetros < 0 || strcmp_P(estadoStr, PSTR("WAIT")) == 0);

  // ================= FAIXA AMARELA (y = 0..15) =================
  if (emAlerta && bannerInvertido) {
    display.fillRect(0, 0, 128, 15, SSD1306_WHITE);
    if (ehTeste) {
      desenharCentralizadoP(F("!! TESTE ONIBUS !!"), 3, 1, SSD1306_BLACK);
    } else if (distMetros >= 0 && distMetros <= 80) {
      char ban[22];
      snprintf_P(ban, sizeof(ban), PSTR("! 371%s NA PORTA !"), sentidoStr);
      desenharCentralizadoRAM(ban, 3, 1, SSD1306_BLACK);
    } else {
      char ban[22];
      snprintf_P(ban, sizeof(ban), PSTR("! 371%s PERTO !"), sentidoStr);
      desenharCentralizadoRAM(ban, 3, 1, SSD1306_BLACK);
    }
  } else {
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 3);
    if (acabouDePassar) {
      display.print(F("PASSOU"));
      if (sentidoStr[0]) {
        display.print(' ');
        display.print(sentidoStr);
      }
    } else if (sentidoStr[0]) {
      display.print(F("371 "));
      display.print(sentidoStr);
    } else {
      display.print(F("LINHA 371"));
    }

    char passBuf[12];
    snprintf_P(passBuf, sizeof(passBuf), PSTR("P:%d"), totalPassaram);
    int xPass = 128 - (int)strlen(passBuf) * 6;
    if (xPass < 78) xPass = 78;
    display.setCursor(xPass, 3);
    display.print(passBuf);
    display.drawLine(0, 15, 127, 15, SSD1306_WHITE);
  }

  // ================= FAIXA AZUL (y = 16..63) =================
  if (semOnibus) {
    desenharCentralizadoP(F("Sem 371 ativo"), 26, 1, SSD1306_WHITE);
    char infoBuf[20];
    snprintf_P(infoBuf, sizeof(infoBuf), PSTR("Ativos: %d"), totalAtivos);
    desenharCentralizadoRAM(infoBuf, 46, 1, SSD1306_WHITE);
    display.display();
    return;
  }

  char distTxt[11];
  formatarDistancia(distMetros, acabouDePassar, distTxt, sizeof(distTxt));
  uint8_t tamDist = (strlen(distTxt) <= 6) ? 3 : 2;
  int yDist = (tamDist == 3) ? 19 : 22;
  desenharCentralizadoRAM(distTxt, yDist, tamDist, SSD1306_WHITE);

  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 44);
  if (ehTeste) {
    display.print(F("TESTE HARDWARE"));
  } else if (acabouDePassar) {
    display.print(F("AFASTANDO"));
  } else if (strcmp_P(estadoStr, PSTR("PERTO")) == 0) {
    display.print(distMetros <= 80 ? F("PASSANDO AGORA") : F("CHEGANDO!"));
  } else if (strcmp_P(estadoStr, PSTR("APROX")) == 0) {
    display.print(velKmh <= 2 ? F("SINAL/PONTO") : F("APROXIMANDO"));
  } else if (strcmp_P(estadoStr, PSTR("AFAST")) == 0) {
    display.print(F("AFASTANDO"));
  } else if (strcmp_P(estadoStr, PSTR("PARADO")) == 0) {
    display.print(F("SINAL/PONTO"));
  } else {
    display.print(F("RASTREANDO"));
  }

  char velBuf[10];
  snprintf_P(velBuf, sizeof(velBuf), PSTR("%dkm/h"), velKmh);
  display.setCursor(128 - (int)strlen(velBuf) * 6, 44);
  display.print(velBuf);

  display.setCursor(0, 55);
  display.print(prefixoStr);

  char dirBuf[14];
  if (acabouDePassar && proxMetros >= 0) {
    char px[10];
    formatarDistancia(proxMetros, false, px, sizeof(px));
    snprintf_P(dirBuf, sizeof(dirBuf), PSTR("Prox:%s"), px);
  } else if (etaMin > 0 && !acabouDePassar) {
    snprintf_P(dirBuf, sizeof(dirBuf), PSTR("ETA ~%dm"), etaMin);
  } else {
    snprintf_P(dirBuf, sizeof(dirBuf), PSTR("Bus:%d"), totalAtivos);
  }
  display.setCursor(128 - (int)strlen(dirBuf) * 6, 55);
  display.print(dirBuf);

  display.display();
}

void copiarCampo(char *dst, size_t dstSize, const char *src) {
  if (!src) {
    dst[0] = '\0';
    return;
  }
  strncpy(dst, src, dstSize - 1);
  dst[dstSize - 1] = '\0';
}

uint8_t separarCampos(char *p, char **campos, uint8_t maxCampos) {
  uint8_t n = 0;
  while (n < maxCampos) {
    campos[n++] = p;
    char *sep = strchr(p, '|');
    if (!sep) break;
    *sep = '\0';
    p = sep + 1;
  }
  return n;
}

void processarLinha(char *linha) {
  if (linha[0] == '\0') return;

  if (linha[0] == 'P' && (linha[1] == '\0' || linha[1] == '|')) {
    Serial.println(F("PONG|RADAR371"));
    return;
  }

  if (linha[0] == 'M' && linha[1] == '|') {
    buzzerPassivo = (linha[2] != '0');
    pararAlarme();
    Serial.print(F("OK|BUZZER="));
    Serial.println(buzzerPassivo ? F("PASSIVO") : F("ATIVO"));
    return;
  }

  // Pacote ONIBUS: D|ESTADO|DIST_M|VEL_KMH|ETA_MIN|PASSARAM|ALERTA|PREFIXO|PROX_M|ATIVOS|SENTIDO
  if (linha[0] == 'D' && linha[1] == '|') {
    char *campos[10];
    uint8_t n = separarCampos(linha + 2, campos, 10);
    if (n >= 7) {
      uint8_t alertaAnt = nivelAlerta;
      modoAviao = false;
      copiarCampo(estadoStr, sizeof(estadoStr), campos[0]);
      distMetros = atol(campos[1]);
      velKmh = atoi(campos[2]);
      etaMin = atoi(campos[3]);
      totalPassaram = atoi(campos[4]);
      nivelAlerta = (uint8_t)atoi(campos[5]);
      copiarCampo(prefixoStr, sizeof(prefixoStr), campos[6]);
      proxMetros = (n >= 8) ? atol(campos[7]) : -1;
      totalAtivos = (n >= 9) ? atoi(campos[8]) : 0;
      if (n >= 10) copiarCampo(sentidoStr, sizeof(sentidoStr), campos[9]);
      else sentidoStr[0] = '\0';

      conectadoPC = true;
      ultimoPacoteMs = millis();
      precisaRedesenhar = true;

      if (nivelAlerta == 0 || nivelAlerta != alertaAnt) {
        pararAlarme();
      }
      Serial.println(F("ACK"));
    }
    return;
  }

  // Pacote AVIAO: A|CALLSIGN|DIST_M|ALT_M|VEL_KMH|PASS_AV|ALERTA|MODELO|ROTA|DIRECAO|ELEV_DEG
  if (linha[0] == 'A' && linha[1] == '|') {
    char *campos[10];
    uint8_t n = separarCampos(linha + 2, campos, 10);
    if (n >= 7) {
      uint8_t alertaAnt = nivelAlerta;
      modoAviao = true;
      copiarCampo(avCallsign, sizeof(avCallsign), campos[0]);
      distMetros = atol(campos[1]);
      avAltM = atoi(campos[2]);
      velKmh = atoi(campos[3]);
      avPassaram = atoi(campos[4]);
      nivelAlerta = (uint8_t)atoi(campos[5]);
      copiarCampo(avModelo, sizeof(avModelo), campos[6]);
      if (n >= 8) copiarCampo(avRota, sizeof(avRota), campos[7]);
      else copiarCampo(avRota, sizeof(avRota), "---");
      if (n >= 9) copiarCampo(avDir, sizeof(avDir), campos[8]);
      else copiarCampo(avDir, sizeof(avDir), "--");
      avElevDeg = (n >= 10) ? atoi(campos[9]) : 0;

      conectadoPC = true;
      ultimoPacoteMs = millis();
      precisaRedesenhar = true;

      if (nivelAlerta == 0 || nivelAlerta != alertaAnt) {
        pararAlarme();
      }
      Serial.println(F("ACK"));
    }
  }
}

void lerSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      rxBuf[rxLen] = '\0';
      processarLinha(rxBuf);
      rxLen = 0;
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    }
  }
}

void atualizarAlarme(unsigned long agora) {
  if (!conectadoPC || nivelAlerta == 0) {
    if (passoAlarme != 0 || bannerInvertido) {
      pararAlarme();
    }
    return;
  }

  // Niveis 1, 2, 3: Alerta de Onibus 371
  if (nivelAlerta <= 3) {
    bool ligado = (passoAlarme == 1);
    unsigned long espera = ligado
      ? ((nivelAlerta == 2) ? 140UL : 220UL)
      : ((nivelAlerta == 2) ? 160UL : 380UL);

    if (agora - ultimoToggleAlertaMs >= espera) {
      ultimoToggleAlertaMs = agora;
      passoAlarme = ligado ? 0 : 1;
      bool novoLig = (passoAlarme == 1);
      bannerInvertido = novoLig;

      digitalWrite(PINO_LED_VERM, novoLig ? HIGH : LOW);
      if (nivelAlerta == 3) {
        acionarBuzzer(false, 0);
      } else {
        acionarBuzzer(novoLig, (nivelAlerta == 2) ? 2800 : 2100);
      }
      precisaRedesenhar = true;
    }
    return;
  }

  // Nivel 4: Alerta de Aviao (toque duplo sonar 1350Hz -> 1950Hz + pausa longa)
  // Nivel 5: Aviao visual (so pulso suave no LED)
  if (nivelAlerta == 4) {
    // 4 passos: 0=pausa(900ms) -> 1=tom1(110ms) -> 2=gap(70ms) -> 3=tom2(120ms)
    unsigned long dur = 900UL;
    if (passoAlarme == 1) dur = 110UL;
    else if (passoAlarme == 2) dur = 70UL;
    else if (passoAlarme == 3) dur = 120UL;

    if (agora - ultimoToggleAlertaMs >= dur) {
      ultimoToggleAlertaMs = agora;
      passoAlarme = (passoAlarme + 1) % 4;
      if (passoAlarme == 1) {
        digitalWrite(PINO_LED_VERM, HIGH);
        acionarBuzzer(true, 1350);
        bannerInvertido = true;
      } else if (passoAlarme == 3) {
        digitalWrite(PINO_LED_VERM, HIGH);
        acionarBuzzer(true, 1950);
        bannerInvertido = true;
      } else {
        digitalWrite(PINO_LED_VERM, LOW);
        acionarBuzzer(false, 0);
        bannerInvertido = (passoAlarme == 2);
      }
      precisaRedesenhar = true;
    }
    return;
  }

  if (nivelAlerta == 5) {
    bool ligado = (passoAlarme == 1);
    unsigned long espera = ligado ? 260UL : 740UL;
    if (agora - ultimoToggleAlertaMs >= espera) {
      ultimoToggleAlertaMs = agora;
      passoAlarme = ligado ? 0 : 1;
      bool novoLig = (passoAlarme == 1);
      bannerInvertido = novoLig;
      digitalWrite(PINO_LED_VERM, novoLig ? HIGH : LOW);
      acionarBuzzer(false, 0);
      precisaRedesenhar = true;
    }
  }
}

void setup() {
  pinMode(PINO_LED_VERM, OUTPUT);
  pinMode(PINO_BUZZER, OUTPUT);
  pararAlarme();

  Serial.begin(115200);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    for (;;) {
      digitalWrite(PINO_LED_VERM, HIGH);
      delay(400);
      digitalWrite(PINO_LED_VERM, LOW);
      delay(400);
    }
  }

  display.cp437(true);
  desenharTelaAguardando();

  for (int i = 0; i < 2; i++) {
    digitalWrite(PINO_LED_VERM, HIGH);
    delay(90);
    digitalWrite(PINO_LED_VERM, LOW);
    delay(90);
  }

  Serial.println(F("READY|RADAR371"));
}

void loop() {
  lerSerial();

  unsigned long agora = millis();

  if (conectadoPC && (agora - ultimoPacoteMs > TIMEOUT_SERIAL_MS)) {
    conectadoPC = false;
    nivelAlerta = 0;
    pararAlarme();
    desenharTelaAguardando();
    precisaRedesenhar = false;
  }

  atualizarAlarme(agora);

  if (precisaRedesenhar && (agora - ultimoRedrawMs >= 100UL)) {
    ultimoRedrawMs = agora;
    precisaRedesenhar = false;
    if (!conectadoPC) {
      desenharTelaAguardando();
    } else if (modoAviao) {
      desenharTelaAviao();
    } else {
      desenharTelaOnibus();
    }
  }
}
