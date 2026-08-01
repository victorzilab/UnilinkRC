/*
 * TX Firmware Base - Rádio DX6 convertido para ESP32
 * DOIT ESP32 DEVKIT V1
 *
 * Funções desta versão:
 *  - Leitura de 4 potenciômetros (canais) com suavização
 *  - Encoder rotativo + botão com debounce
 *  - Menu simples no OLED (Home + lista de opções)
 *  - Envio dos canais via ESP-NOW em modo broadcast
 *
 * Bibliotecas necessárias (Library Manager):
 *  - Adafruit GFX Library
 *  - Adafruit SSD1306
 *  - ESP32 board package (esp_now.h e WiFi.h já vêm com ele)
 */

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <esp_now.h>
#include <WiFi.h>

// ---------------------- PINAGEM ----------------------
#define PIN_CH1   32
#define PIN_CH2   33
#define PIN_CH3   34
#define PIN_CH4   35

#define PIN_ENC_CLK 18
#define PIN_ENC_DT  19
#define PIN_ENC_SW  23

#define OLED_SDA 21
#define OLED_SCL 22

// ---------------------- DEBUG ----------------------
#define DEBUG_ENCODER true // deixe true enquanto estiver validando o hardware

// ---------------------- OLED ----------------------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDR 0x3C
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// Muitos displays SSD1306 128x64 tem uma faixa amarela fixa no topo e o
// restante azul. Esses valores definem essa divisão física para o layout
// respeitar a fronteira entre as duas cores. Ajuste YELLOW_BAND_HEIGHT se
// o seu módulo tiver uma faixa de altura diferente (ex: alguns usam 16px,
// outros 8px — meça/olhe o seu display).
#define YELLOW_BAND_HEIGHT 16      // altura da faixa amarela (y: 0 a 15)
#define BLUE_AREA_Y (YELLOW_BAND_HEIGHT) // topo da área azul (y: 16 a 63)

// ---------------------- CANAIS ----------------------
const int NUM_CHANNELS = 4;
const int channelPins[NUM_CHANNELS] = { PIN_CH1, PIN_CH2, PIN_CH3, PIN_CH4 };

// valores brutos suavizados (0-4095) e valores finais mapeados (0-2000, estilo PPM/CRSF)
int rawSmooth[NUM_CHANNELS];
uint16_t channelOut[NUM_CHANNELS];

// (o filtro agora é adaptativo — veja SMOOTH_ALPHA_SLOW/FAST perto de readChannels())

// ---------------------- ENCODER ----------------------
volatile int encoderDelta = 0;      // acumula passos desde a última leitura

// botão
bool btnState = HIGH;
bool btnLastRead = HIGH;
unsigned long btnLastDebounce = 0;
const unsigned long DEBOUNCE_MS = 30;
bool btnPressedEvent = false; // "flag" de clique único

// ---------------------- MENU ----------------------
enum ScreenState { SCREEN_HOME, SCREEN_MENU };
ScreenState currentScreen = SCREEN_HOME;

const char* menuItems[] = {
  "Calibrar canais",
  "Trims",
  "Info ESP-NOW",
  "Plot canais",
  "Voltar"
};
const int MENU_ITEM_COUNT = sizeof(menuItems) / sizeof(menuItems[0]);

// Liga/desliga o envio dos valores dos canais pelo Serial no formato do
// Serial Plotter (Arduino IDE: Tools > Serial Plotter, ou Serial Monitor
// mesmo, dá pra ler os números). Controlado pelo item de menu acima.
bool plotChannelsEnabled = false;
int menuIndex = 0;

// ---------------------- ESP-NOW ----------------------
// Estrutura enviada para o receptor. Altamente modular e futura-prova.
// Suporta versões de protocolo, contador de canais ativos, até 16 canais e bitmask de botões.
#define PROTOCOL_VERSION 1
#define MAX_PACKET_CHANNELS 16

typedef struct {
  uint8_t version;         // Versão do protocolo
  uint8_t channel_count;   // Número de canais sendo transmitidos
  uint16_t ch[MAX_PACKET_CHANNELS]; // Valores dos canais (geralmente mapeados de 0 a 2000)
  uint32_t buttons;        // Bitmask para até 32 botões/chaves
} radio_packet_t;

radio_packet_t packet;

// Endereço de broadcast: qualquer ESP32 escutando recebe, sem parear MAC.
uint8_t broadcastAddress[] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

unsigned long lastSend = 0;
const unsigned long SEND_INTERVAL_MS = 20; // ~50Hz

// ---------------------- INTERRUPÇÃO DO ENCODER ----------------------
// Versão robusta com debounce de software por tempo (micros) para filtrar
// ruído e bounces de contatos mecânicos de forma confiável.
volatile uint8_t lastCLKState = HIGH;
volatile unsigned long lastEncoderTime = 0;
const unsigned long ENCODER_DEBOUNCE_US = 3000; // 3ms de debounce

#define ENC_LOG_SIZE 64
struct EncLogEntry {
  uint8_t clk;
  uint8_t dt;
  int8_t dir; // +1 = incrementou, -1 = decrementou
};
volatile EncLogEntry encLog[ENC_LOG_SIZE];
volatile uint8_t encLogHead = 0; // próxima posição de escrita (ISR)
volatile uint8_t encLogTail = 0; // próxima posição de leitura (loop)

void IRAM_ATTR handleEncoder() {
  uint8_t clkState = digitalRead(PIN_ENC_CLK);

  if (clkState != lastCLKState) {
    unsigned long now = micros();
    if (now - lastEncoderTime >= ENCODER_DEBOUNCE_US) {
      int8_t dir = 0;
      uint8_t dtState = digitalRead(PIN_ENC_DT);

      // Apenas no flanco de descida (falling edge) do CLK para garantir
      // exatamente 1 pulso (passo) por clique físico do encoder
      if (clkState == LOW) {
        if (dtState == HIGH) {
          encoderDelta++;
          dir = 1;
        } else {
          encoderDelta--;
          dir = -1;
        }

        lastEncoderTime = now;

        // grava no log circular apenas eventos válidos filtrados
        uint8_t nextHead = (encLogHead + 1) % ENC_LOG_SIZE;
        encLog[encLogHead].clk = clkState;
        encLog[encLogHead].dt = dtState;
        encLog[encLogHead].dir = dir;
        encLogHead = nextHead;
        if (encLogHead == encLogTail) {
          encLogTail = (encLogTail + 1) % ENC_LOG_SIZE;
        }
      }
    }
    lastCLKState = clkState;
  }
}

// Chamado no loop() para esvaziar o log e imprimir cada evento bruto
void drainEncoderLog() {
  while (encLogTail != encLogHead) {
    uint8_t clk, dt;
    int8_t dir;

    noInterrupts();
    clk = encLog[encLogTail].clk;
    dt = encLog[encLogTail].dt;
    dir = encLog[encLogTail].dir;
    encLogTail = (encLogTail + 1) % ENC_LOG_SIZE;
    interrupts();

    Serial.print("ENC clk=");
    Serial.print(clk);
    Serial.print(" dt=");
    Serial.print(dt);
    Serial.print(" dir=");
    Serial.println(dir);
  }
}

// ---------------------- CALLBACK ESP-NOW (envio) ----------------------
void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  // Deixe vazio ou use para debug via Serial se precisar
}

// ---------------------- SETUP ----------------------
void setup() {
  Serial.begin(115200);

  // Pinos
  // IMPORTANTE: CLK e DT usam INPUT_PULLUP. Sem isso, em muitos módulos de
  // encoder (principalmente os "bare", sem resistores próprios), os pinos
  // ficam flutuando e o encoder simplesmente não responde ou responde de
  // forma errática.
  pinMode(PIN_ENC_CLK, INPUT_PULLUP);
  pinMode(PIN_ENC_DT, INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);

  lastCLKState = digitalRead(PIN_ENC_CLK);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_CLK), handleEncoder, CHANGE);

  // ADC
  analogReadResolution(12); // 0-4095
  for (int i = 0; i < NUM_CHANNELS; i++) {
    analogSetPinAttenuation(channelPins[i], ADC_11db); // faixa completa ~0-3.3V
    rawSmooth[i] = analogRead(channelPins[i]);
  }

  // OLED
  Wire.begin(OLED_SDA, OLED_SCL);
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("Falha ao iniciar OLED");
  }
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("Iniciando TX...");
  display.display();

  // Wi-Fi em modo STA (necessário para ESP-NOW), sem conectar a nenhuma rede
  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("Erro ao iniciar ESP-NOW");
    display.setCursor(0, 20);
    display.println("Erro ESP-NOW!");
    display.display();
  } else {
    esp_now_register_send_cb(onDataSent);

    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, broadcastAddress, 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
      Serial.println("Falha ao adicionar peer broadcast");
    }
  }

  // Inicializa o pacote modular com valores padrões
  memset(&packet, 0, sizeof(packet));
  packet.version = PROTOCOL_VERSION;
  packet.channel_count = NUM_CHANNELS;

  delay(500);
}

// ---------------------- LEITURA DOS CANAIS ----------------------
const int OVERSAMPLE_SAMPLES = 16;   // quantas leituras médias por ciclo (reduz ruído de alta frequência)
const int OUTPUT_DEADBAND = 2;       // ignora variações menores que isso no valor final (0-2000)

// Filtro adaptativo: usa um alpha PEQUENO (suave) quando a leitura está
// quase parada (rejeita ruído), e um alpha GRANDE (rápido) quando detecta
// movimento de verdade (resposta ágil ao mover o stick).
const float SMOOTH_ALPHA_SLOW = 0.15; // parado: prioriza estabilidade
const float SMOOTH_ALPHA_FAST = 0.6;  // em movimento: prioriza velocidade
const int MOVEMENT_THRESHOLD_RAW = 25; // diferença (em contagens ADC, 0-4095) que já conta como "movimento"

// Confirmação temporal: uma mudança fora da zona morta só é aceita se
// persistir por esse tempo. Isso filtra tanto ruído elétrico pontual
// quanto o pequeno "assentamento mecânico" do stick logo após soltá-lo,
// sem atrasar percepção de movimento real (que dura bem mais que isso).
const unsigned long OUTPUT_CONFIRM_MS = 180;

unsigned long candidateSince[NUM_CHANNELS] = { 0, 0, 0, 0 };
uint16_t candidateValue[NUM_CHANNELS] = { 0, 0, 0, 0 };
bool hasCandidate[NUM_CHANNELS] = { false, false, false, false };

// Faz várias leituras rápidas e tira a média, atenuando ruído pontual do ADC
int readAveraged(int pin) {
  long sum = 0;
  for (int s = 0; s < OVERSAMPLE_SAMPLES; s++) {
    sum += analogRead(pin);
  }
  return (int)(sum / OVERSAMPLE_SAMPLES);
}

void readChannels() {
  unsigned long now = millis();

  for (int i = 0; i < NUM_CHANNELS; i++) {
    int reading = readAveraged(channelPins[i]);

    int diff = reading - rawSmooth[i];
    float alpha = (abs(diff) > MOVEMENT_THRESHOLD_RAW) ? SMOOTH_ALPHA_FAST : SMOOTH_ALPHA_SLOW;

    rawSmooth[i] = (int)(rawSmooth[i] + alpha * diff);

    // mapeia 0-4095 (ADC) para 0-2000 (padrão usado em PPM/CRSF, ajustável depois)
    uint16_t mapped = map(rawSmooth[i], 0, 4095, 0, 2000);

    if (abs((int)mapped - (int)channelOut[i]) <= OUTPUT_DEADBAND) {
      // dentro da zona morta: cancela qualquer candidato pendente, nada muda
      hasCandidate[i] = false;
      continue;
    }

    // Movimento real e rápido: aceita na hora, sem esperar confirmação,
    // pra não introduzir atraso perceptível quando o stick está de fato
    // se movendo (é justamente o caso que você quer responsivo).
    if (abs(diff) > MOVEMENT_THRESHOLD_RAW) {
      channelOut[i] = mapped;
      hasCandidate[i] = false;
      continue;
    }

    // Mudança pequena e fora da zona morta (ex: aquele "creep" de poucas
    // unidades): só aceita se o mesmo valor persistir por OUTPUT_CONFIRM_MS.
    if (!hasCandidate[i] || abs((int)mapped - (int)candidateValue[i]) > OUTPUT_DEADBAND) {
      candidateValue[i] = mapped;
      candidateSince[i] = now;
      hasCandidate[i] = true;
    } else if (now - candidateSince[i] >= OUTPUT_CONFIRM_MS) {
      channelOut[i] = mapped;
      hasCandidate[i] = false;
    }
  }
}

// ---------------------- LEITURA DO BOTÃO (debounce) ----------------------
void readButton() {
  bool reading = digitalRead(PIN_ENC_SW);

  if (reading != btnLastRead) {
    btnLastDebounce = millis();
  }

  if ((millis() - btnLastDebounce) > DEBOUNCE_MS) {
    if (reading != btnState) {
      btnState = reading;
      // botão com INPUT_PULLUP: pressionado = LOW
      if (btnState == LOW) {
        btnPressedEvent = true;
      }
    }
  }

  btnLastRead = reading;
}

// ---------------------- NAVEGAÇÃO DO MENU ----------------------
void handleMenuNavigation() {
  // le e "consome" o acumulado do encoder de forma segura
  noInterrupts();
  int delta = encoderDelta;
  encoderDelta = 0;
  interrupts();

#if DEBUG_ENCODER
  if (delta != 0) {
    Serial.print("Encoder delta: ");
    Serial.println(delta);
  }
  if (btnPressedEvent) {
    Serial.println("Botao pressionado");
  }
#endif

  if (delta != 0) {
    if (currentScreen == SCREEN_HOME) {
      // gira o encoder na home -> entra no menu direto
      currentScreen = SCREEN_MENU;
    } else if (currentScreen == SCREEN_MENU) {
      menuIndex += (delta > 0 ? 1 : -1);
      if (menuIndex < 0) menuIndex = MENU_ITEM_COUNT - 1;
      if (menuIndex >= MENU_ITEM_COUNT) menuIndex = 0;
    }
  }

  if (btnPressedEvent) {
    btnPressedEvent = false;

    if (currentScreen == SCREEN_HOME) {
      currentScreen = SCREEN_MENU;
      menuIndex = 0;
    } else if (currentScreen == SCREEN_MENU) {
      // Aqui depois entram as ações reais de cada item.
      if (strcmp(menuItems[menuIndex], "Voltar") == 0) {
        currentScreen = SCREEN_HOME;
      } else if (strcmp(menuItems[menuIndex], "Plot canais") == 0) {
        plotChannelsEnabled = !plotChannelsEnabled;
      }
      // outros itens: placeholder para próximas etapas (calibração, trims, etc.)
    }
  }
}

// ---------------------- DESENHO NO OLED ----------------------
// Cabeçalho fixo, sempre desenhado dentro da faixa amarela (y: 0 a
// YELLOW_BAND_HEIGHT-1). Mantém texto curto pra caber com folga.
void drawHeader(const char* title) {
  display.setTextSize(1);
  display.setCursor(2, 4); // centralizado verticalmente numa faixa de 16px
  display.print(title);

  // linha separadora exatamente na fronteira amarelo/azul
  display.drawLine(0, YELLOW_BAND_HEIGHT - 1, SCREEN_WIDTH, YELLOW_BAND_HEIGHT - 1, SSD1306_WHITE);
}

void drawHome() {
  display.clearDisplay();

  drawHeader("TX - HOME");

  // Área azul: grade 2x2 pra aproveitar melhor os 48px de altura restantes
  const int colX[2] = { 2, 66 };
  const int rowY[2] = { BLUE_AREA_Y + 6, BLUE_AREA_Y + 30 };

  for (int i = 0; i < NUM_CHANNELS; i++) {
    int col = i % 2;
    int row = i / 2;
    display.setCursor(colX[col], rowY[row]);
    display.print("CH");
    display.print(i + 1);
    display.print(":");
    display.setCursor(colX[col], rowY[row] + 10);
    display.print(channelOut[i]);
  }

  display.display();
}

void drawMenu() {
  display.clearDisplay();

  drawHeader("MENU");

  for (int i = 0; i < MENU_ITEM_COUNT; i++) {
    display.setCursor(10, BLUE_AREA_Y + 2 + i * 11);
    if (i == menuIndex) {
      display.print("> ");
    } else {
      display.print("  ");
    }
    display.print(menuItems[i]);

    if (strcmp(menuItems[i], "Plot canais") == 0) {
      display.print(plotChannelsEnabled ? " [ON]" : " [OFF]");
    }
  }

  display.display();
}

// ---------------------- ENVIO ESP-NOW ----------------------
void sendChannels() {
  packet.version = PROTOCOL_VERSION;
  packet.channel_count = NUM_CHANNELS;
  for (int i = 0; i < NUM_CHANNELS; i++) {
    packet.ch[i] = channelOut[i];
  }
  // No futuro, outros canais e bitmask de botões serão populados aqui.
  packet.buttons = 0; // por enquanto, nenhum botão extra sendo enviado como canal

  esp_now_send(broadcastAddress, (uint8_t *)&packet, sizeof(packet));

  // Envia os dados via Serial (USB) de forma estruturada para o PC no prefixo RC:
  // Formato: RC:<versao>,<num_canais>,<ch1>,<ch2>,<ch3>,<ch4>,<buttons_bitmask>
  Serial.print("RC:");
  Serial.print(packet.version);
  Serial.print(",");
  Serial.print(packet.channel_count);
  for (int i = 0; i < NUM_CHANNELS; i++) {
    Serial.print(",");
    Serial.print(packet.ch[i]);
  }
  Serial.print(",");
  Serial.println(packet.buttons);
}

// ---------------------- LOOP ----------------------
// ---------------------- PLOT DOS CANAIS (SERIAL) ----------------------
// Formato "nome:valor" separado por espaço é reconhecido nativamente pelo
// Serial Plotter da Arduino IDE (Tools > Serial Plotter), mas também dá
// pra simplesmente ler os números no Serial Monitor normal.
unsigned long lastPlotMs = 0;
const unsigned long PLOT_INTERVAL_MS = 50; // ~20Hz, suficiente para visualizar movimento

void plotChannelsSerial() {
  Serial.print("CH1:");
  Serial.print(channelOut[0]);
  Serial.print(" CH2:");
  Serial.print(channelOut[1]);
  Serial.print(" CH3:");
  Serial.print(channelOut[2]);
  Serial.print(" CH4:");
  Serial.println(channelOut[3]);
}

void loop() {
  drainEncoderLog(); // imprime no Serial cada evento bruto do encoder

  readChannels();
  readButton();
  handleMenuNavigation();

  if (plotChannelsEnabled && (millis() - lastPlotMs >= PLOT_INTERVAL_MS)) {
    lastPlotMs = millis();
    plotChannelsSerial();
  }

  if (currentScreen == SCREEN_HOME) {
    drawHome();
  } else {
    drawMenu();
  }

  if (millis() - lastSend >= SEND_INTERVAL_MS) {
    lastSend = millis();
    sendChannels();
  }
}
