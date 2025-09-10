#include <Arduino.h>
#include <WiFi.h>

// ===== CONFIG REDE (iguais aos que já usamos) =====
#define WIFI_SSID     "Wokwi-GUEST"
#define WIFI_PASSWORD ""
#define WIFI_CHANNEL  6

// ===== PINAGEM DOS 4 HC-SR04 =====
// (ECHO em GPIO 34..39: apenas entrada. TRIG em GPIO com saída.)
#define S1_ECHO 34
#define S1_TRIG 5

#define S2_ECHO 35
#define S2_TRIG 17

#define S3_ECHO 32
#define S3_TRIG 16

#define S4_ECHO 33
#define S4_TRIG 4

// TRIGGER
#define TRIGGER_PIN 25

// ===== PARÂMETROS DE MEDIÇÃO =====
static const int   MIN_CM      = 2;
static const int   MAX_CM      = 100;     // ajuste se quiser “capar” a leitura
static const auto  TIMEOUT_US  = 20000UL; // ~3.4 m (evita travar no pulseIn)
static const int   GAP_BETWEEN_SENSORS_MS = 60;  // evita “crosstalk”
static const int   SEND_PERIOD_MS         = 200; // ~5 Hz

enum : uint8_t { GROUP_REAR = 0, GROUP_FRONT = 1 };

// ===== PAYLOAD (compartilhado com o receiver) =====
typedef struct {
  uint32_t seq;        // contador de pacotes
  uint32_t millis_ts;  // millis() de quem enviou
  int16_t  cm[4];      // -1 = timeout
  uint8_t  group;      // <- NOVO: 0=rear, 1=front
  uint8_t  _pad;    // alinhamento (mantém múltiplo de 4)
  uint32_t sender_id;  // <- NOVO: opcional (ex.: últimos 4 bytes do MAC)
} Msg;

Msg pkt;
uint32_t lastSend = 0;
uint32_t seq = 0;

// ======== MEDIÇÃO ========
static inline int usToCm(uint32_t us) {
  // v_som ~0.0343 cm/us; ida/volta => /2
  return (int)roundf((us * 0.0343f) / 2.0f);
}

static uint32_t readEchoUS(int trigPin, int echoPin, uint32_t timeout_us=TIMEOUT_US) {
  // pulso de 10us no TRIG
  digitalWrite(trigPin, LOW);  delayMicroseconds(3);
  digitalWrite(trigPin, HIGH); delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  return pulseIn(echoPin, HIGH, timeout_us);
}

static int measure_cm(int trigPin, int echoPin) {
  uint32_t us = readEchoUS(trigPin, echoPin, TIMEOUT_US);
  if (us == 0) return -1; // timeout
  int cm = usToCm(us);
  // aplica faixa útil opcional (mantendo -1 p/ timeout)
  if (cm < MIN_CM) cm = MIN_CM;
  if (cm > MAX_CM) cm = MAX_CM;
  return cm;
}

// =================== MODO WOKWI (UDP shim) ===================
#ifdef WOKWI
  #include <WiFiUdp.h>

  // IPs usados na simulação
  const IPAddress kLocalIP(10,13,37,4);
  const IPAddress kGateway(10,13,37,1);
  const IPAddress kMask(255,255,255,0);

  // Receiver (simulado) no IP 10.13.37.3
  const IPAddress kReceiverIP(10,13,37,3);
  const uint16_t kPort = 3333;

  WiFiUDP udp;

  void setup() {
    Serial.begin(115200);

    // pinos
    pinMode(S1_TRIG, OUTPUT); pinMode(S1_ECHO, INPUT); digitalWrite(S1_TRIG, LOW);
    pinMode(S2_TRIG, OUTPUT); pinMode(S2_ECHO, INPUT); digitalWrite(S2_TRIG, LOW);
    pinMode(S3_TRIG, OUTPUT); pinMode(S3_ECHO, INPUT); digitalWrite(S3_TRIG, LOW);
    pinMode(S4_TRIG, OUTPUT); pinMode(S4_ECHO, INPUT); digitalWrite(S4_TRIG, LOW);

    // Wi-Fi (STA c/ IP estático) para o shim UDP
    WiFi.config(kLocalIP, kGateway, kMask);
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD, WIFI_CHANNEL);
    while (WiFi.status() != WL_CONNECTED) { delay(50); }

    udp.begin(kPort);
    Serial.printf("REAR WOKWI UDP shim ready. My IP: %s\n", WiFi.localIP().toString().c_str());
    pkt.group=GROUP_REAR; pkt._pad=0; pkt.sender_id = (uint32_t)ESP.getEfuseMac(); // últimos 4 bytes do MAC

    pinMode(TRIGGER_PIN, INPUT_PULLUP);
    Serial.println("Esperando sinal do gatilho...");
  }

  void loop() {
    bool shouldMeasure = (digitalRead(TRIGGER_PIN) == LOW);

    if (!shouldMeasure) {
      delay(20);
      return; // não mede nem envia nada
    }

    // mede os 4 sensores com intervalo para reduzir interferência
    pkt.cm[0] = measure_cm(S1_TRIG, S1_ECHO);
    delay(GAP_BETWEEN_SENSORS_MS);
    pkt.cm[1] = measure_cm(S2_TRIG, S2_ECHO);
    delay(GAP_BETWEEN_SENSORS_MS);
    pkt.cm[2] = measure_cm(S3_TRIG, S3_ECHO);
    delay(GAP_BETWEEN_SENSORS_MS);
    pkt.cm[3] = measure_cm(S4_TRIG, S4_ECHO);

    // imprime no terminal
    Serial.printf("[REAR] S1=%d cm | S2=%d cm | S3=%d cm | S4=%d cm\n",
                  pkt.cm[0], pkt.cm[1], pkt.cm[2], pkt.cm[3]);

    // envia a cada SEND_PERIOD_MS
    if (millis() - lastSend >= SEND_PERIOD_MS) {
      lastSend = millis();
      pkt.seq = ++seq;
      pkt.millis_ts = millis();

      udp.beginPacket(kReceiverIP, kPort);
      udp.write((uint8_t*)&pkt, sizeof(pkt));
      bool ok = udp.endPacket() == 1;
      Serial.println(ok ? "Sent (UDP shim)" : "Send error");
    }

    delay(5);
  }

// =================== MODO HARDWARE (ESP-NOW real) ===================
#else
  #include <esp_now.h>
  #include <esp_wifi.h>

  // MAC do RECEIVER (o que você definiu no diagram.json dele)
  uint8_t peerMac[] = {0x02,0x11,0x22,0x33,0x44,0x66};

  esp_now_peer_info_t peerInfo;

  void onSent(const uint8_t* mac, esp_now_send_status_t s) {
    Serial.printf("Send status: %s\n", s == ESP_NOW_SEND_SUCCESS ? "OK" : "FAIL");
  }

  void setup() {
    Serial.begin(115200);

    // pinos
    pinMode(S1_TRIG, OUTPUT); pinMode(S1_ECHO, INPUT); digitalWrite(S1_TRIG, LOW);
    pinMode(S2_TRIG, OUTPUT); pinMode(S2_ECHO, INPUT); digitalWrite(S2_TRIG, LOW);
    pinMode(S3_TRIG, OUTPUT); pinMode(S3_ECHO, INPUT); digitalWrite(S3_TRIG, LOW);
    pinMode(S4_TRIG, OUTPUT); pinMode(S4_ECHO, INPUT); digitalWrite(S4_TRIG, LOW);

    // ESP-NOW puro (sem AP) no mesmo canal nos dois lados
    WiFi.mode(WIFI_STA);
    esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

    if (esp_now_init() != ESP_OK) {
      Serial.println("ESP-NOW init error");
      return;
    }
    esp_now_register_send_cb(onSent);

    memset(&peerInfo, 0, sizeof(peerInfo));
    memcpy(peerInfo.peer_addr, peerMac, 6);
    peerInfo.ifidx   = WIFI_IF_STA;
    peerInfo.channel = WIFI_CHANNEL; // ou 0 se você estiver conectado a um AP
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
      Serial.println("add_peer failed");
      return;
    }

    Serial.println("REAR ESP-NOW sender ready.");
    pkt.group=GROUP_REAR; pkt._pad=0; pkt.sender_id = (uint32_t)ESP.getEfuseMac(); // últimos 4 bytes do MAC

    pinMode(TRIGGER_PIN, INPUT_PULLUP);
    Serial.println("Esperando sinal do gatilho...");
  }

  void loop() {
    bool shouldMeasure = (digitalRead(TRIGGER_PIN) == LOW);

    if (!shouldMeasure) {
      delay(20);
      return; // não mede nem envia nada
    }

    // mede
    pkt.cm[0] = measure_cm(S1_TRIG, S1_ECHO);
    delay(GAP_BETWEEN_SENSORS_MS);
    pkt.cm[1] = measure_cm(S2_TRIG, S2_ECHO);
    delay(GAP_BETWEEN_SENSORS_MS);
    pkt.cm[2] = measure_cm(S3_TRIG, S3_ECHO);
    delay(GAP_BETWEEN_SENSORS_MS);
    pkt.cm[3] = measure_cm(S4_TRIG, S4_ECHO);

    // log no Serial
    Serial.printf("[FRONT] S1=%d cm | S2=%d cm | S3=%d cm | S4=%d cm\n",
                  pkt.cm[0], pkt.cm[1], pkt.cm[2], pkt.cm[3]);

    // envia periodicamente
    if (millis() - lastSend >= SEND_PERIOD_MS) {
      lastSend = millis();
      pkt.seq = ++seq;
      pkt.millis_ts = millis();

      esp_err_t r = esp_now_send(peerMac, (uint8_t*)&pkt, sizeof(pkt));
      if (r != ESP_OK) Serial.println("Send error");
    }
    delay(5);
  }
#endif
