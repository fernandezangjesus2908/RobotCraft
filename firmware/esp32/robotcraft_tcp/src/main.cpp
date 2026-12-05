// RobotCraft TCP · firmware de ejemplo para ESP32.
//
// La placa actúa como servidor TCP en el puerto 4210 y habla el protocolo de
// texto de RobotCraft. Por defecto no mueve servos: primero comprueba la
// conexión y la telemetría, luego activa ENABLE_SERVO_OUTPUT con la alimentación
// externa conectada.
//
// Protocolo:
//   app  -> ESP32 : Q <q1> ... <q6>   grados
//                   STOP
//                   PING
//   ESP32 -> app  : HELLO ROBOTCRAFT 1 <nombre>
//                   STATE <q1> ... <q6>
//                   ACK Q | ACK STOP
//                   PONG
//                   ERR <mensaje>

#include <Arduino.h>
#include <ESP32Servo.h>
#include <ESPmDNS.h>
#include <WiFi.h>
#include <cmath>

#if __has_include("secrets.h")
#include "secrets.h"
#else
#warning "Crea include/secrets.h a partir de secrets.example.h"
#define WIFI_SSID "TU_WIFI"
#define WIFI_PASSWORD "TU_CLAVE"
#endif

#ifndef ENABLE_SERVO_OUTPUT
#define ENABLE_SERVO_OUTPUT 0
#endif

static const uint16_t SERVER_PORT = 4210;
static const float JOINT_LIMIT_DEG = 170.0f;
static const float SLEW_DEG_PER_SEC = 60.0f;
static const unsigned long STATE_PERIOD_MS = 100;
static const size_t MAX_LINE_LENGTH = 160;

// Ajusta los pines a tu montaje. Un servo por articulación.
static const int SERVO_PINS[6] = {13, 12, 14, 27, 26, 25};
// Invierte el sentido de un servo poniendo -1.0f.
static const float SERVO_DIRECTION[6] = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f};
// Ajuste fino en grados de servo (centro, trim mecánico).
static const float SERVO_TRIM[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

WiFiServer server(SERVER_PORT);
WiFiClient client;
Servo servos[6];

float current_q[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
float target_q[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
String rx_line;
unsigned long last_state_ms = 0;
unsigned long last_wifi_attempt_ms = 0;
unsigned long last_tick_ms = 0;

static float clampf(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

static void send_line(const String &line) {
  if (client && client.connected()) {
    client.print(line);
    client.print('\n');
  }
}

static void handle_line(String line) {
  line.trim();
  if (line.length() == 0) {
    return;
  }

  if (line == "PING") {
    send_line("PONG");
    return;
  }

  if (line == "STOP") {
    for (int i = 0; i < 6; ++i) {
      target_q[i] = current_q[i];
    }
    send_line("ACK STOP");
    return;
  }

  if (line.startsWith("Q ")) {
    float values[6];
    const int parsed = sscanf(line.c_str(), "Q %f %f %f %f %f %f",
                              &values[0], &values[1], &values[2],
                              &values[3], &values[4], &values[5]);
    if (parsed != 6) {
      send_line("ERR Q necesita 6 angulos");
      return;
    }
    for (int i = 0; i < 6; ++i) {
      if (!std::isfinite(values[i]) || fabsf(values[i]) > JOINT_LIMIT_DEG) {
        send_line("ERR limite articular superado");
        return;
      }
    }
    for (int i = 0; i < 6; ++i) {
      target_q[i] = values[i];
    }
    send_line("ACK Q");
    return;
  }

  send_line("ERR comando desconocido");
}

static void update_motion(float dt) {
  const float max_step = SLEW_DEG_PER_SEC * dt;
  for (int i = 0; i < 6; ++i) {
    const float delta = target_q[i] - current_q[i];
    current_q[i] += clampf(delta, -max_step, max_step);
    current_q[i] = clampf(current_q[i], -JOINT_LIMIT_DEG, JOINT_LIMIT_DEG);
  }

#if ENABLE_SERVO_OUTPUT
  for (int i = 0; i < 6; ++i) {
    // Los servos de 180° cubren ±JOINT_LIMIT_DEG alrededor del centro.
    const float angle = 90.0f + SERVO_DIRECTION[i] * current_q[i] *
                                     (90.0f / JOINT_LIMIT_DEG) +
                        SERVO_TRIM[i];
    servos[i].write((int)clampf(angle, 0.0f, 180.0f));
  }
#endif
}

static void send_state() {
  char buffer[160];
  snprintf(buffer, sizeof(buffer),
           "STATE %.2f %.2f %.2f %.2f %.2f %.2f",
           current_q[0], current_q[1], current_q[2],
           current_q[3], current_q[4], current_q[5]);
  send_line(buffer);
}

static void stop_client() {
  if (client) {
    client.stop();
  }
  for (int i = 0; i < 6; ++i) {
    target_q[i] = current_q[i];
  }
  rx_line = "";
}

static void ensure_wifi() {
  if (WiFi.status() == WL_CONNECTED) {
    return;
  }
  const unsigned long now = millis();
  if (now - last_wifi_attempt_ms < 5000) {
    return;
  }
  last_wifi_attempt_ms = now;
  Serial.printf("Conectando a WiFi '%s'...\n", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("RobotCraft TCP · ESP32");

  for (int i = 0; i < 6; ++i) {
    current_q[i] = 0.0f;
    target_q[i] = 0.0f;
  }

#if ENABLE_SERVO_OUTPUT
  for (int i = 0; i < 6; ++i) {
    servos[i].setPeriodHertz(50);
    servos[i].attach(SERVO_PINS[i], 500, 2400);
    servos[i].write(90);
  }
  Serial.println("Salida de servos activada.");
#else
  Serial.println("Salida de servos desactivada (modo simulación).");
#endif

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  last_tick_ms = millis();
}

void loop() {
  ensure_wifi();

  if (WiFi.status() == WL_CONNECTED) {
    static bool mdns_started = false;
    if (!mdns_started) {
      mdns_started = true;
      server.begin();
      if (MDNS.begin("robotcraft")) {
        MDNS.addService("robotcraft", "tcp", SERVER_PORT);
        Serial.println("mDNS: robotcraft.local");
      }
      Serial.print("IP: ");
      Serial.println(WiFi.localIP());
    }
  } else {
    stop_client();
    delay(20);
    return;
  }

  if (client && !client.connected()) {
    Serial.println("Cliente desconectado.");
    stop_client();
  }

  if (!client || !client.connected()) {
    WiFiClient incoming = server.accept();
    if (incoming) {
      stop_client();
      client = incoming;
      client.setNoDelay(true);
      rx_line = "";
      Serial.print("Cliente conectado: ");
      Serial.println(client.remoteIP());
      send_line("HELLO ROBOTCRAFT 1 ESP32");
      last_state_ms = 0;
    }
  }

  const unsigned long now = millis();
  float dt = (now - last_tick_ms) / 1000.0f;
  last_tick_ms = now;
  dt = clampf(dt, 0.0f, 0.1f);
  update_motion(dt);

  if (client && client.connected()) {
    while (client.available()) {
      const char c = (char)client.read();
      if (c == '\n') {
        handle_line(rx_line);
        rx_line = "";
      } else if (c != '\r' && rx_line.length() < MAX_LINE_LENGTH) {
        rx_line += c;
      }
    }

    if (now - last_state_ms >= STATE_PERIOD_MS) {
      last_state_ms = now;
      send_state();
    }
  }

  delay(2);
}
