/**
 * Sainlogic console tap -> MQTT bridge (ESP32)
 *
 * Rebuilt from axlan/sainlogic-sdr, whose ESP8266 firmware tapped the two
 * signal lines the indoor console's 433.92MHz receiver exposes:
 *
 *   GPIO5 (PIN_STROBE) - goes low while the console is receiving a packet
 *   GPIO4 (PIN_DATA)   - the demodulated PPM data stream
 *
 * The PPM demodulation, CRC-8/NRSC-5 check and field decoding are carried
 * over unchanged - they are proven. What is new here is everything that made
 * the last failure invisible for so long:
 *
 *   - OTA updates, so serial is never needed again
 *   - logs and health published over MQTT, so there is nothing to plug in
 *   - an edge counter on the data pin, so a disconnected tap reports itself
 *     instead of just going quiet
 *
 * The MQTT topic and JSON keys deliberately match the old firmware so the
 * existing Home Assistant sensors resume with no HA-side changes.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PubSubClient.h>

#include "ring_buffer.h"
#include "ppm_tracker.h"
#include "data_decode.h"
#include "secrets.h"

// Console tap. GPIO5 goes low during receive; GPIO4 carries the data.
#define PIN_STROBE 5
#define PIN_DATA 4

// Target time between samples.
// Expected samples/symbol = SAMPLE_PERIOD_US / 46.3us
#define SAMPLE_PERIOD_US 40

// Parameters for synching data
#define MIN_SAMPLES 4
#define MAX_SAMPLES 16

#define TOPIC_DATA "weather_decoded"
#define TOPIC_RAW "weather_bridge/raw"
#define TOPIC_LOG "weather_bridge/log"
#define TOPIC_STATUS "weather_bridge/status"
#define TOPIC_AVAIL "weather_bridge/availability"

// The outdoor unit transmits every ~16s. If nothing decodes for this long the
// bridge is not doing its job, and says so rather than failing silently.
#define STALE_AFTER_MS (5 * 60 * 1000UL)
#define STATUS_PERIOD_MS 30000UL
#define MQTT_RETRY_MS 5000UL

WiFiClient wifi_client;
PubSubClient client(wifi_client);

BinaryPpmTracker tracker(MIN_SAMPLES, MAX_SAMPLES);

hw_timer_t *sample_timer = nullptr;

uint32_t packets_decoded = 0;
uint32_t crc_failures = 0;
uint32_t overruns = 0;
uint32_t last_decode_ms = 0;
uint32_t last_status_ms = 0;
uint32_t last_mqtt_try_ms = 0;

// Log to serial and, when connected, to MQTT. Serial still works if you happen
// to have it wired, but nothing depends on it.
void log_line(const String &msg) {
  Serial.println(msg);
  if (client.connected()) {
    client.publish(TOPIC_LOG, msg.c_str());
  }
}

void setup_wifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(OTA_HOSTNAME);
  // Let the ESP32 reconnect on its own rather than blocking the sampler.
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.print("Connecting to ");
  Serial.println(WIFI_SSID);

  const uint32_t started = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - started < 20000) {
    delay(250);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println();
    Serial.print("WiFi connected, IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("\nWiFi did not connect; will keep retrying in background");
  }
}

void setup_ota() {
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);

  // Sampling at 25kHz starves the OTA socket and corrupts the image, so the
  // timer is stopped for the duration of the update.
  ArduinoOTA.onStart([]() {
    if (sample_timer != nullptr) {
      timerAlarmDisable(sample_timer);
    }
    Serial.println("OTA start");
  });
  ArduinoOTA.onEnd([]() { Serial.println("OTA end"); });
  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("OTA error %u\n", error);
    if (sample_timer != nullptr) {
      timerAlarmEnable(sample_timer);
    }
  });

  ArduinoOTA.begin();
}

// Non-blocking: one attempt per MQTT_RETRY_MS. The original firmware spun in a
// blocking while-loop here, which stalled sampling whenever the broker blipped.
void mqtt_reconnect() {
  if (client.connected() || WiFi.status() != WL_CONNECTED) {
    return;
  }
  if (millis() - last_mqtt_try_ms < MQTT_RETRY_MS) {
    return;
  }
  last_mqtt_try_ms = millis();

  String client_id = "sainlogic-bridge-";
  client_id += String((uint32_t)ESP.getEfuseMac(), HEX);

  // Retained LWT: if this bridge dies, HA sees "offline" rather than a stale
  // reading frozen at whatever it last published.
  const bool ok = client.connect(client_id.c_str(), MQTT_USER, MQTT_PASSWORD,
                                 TOPIC_AVAIL, 0, true, "offline");
  if (ok) {
    client.publish(TOPIC_AVAIL, "online", true);
    log_line("MQTT connected as " + client_id);
  } else {
    Serial.printf("MQTT connect failed, rc=%d\n", client.state());
  }
}

void publish_status() {
  const uint32_t edges = edge_count();
  const bool tap_alive = edges > 0;
  const uint32_t since_decode =
      (last_decode_ms == 0) ? 0 : (millis() - last_decode_ms);
  const bool stale = (last_decode_ms == 0) || (since_decode > STALE_AFTER_MS);

  String json = "{";
  json += "\"uptime_s\": " + String(millis() / 1000) + ", ";
  json += "\"rssi\": " + String(WiFi.RSSI()) + ", ";
  json += "\"ip\": \"" + WiFi.localIP().toString() + "\", ";
  json += "\"packets_decoded\": " + String(packets_decoded) + ", ";
  json += "\"crc_failures\": " + String(crc_failures) + ", ";
  json += "\"overruns\": " + String(overruns) + ", ";
  json += "\"tap_edges\": " + String(edges) + ", ";
  // tap_alive == false means the GPIO4 wire is flat: not connected, or the
  // console is not driving it. That is exactly how this bridge failed before.
  json += "\"tap_alive\": " + String(tap_alive ? "true" : "false") + ", ";
  json += "\"seconds_since_decode\": " + String(since_decode / 1000) + ", ";
  json += "\"stale\": " + String(stale ? "true" : "false");
  json += "}";

  client.publish(TOPIC_STATUS, json.c_str(), true);

  if (!tap_alive) {
    log_line("WARNING: no edges on GPIO4 - the console tap looks disconnected");
  } else if (stale) {
    log_line("WARNING: tap is active but nothing has decoded recently");
  }
}

void decode_and_publish(const uint8_t *msg) {
  if (!check_crc(msg)) {
    crc_failures++;
    return;
  }

  // get_temperature() is raw/10 - 40, which is Celsius. The upstream comment
  // calling it Fahrenheit is wrong; only the JSON key needed correcting.
  String json = "{";
  json += String("\"temp_c\": ") + String(get_temperature(msg)) + ", ";
  json += String("\"humidity_%\": ") + String(get_humidity(msg)) + ", ";
  json += String("\"wind_dir_deg\": ") + String(get_direction(msg)) + ", ";
  json += String("\"avr_wind_m/s\": ") + String(get_avr_wind_speed(msg)) + ", ";
  json += String("\"gust_wind_m/s\": ") + String(get_gust_wind_speed(msg)) + ", ";
  json += String("\"rain_mm\": ") + String(get_rain(msg));
  json += "}";

  client.publish(TOPIC_DATA, json.c_str(), json.length());
  packets_decoded++;
  last_decode_ms = millis();
  log_line(json);
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_STROBE, INPUT);
  pinMode(PIN_DATA, INPUT);
  set_sample_pin(PIN_DATA);

  setup_wifi();
  setup_ota();

  client.setServer(MQTT_HOST, MQTT_PORT);
  client.setKeepAlive(60);
  client.setBufferSize(512);

  // 80MHz APB / 80 = 1MHz tick, so the alarm value is microseconds.
  sample_timer = timerBegin(0, 80, true);
  timerAttachInterrupt(sample_timer, &sample_input, true);
  timerAlarmWrite(sample_timer, SAMPLE_PERIOD_US, true);
  timerAlarmEnable(sample_timer);

  Serial.println("Sampler started");
}

void loop() {
  ArduinoOTA.handle();
  mqtt_reconnect();
  client.loop();

  const size_t buffered_len = num_samples();

  // The consumer fell behind the 25kHz ISR; the buffer is no longer coherent.
  if (buffered_len > SAMPLE_LEN / 2) {
    overruns++;
    reset_sampler();
    tracker.reset();
    return;
  }

  for (size_t i = 0; i < buffered_len; i++) {
    tracker.process_sample(get_next_sample());

    if (tracker.cur_rx_len() == MSG_LEN) {
      const uint8_t *msg = tracker.get_msg();

      char hex[MSG_BYTES * 2 + 1];
      for (int b = 0; b < MSG_BYTES; b++) {
        sprintf(&hex[b * 2], "%02X", msg[b]);
      }
      client.publish(TOPIC_RAW, hex);

      decode_and_publish(msg);

      reset_sampler();
      tracker.reset();
      break;
    }
  }

  if (millis() - last_status_ms > STATUS_PERIOD_MS) {
    last_status_ms = millis();
    if (client.connected()) {
      publish_status();
    }
  }
}
