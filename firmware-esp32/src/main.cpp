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

// Console tap.
//
// Upstream (ESP8266) had data on GPIO4 and the receive strobe on GPIO5. On THIS
// board the data stream is measurably on GPIO5: it carries ~500 edges per
// packet (~1000 per 30s at the outdoor unit's ~16s transmit interval), while
// GPIO4 sits flat and never moves. Only the one wire is actually landed.
//
// That is fine. The strobe is not used for decoding - the PPM tracker syncs on
// the data stream itself, and set_sample_pin() below is the only input that
// feeds the decoder. GPIO4 is still watched, purely so it can be reported on.
#define PIN_DATA 5
#define PIN_STROBE 4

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
uint32_t last_data_edges = 0;
uint32_t last_strobe_edges = 0;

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
  // Modem sleep pushes LAN round-trips to 150ms+ and starves the OTA socket
  // badly enough that updates fail part-way through. This board is mains
  // powered, so there is nothing to gain by letting the radio doze.
  WiFi.setSleep(false);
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
  const uint32_t data_edges = edge_count();
  const uint32_t strobe_edges = aux_edge_count();

  // Rates matter more than totals: a line that ticked once at boot and then sat
  // flat is not carrying data, even though its total is non-zero.
  const uint32_t data_rate = data_edges - last_data_edges;
  const uint32_t strobe_rate = strobe_edges - last_strobe_edges;
  last_data_edges = data_edges;
  last_strobe_edges = strobe_edges;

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
  // The data line should carry ~500 edges per packet. The aux line is only
  // watched, so a wire landing on the wrong pin shows up as the rates trading
  // places rather than as silence.
  json += "\"data_pin\": " + String(PIN_DATA) + ", ";
  json += "\"data_edges\": " + String(data_edges) + ", ";
  json += "\"data_new\": " + String(data_rate) + ", ";
  json += "\"data_level\": " + String(sample_level() ? 1 : 0) + ", ";
  json += "\"aux_pin\": " + String(PIN_STROBE) + ", ";
  json += "\"aux_edges\": " + String(strobe_edges) + ", ";
  json += "\"aux_new\": " + String(strobe_rate) + ", ";
  json += "\"aux_level\": " + String(aux_level() ? 1 : 0) + ", ";
  json += "\"seconds_since_decode\": " + String(since_decode / 1000) + ", ";
  json += "\"stale\": " + String(stale ? "true" : "false");
  json += "}";

  client.publish(TOPIC_STATUS, json.c_str(), true);

  if (data_rate == 0 && strobe_rate == 0) {
    log_line("WARNING: both tap lines are flat - either nothing is arriving at "
             "the console, or the wires/GND are not connected");
  } else if (data_rate == 0 && strobe_rate > 0) {
    log_line("WARNING: the data pin is flat but the aux pin is busy - the tap "
             "wire is on the wrong pin (swap PIN_DATA and PIN_STROBE)");
  } else if (stale) {
    log_line("WARNING: data line is active but nothing has decoded recently");
  }
}

void decode_and_publish(const uint8_t *msg) {
  if (!check_crc(msg)) {
    crc_failures++;
    return;
  }

  // get_temperature() returns FAHRENHEIT: the field is a 12-bit value with a
  // 400 offset, scaled by 10, per the Cotech 36-7959 protocol this station
  // speaks (rtl_433 protocol 153). raw/10 - 40 looks like the Celsius idiom but
  // is not - it decodes to degF. Publishing it unconverted under a temp_c key
  // reads ~72 in summer, which is obviously wrong once you look.
  const float temp_c = (get_temperature(msg) - 32.0f) * 5.0f / 9.0f;

  String json = "{";
  json += String("\"temp_c\": ") + String(temp_c) + ", ";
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
  set_aux_pin(PIN_STROBE);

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
