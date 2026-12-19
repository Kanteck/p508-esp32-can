#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <Preferences.h>
#include "driver/twai.h"

#define CAN_TX_PIN GPIO_NUM_4
#define CAN_RX_PIN GPIO_NUM_5

const char* AP_SSID = "Peugeot508_CAN";
const char* AP_PASS = "12345678";

WebServer server(80);
Preferences prefs;

volatile uint32_t rxTotalCount = 0;
volatile uint32_t txSignCount = 0;
volatile uint32_t txHudCount = 0;
volatile uint32_t cnt1E5 = 0;
volatile uint32_t cnt168 = 0;
volatile uint32_t longPressCount = 0;
bool twaiOk = false;

uint8_t savedB1 = 0x10;
String staSsid = "";
String staPass = "";
uint8_t steerTargetB0 = 0x00;
uint16_t steerHoldMs = 1500;
bool autoHudClear = false;
uint16_t hudTargetId = 0x1E5;
uint8_t hudTriggerB0 = 0x00;
uint8_t hudClearFrame[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

String last1E9 = "Brak";
String last268 = "Brak";
String last1E5 = "Brak";
String last168 = "Brak";
String last21F = "Brak";
String last276 = "Brak";
String last0F6 = "Brak";
String last1A5 = "Brak";
String last165 = "Brak";

const int LOG_SIZE = 12;
String hudLog[LOG_SIZE];
int hudLogIdx = 0;
String prev1E5 = "";
String prev168 = "";

bool repeatEnabled = false;
uint8_t custom268[8] = {0x46, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
uint32_t lastRepeatMs = 0;

uint8_t customHud[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
bool txSelfGuard = false;

uint32_t steerPressStart = 0;
bool steerLongFired = false;

String formatFrame(const twai_message_t& m) {
  char buf[32];
  int pos = 0;
  buf[0] = '\0';
  for (int i = 0; i < m.data_length_code && i < 8; i++) {
    pos += snprintf(buf + pos, sizeof(buf) - pos, "%02X ", m.data[i]);
  }
  return String(buf);
}

uint8_t parseHexByte(const String& s, uint8_t fallback) {
  if (s.length() == 0) return fallback;
  return (uint8_t)strtoul(s.c_str(), nullptr, 16);
}

void pushHudLog(uint16_t id, const String& dataStr) {
  char line[64];
  snprintf(line, sizeof(line), "%6lus | 0x%03X | %s", millis() / 1000UL, id, dataStr.c_str());
  hudLog[hudLogIdx] = String(line);
  hudLogIdx = (hudLogIdx + 1) % LOG_SIZE;
}

const char* twaiStateName(twai_state_t st) {
  switch (st) {
    case TWAI_STATE_STOPPED: return "STOPPED";
    case TWAI_STATE_RUNNING: return "RUNNING";
    case TWAI_STATE_BUS_OFF: return "BUS_OFF";
    case TWAI_STATE_RECOVERING: return "RECOVERING";
    default: return "UNKNOWN";
  }
}

void sendFrame8(uint16_t id, const uint8_t d[8], bool isHud) {
  twai_message_t txMsg;
  memset(&txMsg, 0, sizeof(txMsg));
  txMsg.identifier = id;
  txMsg.extd = 0;
  txMsg.rtr = 0;
  txMsg.data_length_code = 8;
  memcpy(txMsg.data, d, 8);

  txSelfGuard = true;
  if (twai_transmit(&txMsg, pdMS_TO_TICKS(10)) == ESP_OK) {
    if (isHud) {
      txHudCount++;
    } else {
      txSignCount++;
      last268 = formatFrame(txMsg);
    }
  }
  txSelfGuard = false;
}

void loadSettings() {
  prefs.begin("p508can", true);
  savedB1 = prefs.getUChar("b1", 0x10);
  if (savedB1 == 0xFF) savedB1 = 0x10;
  staSsid = prefs.getString("ssid", "");
  staPass = prefs.getString("pass", "");
  steerTargetB0 = prefs.getUChar("swb0", 0x00);
  steerHoldMs = prefs.getUShort("swhold", 1500);
  autoHudClear = prefs.getBool("hauto", false);
  hudTargetId = prefs.getUShort("hid", 0x1E5);
  hudTriggerB0 = prefs.getUChar("htrig", 0x00);
  prefs.getBytes("hclr", hudClearFrame, sizeof(hudClearFrame));
  prefs.end();
  custom268[1] = savedB1;
  memcpy(customHud, hudClearFrame, sizeof(customHud));
}

void setupWiFi() {
  if (staSsid.length() > 0) {
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(AP_SSID, AP_PASS);
    WiFi.begin(staSsid.c_str(), staPass.c_str());
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
  }
}

void setupCAN() {
    gpio_reset_pin(CAN_TX_PIN);
  gpio_reset_pin(CAN_RX_PIN);
  
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  g_config.rx_queue_len = 64;
  g_config.tx_queue_len = 16;

  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_125KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  
  

  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) {
    if (twai_start() == ESP_OK) {
      twaiOk = true;
    }
  }
}

void handleRoot() {
  char hexB[8][4];
  char hexH[8][4];
  for (int i = 0; i < 8; i++) {
    snprintf(hexB[i], sizeof(hexB[i]), "%02X", custom268[i]);
    snprintf(hexH[i], sizeof(hexH[i]), "%02X", customHud[i]);
  }
  char savedB1Hex[4], swB0Hex[4], trigHex[4], hudIdHex[6];
  snprintf(savedB1Hex, sizeof(savedB1Hex), "%02X", savedB1);
  snprintf(swB0Hex, sizeof(swB0Hex), "%02X", steerTargetB0);
  snprintf(trigHex, sizeof(trigHex), "%02X", hudTriggerB0);
  snprintf(hudIdHex, sizeof(hudIdHex), "%03X", hudTargetId);

  twai_status_info_t st;
  memset(&st, 0, sizeof(st));
  twai_get_status_info(&st);

  String staInfo = (WiFi.status() == WL_CONNECTED)
                     ? ("<span style='color:#4caf50'>Polaczono (" + WiFi.localIP().toString() + ")</span>")
                     : "Niepolaczono";

  String html = "<!DOCTYPE html><html><head><meta charset='UTF-8'>";
  html += "<meta name='viewport' content='width=device-width, initial-scale=1'>";
  html += "<title>Peugeot 508 RXH - ESP32 Faza 2 HUD</title>";
  html += "<style>body{font-family:Arial;background:#111;color:#eee;padding:12px;font-size:14px;}";
  html += ".card{background:#1e1e1e;padding:12px;border-radius:10px;margin-bottom:12px;}";
  html += ".btn{display:inline-block;padding:8px 12px;background:#0078d7;color:#fff;text-decoration:none;border-radius:7px;border:none;font-size:13px;margin:3px 2px;cursor:pointer;}";
  html += ".btn2{background:#2e7d32;}.btn3{background:#c62828;}";
  html += "input.hx{width:34px;text-align:center;background:#2c2c2c;color:#4fc3f7;border:1px solid #555;border-radius:5px;padding:5px;font-family:monospace;}";
  html += "input.txt{width:95%;background:#2c2c2c;color:#eee;border:1px solid #555;border-radius:5px;padding:6px;margin:4px 0;}";
  html += "pre{background:#151515;padding:8px;border-radius:6px;color:#80deea;font-size:12px;overflow-x:auto;}";
  html += "code{color:#4fc3f7;}</style></head><body>";
  html += "<h3>Peugeot 508 RXH — ESP32-S3 (Faza 2: HUD 0x1E5 / 0x168)</h3>";

  html += "<div class='card'><b>CAN 125k:</b> " + String(twaiOk ? "<span style='color:#4caf50'>AKTYWNY</span>" : "<span style='color:#f44336'>BLAD</span>");
  html += " (<code>" + String(twaiStateName(st.state)) + "</code>)<br>";
  html += "<b>RX:</b> <code>" + String(rxTotalCount) + "</code> | <b>TX 268:</b> <code>" + String(txSignCount) + "</code> | <b>TX HUD:</b> <code>" + String(txHudCount) + "</code><br>";
  html += "<b>TEC:</b> <code>" + String(st.tx_error_counter) + "</code> | <b>REC:</b> <code>" + String(st.rx_error_counter) + "</code> | <b>Missed:</b> <code>" + String(st.rx_missed_count) + "</code><br>";
    String scanRes = "brak";
  twai_stop();
  twai_driver_uninstall();
  const char* spNames[] = {"125k", "500k", "250k", "100k"};
  twai_timing_config_t spCfgs[] = {
    TWAI_TIMING_CONFIG_125KBITS(),
    TWAI_TIMING_CONFIG_500KBITS(),
    TWAI_TIMING_CONFIG_250KBITS(),
    TWAI_TIMING_CONFIG_100KBITS()
  };
  for (int s = 0; s < 4; s++) {
    twai_general_config_t gc = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_LISTEN_ONLY);
    twai_filter_config_t fc = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    if (twai_driver_install(&gc, &spCfgs[s], &fc) == ESP_OK && twai_start() == ESP_OK) {
      twai_message_t m;
      if (twai_receive(&m, pdMS_TO_TICKS(80)) == ESP_OK) {
        scanRes = String(spNames[s]) + " ID=0x" + String(m.identifier, HEX) + " [" + formatFrame(m) + "]";
        twai_stop();
        twai_driver_uninstall();
        break;
      }
      twai_stop();
      twai_driver_uninstall();
    }
  }
  twaiOk = false;
  setupCAN();
  html += "<b>Skan CAN:</b> <code>" + scanRes + "</code><br>";

  html += "<b>Aktywne B1 (SpeedSign):</b> <code>0x" + String(savedB1Hex) + "</code> | <b>Auto-clear HUD:</b> <code>" + String(autoHudClear ? "ON" : "OFF") + "</code><br>";
  html += "<b>Hotspot STA:</b> " + staInfo + "<br>";
  html += "<b>0x1E9 (NAC znak):</b> <code>" + last1E9 + "</code><br>";
  html += "<b>0x268 (wyslana):</b> <code>" + last268 + "</code><br>";
  html += "<b>0x1E5 (HUD/navi 1, n=" + String(cnt1E5) + "):</b> <code>" + last1E5 + "</code><br>";
  html += "<b>0x168 (HUD/navi 2, n=" + String(cnt168) + "):</b> <code>" + last168 + "</code><br>";
  html += "<b>0x21F (kierownica):</b> <code>" + last21F + "</code> (dlugie: <code>" + String(longPressCount) + "</code>)<br>";
  html += "<b>0x276 (zegar):</b> <code>" + last276 + "</code> | <b>0x0F6 (temp):</b> <code>" + last0F6 + "</code><br>";
  html += "<b>0x1A5 (RDS 1):</b> <code>" + last1A5 + "</code><br>";
  html += "<b>0x165 (RDS 2):</b> <code>" + last165 + "</code><br>";
  html += "<a class='btn' href='/'>Odswiez ramki</a>";
  html += "<a class='btn btn3' href='/clearLog'>Wyczysc historie HUD</a></div>";

  html += "<div class='card'><b>Historia zmian 0x1E5 / 0x168 (ostatnie 12):</b><pre>";
  for (int i = 0; i < LOG_SIZE; i++) {
    int idx = (hudLogIdx + i) % LOG_SIZE;
    if (hudLog[idx].length() > 0) {
      html += hudLog[idx] + "\n";
    }
  }
  html += "</pre></div>";

  html += "<div class='card'><b>Tester i auto-nadpisanie HUD 508 I (0x1E5 / 0x168):</b><br><br>";
  html += "<form method='GET' action='/sendHud'>";
  html += "ID: <select name='id' style='background:#2c2c2c;color:#4fc3f7;padding:5px;border-radius:5px;border:1px solid #555;'>";
  html += "<option value='1E5'" + String(hudTargetId == 0x1E5 ? " selected" : "") + ">0x1E5</option>";
  html += "<option value='168'" + String(hudTargetId == 0x168 ? " selected" : "") + ">0x168</option></select> ";
  html += "Wyzwalacz B0 (hex): <input class='hx' name='trig' value='" + String(trigHex) + "' maxlength='2'><br><br>";
  for (int i = 0; i < 8; i++) {
    html += "<input class='hx' name='h" + String(i) + "' value='" + String(hexH[i]) + "' maxlength='2'> ";
  }
  html += "<br><br><button class='btn' type='submit'>Wyslij raz</button>";
  html += "<a class='btn btn2' href='/sendHud?id=" + String(hudIdHex) + "&h0=00&h1=00&h2=00&h3=00&h4=00&h5=00&h6=00&h7=00'>Wyslij zera</a>";
  html += "<a class='btn " + String(autoHudClear ? "btn3" : "btn2") + "' href='/toggleAutoHud'>";
  html += String(autoHudClear ? "Wylacz auto-nadpisanie" : "Wlacz auto-nadpisanie") + "</a></form></div>";

  html += "<div class='card'><b>Tester 0x268 (SpeedSign, hex):</b><br><br>";
  html += "<form method='GET' action='/send268'>";
  for (int i = 0; i < 8; i++) {
    html += "<input class='hx' name='b" + String(i) + "' value='" + String(hexB[i]) + "' maxlength='2'> ";
  }
  html += "<br><br><button class='btn' type='submit'>Wyslij raz</button>";
  html += "<a class='btn " + String(repeatEnabled ? "btn3" : "btn2") + "' href='/toggleRepeat'>";
  html += String(repeatEnabled ? "STOP petla 200ms" : "START petla 200ms") + "</a>";
  html += "<a class='btn btn2' href='/saveB1'>Zapisz B1 na stale</a>";
  html += "<a class='btn' href='/resetB1'>Przywroc B1=10</a></form></div>";

  html += "<div class='card'><b>Ustawienia (Faza 3 + Wi-Fi Hotspot STA):</b><form method='POST' action='/saveCfg'>";
  html += "Hotspot SSID (puste = tylko AP):<input class='txt' name='ssid' value='" + staSsid + "'>";
  html += "Haslo hotspota:<input class='txt' name='pass' type='password' value='" + staPass + "'>";
  html += "Przycisk 0x21F B0 (hex, 00=wyl): <input class='hx' name='swb0' value='" + String(swB0Hex) + "' maxlength='2'> ";
  html += "Czas (ms): <input class='hx' style='width:54px' name='swhold' value='" + String(steerHoldMs) + "'><br><br>";
  html += "<button class='btn btn2' type='submit'>Zapisz i restartuj</button></form></div>";

  html += "<div class='card'><b>Aktualizacja OTA (.bin):</b><br><br>";
  html += "<form method='POST' action='/update' enctype='multipart/form-data'>";
  html += "<input type='file' name='update' accept='.bin' required><br><br>";
  html += "<button class='btn' type='submit'>Wgraj .bin</button></form></div>";
  html += "</body></html>";
  server.send(200, "text/html", html);
}

void handleSendHud() {
  if (server.hasArg("id")) {
    uint16_t parsedId = (uint16_t)strtoul(server.arg("id").c_str(), nullptr, 16);
    if (parsedId == 0x1E5 || parsedId == 0x168) {
      hudTargetId = parsedId;
    }
  }
  if (server.hasArg("trig")) {
    hudTriggerB0 = parseHexByte(server.arg("trig"), hudTriggerB0);
  }
  for (int i = 0; i < 8; i++) {
    String key = "h" + String(i);
    if (server.hasArg(key)) {
      customHud[i] = parseHexByte(server.arg(key), customHud[i]);
      hudClearFrame[i] = customHud[i];
    }
  }
  prefs.begin("p508can", false);
  prefs.putUShort("hid", hudTargetId);
  prefs.putUChar("htrig", hudTriggerB0);
  prefs.putBytes("hclr", hudClearFrame, sizeof(hudClearFrame));
  prefs.end();

  sendFrame8(hudTargetId, customHud, true);
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleToggleAutoHud() {
  autoHudClear = !autoHudClear;
  prefs.begin("p508can", false);
  prefs.putBool("hauto", autoHudClear);
  prefs.end();
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleClearLog() {
  for (int i = 0; i < LOG_SIZE; i++) {
    hudLog[i] = "";
  }
  hudLogIdx = 0;
  prev1E5 = "";
  prev168 = "";
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleSend268() {
  for (int i = 0; i < 8; i++) {
    String key = "b" + String(i);
    if (server.hasArg(key)) {
      custom268[i] = parseHexByte(server.arg(key), custom268[i]);
    }
  }
  sendFrame8(0x268, custom268, false);
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleSaveB1() {
  savedB1 = custom268[1];
  prefs.begin("p508can", false);
  prefs.putUChar("b1", savedB1);
  prefs.end();
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleResetB1() {
  savedB1 = 0x10;
  custom268[1] = 0x10;
  prefs.begin("p508can", false);
  prefs.putUChar("b1", 0x10);
  prefs.end();
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleToggleRepeat() {
  repeatEnabled = !repeatEnabled;
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleSaveCfg() {
  prefs.begin("p508can", false);
  if (server.hasArg("ssid")) prefs.putString("ssid", server.arg("ssid"));
  if (server.hasArg("pass")) prefs.putString("pass", server.arg("pass"));
  if (server.hasArg("swb0")) prefs.putUChar("swb0", parseHexByte(server.arg("swb0"), steerTargetB0));
  if (server.hasArg("swhold")) prefs.putUShort("swhold", (uint16_t)server.arg("swhold").toInt());
  prefs.end();
  server.send(200, "text/plain", "Zapisano. Restart ESP32-S3...");
  delay(400);
  ESP.restart();
}

void setupWebServer() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/sendHud", HTTP_GET, handleSendHud);
  server.on("/toggleAutoHud", HTTP_GET, handleToggleAutoHud);
  server.on("/clearLog", HTTP_GET, handleClearLog);
  server.on("/send268", HTTP_GET, handleSend268);
  server.on("/saveB1", HTTP_GET, handleSaveB1);
  server.on("/resetB1", HTTP_GET, handleResetB1);
  server.on("/toggleRepeat", HTTP_GET, handleToggleRepeat);
  server.on("/saveCfg", HTTP_POST, handleSaveCfg);

  server.on("/update", HTTP_POST, []() {
    server.send(200, "text/plain", (Update.hasError()) ? "BLAD OTA!" : "SUKCES! Restart ESP32-S3...");
    delay(500);
    ESP.restart();
  }, []() {
    HTTPUpload& upload = server.upload();
    if (upload.status == UPLOAD_FILE_START) {
      Update.begin(UPDATE_SIZE_UNKNOWN);
    } else if (upload.status == UPLOAD_FILE_WRITE) {
      Update.write(upload.buf, upload.currentSize);
    } else if (upload.status == UPLOAD_FILE_END) {
      Update.end(true);
    }
  });

  server.begin();
}

void setup() {
  Serial.begin(115200);
  delay(300);
  loadSettings();
  setupWiFi();
  setupCAN();
  setupWebServer();
}

void loop() {
  server.handleClient();

  if (repeatEnabled && millis() - lastRepeatMs >= 200) {
    lastRepeatMs = millis();
    sendFrame8(0x268, custom268, false);
  }

  twai_message_t rxMsg;
  while (twai_receive(&rxMsg, 0) == ESP_OK) {
    rxTotalCount++;

    if (!rxMsg.extd) {
      switch (rxMsg.identifier) {
        case 0x1E9:
          if (rxMsg.data_length_code >= 3) {
            last1E9 = formatFrame(rxMsg);
            if (bitRead(rxMsg.data[2], 3) == 1) {
              uint8_t d[8] = {rxMsg.data[0], savedB1, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
              sendFrame8(0x268, d, false);
            }
          }
          break;
        case 0x1E5:
          cnt1E5++;
          last1E5 = formatFrame(rxMsg);
          if (last1E5 != prev1E5) {
            prev1E5 = last1E5;
            pushHudLog(0x1E5, last1E5);
          }
          if (autoHudClear && !txSelfGuard && hudTargetId == 0x1E5 &&
              rxMsg.data_length_code >= 1 && rxMsg.data[0] == hudTriggerB0) {
            sendFrame8(0x1E5, hudClearFrame, true);
          }
          break;
        case 0x168:
          cnt168++;
          last168 = formatFrame(rxMsg);
          if (last168 != prev168) {
            prev168 = last168;
            pushHudLog(0x168, last168);
          }
          if (autoHudClear && !txSelfGuard && hudTargetId == 0x168 &&
              rxMsg.data_length_code >= 1 && rxMsg.data[0] == hudTriggerB0) {
            sendFrame8(0x168, hudClearFrame, true);
          }
          break;
        case 0x21F:
          last21F = formatFrame(rxMsg);
          if (steerTargetB0 != 0x00 && rxMsg.data_length_code >= 1) {
            if (rxMsg.data[0] == steerTargetB0) {
              if (steerPressStart == 0) {
                steerPressStart = millis();
                steerLongFired = false;
              } else if (!steerLongFired && millis() - steerPressStart >= steerHoldMs) {
                steerLongFired = true;
                longPressCount++;
              }
            } else {
              steerPressStart = 0;
              steerLongFired = false;
            }
          }
          break;
        case 0x276:
          last276 = formatFrame(rxMsg);
          break;
        case 0x0F6:
          last0F6 = formatFrame(rxMsg);
          break;
        case 0x1A5:
          last1A5 = formatFrame(rxMsg);
          break;
        case 0x165:
          last165 = formatFrame(rxMsg);
          break;
      }
    }
  }

  twai_status_info_t status_info;
  if (twai_get_status_info(&status_info) == ESP_OK && status_info.state == TWAI_STATE_BUS_OFF) {
    twai_initiate_recovery();
  }
}
