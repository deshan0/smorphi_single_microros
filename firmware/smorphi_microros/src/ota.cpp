#include "ota.h"

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <WiFi.h>

#include "base_controller.h"
#include "settings.h"

static bool updating = false, failed = false;

// Called after the password check and before the first flash write.
static void onStart() {
  Serial.println("Update over Wi-Fi: stopping the motors");
  updating = true;
  if (!baseStartUpdate()) {
    Serial.println("Motor board not answering, update cancelled");
    Update.abort();  // nothing has been written; ArduinoOTA then reports an error
  }
}

static void onEnd() { Serial.println("Update done, restarting"); }

static void onError(ota_error_t error) {
  if (error == OTA_AUTH_ERROR) {
    Serial.println("Update refused: wrong password");
    return;
  }
  Serial.printf("Update failed (error %d: %s), the old firmware keeps running\n", (int)error, Update.errorString());
  if (!updating) return;
  updating = false;
  failed = true;
  baseEndUpdate();
}

void otaSetup() {
  if (!robot.ota_pass[0]) return;
  ArduinoOTA.setHostname(robot.name);
  ArduinoOTA.setPassword(robot.ota_pass);
  ArduinoOTA.setMdnsEnabled(false);  // uploads go to the IP address
  ArduinoOTA.onStart(onStart);
  ArduinoOTA.onEnd(onEnd);
  ArduinoOTA.onError(onError);
}

bool otaHandle() {
  static uint32_t last = 0;
  static bool listening = false;
  // Not on every loop: each check allocates a packet buffer.
  if (!robot.ota_pass[0] || millis() - last < 50) return false;
  last = millis();

  bool up = WiFi.status() == WL_CONNECTED;
  if (up != listening) {  // start when Wi-Fi comes up, start afresh after a reconnect
    if (up) {
      ArduinoOTA.begin();
      Serial.printf("Update over Wi-Fi ready at %s\n", WiFi.localIP().toString().c_str());
    } else {
      ArduinoOTA.end();
    }
    listening = up;
  }
  failed = false;
  ArduinoOTA.handle();  // does nothing while stopped
  return failed;
}
