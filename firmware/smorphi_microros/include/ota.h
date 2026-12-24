// Firmware update over Wi-Fi (ArduinoOTA). Off until a password is saved on the robot: serial command "ota <password>".
#pragma once

void otaSetup();   // once, after settingsLoad()
// Call from every loop(). Blocks while an upload runs. True once after an upload failed (normal operation resumes).
bool otaHandle();
