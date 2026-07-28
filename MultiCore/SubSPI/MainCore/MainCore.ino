/*
 *  MainCore.ino - SubSPI Example using MM-ToF10 (MainCore)
 *
 *  Launches SubCore1 which reads ToF distance via SPI5 (MM-ToF10 add-on board).
 *  MainCore requests distance every 100 ms, prints to Serial, and logs to SD card.
 *
 *  SD card log file: /tof_log.csv
 *    columns: elapsed_ms, distance_mm
 *
 *  This library is free software; you can redistribute it and/or
 *  modify it under the terms of the GNU Lesser General Public
 *  License as published by the Free Software Foundation; either
 *  version 2.1 of the License, or (at your option) any later version.
 */

#ifdef SUBCORE
#error "Core selection is wrong!!"
#endif

#include <MP.h>
#include <SDHCI.h>

#define SUBCORE_ID        1
#define MSG_REQ_DISTANCE  10
#define MSG_RET_DISTANCE  11
#define LOG_FILENAME      "tof_log.csv"
#define TEST_DURATION_MS  10000

struct ToFData {
  float distance_mm;
};

SDClass SD;
File    logFile;
unsigned long startTime = 0;

void setup() {
  Serial.begin(115200);
  delay(500);  // non-blocking startup; avoid while(!Serial) stall

  // --- SD card ---
  if (!SD.begin()) {
    Serial.println("[Main] SD init failed — logging disabled");
  } else {
    // Append to existing file (or create new)
    logFile = SD.open(LOG_FILENAME, FILE_WRITE);
    if (logFile) {
      logFile.println("elapsed_ms,distance_mm");
      logFile.flush();
      Serial.print("[Main] Logging to ");
      Serial.println(LOG_FILENAME);
    } else {
      Serial.println("[Main] SD open failed — logging disabled");
    }
  }

  // --- SubCore ---
  MP.begin(SUBCORE_ID);
  MP.RecvTimeout(3000);

  startTime = millis();

  Serial.println("[Main] SubSPI MM-ToF10 sample started");
  Serial.println("elapsed_ms,distance_mm");
}

void loop() {
  // Check if test duration exceeded
  if (millis() - startTime > TEST_DURATION_MS) {
    if (logFile) {
      logFile.close();
      Serial.println("[Main] File closed after 10 seconds");
    }
    while (1) { delay(10); }  // Stop
  }

  // Request ToF distance from SubCore1
  int ret = MP.Send(MSG_REQ_DISTANCE, (uint32_t)0, SUBCORE_ID);
  if (ret < 0) {
    Serial.print("[Main] MP.Send failed: ");
    Serial.println(ret);
    return;
  }

  int8_t  msgid;
  ToFData *data = nullptr;

  if (MP.Recv(&msgid, &data, SUBCORE_ID) >= 0
      && msgid == MSG_RET_DISTANCE && data != nullptr) {

    unsigned long t = millis();

    // Serial output
    Serial.print(t);
    Serial.print(',');
    Serial.println(data->distance_mm, 1);

    // SD card output
    if (logFile) {
      logFile.print(t);
      logFile.print(',');
      logFile.println(data->distance_mm, 1);
      logFile.flush();
    }
  } else {
    Serial.println("[Main] No data received");
  }
}
