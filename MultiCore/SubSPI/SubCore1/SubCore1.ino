/*
 *  SubCore1.ino - MultiCore SPI Example using MM-ToF10 (SubCore1)
 *
 *  Reads ToF distance via SPI5 using the MM-ToF10 library and sends
 *  1D distance data (mm) to MainCore on request.
 *
 *  Hardware: MM-ToF10 add-on board connected to Spresense extension board.
 *  Library : https://github.com/Interested-In-Spresense/MM-ToF10
 *
 *  This library is free software; you can redistribute it and/or
 *  modify it under the terms of the GNU Lesser General Public
 *  License as published by the Free Software Foundation; either
 *  version 2.1 of the License, or (at your option) any later version.
 */

#if (SUBCORE != 1)
#error "Core selection is wrong!!"
#endif

#include <MP.h>
#include <MM-TOF10.h>

#define MSG_REQ_DISTANCE  10
#define MSG_RET_DISTANCE  11

// Shared result buffer (SubCore static → MainCore reads via MP pointer)
struct ToFData {
  float distance_mm;
};
static ToFData tofBuf;

// ---- Setup -------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(500);

  // Initialize MM-ToF10 (uses SPI5 internally)
  MMToF10.begin();
  MMToF10.sync();
  MMToF10.nomal(ShortDistance, LowSpeed);

  MP.begin();
  MP.RecvTimeout(3000);
  Serial.println("[Sub1] MM-ToF10 ready");
}

// ---- Loop --------------------------------------------------------------
void loop() {
  int8_t msgid;
  uint32_t dummy;

  if (MP.Recv(&msgid, &dummy) >= 0 && msgid == MSG_REQ_DISTANCE) {
    tofBuf.distance_mm = MMToF10.get1d();

    Serial.print("[Sub1] dist=");
    Serial.print(tofBuf.distance_mm, 1);
    Serial.println(" mm");
    Serial.flush();

    MP.Send(MSG_RET_DISTANCE, &tofBuf);

  } else {
    Serial.println("[Sub1] recv timeout");
  }
}
