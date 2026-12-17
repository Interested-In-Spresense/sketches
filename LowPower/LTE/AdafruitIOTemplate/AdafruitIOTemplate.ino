/*
 *  AdafruitIOTemplate.ino - Adafruit IO MQTT template via LTE for Low-Power Sensing
 *  Author Interested-In-Spresense
 *
 *  This library is free software; you can redistribute it and/or
 *  modify it under the terms of the GNU Lesser General Public
 *  License as published by the Free Software Foundation; either
 *  version 2.1 of the License, or (at your option) any later version.
 *
 *  This library is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 *  Lesser General Public License for more details.
 *
 *  You should have received a copy of the GNU Lesser General Public
 *  License along with this library; if not, write to the Free Software
 *  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
 */

#include <SDHCI.h>
#include <LTE.h>
#include <ArduinoMqttClient.h>
#include <LowPower.h>
#include <RTC.h>

// Change the settings according to your SIM card.
#define APP_LTE_APN "iijmio.jp"
#define APP_LTE_USER_NAME "mio@iij"
#define APP_LTE_PASSWORD "iij"
#define APP_LTE_AUTH_TYPE LTE_NET_AUTHTYPE_CHAP
#define APP_LTE_IP_TYPE LTE_NET_IPTYPE_V4V6
#define APP_LTE_RAT LTE_NET_RAT_CATM

// Change the settings according to your Adafruit IO account.
#define IO_USERNAME "YOUR_ADAFRUIT_IO_USERNAME"
#define IO_KEY "YOUR_ADAFRUIT_IO_KEY"
#define ADAFRUIT_BROKER "io.adafruit.com"
#define ADAFRUIT_PORT 8883
#define ADAFRUIT_ROOT_CA "adafruit-ca.der"

#define DATA_TOPIC IO_USERNAME "/feeds/data"

// Deep sleep interval settings (adjust as needed).
#define LOW_POWER_SLEEP_SEC 3600
//#define LOW_POWER_SLEEP_SEC 3

SDClass theSD;
LTE lteAccess;
LTETLSClient tlsClient;
MqttClient mqttClient(tlsClient);

static bool doAttach()
{
  while (lteAccess.begin() != LTE_SEARCHING) {
    Serial.println("Could not transition to LTE_SEARCHING.");
    return false;
  }

  if (lteAccess.attach(APP_LTE_RAT,
                       APP_LTE_APN,
                       APP_LTE_USER_NAME,
                       APP_LTE_PASSWORD,
                       APP_LTE_AUTH_TYPE,
                       APP_LTE_IP_TYPE,
                       false) != LTE_CONNECTING) {
    Serial.println("An error occurred, shutdown and try again.");
    lteAccess.shutdown();
    sleep(1);
    return false;
  }

  Serial.println("Attempting to connect to network.");

  while (lteAccess.getStatus() != LTE_READY) {
    if (lteAccess.getStatus() == LTE_ERROR) {
      Serial.println("LTE attach failed; shutdown and retry.");
      lteAccess.shutdown();
      return false;
    }
    sleep(1);
  }

  Serial.println("attach succeeded.");
  return true;
}

static void sleepForLowPower()
{
  mqttClient.stop();
  lteAccess.shutdown();
  Serial.print("Going to deep sleep for ");
  Serial.print(LOW_POWER_SLEEP_SEC);
  Serial.println(" sec.");
  delay(100);
  LowPower.deepSleep(LOW_POWER_SLEEP_SEC);
}

static bool publishValue(const char* topic, float value)
{
  String payload(value, 2);
  Serial.print("Sending message to topic: ");
  Serial.println(topic);
  Serial.print("Publish: ");
  Serial.println(payload);

  if (!mqttClient.beginMessage(topic, (unsigned long)payload.length())) {
    return false;
  }
  mqttClient.print(payload);
  return mqttClient.endMessage() != 0;
}

void setup()
{
  Serial.begin(115200);
  Serial.println("Wake up!");

  LowPower.begin();
  Serial.println("lowpower begin!");

  while (!theSD.begin()) {
    Serial.println("SD init failed; retrying.");
    sleep(1);
  }

  while (!doAttach()) {
    Serial.println("LTE attach failed; retrying.");
    sleep(1);
  }

  RTC.begin();
  unsigned long currentTime = 0;
  while ((currentTime = lteAccess.getTime()) == 0) {
    sleep(1);
  }
  RtcTime rtc(currentTime);
  RTC.setTime(rtc);
  randomSeed((unsigned long)currentTime);

  File rootCert = theSD.open(ADAFRUIT_ROOT_CA, FILE_READ);
  if (!rootCert) {
    Serial.println("ERROR: CA file not found!");
    sleepForLowPower();
  }

  Serial.print("CA file size = ");
  Serial.println(rootCert.size());
  tlsClient.setCACert(rootCert, rootCert.size());
  rootCert.close();

  mqttClient.setUsernamePassword(IO_USERNAME, IO_KEY);

  Serial.print("Attempting to connect to the MQTT broker: ");
  Serial.println(ADAFRUIT_BROKER);

  if (!mqttClient.connect(ADAFRUIT_BROKER, ADAFRUIT_PORT)) {
    Serial.print("MQTT connection failed! Error code = ");
    Serial.println(mqttClient.connectError());
    sleepForLowPower();
  }

  Serial.println("You're connected to the MQTT broker!");
}

void loop()
{
  static float data = 10.0f;
  int change = random(-1, 2);
  data += (float)change;

  bool dataOk = publishValue(DATA_TOPIC, data);

  Serial.print("data=");
  Serial.print(data);
  Serial.print(" dataOk=");
  Serial.println(dataOk ? 1 : 0);

  if (!dataOk) {
    Serial.println("*** ERROR! LTE reboot! ***");
    mqttClient.stop();
    lteAccess.shutdown();
    while (!doAttach()) {
      Serial.println("Connecting Network...");
      sleep(1);
    }
  }

  sleep(3);
  sleepForLowPower();
}
