/*
 *  SoilMonitoring.ino - Soil monitoring on Adafruit IO via LTE for Low-Power Sensing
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

#include <LowPower.h>
#include <SDHCI.h>
#include <LTE.h>
#include <ArduinoMqttClient.h>
#include <SoftwareSerial.h>
#include "SLT5006.h"

// RX=29, TX=30 on Spresense; ENA=2.
static const uint8_t RX_PIN = 29;
static const uint8_t TX_PIN = 30;
static const uint8_t ENABLE_PIN = 2;

SoftwareSerial sw(RX_PIN, TX_PIN);
SLT5006 Sensor(sw, ENABLE_PIN);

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

#define TEMPERATURE_TOPIC IO_USERNAME "/feeds/temperature"
#define VWC_TOPIC IO_USERNAME "/feeds/vwc"
#define EC_PORE_TOPIC IO_USERNAME "/feeds/ec-pore"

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

static bool publishFloat(const char* topic, float value)
{
  String payload(value, 4);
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

  Serial.println("SLT5006 sample_softserial start");
  Sensor.begin(ENABLE_PIN);
  Sensor.enable();

  while (!theSD.begin()) {
    Serial.println("SD init failed; retrying.");
    sleep(1);
  }

  while (!doAttach()) {
    Serial.println("LTE attach failed; retrying.");
    sleep(1);
  }

  uint8_t major, minor, rev;
  if (Sensor.version(major, minor, rev)) {
    Serial.print("FW version: ");
    Serial.print(major); Serial.print(".");
    Serial.print(minor); Serial.print(".");
    Serial.println(rev);
  } else {
    Serial.println("version get failed");
  }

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
  if (!Sensor.send()) {
    Serial.println("send failed");
    sleep(3);
    sleepForLowPower();
  }

  if (!Sensor.receive(5000)) {
    Serial.println("receive failed");
    sleep(3);
    sleepForLowPower();
  }

  float temperature = Sensor.temp();
  float vwc = Sensor.vwc();
  float ecPore = Sensor.ec_pore();

  bool temperatureOk = publishFloat(TEMPERATURE_TOPIC, temperature);
  bool vwcOk = publishFloat(VWC_TOPIC, vwc);
  bool ecPoreOk = publishFloat(EC_PORE_TOPIC, ecPore);

  Serial.print("Temp[degC]=");
  Serial.print(temperature, 4);
  Serial.print(", VWC[%]=");
  Serial.print(vwc, 4);
  Serial.print(", EC_PORE[dS/m]=");
  Serial.println(ecPore, 4);

  if (!temperatureOk || !vwcOk || !ecPoreOk) {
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
