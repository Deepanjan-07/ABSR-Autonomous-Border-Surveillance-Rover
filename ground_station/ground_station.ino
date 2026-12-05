/*
  ABSR - GROUND STATION (NodeMCU ESP8266 + SX1278 / Ra-02 433 MHz LoRa)
  Also retains ESP32 fallback via #if defined(ESP8266) ... #else ... #endif

  NodeMCU ESP8266 <-> SX1278 / Ra-02 Wiring:
    VCC  -> 3V3   (NEVER connect to 5V / VIN!)
    GND  -> GND
    SCK  -> D5    (GPIO 14)
    MISO -> D6    (GPIO 12)
    MOSI -> D7    (GPIO 13)
    NSS  -> D8    (GPIO 15)
    RST  -> D1    (GPIO 5)
    DIO0 -> D2    (GPIO 4)

  Arduino IDE Board: "NodeMCU 1.0 (ESP-12E Module)" | Baud: 115200
*/
#include <SPI.h>
#include <LoRa.h>

#define LORA_FREQ  433E6
#define LORA_SF    9

#if defined(ESP8266)
  // NodeMCU ESP8266 Hardware SPI uses D5(SCK), D6(MISO), D7(MOSI) automatically
  #define SS_PIN    D8   // GPIO 15
  #define RST_PIN   D1   // GPIO 5
  #define DIO0_PIN  D2   // GPIO 4
#else
  // ESP32 (Bharat Pi ESP32) fallback pins
  #define SCK_PIN   18
  #define MISO_PIN  19
  #define MOSI_PIN  23
  #define SS_PIN    5
  #define RST_PIN   27
  #define DIO0_PIN  26
#endif

String rxLine = "";
bool loraReady = false;
unsigned long lastRetryMs = 0;

bool initLora() {
#if defined(ESP8266)
  SPI.begin();
#else
  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, SS_PIN);
  LoRa.setSPI(SPI);
#endif
  LoRa.setPins(SS_PIN, RST_PIN, DIO0_PIN);

  if (!LoRa.begin(LORA_FREQ)) {
    return false;
  }

  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.setPreambleLength(12);
  LoRa.setSyncWord(0xA5);
  LoRa.enableCrc();
  LoRa.setTxPower(17);
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(500);

  loraReady = initLora();
  if (loraReady) {
    Serial.println("READY");
  } else {
    Serial.println("ERR,LoRa module not found - check 3.3V and SPI wiring (retrying...)");
  }
}

void sendCommand(const String& m) {
  if (!loraReady) return;
  for (int i = 0; i < 3; i++) {
    LoRa.beginPacket();
    LoRa.print(m);
    LoRa.endPacket();
    delay(150);
    yield();
  }
}

void loop() {
  if (!loraReady) {
    if (millis() - lastRetryMs >= 2000) {
      lastRetryMs = millis();
      loraReady = initLora();
      if (loraReady) {
        Serial.println("READY");
      } else {
        Serial.println("ERR,LoRa not found - check 3.3V & D5/D6/D7/D8/D1/D2");
      }
    }
    yield();
    return;
  }

  int size = LoRa.parsePacket();
  if (size) {
    String p = "";
    while (LoRa.available()) {
      p += (char)LoRa.read();
    }
    p.replace("\n", " ");
    p.replace("\r", " ");
    Serial.println("RX," + String(LoRa.packetRssi()) + "," + String(LoRa.packetSnr(), 1) + "," + p);
  }

  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      rxLine.trim();
      if (rxLine.startsWith("TX,")) {
        sendCommand(rxLine.substring(3));
      }
      rxLine = "";
    } else if (c != '\r' && rxLine.length() < 200) {
      rxLine += c;
    }
  }

  yield();
}
