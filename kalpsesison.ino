#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// FOR OLED 
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ADC
#define ADC_PIN 36
const int sampleRate = 1000;
const int sampleDelay = 1000000 / sampleRate;

// BLE CONNECTION
#define SERVICE_UUID        "4fa2c794-213d-4c3e-80e5-79a0b16cbdf4"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

BLEServer* pServer = nullptr;
BLECharacteristic* pCharacteristic = nullptr;

bool deviceConnected = false;
bool oldDeviceConnected = false;

// OLED DRAW 
int xPos = 0;
int lastY = SCREEN_HEIGHT / 2;
int displayCounter = 0;

// DC REMOVAL 
float dcAlpha = 0.995;
float dcEstimate = 2048;

//  MOVING AVERAGE 
#define MA_SIZE 4
int maBuffer[MA_SIZE] = {0};
int maIndex = 0;
long maSum = 0;

//  FIR 51 TAP 
#define FIR_TAP_NUM 51
float firBuffer[FIR_TAP_NUM] = {0};
int firIndex = 0;

float firCoeffs[FIR_TAP_NUM] = {
  0.0010,0.0012,0.0015,0.0018,0.0021,
  0.0025,0.0030,0.0036,0.0042,0.0048,
  0.0055,0.0062,0.0069,0.0076,0.0082,
  0.0088,0.0093,0.0097,0.0100,0.0102,
  0.0103,0.0104,0.0105,0.0105,0.0105,
  0.0105,0.0105,0.0105,0.0104,0.0103,
  0.0102,0.0100,0.0097,0.0093,0.0088,
  0.0082,0.0076,0.0069,0.0062,0.0055,
  0.0048,0.0042,0.0036,0.0030,0.0025,
  0.0021,0.0018,0.0015,0.0012,0.0010
};

//  KALMAN FILTER 
float kx = 0;
float kp = 1;
float kq = 0.01;
float kr = 2;

// NORMALIZE
float sigMin = 100000;
float sigMax = -100000;

// CALLBACK 
class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) { deviceConnected = true; }
  void onDisconnect(BLEServer* pServer) { deviceConnected = false; }
};

// SETUP 
void setup() {

  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(ADC_PIN, ADC_11db);

  // OLED
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    for (;;);
  }

  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(10, 25);
  display.println("SMART-RHYTHM");
  display.display();
  delay(1500);

  // BLE
  BLEDevice::init("SMART-RHYTHM");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  BLEService *service = pServer->createService(SERVICE_UUID);

  pCharacteristic = service->createCharacteristic(
    CHARACTERISTIC_UUID,
    BLECharacteristic::PROPERTY_NOTIFY
  );

  pCharacteristic->addDescriptor(new BLE2902());
  service->start();

  BLEDevice::startAdvertising();

  display.clearDisplay();
  display.setCursor(10, 25);
  display.println("BLE WAITING...");
  display.display();
}

void loop() {

  unsigned long t0 = micros();

  int raw = analogRead(ADC_PIN);

  dcEstimate = dcAlpha * dcEstimate + (1 - dcAlpha) * raw;
  float x = raw - dcEstimate;

  maSum -= maBuffer[maIndex];
  maBuffer[maIndex] = x;
  maSum += x;
  maIndex = (maIndex + 1) % MA_SIZE;
  float maOut = maSum / MA_SIZE;

  // FIR FILTER
  firBuffer[firIndex] = maOut;
  firIndex = (firIndex + 1) % FIR_TAP_NUM;

  float firOut = 0;
  int idx = firIndex;

  for (int i = 0; i < FIR_TAP_NUM; i++) {
    idx = (idx != 0) ? idx - 1 : FIR_TAP_NUM - 1;
    firOut += firBuffer[idx] * firCoeffs[i];
  }

  // KALMAN FILTER
  float xp = kx;
  kp = kp + kq;
  float kg = kp / (kp + kr);
  kx = xp + kg * (firOut - xp);
  kp = (1 - kg) * kp;

  float filtered = kx;

  // NORMALIZE
  if (filtered < sigMin) sigMin = filtered;
  if (filtered > sigMax) sigMax = filtered;

  float norm = map(filtered, sigMin, sigMax, 0, 4095);
  Serial.println(filtered);

  if (deviceConnected) {
    int v = (int)norm;
    uint8_t data[2] = { (v >> 8) & 0xFF, v & 0xFF };
    pCharacteristic->setValue(data, 2);
    pCharacteristic->notify();
  }

  int y = map((int)norm, 0, 4095, SCREEN_HEIGHT - 1, 0);
  display.drawLine(xPos - 1, lastY, xPos, y, SSD1306_WHITE);
  lastY = y;
  xPos++;

  if (xPos >= SCREEN_WIDTH) {
    xPos = 0;
    display.clearDisplay();
  }

  displayCounter++;
  if (displayCounter >= 25) {
    display.display();
    displayCounter = 0;
  }

  // BLE reconnect 
  if (!deviceConnected && oldDeviceConnected) {
    delay(500);
    BLEDevice::startAdvertising();
    oldDeviceConnected = deviceConnected;
  }
  if (deviceConnected && !oldDeviceConnected) {
    oldDeviceConnected = deviceConnected;
    display.clearDisplay();
  }

  // TIMING 
  while (micros() - t0 < sampleDelay);
}
