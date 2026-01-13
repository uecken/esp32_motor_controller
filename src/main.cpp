#include <M5StickC.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ==== BLE設定 ====
#define SERVICE_UUID           "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

BLEServer *pServer = NULL;
BLECharacteristic *pTxCharacteristic;
bool deviceConnected = false;
bool oldDeviceConnected = false;

// ==== GPIO設定 ====
const int LEFT_MOTOR_PIN = 26;
const int RIGHT_MOTOR_PIN = 0;

// ==== PWM設定（LEDC） ====
const int PWM_FREQ = 50;
const int PWM_RESOLUTION = 16;
const int LEFT_CHANNEL = 0;
const int RIGHT_CHANNEL = 1;

// ==== パルス幅設定（FT-MSC-2CH制御カーブより） ====
// 1000us=CCW(-100%), 1500us=Stop, 2000us=CW(+100%)
// デッドバンド: 1480-1520us
const int PULSE_MIN = 1000;
const int PULSE_STOP = 1500;
const int PULSE_MAX = 2000;

// ==== 現在の速度設定 ====
int speedPercent = 100;
int currentLeftSpeed = 0;
int currentRightSpeed = 0;

// 速度(-100〜+100)をパルス幅に変換（線形）
int speedToPulse(int speed) {
  // speed: -100 to +100
  // pulse: 1000 to 2000 (linear mapping)
  // 0 -> 1500, +100 -> 2000, -100 -> 1000
  return PULSE_STOP + (speed * 5);
}

// パルス幅をduty値に変換
uint32_t pulseToDuty(int pulseUs) {
  return (uint32_t)((pulseUs * 65535UL) / 20000UL);
}

// モーター速度設定（速度値で指定: -100〜+100）
void setMotors(int leftSpeed, int rightSpeed) {
  currentLeftSpeed = constrain(leftSpeed, -100, 100);
  currentRightSpeed = constrain(rightSpeed, -100, 100);
  
  int leftPulse = speedToPulse(currentLeftSpeed);
  int rightPulse = speedToPulse(-currentRightSpeed);  // 右モーターは逆向き
  
  Serial.printf("Motors: L=%d(%dus) R=%d(%dus)\n", 
    currentLeftSpeed, leftPulse, currentRightSpeed, rightPulse);
  
  ledcWrite(LEFT_CHANNEL, pulseToDuty(leftPulse));
  ledcWrite(RIGHT_CHANNEL, pulseToDuty(rightPulse));
}

// BLE送信関数
void bleSend(const char* msg) {
  if (deviceConnected) {
    pTxCharacteristic->setValue((uint8_t*)msg, strlen(msg));
    pTxCharacteristic->notify();
  }
}

// 状態表示更新
void updateDisplay(const char* state) {
  M5.Lcd.fillScreen(BLACK);
  M5.Lcd.setCursor(5, 5);
  M5.Lcd.setTextSize(2);
  M5.Lcd.println(state);
  M5.Lcd.setCursor(5, 30);
  M5.Lcd.setTextSize(1);
  M5.Lcd.printf("Spd:%d%% L:%d R:%d", speedPercent, currentLeftSpeed, currentRightSpeed);
}

// ==== 移動コマンド ====
void moveForward() {
  int spd = speedPercent;
  setMotors(spd, spd);
  updateDisplay("FORWARD");
  char buf[32];
  snprintf(buf, sizeof(buf), "FWD:%d\n", spd);
  bleSend(buf);
}

void moveBackward() {
  int spd = speedPercent;
  setMotors(-spd, -spd);
  updateDisplay("BACKWARD");
  char buf[32];
  snprintf(buf, sizeof(buf), "BWD:%d\n", spd);
  bleSend(buf);
}

void turnRight() {
  int spd = speedPercent;
  setMotors(-spd, spd);
  updateDisplay("RIGHT");
  char buf[32];
  snprintf(buf, sizeof(buf), "RIGHT:%d\n", spd);
  bleSend(buf);
}

void turnLeft() {
  int spd = speedPercent;
  setMotors(spd, -spd);
  updateDisplay("LEFT");
  char buf[32];
  snprintf(buf, sizeof(buf), "LEFT:%d\n", spd);
  bleSend(buf);
}

void stopMotors() {
  setMotors(0, 0);
  updateDisplay("STOP");
  bleSend("STOP\n");
}

// ジョイスティック制御（x: -100〜100, y: -100〜100）
void joystickControl(int x, int y) {
  // 速度レベルを適用
  int scaledX = (x * speedPercent) / 100;
  int scaledY = (y * speedPercent) / 100;
  
  // ミキシング
  int leftSpeed = scaledY - scaledX;
  int rightSpeed = scaledY + scaledX;
  
  leftSpeed = constrain(leftSpeed, -100, 100);
  rightSpeed = constrain(rightSpeed, -100, 100);
  
  setMotors(leftSpeed, rightSpeed);
  
  M5.Lcd.fillScreen(BLACK);
  M5.Lcd.setCursor(5, 5);
  M5.Lcd.setTextSize(1);
  M5.Lcd.printf("JOY X:%d Y:%d", x, y);
  M5.Lcd.setCursor(5, 20);
  M5.Lcd.printf("L:%d R:%d", leftSpeed, rightSpeed);
  M5.Lcd.setCursor(5, 35);
  M5.Lcd.printf("Speed:%d%%", speedPercent);
}

// 速度設定
void setSpeed(int percent) {
  speedPercent = constrain(percent, 0, 100);
  Serial.printf("Speed set to %d%%\n", speedPercent);
  char buf[32];
  snprintf(buf, sizeof(buf), "SPD:%d\n", speedPercent);
  bleSend(buf);
  
  M5.Lcd.fillScreen(BLACK);
  M5.Lcd.setCursor(20, 20);
  M5.Lcd.setTextSize(2);
  M5.Lcd.printf("SPD:%d%%", speedPercent);
}

// コマンド処理
void processCommand(const String& cmd) {
  Serial.printf("CMD: [%s]\n", cmd.c_str());
  
  if (cmd.length() == 0) return;
  
  // J:x,y - ジョイスティック
  if (cmd.startsWith("J:")) {
    int commaPos = cmd.indexOf(',');
    if (commaPos > 2) {
      int x = cmd.substring(2, commaPos).toInt();
      int y = cmd.substring(commaPos + 1).toInt();
      Serial.printf("Joy: x=%d, y=%d\n", x, y);
      joystickControl(x, y);
    }
    return;
  }
  
  // V:speed - 速度設定
  if (cmd.startsWith("V:")) {
    int spd = cmd.substring(2).toInt();
    Serial.printf("Speed: %d\n", spd);
    setSpeed(spd);
    return;
  }
  
  // 単一文字コマンド
  char c = cmd.charAt(0);
  switch (c) {
    case 'F': case 'f': moveForward();  break;
    case 'B': case 'b': moveBackward(); break;
    case 'R': case 'r': turnRight();    break;
    case 'L': case 'l': turnLeft();     break;
    case 'S': case 's': stopMotors();   break;
    case '1': setSpeed(25);  break;
    case '2': setSpeed(50);  break;
    case '3': setSpeed(75);  break;
    case '4': setSpeed(100); break;
  }
}

// ==== BLEコールバック ====
class MyServerCallbacks: public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) {
    deviceConnected = true;
    Serial.println("BLE Connected");
    M5.Lcd.fillScreen(BLACK);
    M5.Lcd.setCursor(5, 10);
    M5.Lcd.setTextSize(2);
    M5.Lcd.println("BLE OK");
  }

  void onDisconnect(BLEServer* pServer) {
    deviceConnected = false;
    Serial.println("BLE Disconnected");
    stopMotors();
  }
};

class MyCallbacks: public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pCharacteristic) {
    String rxValue = pCharacteristic->getValue().c_str();
    rxValue.trim();  // 改行除去
    
    Serial.printf("BLE RX: [%s] len=%d\n", rxValue.c_str(), rxValue.length());
    
    if (rxValue.length() > 0) {
      processCommand(rxValue);
    }
  }
};

void setupBLE() {
  BLEDevice::init("ESP32-Robot");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());
  
  BLEService *pService = pServer->createService(SERVICE_UUID);
  
  pTxCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID_TX,
    BLECharacteristic::PROPERTY_NOTIFY
  );
  pTxCharacteristic->addDescriptor(new BLE2902());
  
  BLECharacteristic *pRxCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID_RX,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  pRxCharacteristic->setCallbacks(new MyCallbacks());
  
  pService->start();
  
  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  BLEDevice::startAdvertising();
  
  Serial.println("BLE Ready: ESP32-Robot");
}

// シリアルバッファ
String serialBuffer = "";

void setup() {
  M5.begin();
  M5.Lcd.setRotation(3);
  M5.Lcd.fillScreen(BLACK);
  M5.Lcd.setTextColor(WHITE);
  
  Serial.begin(115200);
  delay(100);
  
  ledcSetup(LEFT_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcSetup(RIGHT_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(LEFT_MOTOR_PIN, LEFT_CHANNEL);
  ledcAttachPin(RIGHT_MOTOR_PIN, RIGHT_CHANNEL);
  
  stopMotors();
  setupBLE();
  
  Serial.println("\n=== ESP32 Robot Ready ===");
  Serial.printf("Speed: %d%%\n", speedPercent);
  
  M5.Lcd.setCursor(5, 5);
  M5.Lcd.setTextSize(1);
  M5.Lcd.println("ESP32-Robot");
  M5.Lcd.setCursor(5, 20);
  M5.Lcd.printf("Speed:%d%%", speedPercent);
  M5.Lcd.setCursor(5, 35);
  M5.Lcd.println("BLE Ready");
}

void loop() {
  M5.update();
  
  // シリアル入力処理
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialBuffer.length() > 0) {
        processCommand(serialBuffer);
        serialBuffer = "";
      }
    } else {
      serialBuffer += c;
    }
  }
  
  // ボタン処理
  if (M5.BtnA.wasPressed()) {
    stopMotors();
  }
  
  if (M5.BtnB.wasPressed()) {
    if (speedPercent >= 100) setSpeed(25);
    else if (speedPercent >= 75) setSpeed(100);
    else if (speedPercent >= 50) setSpeed(75);
    else setSpeed(50);
  }
  
  // BLE再接続
  if (!deviceConnected && oldDeviceConnected) {
    delay(500);
    pServer->startAdvertising();
    oldDeviceConnected = deviceConnected;
  }
  if (deviceConnected && !oldDeviceConnected) {
    oldDeviceConnected = deviceConnected;
  }
  
  delay(10);
}
