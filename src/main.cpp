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

// ==== BLE接続パラメータ（最適化） ====
// 単位: 1.25ms, BLE仕様の最小値は6 (7.5ms)
// 参照: docs/BLE_TIMING_ANALYSIS.md
const uint16_t BLE_MIN_INTERVAL = 6;   // 7.5ms (6 * 1.25ms)
const uint16_t BLE_MAX_INTERVAL = 12;  // 15ms (12 * 1.25ms)
const uint16_t BLE_LATENCY = 0;        // スレーブレイテンシ（即応答）
const uint16_t BLE_TIMEOUT = 100;      // 1000ms (100 * 10ms)

// ==== GPIO設定 ====
const int LEFT_MOTOR_PIN = 26;
const int RIGHT_MOTOR_PIN = 0;

// ==== PWM設定（LEDC） ====
const int PWM_FREQ = 50;
const int PWM_RESOLUTION = 16;
const int LEFT_CHANNEL = 0;
const int RIGHT_CHANNEL = 1;

// ==== パルス幅設定（FT-MSC-2CH制御カーブより） ====
const int PULSE_MIN = 1000;
const int PULSE_STOP = 1500;
const int PULSE_MAX = 2000;

// ==== 現在の速度設定 ====
int speedPercent = 100;
int currentLeftSpeed = 0;
int currentRightSpeed = 0;

// ==== BLEバッファ ====
String bleBuffer = "";
unsigned long bleLastReceive = 0;
const unsigned long BLE_CMD_TIMEOUT = 15;  // 15ms（フォールバック）

// ==== ジョイスティック デッドゾーン ====
const int JOYSTICK_DEADZONE = 5;

// 速度(-100〜+100)をパルス幅に変換
int speedToPulse(int speed) {
  return PULSE_STOP + (speed * 5);
}

// パルス幅をduty値に変換
uint32_t pulseToDuty(int pulseUs) {
  return (uint32_t)((pulseUs * 65535UL) / 20000UL);
}

// モーター速度設定
void setMotors(int leftSpeed, int rightSpeed) {
  currentLeftSpeed = constrain(leftSpeed, -100, 100);
  currentRightSpeed = constrain(rightSpeed, -100, 100);
  
  int leftPulse = speedToPulse(currentLeftSpeed);
  int rightPulse = speedToPulse(-currentRightSpeed);
  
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
}

void moveBackward() {
  int spd = speedPercent;
  setMotors(-spd, -spd);
  updateDisplay("BACKWARD");
}

void turnRight() {
  int spd = speedPercent;
  setMotors(-spd, spd);
  updateDisplay("RIGHT");
}

void turnLeft() {
  int spd = speedPercent;
  setMotors(spd, -spd);
  updateDisplay("LEFT");
}

void stopMotors() {
  setMotors(0, 0);
  updateDisplay("STOP");
}

// デッドゾーン適用
int applyDeadzone(int value) {
  if (abs(value) <= JOYSTICK_DEADZONE) {
    return 0;
  }
  return value;
}

// ジョイスティック制御
// 座標系: 上=Y正(前進), 下=Y負(後退), 左=X負(左回転), 右=X正(右回転)
void joystickControl(int x, int y) {
  x = applyDeadzone(x);
  y = applyDeadzone(y);
  
  if (x == 0 && y == 0) {
    setMotors(0, 0);
    M5.Lcd.fillScreen(BLACK);
    M5.Lcd.setCursor(30, 20);
    M5.Lcd.setTextSize(2);
    M5.Lcd.println("STOP");
    return;
  }
  
  int scaledX = (x * speedPercent) / 100;
  int scaledY = (y * speedPercent) / 100;
  
  // 旋回成分を50%に減らして前後移動を優先
  // これにより、上に動かしたとき多少Xがずれても前進する
  int turnComponent = scaledX / 2;
  
  int leftSpeed = constrain(scaledY - turnComponent, -100, 100);
  int rightSpeed = constrain(scaledY + turnComponent, -100, 100);
  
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
  
  M5.Lcd.fillScreen(BLACK);
  M5.Lcd.setCursor(20, 20);
  M5.Lcd.setTextSize(2);
  M5.Lcd.printf("SPD:%d%%", speedPercent);
}

// コマンド処理
void processCommand(const String& cmd) {
  if (cmd.length() == 0) return;
  
  Serial.printf("CMD: [%s]\n", cmd.c_str());
  
  if (cmd.startsWith("J:")) {
    int commaPos = cmd.indexOf(',');
    if (commaPos > 2) {
      int x = cmd.substring(2, commaPos).toInt();
      int y = cmd.substring(commaPos + 1).toInt();
      joystickControl(x, y);
    }
    return;
  }
  
  if (cmd.startsWith("V:")) {
    int spd = cmd.substring(2).toInt();
    setSpeed(spd);
    return;
  }
  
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

// BLEバッファ処理
void processBleBuffer() {
  if (bleBuffer.length() == 0) return;
  processCommand(bleBuffer);
  bleBuffer = "";
}

// コマンド完了チェック
bool isCommandComplete(const String& buf) {
  if (buf.startsWith("J:")) {
    int commaPos = buf.indexOf(',');
    if (commaPos > 2) {
      String afterComma = buf.substring(commaPos + 1);
      if (afterComma.length() > 0) {
        char last = afterComma.charAt(afterComma.length() - 1);
        if ((last >= '0' && last <= '9') || last == '-') {
          // 負の数の場合、数字が続くのを待つ
          if (last == '-') return false;
          return true;
        }
      }
    }
    return false;
  }
  
  if (buf.startsWith("V:")) {
    String afterV = buf.substring(2);
    if (afterV.length() > 0) {
      char last = afterV.charAt(afterV.length() - 1);
      if (last >= '0' && last <= '9') {
        return true;
      }
    }
    return false;
  }
  
  return false;
}

// BLE文字受信処理
void receiveBleChar(char c) {
  bleLastReceive = millis();
  
  // 単一文字コマンド（即座に実行）
  if (bleBuffer.length() == 0 && 
      (c == 'F' || c == 'f' || c == 'B' || c == 'b' || 
       c == 'R' || c == 'r' || c == 'L' || c == 'l' || 
       c == 'S' || c == 's' || 
       c == '1' || c == '2' || c == '3' || c == '4')) {
    bleBuffer = String(c);
    processBleBuffer();
    return;
  }
  
  bleBuffer += c;
  
  // コマンド完了チェック
  if (isCommandComplete(bleBuffer)) {
    processBleBuffer();
  }
}

// ==== BLEコールバック ====
class MyServerCallbacks: public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) {
    deviceConnected = true;
    Serial.println("BLE Connected");
    // 注: 接続パラメータはセントラル（スマホ/PC）が決定
    // 低遅延を実現するにはアプリ側の設定も重要
    // 詳細: docs/BLE_TIMING_ANALYSIS.md
    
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
    std::string rxValue = pCharacteristic->getValue();
    
    // 一度のBLE write呼び出しで受け取ったデータは一つのコマンドとして処理
    // これにより、パケット分割による誤認識を防ぐ
    String cmd = "";
    for (size_t i = 0; i < rxValue.length(); i++) {
      char c = rxValue[i];
      if (c != '\n' && c != '\r') {
        cmd += c;
      }
    }
    
    if (cmd.length() > 0) {
      processCommand(cmd);
    }
  }
};

void setupBLE() {
  BLEDevice::init("ESP32-Robot");
  
  // MTUサイズを大きく設定（パケット効率向上）
  BLEDevice::setMTU(64);
  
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
  
  // アドバタイジング設定
  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  
  // 高速接続のためのアドバタイジング間隔設定
  pAdvertising->setMinPreferred(BLE_MIN_INTERVAL);
  pAdvertising->setMaxPreferred(BLE_MAX_INTERVAL);
  
  BLEDevice::startAdvertising();
  
  Serial.println("BLE Ready: ESP32-Robot");
  Serial.printf("Target interval: %.1f-%.1fms\n",
    BLE_MIN_INTERVAL * 1.25, BLE_MAX_INTERVAL * 1.25);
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
  
  // BLEバッファタイムアウト（フォールバック）
  if (bleBuffer.length() > 0 && (millis() - bleLastReceive) > BLE_CMD_TIMEOUT) {
    processBleBuffer();
  }
  
  if (M5.BtnA.wasPressed()) {
    stopMotors();
  }
  
  if (M5.BtnB.wasPressed()) {
    if (speedPercent >= 100) setSpeed(25);
    else if (speedPercent >= 75) setSpeed(100);
    else if (speedPercent >= 50) setSpeed(75);
    else setSpeed(50);
  }
  
  if (!deviceConnected && oldDeviceConnected) {
    delay(500);
    pServer->startAdvertising();
    oldDeviceConnected = deviceConnected;
  }
  if (deviceConnected && !oldDeviceConnected) {
    oldDeviceConnected = deviceConnected;
  }
  
  delay(5);  // ループ間隔を短縮（10ms→5ms）
}
