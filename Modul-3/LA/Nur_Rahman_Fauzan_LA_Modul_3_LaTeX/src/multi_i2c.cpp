#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>

#define SDA_PIN 21
#define SCL_PIN 22

// Alamat I2C keempat perangkat pada satu bus
const uint8_t IMU1_ADDR  = 0x68;  // AD0 -> GND
const uint8_t IMU2_ADDR  = 0x69;  // AD0 -> 3V3
const uint8_t OLED1_ADDR = 0x3C;  // menampilkan IMU1
const uint8_t OLED2_ADDR = 0x3D;  // menampilkan IMU2

U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled1(U8G2_R0, U8X8_PIN_NONE);
U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled2(U8G2_R0, U8X8_PIN_NONE);

struct ImuData { float ax, ay, az, gx, gy, gz; };

bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, len, (uint8_t)true) != len) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

int16_t toInt16(uint8_t hi, uint8_t lo) {
  return (int16_t)(((uint16_t)hi << 8) | lo);
}

bool initImu(uint8_t addr) {
  if (!writeReg(addr, 0x6B, 0x00)) return false;  // bangun dari sleep
  if (!writeReg(addr, 0x1B, 0x00)) return false;  // gyro +/-250 dps
  if (!writeReg(addr, 0x1C, 0x00)) return false;  // accel +/-2 g
  return true;
}

bool readImu(uint8_t addr, ImuData &d) {
  uint8_t b[14];
  if (!readRegs(addr, 0x3B, b, 14)) return false;
  d.ax = toInt16(b[0], b[1]) / 16384.0f;
  d.ay = toInt16(b[2], b[3]) / 16384.0f;
  d.az = toInt16(b[4], b[5]) / 16384.0f;
  d.gx = toInt16(b[8], b[9]) / 131.0f;
  d.gy = toInt16(b[10], b[11]) / 131.0f;
  d.gz = toInt16(b[12], b[13]) / 131.0f;
  return true;
}

void scanBus() {
  Serial.print("Perangkat I2C ditemukan:");
  uint8_t n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf(" 0x%02X", a);
      n++;
    }
  }
  Serial.printf(" (total %u)\n", n);
}

void showImu(U8G2 &oled, const char *title, bool ok, const ImuData &d) {
  char line[28];
  oled.clearBuffer();
  oled.setFont(u8g2_font_5x7_tr);
  oled.drawStr(0, 8, title);
  oled.drawHLine(0, 11, 128);
  if (!ok) {
    oled.drawStr(0, 30, "IMU TIDAK TERDETEKSI");
  } else {
    snprintf(line, sizeof(line), "AX: %+.2f g", d.ax);  oled.drawStr(0, 21, line);
    snprintf(line, sizeof(line), "AY: %+.2f g", d.ay);  oled.drawStr(0, 30, line);
    snprintf(line, sizeof(line), "AZ: %+.2f g", d.az);  oled.drawStr(0, 39, line);
    snprintf(line, sizeof(line), "GX: %+.1f dps", d.gx); oled.drawStr(0, 48, line);
    snprintf(line, sizeof(line), "GY: %+.1f dps", d.gy); oled.drawStr(0, 56, line);
    snprintf(line, sizeof(line), "GZ: %+.1f dps", d.gz); oled.drawStr(0, 64, line);
  }
  oled.sendBuffer();
}

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  oled1.setI2CAddress(OLED1_ADDR * 2);
  oled2.setI2CAddress(OLED2_ADDR * 2);
  oled1.begin();
  oled2.begin();

  scanBus();

  // Gagal inisialisasi tidak menghentikan program, agar perangkat lain tetap berjalan
  Serial.printf("Init IMU1 (0x%02X): %s\n", IMU1_ADDR, initImu(IMU1_ADDR) ? "OK" : "GAGAL");
  Serial.printf("Init IMU2 (0x%02X): %s\n", IMU2_ADDR, initImu(IMU2_ADDR) ? "OK" : "GAGAL");
}

void loop() {
  ImuData d1 = {}, d2 = {};
  bool ok1 = readImu(IMU1_ADDR, d1);
  bool ok2 = readImu(IMU2_ADDR, d2);

  showImu(oled1, "IMU1 0x68 -> OLED 0x3C", ok1, d1);
  showImu(oled2, "IMU2 0x69 -> OLED 0x3D", ok2, d2);

  Serial.printf("IMU1 ");
  if (ok1) Serial.printf("AX:%+.2f AY:%+.2f AZ:%+.2f GX:%+.1f GY:%+.1f GZ:%+.1f", d1.ax, d1.ay, d1.az, d1.gx, d1.gy, d1.gz);
  else     Serial.printf("tidak terdeteksi");
  Serial.printf(" | IMU2 ");
  if (ok2) Serial.printf("AX:%+.2f AY:%+.2f AZ:%+.2f GX:%+.1f GY:%+.1f GZ:%+.1f\n", d2.ax, d2.ay, d2.az, d2.gx, d2.gy, d2.gz);
  else     Serial.printf("tidak terdeteksi\n");

  delay(200);
}
