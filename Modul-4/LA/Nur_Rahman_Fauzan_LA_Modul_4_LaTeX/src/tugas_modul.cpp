// Tugas Modul 4 - Pengendali konveyor dengan tombol darurat (E-STOP)
// Contoh sistem yang membutuhkan interrupt, watchdog, dan multitasking.
//
//  - Interrupt  : tombol E-STOP mematikan motor langsung dari dalam ISR.
//  - Watchdog   : task kontrol wajib memberi makan Task Watchdog; bila task
//                 kontrol macet, sistem di-reset dan kembali ke keadaan aman.
//  - Multitasking: task kontrol (core 1) dan task tampilan (core 0) berjalan
//                 terpisah dan bertukar data lewat queue.
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <esp_idf_version.h>

// ---------------- Pin ----------------
#define PIN_SDA 21
#define PIN_SCL 22
#define PIN_POT 34        // potensiometer: setpoint kecepatan
#define PIN_BTN_ESTOP 27  // tombol darurat (interrupt, FALLING)
#define PIN_BTN_START 14  // tombol START / reset E-STOP (polling)
#define PIN_BTN_HANG 26   // tombol simulasi hang pada task kontrol (polling)
#define PIN_MOTOR_EN 25   // LED hijau: motor diizinkan berputar
#define PIN_MOTOR_PWM 33  // LED biru: kecepatan motor (PWM)
#define PIN_LED_ALARM 32  // LED merah: E-STOP aktif

#define OLED_ADDR 0x3C
#define WDT_TIMEOUT_S 3      // batas waktu watchdog task kontrol
#define PERIODE_KONTROL_MS 50
#define PERIODE_TAMPIL_MS 200

U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);

enum Keadaan : uint8_t { STOP = 0, RUN = 1, ESTOP = 2 };
const char *const NAMA_KEADAAN[] = {"STOP", "RUN", "E-STOP"};

// Data yang dikirim task kontrol ke task tampilan lewat queue
struct Status {
  uint8_t keadaan;
  uint8_t kecepatanPersen;
  uint32_t siklus;      // jumlah siklus task kontrol sejak boot
  uint32_t jumlahEStop; // jumlah E-STOP sejak boot
};

QueueHandle_t antreanStatus;

// Dipakai bersama oleh ISR dan task kontrol
volatile bool eStopTerkunci = false;
volatile uint32_t jumlahEStop = 0;
portMUX_TYPE muxEStop = portMUX_INITIALIZER_UNLOCKED;

// ---------------- Interrupt: tombol darurat ----------------
// Motor dimatikan di dalam ISR, bukan lewat flag, supaya tetap berhenti
// walaupun task kontrol sedang macet.
void IRAM_ATTR isrEStop() {
  digitalWrite(PIN_MOTOR_EN, LOW);
  digitalWrite(PIN_LED_ALARM, HIGH);
  portENTER_CRITICAL_ISR(&muxEStop);
  if (!eStopTerkunci) {
    eStopTerkunci = true;
    jumlahEStop++;
  }
  portEXIT_CRITICAL_ISR(&muxEStop);
}

// ---------------- Watchdog ----------------
void siapkanWatchdog() {
#if ESP_IDF_VERSION_MAJOR >= 5
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = WDT_TIMEOUT_S * 1000;
  cfg.idle_core_mask = 0;
  cfg.trigger_panic = true; // reset sistem saat batas waktu terlampaui
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) {
    esp_task_wdt_init(&cfg);
  }
#else
  esp_task_wdt_init(WDT_TIMEOUT_S, true); // true = panic lalu reset
#endif
}

const char *namaAlasanReset(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "POWERON";
    case ESP_RST_SW:       return "SW";
    case ESP_RST_PANIC:    return "PANIC";
    case ESP_RST_INT_WDT:  return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT:      return "WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    default:               return "LAIN";
  }
}

// ---------------- Task 1: kontrol motor (core 1) ----------------
void taskKontrol(void *pv) {
  esp_task_wdt_add(NULL); // task ini diawasi watchdog

  Status st = {STOP, 0, 0, 0};
  bool startSebelum = HIGH, hangSebelum = HIGH, eStopSebelum = false;
  TickType_t waktuBangun = xTaskGetTickCount();

  while (true) {
    // 1) Baca masukan
    int adc = analogRead(PIN_POT);                // 0..4095
    uint8_t setpoint = map(adc, 0, 4095, 0, 100); // persen
    bool startKini = digitalRead(PIN_BTN_START);
    bool hangKini = digitalRead(PIN_BTN_HANG);

    bool eStop;
    uint32_t nEStop;
    portENTER_CRITICAL(&muxEStop);
    eStop = eStopTerkunci;
    nEStop = jumlahEStop;
    portEXIT_CRITICAL(&muxEStop);

    // 2) Logika keadaan
    if (eStop && !eStopSebelum) {
      Serial.println("[KONTROL] E-STOP: motor sudah dimatikan oleh ISR");
    }
    if (eStop) {
      st.keadaan = ESTOP;
    }
    if (startKini == LOW && startSebelum == HIGH) { // tepi turun tombol START
      if (digitalRead(PIN_BTN_ESTOP) == HIGH) {     // E-STOP sudah dilepas
        portENTER_CRITICAL(&muxEStop);
        eStopTerkunci = false;
        portEXIT_CRITICAL(&muxEStop);
        eStop = false;
        digitalWrite(PIN_LED_ALARM, LOW);
        st.keadaan = RUN;
        Serial.println("[KONTROL] START ditekan -> RUN");
      }
    }

    // 3) Keluaran
    if (st.keadaan == RUN) {
      st.kecepatanPersen = setpoint;
      analogWrite(PIN_MOTOR_PWM, map(setpoint, 0, 100, 0, 255));
      // EN hanya dinaikkan bila E-STOP tidak aktif. Pemeriksaan dan penulisan
      // dilakukan dalam satu critical section supaya ISR tidak menyela di antaranya.
      portENTER_CRITICAL(&muxEStop);
      if (!eStopTerkunci) {
        digitalWrite(PIN_MOTOR_EN, HIGH);
      }
      portEXIT_CRITICAL(&muxEStop);
    } else {
      st.kecepatanPersen = 0;
      analogWrite(PIN_MOTOR_PWM, 0);
      digitalWrite(PIN_MOTOR_EN, LOW);
    }

    // 4) Kirim status terbaru ke task tampilan (queue berkapasitas 1)
    st.siklus++;
    st.jumlahEStop = nEStop;
    xQueueOverwrite(antreanStatus, &st);

    // 5) Simulasi hang: task kontrol terjebak, watchdog tidak diberi makan
    if (hangKini == LOW && hangSebelum == HIGH) {
      Serial.println("[KONTROL] Tombol HANG: task kontrol sengaja macet (while(true))");
      while (true) {
      }
    }

    startSebelum = startKini;
    hangSebelum = hangKini;
    eStopSebelum = eStop;

    // 6) Beri makan watchdog: bukti bahwa satu siklus kontrol selesai
    esp_task_wdt_reset();
    vTaskDelayUntil(&waktuBangun, pdMS_TO_TICKS(PERIODE_KONTROL_MS));
  }
}

// ---------------- Task 2: tampilan OLED dan log (core 0) ----------------
void taskTampilan(void *pv) {
  const char *alasan = namaAlasanReset(esp_reset_reason());
  Status st = {STOP, 0, 0, 0};
  unsigned long terakhirTerima = millis();
  unsigned long terakhirLog = 0;
  float sudut = 0;

  while (true) {
    Status baru;
    if (xQueueReceive(antreanStatus, &baru, 0) == pdTRUE) {
      st = baru;
      terakhirTerima = millis();
    }
    // Tidak ada data baru > 500 ms berarti task kontrol tidak merespons
    bool kontrolHidup = (millis() - terakhirTerima) < 500;

    char baris[32];
    oled.clearBuffer();
    oled.setFont(u8g2_font_6x10_tf);

    snprintf(baris, sizeof(baris), "KONVEYOR [%s]", NAMA_KEADAAN[st.keadaan]);
    oled.drawStr(0, 9, baris);
    // Roda kecil: tanda bahwa task tampilan masih berjalan
    oled.drawCircle(120, 6, 5);
    oled.drawLine(120, 6, 120 + (int)(5 * cos(sudut)), 6 + (int)(5 * sin(sudut)));
    sudut += 0.5f;
    if (sudut > 2 * PI) sudut -= 2 * PI;

    snprintf(baris, sizeof(baris), "Kecepatan: %3u %%", st.kecepatanPersen);
    oled.drawStr(0, 20, baris);
    oled.drawFrame(0, 23, 104, 7);
    if (st.kecepatanPersen > 0) {
      oled.drawBox(2, 25, st.kecepatanPersen, 3);
    }

    snprintf(baris, sizeof(baris), "Kontrol: %s", kontrolHidup ? "OK" : "MACET!");
    oled.drawStr(0, 41, baris);
    snprintf(baris, sizeof(baris), "E-stop:%lu Up:%lus", (unsigned long)st.jumlahEStop,
             millis() / 1000UL);
    oled.drawStr(0, 52, baris);
    snprintf(baris, sizeof(baris), "Reset: %s", alasan);
    oled.drawStr(0, 63, baris);
    oled.sendBuffer();

    if (millis() - terakhirLog >= 1000) {
      terakhirLog = millis();
      Serial.printf("[STATUS] t=%lus keadaan=%s kecepatan=%u%% siklus=%lu estop=%lu kontrol=%s\n",
                    millis() / 1000UL, NAMA_KEADAAN[st.keadaan], st.kecepatanPersen,
                    (unsigned long)st.siklus, (unsigned long)st.jumlahEStop,
                    kontrolHidup ? "OK" : "MACET");
    }
    vTaskDelay(pdMS_TO_TICKS(PERIODE_TAMPIL_MS));
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_MOTOR_EN, OUTPUT);
  pinMode(PIN_LED_ALARM, OUTPUT);
  digitalWrite(PIN_MOTOR_EN, LOW); // keadaan aman saat boot: motor mati
  digitalWrite(PIN_LED_ALARM, LOW);
  analogWrite(PIN_MOTOR_PWM, 0);
  pinMode(PIN_BTN_ESTOP, INPUT_PULLUP);
  pinMode(PIN_BTN_START, INPUT_PULLUP);
  pinMode(PIN_BTN_HANG, INPUT_PULLUP);

  Wire.begin(PIN_SDA, PIN_SCL);
  oled.setI2CAddress(OLED_ADDR * 2);
  oled.begin();

  Serial.println();
  Serial.println("=== Pengendali Konveyor (Tugas Modul 4) ===");
  Serial.printf("Alasan reset terakhir: %s\n", namaAlasanReset(esp_reset_reason()));
  Serial.printf("Watchdog task kontrol: timeout %d s\n", WDT_TIMEOUT_S);
  Serial.println("Keadaan awal STOP. Tekan START untuk menjalankan konveyor.");

  antreanStatus = xQueueCreate(1, sizeof(Status));
  siapkanWatchdog();
  attachInterrupt(digitalPinToInterrupt(PIN_BTN_ESTOP), isrEStop, FALLING);

  xTaskCreatePinnedToCore(taskKontrol, "Kontrol", 4096, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(taskTampilan, "Tampilan", 4096, NULL, 1, NULL, 0);
}

void loop() {
  // Seluruh pekerjaan ada di dua task di atas.
  vTaskDelay(pdMS_TO_TICKS(1000));
}
