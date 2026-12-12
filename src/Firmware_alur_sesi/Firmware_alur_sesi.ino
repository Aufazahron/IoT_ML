/*
  ============================================================
  Monitoring Pengering Gabah: Kelembapan Gabah + 3x SHT31
  + Load Cell 1 kg + LCD TFT 2.8"
  Board  : ESP32-S3
  Output : LCD TFT 320x240 (landscape) + Serial Monitor 115200 baud

  Library (Library Manager):
    - Adafruit ILI9341
    - Adafruit GFX Library
    - HX711 Arduino Library (bogde)
    - XPT2046_Touchscreen (Paul Stoffregen)
    - ArduinoJson v7 (Benoit Blanchon)      <- baru, untuk Firebase
  (WiFi, HTTPClient, WiFiClientSecure sudah bawaan board ESP32)

  FIREBASE (Realtime Database lewat REST, sama dengan simulasi_esp32.py)
  ------------------------------------------------------------
  Isi WIFI_SSID, WIFI_PASS, FB_API_KEY di bagian KONFIGURASI di bawah.
  Login memakai akun esp32.device@dryer-iot.com.
  Sensor dibaca & dicetak ke Serial tiap 1 detik. Pembacaan itu dirata-rata,
  lalu rata-ratanya dikirim ke Firebase tiap 15 detik.
  Dua task terpisah di core 0 (layar & sensor tidak terhenti):
   AKTUATOR, tiap 2 detik (relay cepat tanggap):
    GET  active_session                  -> sesi yang sedang berjalan
    GET  sessions/<sid>                  -> status "run", target_weight_g
    GET  commands/esp32_1                -> mode manual: heater/fan/motor
   DATA, tiap 15 detik:
    PUT  readings/<sid>/<epoch>          -> temp_1..3, rh_1..3, weight_g, rpm,
                                            soil_mv, soil_pct, status aktuator
    PUT  device_status/esp32_1           -> online, last_seen, weight_g, moisture_pct
    PUT  events/<sid>/<epoch>_oh / _dn   -> overheat / done
  ALUR SESI (dimulai dari alat):
    Ketuk MULAI SESI -> timbang gabah di penampung -> TAMBAH LAGI / SETUJU
    -> katup buka, 5 detik, tutup. Berat diakumulasi sampai SETUJU, lalu alat
    membuat sessions/esp_<epoch> dan active_session. Reading baru dikirim
    setelah sesi berjalan. Load cell hanya menimbang penampung, jadi sesi
    dihentikan manual (ketuk panel sesi, atau dari dashboard).
  ============================================================

  WIRING
  ------------------------------------------------------------
  LCD TFT 2.8" SPI (ILI9341)
    VCC -> 5V      | GND -> GND    | LED -> 3V3
    CS  -> GPIO10  | RESET -> GPIO4 | DC/RS -> GPIO14
    SDI -> GPIO11  | SCK -> GPIO12 | SDO -> GPIO13
    T_CLK -> GPIO12 | T_DIN -> GPIO11 | T_DO -> GPIO13
    T_CS  -> GPIO6  | T_IRQ -> GPIO7

  Sensor Kelembapan Gabah (kapasitif)
    VCC -> 3V3 | GND -> GND | AOUT -> GPIO5

  SHT31 (modul 4 pin, alamat 0x44 semua)
    #1 : VIN -> 3V3 | GND -> GND | SDA -> GPIO8  | SCL -> GPIO9
    #2 : VIN -> 3V3 | GND -> GND | SDA -> GPIO17 | SCL -> GPIO18
    #3 : VIN -> 3V3 | GND -> GND | SDA -> GPIO1  | SCL -> GPIO2

  Load Cell 1 kg + HX711
    Load cell : Merah -> E+ | Hitam -> E- | Putih -> A- | Hijau -> A+
    HX711     : VCC -> 3V3 | GND -> GND | DT -> GPIO15 | SCK -> GPIO16

  Katup tabung gabah
    Servo 360 : Sinyal -> GPIO42 | VCC -> 5V catu terpisah | GND -> GND bersama
    Limit sw  : NO -> GPIO39 | COM -> GND (boleh dijumper dengan GND servo)

  Speed Sensor (modul 3 pin: VCC, GND, OUT)
    VCC -> 3V3 | GND -> GND | OUT -> GPIO21
    PENTING: GPIO ESP32-S3 maksimal 3.3V. Coba beri daya 3V3 dulu.
    Jika modul wajib 5V, pasang pembagi tegangan di OUT:
      OUT -- 10k -- GPIO21 -- 20k -- GND
    Kalibrasi RPM drum lewat Serial (pmulai lalu p<jumlah putaran>),
    hasilnya tersimpan di flash (namespace "speed").

  Kalibrasi gabah (namespace "soil", nama lama dipertahankan
  supaya data kalibrasi yang sudah tersimpan tetap terbaca) dan load cell (namespace
  "timbangan") dibaca dari flash, jadi tidak perlu kalibrasi ulang.

  PERINTAH SERIAL (line ending "Newline")
    Load cell : t = tare | k500 = kalibrasi dgn beban 500 g
                f2150.5 = isi faktor manual | r = reset faktor
    Gabah     : kalibrasi tetap di kode (KAL_MV_1/2, KAL_KA_1/2)
    Touch     : touch = kalibrasi touch | coret = tes coret layar
    RPM drum  : pmulai = mulai hitung pulsa
                p10    = selesai, drum sudah berputar 10 kali
                pp82.5 = isi pulsa per putaran drum manual
                preset = kembali ke nilai awal (20)
    Umum      : i = info semua kalibrasi

  TOUCHSCREEN
    Tahan layar 2 detik di layar utama -> MENU LAYAR:
      KALIBRASI TOUCH   : sentuh 4 tanda + di pojok layar, lalu
                          otomatis lanjut tes coret semua tepi layar
      CEK STATUS SENSOR : status semua sensor, nomor pembacaan,
                          dan lama alat menyala
    Jika touch belum pernah dikalibrasi, tahan 2 detik langsung
    masuk ke kalibrasi.
  ============================================================
*/

#include <Wire.h>
#include <SPI.h>
#include <Preferences.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <HX711.h>
#include <XPT2046_Touchscreen.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <time.h>

// ---------------- KONFIGURASI WIFI & FIREBASE (isi sebelum upload) ----------------
#define WIFI_SSID   "NAMA_WIFI"
#define WIFI_PASS   "PASSWORD_WIFI"
#define FB_API_KEY  "ISI_API_KEY"   // Firebase Console > Project settings > Web API Key
#define FB_DB_URL   "https://smart-grain-dry-default-rtdb.asia-southeast1.firebasedatabase.app"
#define FB_EMAIL    "esp32.device@dryer-iot.com"
#define FB_PASSWORD "ISI_PASSWORD_ESP32"

// ---------------- PIN TFT ----------------
const int TFT_CS   = 10;
const int TFT_DC   = 14;
const int TFT_RST  = 4;
const int TFT_MOSI = 11;
const int TFT_SCK  = 12;
const int TFT_MISO = 13;
const int TOUCH_CS  = 6;
const int TOUCH_IRQ = 7;

Adafruit_ILI9341 tft(&SPI, TFT_DC, TFT_CS, TFT_RST);

// Arah layar MENDATAR untuk modul ini (register MADCTL).
// Modul ini membaca arah berbeda dari ILI9341 biasa, jadi diatur manual:
//   0x40 = mendatar, deretan pin header di sisi KANAN  (default)
//   0x80 = mendatar, deretan pin header di sisi KIRI
//   0x00 / 0xC0 = coba ini jika tulisan tampil terbalik seperti cermin
// Tambahkan 0x08 (mis. 0x48) hanya jika merah & biru tertukar.
const uint8_t ARAH_LCD = 0x40;

// ---------------- WARNA (RGB565) ----------------
const uint16_t C_BG     = 0x0000;   // hitam, kontras paling baik
const uint16_t C_HEADER = 0x03CF;
const uint16_t C_BORDER = 0x428B;
const uint16_t C_LABEL  = 0x9515;
const uint16_t C_TEKS   = ILI9341_WHITE;
const uint16_t C_RATA   = ILI9341_YELLOW;
const uint16_t C_GAGAL  = ILI9341_RED;

// ---------------- SENSOR GABAH ----------------
const int PIN_SOIL        = 5;     // ADC1_CH4
const int JUMLAH_SAMPEL   = 50;

// Kalibrasi terhadap moisture meter (2 titik, garis lurus). Hasil = kadar air (KA) %.
const float KAL_MV_1 = 2260.0f, KAL_KA_1 = 14.0f;
const float KAL_MV_2 = 2165.0f, KAL_KA_2 = 19.0f;
const float KA_MAKS  = 40.0f;      // batas atas tampilan

// ---------------- SHT31 ----------------
const uint8_t SHT31_ADDR = 0x44;

struct SensorSHT {
  TwoWire* bus;
  int      sda;
  int      scl;
  float    offsetSuhu;
  float    offsetHum;
};

// Offset hasil kalibrasi (referensi termostat: 29.2 C & 67 %)
SensorSHT sht[3] = {
  { &Wire,   8,  9, -1.41f, -1.65f },   // SHT31 #1
  { &Wire1, 17, 18, -1.43f,  1.47f },   // SHT31 #2
  { &Wire1,  1,  2, -1.24f,  0.99f },   // SHT31 #3
};
int sensorAktifWire1 = -1;

// ---------------- LOAD CELL ----------------
const int   HX_DT       = 15;
const int   HX_SCK      = 16;
const float BERAT_MAKS  = 1000.0f;   // gram
const float FAKTOR_AWAL = 2000.0f;

HX711 scale;
Preferences prefsTimbangan;
bool  hxOK        = false;
float faktor      = FAKTOR_AWAL;
float beratSaring = 0;

// ---------------- SPEED SENSOR ----------------
const int      PIN_SPEED         = 21;
const float    PULSA_PER_PUTARAN = 20.0f;     // nilai awal sebelum kalibrasi
const uint32_t DEBOUNCE_US       = 2000;      // abaikan getaran sinyal < 2 ms
const uint32_t BATAS_DIAM_US     = 5000000;   // 5 detik tanpa pulsa = berhenti

portMUX_TYPE muxSpeed = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t jumlahPulsa = 0;
volatile uint32_t waktuPulsaPertama = 0;
volatile uint32_t waktuPulsaTerakhir = 0;
volatile uint32_t totalPulsa = 0;
float rpmTerakhir = 0;

// Hasil kalibrasi: jumlah pulsa untuk SATU putaran drum
Preferences prefsSpeed;
float    pulsaPerPutaran = PULSA_PER_PUTARAN;
bool     sedangKalRPM    = false;
uint32_t pulsaAwalKal    = 0;

// ---------------- DATA HASIL BACA ----------------
struct DataBaca {
  int   soilMV;
  bool  soilValid;
  float soilPersen;
  bool  shtOK[3];
  float suhu[3];
  float hum[3];
  int   jumlahOK;
  float rataSuhu;
  float rataHum;
  float berat;
  float rpm;
};
DataBaca data;

// Tipe untuk pengiriman Firebase. Harus di atas semua fungsi: Arduino IDE membuat
// prototipe fungsi otomatis di bagian atas file, jadi tipenya harus sudah dikenal.
struct Snapshot {
  bool          ada;
  unsigned long nomor;
  unsigned long ms;
  DataBaca      d;
  bool          hx;
  bool          heater, fan, motor, overheat;
};
// Penampung rata-rata: dibaca tiap 1 detik (loop), dikirim tiap 15 detik (task cloud)
struct Akum {
  int           n;
  unsigned long nomor, ms;
  float         sT[3], sH[3];
  int           nSHT[3];
  float         sMV, sSoil, sBerat, sRpm;
  int           nSoil, nBerat;
  bool          hx, heater, fan, motor, overheat;   // overheat = pernah terjadi di jendela ini
};

// ---------------- WAKTU ----------------
const unsigned long INTERVAL_MS = 1000;   // baca sensor, LCD, Serial tiap 1 detik
unsigned long waktuTerakhir = 0;
unsigned long nomorBaca = 0;

// ---------------- TOUCHSCREEN ----------------
XPT2046_Touchscreen ts(TOUCH_CS, TOUCH_IRQ);
Preferences prefsTouch;
const int TEKANAN_MIN = 400;   // tekanan minimal agar sentuhan dianggap sah

struct KalTouch {
  bool ok = false;
  bool tukar = false;          // sumbu X/Y mentah tertukar
  int  aKiri, aKanan;          // nilai mentah di x = 20 dan x = 300
  int  bAtas, bBawah;          // nilai mentah di y = 20 dan y = 220
};
KalTouch tc;

struct StatusTouch {
  bool ditekan = false;
  bool baruDitekan = false;
  bool adaTitikBaru = false;
  int  x = 0, y = 0;
};
StatusTouch st;
unsigned long waktuSentuhTerakhir = 0;

enum ModeLayar { MODE_UTAMA, MODE_MENU, MODE_CORET, MODE_STATUS, MODE_ISI, MODE_KATUP, MODE_STOP };
ModeLayar mode = MODE_UTAMA;
unsigned long mulaiTekan = 0;   // untuk deteksi tahan 2 detik
unsigned long waktuMenu  = 0;
bool sisiOK[4];                 // atas, bawah, kiri, kanan
int  garisX = -1, garisY = -1;

struct Tombol {
  int x, y, w, h;
  const char* teks;
};

// Tombol menu
const Tombol tbKalibrasi = { 40,  40, 240, 50, "KALIBRASI TOUCH" };
const Tombol tbStatus    = { 40, 102, 240, 50, "CEK STATUS SENSOR" };
const Tombol tbKembali   = { 40, 164, 240, 50, "KEMBALI" };

// Tombol di layar tes coret
const Tombol tbHapus     = { 60,  96,  90, 40, "HAPUS" };
const Tombol tbSelesai   = { 170, 96,  90, 40, "SELESAI" };

// Tombol di layar status sensor
const Tombol tbTutupStatus = { 80, 196, 160, 38, "KEMBALI" };

// Deklarasi awal (fungsi didefinisikan di bawah)
void jalankanKalibrasiTouch();
void bukaTesCoret();
void infoTouch();
void keUtama();
void bukaStatus();
void mulaiIsi();
bool kedip = false;


// ============================================================
//  SENSOR GABAH
// ============================================================
// Filter 1: MEDIAN dari 50 sampel (buang lonjakan noise motor)
int bacaMilivolt() {
  int s[JUMLAH_SAMPEL];
  for (int i = 0; i < JUMLAH_SAMPEL; i++) {
    s[i] = analogReadMilliVolts(PIN_SOIL);
    delay(10);
  }
  for (int i = 1; i < JUMLAH_SAMPEL; i++) {          // insertion sort
    int v = s[i], j = i - 1;
    while (j >= 0 && s[j] > v) { s[j + 1] = s[j]; j--; }
    s[j + 1] = v;
  }
  return s[JUMLAH_SAMPEL / 2];
}

// Filter 2: PERSENTIL dari jendela 10 detik. Gabah yang berguncang menimbulkan celah
// udara sehingga sensor tampak lebih KERING (mV naik). Nilai yang paling basah
// (mV rendah) lebih mewakili kenyataan, jadi diambil persentil ke-20 dari bawah.
const int SOIL_JENDELA   = 10;   // jumlah pembacaan (1 detik per pembacaan)
const int SOIL_PERSENTIL = 20;   // 0 = paling basah, 50 = median
int soilRiwayat[SOIL_JENDELA];
int soilJumlah = 0, soilIdx = 0;

int saringSoil(int mvBaru) {
  soilRiwayat[soilIdx] = mvBaru;
  soilIdx = (soilIdx + 1) % SOIL_JENDELA;
  if (soilJumlah < SOIL_JENDELA) soilJumlah++;

  int s[SOIL_JENDELA];
  for (int i = 0; i < soilJumlah; i++) s[i] = soilRiwayat[i];
  for (int i = 1; i < soilJumlah; i++) {
    int v = s[i], j = i - 1;
    while (j >= 0 && s[j] > v) { s[j + 1] = s[j]; j--; }
    s[j + 1] = v;
  }
  return s[(soilJumlah - 1) * SOIL_PERSENTIL / 100];
}

float hitungKA(int mv) {
  float ka = KAL_KA_1 + (mv - KAL_MV_1) * (KAL_KA_2 - KAL_KA_1) / (KAL_MV_2 - KAL_MV_1);
  return constrain(ka, 0.0f, KA_MAKS);
}

// Batas status dalam KA %: target pengeringan 14 %
const char* statusGabah(float ka) {
  if (ka <= 14.0f) return "KERING";
  if (ka <= 18.0f) return "LEMBAP";
  return "BASAH";
}

uint16_t warnaStatus(float ka) {
  if (ka <= 14.0f) return ILI9341_ORANGE;
  if (ka <= 18.0f) return ILI9341_GREEN;
  return ILI9341_CYAN;
}

void infoGabah() {
  Serial.printf(">> Gabah  : %.0f mV = %.1f %% | %.0f mV = %.1f %%\n",
                KAL_MV_1, KAL_KA_1, KAL_MV_2, KAL_KA_2);
}


// ============================================================
//  SHT31
// ============================================================
void aktifkanBus(int i) {
  if (sht[i].bus != &Wire1 || sensorAktifWire1 == i) return;
  if (sensorAktifWire1 != -1) Wire1.end();
  Wire1.begin(sht[i].sda, sht[i].scl, 100000);
  sensorAktifWire1 = i;
}

uint8_t crc8(const uint8_t* d, int len) {
  uint8_t crc = 0xFF;
  for (int i = 0; i < len; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

bool bacaSHT31(int i, float& suhu, float& hum) {
  aktifkanBus(i);
  TwoWire* bus = sht[i].bus;

  bus->beginTransmission(SHT31_ADDR);
  bus->write(0x24);
  bus->write(0x00);
  if (bus->endTransmission() != 0) return false;

  delay(20);

  if (bus->requestFrom(SHT31_ADDR, (uint8_t)6) != 6) return false;

  uint8_t d[6];
  for (int k = 0; k < 6; k++) d[k] = bus->read();
  if (crc8(d, 2) != d[2] || crc8(d + 3, 2) != d[5]) return false;

  uint16_t rawT = ((uint16_t)d[0] << 8) | d[1];
  uint16_t rawH = ((uint16_t)d[3] << 8) | d[4];

  suhu = -45.0f + 175.0f * (rawT / 65535.0f) + sht[i].offsetSuhu;
  hum  = 100.0f * (rawH / 65535.0f) + sht[i].offsetHum;
  hum  = constrain(hum, 0.0f, 100.0f);
  return true;
}

void cekSensorSHT() {
  for (int i = 0; i < 3; i++) {
    aktifkanBus(i);
    sht[i].bus->beginTransmission(SHT31_ADDR);
    bool ada = (sht[i].bus->endTransmission() == 0);
    Serial.printf("SHT31 #%d (SDA %d, SCL %d): %s\n",
                  i + 1, sht[i].sda, sht[i].scl,
                  ada ? "terdeteksi" : "TIDAK terdeteksi");
  }
}


// ============================================================
//  SPEED SENSOR (putaran drum)
// ============================================================
void IRAM_ATTR isrSpeed() {
  uint32_t t = micros();
  portENTER_CRITICAL_ISR(&muxSpeed);
  if (t - waktuPulsaTerakhir >= DEBOUNCE_US) {
    if (jumlahPulsa == 0) waktuPulsaPertama = t;
    waktuPulsaTerakhir = t;
    jumlahPulsa++;
    totalPulsa++;
  }
  portEXIT_CRITICAL_ISR(&muxSpeed);
}

// RPM dihitung dari jarak waktu antar pulsa, jadi tetap akurat
// walaupun drum berputar pelan
float hitungRPM() {
  portENTER_CRITICAL(&muxSpeed);
  uint32_t n  = jumlahPulsa;
  uint32_t t1 = waktuPulsaPertama;
  uint32_t t2 = waktuPulsaTerakhir;
  if (n >= 2) {               // lanjutkan perhitungan dari pulsa terakhir
    jumlahPulsa = 1;
    waktuPulsaPertama = t2;
  }
  portEXIT_CRITICAL(&muxSpeed);

  if (n == 0 || micros() - t2 > BATAS_DIAM_US) {   // drum berhenti
    portENTER_CRITICAL(&muxSpeed);
    jumlahPulsa = 0;
    portEXIT_CRITICAL(&muxSpeed);
    rpmTerakhir = 0;
    return 0;
  }

  if (n >= 2 && t2 != t1) {
    rpmTerakhir = (n - 1) * 60000000.0f / (pulsaPerPutaran * (t2 - t1));
  }
  return rpmTerakhir;          // putaran sangat pelan: pakai nilai terakhir
}

void infoSpeed() {
  Serial.printf(">> RPM    : %.3f pulsa per putaran drum%s\n", pulsaPerPutaran,
                prefsSpeed.isKey("ppr") ? " (hasil kalibrasi)" : " (nilai awal)");
}

void setupSpeed() {
  prefsSpeed.begin("speed", false);
  pulsaPerPutaran = prefsSpeed.getFloat("ppr", PULSA_PER_PUTARAN);

  pinMode(PIN_SPEED, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_SPEED), isrSpeed, FALLING);
  Serial.printf("Speed sensor: GPIO%d\n", PIN_SPEED);
  infoSpeed();
}

void simpanPulsaPerPutaran(float nilai) {
  pulsaPerPutaran = nilai;
  prefsSpeed.putFloat("ppr", pulsaPerPutaran);
  rpmTerakhir = 0;
  Serial.printf(">> Tersimpan: %.3f pulsa per putaran drum\n", pulsaPerPutaran);
}

// Kalibrasi: hitung pulsa selama drum berputar N kali (dihitung manual)
void mulaiKalRPM() {
  pulsaAwalKal = totalPulsa;
  sedangKalRPM = true;
  Serial.println(">> Kalibrasi RPM dimulai. Pulsa mulai dihitung.");
  Serial.println("   Hitung putaran drum (pakai tanda di drum), lalu ketik");
  Serial.println("   p<jumlah putaran> tepat saat tanda lewat, contoh: p10");
}

void selesaiKalRPM(float putaran) {
  if (!sedangKalRPM) {
    Serial.println(">> Ketik pmulai dulu, baru p<jumlah putaran>.");
    return;
  }
  if (putaran <= 0) {
    Serial.println(">> Jumlah putaran harus lebih dari 0. Contoh: p10");
    return;
  }

  uint32_t pulsa = totalPulsa - pulsaAwalKal;
  sedangKalRPM = false;
  Serial.printf(">> Terhitung %lu pulsa untuk %.2f putaran drum\n", (unsigned long)pulsa, putaran);

  if (pulsa < 10) {
    Serial.println(">> Pulsa terlalu sedikit, cek sensor lalu ulangi pmulai.");
    return;
  }
  simpanPulsaPerPutaran(pulsa / putaran);
}


// ============================================================
//  LOAD CELL (HX711)
// ============================================================
void tare() {
  Serial.println(">> Tare... jangan sentuh timbangan");
  scale.tare(20);
  beratSaring = 0;
  prefsTimbangan.putLong("offset", scale.get_offset());
  Serial.printf(">> Tare selesai & disimpan. Offset = %ld\n", scale.get_offset());
}

void kalibrasiBeban(float gramAcuan) {
  if (gramAcuan <= 0 || gramAcuan > BERAT_MAKS) {
    Serial.println(">> Berat acuan harus 1 - 1000 gram. Contoh: k500");
    return;
  }
  Serial.printf(">> Kalibrasi dengan beban %.1f g... jangan sentuh timbangan\n", gramAcuan);
  long  rata    = scale.read_average(30);
  float selisih = (float)(rata - scale.get_offset());

  if (fabs(selisih) < 1000) {
    Serial.println(">> Beban hampir tidak terbaca! Cek kabel & pastikan sudah tare.");
    return;
  }

  faktor = selisih / gramAcuan;
  scale.set_scale(faktor);
  prefsTimbangan.putFloat("faktor", faktor);
  beratSaring = gramAcuan;
  Serial.printf(">> Faktor kalibrasi baru: %.3f (disimpan)\n", faktor);
}

void infoTimbangan() {
  if (!hxOK) {
    Serial.println(">> Timbangan: HX711 tidak terdeteksi");
    return;
  }
  long raw = scale.read_average(10);
  Serial.printf(">> Timbangan: Faktor %.3f | Offset %ld | Raw %ld | Raw-Offset %ld\n",
                faktor, scale.get_offset(), raw, raw - scale.get_offset());
}

// Dipanggil terus di loop, tidak menunggu HX711
void bacaBerat() {
  if (!hxOK || !scale.is_ready()) return;

  float g = scale.get_units(1);
  if (fabs(g - beratSaring) > 20) beratSaring = g;          // perubahan besar langsung
  else                            beratSaring = beratSaring * 0.8f + g * 0.2f;   // kecil disaring
}

void setupTimbangan() {
  prefsTimbangan.begin("timbangan", false);
  faktor = prefsTimbangan.getFloat("faktor", FAKTOR_AWAL);

  scale.begin(HX_DT, HX_SCK);
  hxOK = scale.wait_ready_timeout(2000);
  if (!hxOK) {
    Serial.println("HX711 TIDAK terdeteksi! Cek VCC, GND, DT(GPIO15), SCK(GPIO16).");
    return;
  }

  scale.set_scale(faktor);
  Serial.printf("HX711 siap. Faktor tersimpan: %.3f\n", faktor);

  if (prefsTimbangan.isKey("offset")) {
    scale.set_offset(prefsTimbangan.getLong("offset"));
    Serial.printf("Offset tersimpan dipakai: %ld\n", scale.get_offset());
  } else {
    Serial.println("Belum ada offset tersimpan -> tare pertama kali (timbangan harus kosong)");
    tare();
  }
}


// ============================================================
//  KATUP TABUNG GABAH (servo 360 derajat + limit switch)
//  BUKA  : putar berlawanan jarum jam selama 500 ms, lalu mati
//  TUTUP : putar searah jarum jam sampai limit switch tertekan
// ============================================================
const int PIN_SERVO = 42;
const int PIN_LIMIT = 39;        // switch: COM -> GND, NO -> GPIO39 (tertekan = LOW)
const int US_CW  = 1300;         // searah jarum jam (TUTUP). Terbalik? tukar dengan US_CCW
const int US_CCW = 1700;         // berlawanan jarum jam (BUKA)
const unsigned long LAMA_BUKA_MS   = 500;
const unsigned long BATAS_TUTUP_MS = 3000;   // pengaman bila limit switch tak pernah tertekan

const unsigned long TUNGGU_TUTUP_MS = 5000;  // lama katup terbuka saat mengisi drum

volatile int perintahKatup = 0;  // 1 = buka, 2 = tutup, 3 = stop, 4 = siklus buka-tutup
volatile int hasilSiklus = 0;    // 0 = belum selesai, 1 = tertutup, 2 = gagal

// us = lebar pulsa servo; 0 = tanpa pulsa (servo mati)
void putarServo(int us) {
  ledcWrite(PIN_SERVO, (uint32_t)us * 16383 / 20000);
}

// Task sendiri supaya limit switch tetap dicek tiap 10 ms walau sensor sedang dibaca
void katupTask(void*) {
  int gerak = 0;     // 0 = diam, 1 = membuka, 2 = menutup
  int posisi = 0;    // 0 = tidak diketahui, 1 = terbuka, 2 = tertutup
  int hitungKena = 0;
  unsigned long mulai = 0;
  unsigned long bukaSelesai = 0;
  bool siklus = false;

  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(10));

    if (digitalRead(PIN_LIMIT) == LOW) { if (hitungKena < 2) hitungKena++; }
    else hitungKena = 0;
    bool kena = hitungKena >= 2;      // peredam getar switch (2 x 10 ms)

    int p = perintahKatup;
    if (p != 0) {
      perintahKatup = 0;
      if (p == 4) { siklus = true; bukaSelesai = millis(); p = 1; }
      else if (siklus && p == 3) { siklus = false; hasilSiklus = 2; }
      if (p == 1) {
        if (posisi == 1) Serial.println(">> Katup sudah terbuka.");
        else {
          putarServo(US_CCW);
          gerak = 1; posisi = 0; mulai = millis();
          Serial.println(">> Katup membuka...");
        }
      } else if (p == 2) {
        if (kena) { putarServo(0); gerak = 0; posisi = 2; Serial.println(">> Katup sudah tertutup."); }
        else {
          putarServo(US_CW);
          gerak = 2; posisi = 0; mulai = millis();
          Serial.println(">> Katup menutup...");
        }
      } else {
        putarServo(0);
        gerak = 0; posisi = 0;
        Serial.println(">> Katup dihentikan.");
      }
    }

    if (gerak == 1 && millis() - mulai >= LAMA_BUKA_MS) {
      putarServo(0);
      gerak = 0; posisi = 1;
      bukaSelesai = millis();
      Serial.println(">> Katup TERBUKA.");
    } else if (gerak == 2 && kena) {
      putarServo(0);
      gerak = 0; posisi = 2;
      Serial.println(">> Katup TERTUTUP (limit switch).");
    } else if (gerak == 2 && millis() - mulai >= BATAS_TUTUP_MS) {
      putarServo(0);
      gerak = 0;
      Serial.println(">> Limit switch tidak tertekan, servo dimatikan. Cek switch & arah putar.");
    }

    if (gerak == 0 && kena) posisi = 2;

    if (siklus) {
      if (gerak == 0 && posisi == 1 && millis() - bukaSelesai >= TUNGGU_TUTUP_MS) {
        perintahKatup = 2;                       // tutup lagi
        posisi = 0;
        bukaSelesai = millis();
      } else if (gerak == 0 && perintahKatup == 0 && posisi != 1) {
        siklus = false;
        hasilSiklus = (posisi == 2) ? 1 : 2;
      }
    }
  }
}

void setupKatup() {
  pinMode(PIN_LIMIT, INPUT_PULLUP);
  ledcAttach(PIN_SERVO, 50, 14);   // 50 Hz, resolusi 14 bit
  putarServo(0);
  xTaskCreatePinnedToCore(katupTask, "katup", 4096, NULL, 3, NULL, 1);
  Serial.printf("Katup: servo GPIO%d, limit switch GPIO%d\n", PIN_SERVO, PIN_LIMIT);
}


// ============================================================
//  PERINTAH SERIAL
// ============================================================
void bantuan() {
  Serial.println("\n=============== PERINTAH ===============");
  Serial.println("Load cell : t        = tare (timbangan kosong)");
  Serial.println("            k<gram>  = kalibrasi, contoh k500");
  Serial.println("            f<nilai> = faktor manual, contoh f2150.5");
  Serial.println("            r        = reset faktor ke nilai awal");
  Serial.println("Touch     : touch = kalibrasi | coret = tes coret layar");
  Serial.println("RPM drum  : pmulai = mulai hitung | p10 = selesai setelah 10 putaran");
  Serial.println("            pp82.5 = isi manual | preset = reset");
  Serial.println("            (atau tahan layar 2 detik untuk MENU)");
  Serial.println("Katup     : buka | tutup | stop");
  Serial.println("Sesi      : mulai = layar pengisian gabah");
  Serial.println("Umum      : i  = info semua kalibrasi");
  Serial.println("========================================\n");
}

bool cekHX() {
  if (!hxOK) Serial.println(">> HX711 tidak terdeteksi, perintah dibatalkan.");
  return hxOK;
}

void prosesSerial() {
  if (!Serial.available()) return;

  String s = Serial.readStringUntil('\n');
  s.trim();
  s.toLowerCase();
  if (s.length() == 0) return;

  // --- Katup tabung gabah (harus di atas perintah satu huruf 't' = tare) ---
  if (s == "buka")  { perintahKatup = 1; return; }
  if (s == "tutup") { perintahKatup = 2; return; }
  if (s == "stop")  { perintahKatup = 3; return; }
  if (s == "mulai") { mulaiIsi(); return; }

  // --- Perintah kalibrasi RPM drum ---
  if (s == "pmulai") { mulaiKalRPM(); return; }
  if (s == "preset") {
    prefsSpeed.remove("ppr");
    pulsaPerPutaran = PULSA_PER_PUTARAN;
    rpmTerakhir = 0;
    Serial.println(">> Kalibrasi RPM direset ke nilai awal.");
    return;
  }
  if (s.startsWith("pp")) {
    float nilai = s.substring(2).toFloat();
    if (nilai > 0) simpanPulsaPerPutaran(nilai);
    else Serial.println(">> Contoh: pp82.5");
    return;
  }

  // --- Perintah touchscreen ---
  if (s == "touch") { jalankanKalibrasiTouch(); return; }
  if (s == "coret") {
    if (tc.ok) bukaTesCoret();
    else Serial.println(">> Kalibrasi touch dulu (ketik touch).");
    return;
  }

  // --- Perintah load cell & umum ---
  char  cmd   = s.charAt(0);
  float nilai = s.substring(1).toFloat();

  switch (cmd) {
    case 't': if (cekHX()) tare(); break;
    case 'k': if (cekHX()) kalibrasiBeban(nilai); break;
    case 'f':
      if (!cekHX()) break;
      if (nilai == 0) { Serial.println(">> Contoh: f2150.5"); break; }
      faktor = nilai;
      scale.set_scale(faktor);
      prefsTimbangan.putFloat("faktor", faktor);
      Serial.printf(">> Faktor diset ke %.3f (disimpan)\n", faktor);
      break;
    case 'r':
      if (!cekHX()) break;
      faktor = FAKTOR_AWAL;
      scale.set_scale(faktor);
      prefsTimbangan.putFloat("faktor", faktor);
      Serial.printf(">> Faktor direset ke %.1f\n", faktor);
      break;
    case 'p': selesaiKalRPM(nilai); break;
    case 'i':
      infoGabah();
      infoTimbangan();
      infoTouch();
      infoSpeed();
      infoCloud();
      break;
    default:
      bantuan();
  }
}


// ============================================================
//  FIREBASE (REST) + AKTUATOR
// ============================================================
const char*         DEVICE_ID   = "esp32_1";
const unsigned long CLOUD_MS    = 15000;     // jeda kirim data sensor ke Firebase (15 detik)
const unsigned long AKT_MS      = 2000;      // jeda baca sesi & perintah aktuator (2 detik)
const unsigned long TOKEN_MS    = 3000000UL; // login ulang tiap 50 menit (token berlaku 60)
const float         SUHU_BAHAYA = 60.0f;     // pemanas dimatikan di atas ini
const float         SUHU_AMAN   = 55.0f;     // pemanas boleh hidup lagi di bawah ini

// Pin relay (isi nomor GPIO bila sudah dipasang; -1 = tidak ada relay).
const int  RELAY_HEATER = 40;
const int  RELAY_FAN    = 41;
const int  RELAY_MOTOR  = -1;
const bool RELAY_ACTIVE_LOW = true;   // modul relay menyala saat pin LOW (relay ini nyala saat pin = LOW)

enum CloudState : uint8_t { CL_WIFI, CL_AUTH, CL_NOSESI, CL_KIRIM, CL_ERR };
volatile CloudState cloudState = CL_WIFI;

// Dua task terpisah, masing-masing punya koneksi sendiri:
//   aktuatorTask : tiap AKT_MS    -> sesi + perintah dashboard -> relay (cepat)
//   dataTask     : tiap CLOUD_MS  -> kirim rata-rata sensor     (lambat)
WiFiClientSecure clientAuth, clientAkt, clientData;
SemaphoreHandle_t mutexCloud = NULL;   // melindungi idToken dan sidAktif
String        idToken;
String        sidAktif;
unsigned long tokenSejak = 0;
bool          ntpMulai   = false;
volatile float targetGram = 0;
volatile bool  errData = false;        // kirim data terakhir gagal

// Sesi dibuat dari ESP32 setelah pengisian gabah disetujui
volatile float beratSesi = 0;          // berat gabah total sesi ini (akumulasi)
volatile bool  mintaSesi = false;      // menunggu sesi dibuat di Firebase
volatile bool  mintaStop = false;      // menunggu sesi ditandai selesai
volatile int   errSesi = 0;            // kode HTTP bila gagal membuat sesi
unsigned long  waktuKirimSesi = 0;     // tunggu sensor KA membaca gabah baru

// Dibagikan antara task cloud (core 0) dan loop() (core 1)
volatile bool sesiAktif = false;   // sesi berstatus "run"
volatile bool cmdManual = false;
volatile bool cmdHeater = true, cmdFan = true, cmdMotor = true;
bool overheat = false;             // terkunci sampai suhu < SUHU_AMAN
bool aktHeater = false, aktFan = false, aktMotor = false;
volatile unsigned long cloudOkMs = 0;                 // waktu siklus cloud sukses terakhir
const unsigned long CLOUD_TIMEOUT_MS = 30000;   // pemanas mati bila 30 detik tanpa balasan Firebase

Akum ak = {};
portMUX_TYPE muxSnap = portMUX_INITIALIZER_UNLOCKED;

void tulisRelay(int pin, bool on) {
  if (pin >= 0) digitalWrite(pin, (on != RELAY_ACTIVE_LOW) ? HIGH : LOW);
}

// Heater/fan/motor: auto = semua hidup selama sesi jalan, manual = ikut commands.
// Pemanas selalu dimatikan bila terlalu panas atau tidak ada SHT31 yang terbaca.
void terapkanAktuator() {
  bool run = sesiAktif;
  bool man = cmdManual;
  // Pemanas mati juga bila Firebase tidak merespons > 30 detik (perintah dashboard tak bisa dipantau)
  bool cloudHidup = (millis() - cloudOkMs) < CLOUD_TIMEOUT_MS;
  aktHeater = run && (man ? cmdHeater : true) && !overheat && data.jumlahOK > 0 && cloudHidup;
  aktFan    = run && (man ? cmdFan    : true);
  aktMotor  = run && (man ? cmdMotor  : true);
  tulisRelay(RELAY_HEATER, aktHeater);
  tulisRelay(RELAY_FAN,    aktFan);
  tulisRelay(RELAY_MOTOR,  aktMotor);
}

// Dipanggil tiap pembacaan (1 detik): tambahkan ke penampung rata-rata
void publishSnapshot() {
  portENTER_CRITICAL(&muxSnap);
  ak.n++;
  ak.nomor = nomorBaca;
  ak.ms = millis();
  for (int i = 0; i < 3; i++) {
    if (data.shtOK[i]) { ak.sT[i] += data.suhu[i]; ak.sH[i] += data.hum[i]; ak.nSHT[i]++; }
  }
  ak.sMV += data.soilMV;
  if (data.soilValid) { ak.sSoil += data.soilPersen; ak.nSoil++; }
  if (hxOK) { ak.sBerat += data.berat; ak.nBerat++; }
  ak.sRpm += data.rpm;
  ak.hx = hxOK;
  ak.heater = aktHeater;
  ak.fan = aktFan;
  ak.motor = aktMotor;
  if (overheat) ak.overheat = true;
  portEXIT_CRITICAL(&muxSnap);
}

// Hitung rata-rata jendela saat ini (tanpa mengosongkan; kosongkan setelah kirim sukses)
bool hitungRataRata(Snapshot& s) {
  Akum a;
  portENTER_CRITICAL(&muxSnap);
  a = ak;
  portEXIT_CRITICAL(&muxSnap);
  if (a.n == 0 || millis() - a.ms > 20000) return false;

  s.ada = true;
  s.nomor = a.nomor;
  s.ms = a.ms;
  DataBaca& d = s.d;
  d = DataBaca();
  for (int i = 0; i < 3; i++) {
    d.shtOK[i] = a.nSHT[i] > 0;
    if (d.shtOK[i]) { d.suhu[i] = a.sT[i] / a.nSHT[i]; d.hum[i] = a.sH[i] / a.nSHT[i]; }
  }
  d.soilMV    = (int)(a.sMV / a.n);
  d.soilValid = a.nSoil > 0;
  if (d.soilValid) d.soilPersen = a.sSoil / a.nSoil;
  d.berat = a.nBerat > 0 ? a.sBerat / a.nBerat : 0;
  d.rpm   = a.sRpm / a.n;
  s.hx = a.hx && a.nBerat > 0;
  s.heater = a.heater;
  s.fan = a.fan;
  s.motor = a.motor;
  s.overheat = a.overheat;
  return true;
}

void kosongkanRataRata() {
  Akum kosong = {};
  portENTER_CRITICAL(&muxSnap);
  ak = kosong;
  portEXIT_CRITICAL(&muxSnap);
}

double r1(float v) { return round(v * 10.0) / 10.0; }

// ---- Pembagian akses data bersama antar task ----
String ambilToken() {
  String t;
  xSemaphoreTake(mutexCloud, portMAX_DELAY);
  t = idToken;
  xSemaphoreGive(mutexCloud);
  return t;
}

void setToken(const String& t) {
  xSemaphoreTake(mutexCloud, portMAX_DELAY);
  idToken = t;
  xSemaphoreGive(mutexCloud);
}

String ambilSid() {
  String t;
  xSemaphoreTake(mutexCloud, portMAX_DELAY);
  t = sidAktif;
  xSemaphoreGive(mutexCloud);
  return t;
}

void setSid(const String& t) {
  xSemaphoreTake(mutexCloud, portMAX_DELAY);
  sidAktif = t;
  xSemaphoreGive(mutexCloud);
}

bool fbLogin() {
  HTTPClient http;
  String url = String("https://identitytoolkit.googleapis.com/v1/accounts:signInWithPassword?key=") + FB_API_KEY;
  if (!http.begin(clientAuth, url)) return false;
  http.addHeader("Content-Type", "application/json");
  http.setTimeout(10000);

  JsonDocument req;
  req["email"] = FB_EMAIL;
  req["password"] = FB_PASSWORD;
  req["returnSecureToken"] = true;
  String body;
  serializeJson(req, body);

  int code = http.POST(body);
  bool ok = false;
  if (code == 200) {
    JsonDocument res;
    if (!deserializeJson(res, http.getString())) {
      String t = res["idToken"].as<String>();
      setToken(t);
      ok = t.length() > 0;
    }
  } else {
    Serial.printf("[cloud] login gagal (HTTP %d), cek FB_API_KEY / email / password\n", code);
  }
  http.end();
  tokenSejak = millis();
  return ok;
}

// Tiap task memakai koneksi (client) sendiri supaya tidak saling mengganggu
int fbRequest(WiFiClientSecure& cl, const char* method, const String& path, const String& body, String* out) {
  String token = ambilToken();
  if (token.length() == 0) return -2;
  HTTPClient http;
  String url = String(FB_DB_URL) + "/" + path + ".json?auth=" + token;
  if (!http.begin(cl, url)) return -1;
  http.setReuse(true);
  http.setTimeout(8000);
  http.addHeader("Content-Type", "application/json");
  int code = http.sendRequest(method, body);
  if (code > 0 && out) *out = http.getString();
  http.end();
  return code;
}

bool fbOK(int code, const char* path) {
  if (code >= 200 && code < 300) return true;
  if (code == 401) setToken("");   // token ditolak -> login ulang
  Serial.printf("[cloud] %s gagal (HTTP %d)%s\n", path, code,
                code == 403 ? " - ditolak aturan database" : "");
  cloudState = CL_ERR;
  return false;
}

// ============================================================
//  BUAT / HENTIKAN SESI (dijalankan oleh task aktuator)
// ============================================================
String sidBaru;

void buatSesi() {
  long now = (long)time(nullptr);
  if (sidBaru.length() == 0) sidBaru = "esp_" + String(now);
  float w0 = beratSesi;
  float m0 = data.soilPersen;                              // KA awal dari sensor
  float target = m0 > 14.0f ? w0 * (100.0f - m0) / 86.0f : w0;   // berat saat KA 14 %

  JsonDocument d;
  d["status"] = "run";
  d["batch_id"] = sidBaru;
  d["initial_moisture_pct"] = r1(m0);
  d["initial_weight_g"] = r1(w0);
  d["target_weight_g"] = r1(target);
  d["start_time"] = now;
  String body;
  serializeJson(d, body);

  int code = fbRequest(clientAkt, "PUT", "sessions/" + sidBaru, body, nullptr);
  if (fbOK(code, "buat sesi")) {
    code = fbRequest(clientAkt, "PUT", "active_session", String("\"") + sidBaru + "\"", nullptr);
    if (fbOK(code, "set active_session")) {
      Serial.printf("[cloud] Sesi %s dimulai, berat %.1f g, KA awal %.1f %%\n", sidBaru.c_str(), w0, m0);
      sidBaru = "";
      errSesi = 0;
      mintaSesi = false;
      return;
    }
  }
  errSesi = code;
}

void hentikanSesi() {
  String sid = ambilSid();
  if (sid.length() == 0) { mintaStop = false; return; }
  long now = (long)time(nullptr);
  fbRequest(clientAkt, "PUT", "sessions/" + sid + "/end_time", String(now), nullptr);
  if (fbOK(fbRequest(clientAkt, "PUT", "sessions/" + sid + "/status", "\"done\"", nullptr), "stop sesi")) {
    mintaStop = false;
  }
}

// ============================================================
//  TASK AKTUATOR (cepat, tiap 2 detik): sesi + perintah dashboard
// ============================================================
void aktuatorCycle() {
  String out;
  JsonDocument doc;

  if (!fbOK(fbRequest(clientAkt, "GET", "active_session", "", &out), "active_session")) return;
  deserializeJson(doc, out);
  String sid = doc.is<const char*>() ? doc.as<String>() : String("");

  bool  run = false;
  float target = 0;
  if (sid.length()) {
    if (!fbOK(fbRequest(clientAkt, "GET", "sessions/" + sid, "", &out), "sessions")) return;
    JsonDocument m;
    deserializeJson(m, out);
    run    = m["status"] == "run" && !mintaStop;
    target = m["target_weight_g"] | 0.0f;
    if (run && !mintaSesi) beratSesi = m["initial_weight_g"] | 0.0f;
  }
  if (!run && !mintaSesi) beratSesi = 0;

  // Perintah selalu dibaca: katup dipakai mengisi gabah sebelum sesi dimulai
  if (!fbOK(fbRequest(clientAkt, "GET", String("commands/") + DEVICE_ID, "", &out), "commands")) return;
  JsonDocument c;
  deserializeJson(c, out);

  // commands/esp32_1/valve: true = buka, false = tutup (hanya saat nilainya berubah)
  static int valveLalu = -1;
  int valve = (c["valve"] | false) ? 1 : 0;
  if (valveLalu != -1 && valve != valveLalu) perintahKatup = valve ? 1 : 2;
  valveLalu = valve;

  if (run) {
    cmdManual = c["mode"] == "manual";
    cmdHeater = c["heater"] | true;
    cmdFan    = c["fan"] | true;
    cmdMotor  = c["motor"] | true;
  } else {
    cmdManual = false;
    cmdHeater = cmdFan = cmdMotor = true;
  }

  setSid(sid);
  targetGram = target;
  sesiAktif = run;   // paling akhir: relay baru bergerak setelah perintahnya terbaca

  cloudOkMs = millis();
  if (!errData) cloudState = CL_KIRIM;
}

void aktuatorTask(void*) {
  unsigned long terakhir = 0;
  for (;;) {
    vTaskDelay(100 / portTICK_PERIOD_MS);

    if (WiFi.status() != WL_CONNECTED) { cloudState = CL_WIFI; continue; }

    if (!ntpMulai) {
      configTime(0, 0, "pool.ntp.org", "time.google.com");
      ntpMulai = true;
    }
    if (time(nullptr) < 1700000000) { cloudState = CL_WIFI; continue; }   // jam belum sinkron

    // Task ini yang mengurus login (token dipakai juga oleh task data)
    if (ambilToken().length() == 0 || millis() - tokenSejak > TOKEN_MS) {
      cloudState = CL_AUTH;
      if (!fbLogin()) {
        cloudState = CL_ERR;
        vTaskDelay(5000 / portTICK_PERIOD_MS);
        continue;
      }
    }

    static unsigned long cobaSesi = 0;
    if ((mintaStop || (mintaSesi && (long)(millis() - waktuKirimSesi) >= 0)) && millis() - cobaSesi >= 3000) {
      cobaSesi = millis();
      if (mintaStop) hentikanSesi();
      else buatSesi();
    }

    if (millis() - terakhir < AKT_MS) continue;
    terakhir = millis();
    aktuatorCycle();
  }
}

// ============================================================
//  TASK DATA (lambat, tiap 15 detik): kirim rata-rata sensor
// ============================================================
unsigned long nomorTerkirim = 0;
String        sidDataLalu;
bool          overheatTerkirim = false;

bool dataCycle() {
  time_t now = time(nullptr);
  String sid = ambilSid();
  bool   run = sesiAktif && sid.length();

  if (sid != sidDataLalu) {
    sidDataLalu = sid;
    nomorTerkirim = 0;
    overheatTerkirim = false;
  }
  if (!run) kosongkanRataRata();   // sebelum sesi: tidak ada data yang dikumpulkan

  Snapshot s = {};
  bool segar = hitungRataRata(s);   // rata-rata semua pembacaan sejak kirim terakhir

  JsonDocument ds;
  ds["online"] = true;
  ds["last_seen"] = (long)now;

  // Reading hanya dikirim saat sesi berjalan
  if (run && segar) {
    DataBaca& d = s.d;
    JsonDocument r;
    bool shtGagal = false;
    for (int i = 0; i < 3; i++) {
      char kt[8], kh[8];
      snprintf(kt, sizeof(kt), "temp_%d", i + 1);
      snprintf(kh, sizeof(kh), "rh_%d", i + 1);
      if (d.shtOK[i]) { r[kt] = r1(d.suhu[i]); r[kh] = r1(d.hum[i]); }
      else shtGagal = true;
    }
    if (beratSesi > 0) r["weight_g"] = r1(beratSesi);   // berat gabah yang diisi
    r["rpm"]      = r1(d.rpm);
    r["soil_mv"]  = d.soilMV;
    if (d.soilValid) r["soil_pct"] = r1(d.soilPersen);
    r["heater_on"] = s.heater;
    r["fan_on"]    = s.fan;
    r["motor_on"]  = s.motor;
    r["sensor_status"] = shtGagal ? "SHT_FAIL" : (!s.hx ? "HX_FAIL" : "OK");

    String body;
    serializeJson(r, body);
    if (!fbOK(fbRequest(clientData, "PUT", "readings/" + sid + "/" + String((long)now), body, nullptr), "readings")) return false;
    nomorTerkirim = s.nomor;
    kosongkanRataRata();   // jendela rata-rata berikutnya mulai dari nol

    if (beratSesi > 0) ds["weight_g"] = r1(beratSesi);
    if (d.soilValid) ds["moisture_pct"] = r1(d.soilPersen);

    // Event overheat (sekali per kejadian)
    if (run && s.overheat && !overheatTerkirim) {
      float tmax = -100;
      for (int i = 0; i < 3; i++) if (d.shtOK[i] && d.suhu[i] > tmax) tmax = d.suhu[i];
      JsonDocument e;
      e["ts"] = (long)now;
      e["type"] = "overheat";
      e["temp_c"] = r1(tmax);
      String eb;
      serializeJson(e, eb);
      fbRequest(clientData, "PUT", "events/" + sid + "/" + String((long)now) + "_oh", eb, nullptr);
    }
    overheatTerkirim = s.overheat;
  }

  // Status perangkat (juga berfungsi sebagai tanda online)
  String db;
  serializeJson(ds, db);
  return fbOK(fbRequest(clientData, "PUT", String("device_status/") + DEVICE_ID, db, nullptr), "device_status");
}

void dataTask(void*) {
  unsigned long terakhir = 0;
  for (;;) {
    vTaskDelay(100 / portTICK_PERIOD_MS);

    if (WiFi.status() != WL_CONNECTED || time(nullptr) < 1700000000) continue;
    if (ambilToken().length() == 0) continue;   // menunggu login dari task aktuator

    if (millis() - terakhir < CLOUD_MS) continue;
    terakhir = millis();

    bool ok = dataCycle();
    errData = !ok;
    if (ok) cloudState = CL_KIRIM;
  }
}

void setupCloud() {
  mutexCloud = xSemaphoreCreateMutex();

  int pins[3] = { RELAY_HEATER, RELAY_FAN, RELAY_MOTOR };
  for (int i = 0; i < 3; i++) {
    if (pins[i] >= 0) { pinMode(pins[i], OUTPUT); tulisRelay(pins[i], false); }
  }

  clientAuth.setInsecure();   // tanpa verifikasi sertifikat; cukup untuk proyek kuliah
  clientAkt.setInsecure();
  clientData.setInsecure();

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("WiFi: menyambung ke \"%s\" (di latar belakang)\n", WIFI_SSID);

  xTaskCreatePinnedToCore(aktuatorTask, "aktuator", 16384, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(dataTask,     "data",     16384, NULL, 1, NULL, 0);
}

const char* teksCloud() {
  switch (cloudState) {
    case CL_WIFI:   return "WIFI...  ";
    case CL_AUTH:   return "LOGIN... ";
    case CL_NOSESI: return "NO SESI  ";
    case CL_KIRIM:  return "KIRIM OK ";
    default:        return "CLOUD ERR";
  }
}

void infoCloud() {
  String sid = ambilSid();
  Serial.printf(">> Cloud  : %s | WiFi %s | sesi %s | pemanas %s fan %s motor %s%s\n",
                teksCloud(), WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "putus",
                sid.length() ? sid.c_str() : "-",
                aktHeater ? "ON" : "off", aktFan ? "ON" : "off", aktMotor ? "ON" : "off",
                overheat ? " | OVERHEAT" : "");
}


// ============================================================
//  BACA SEMUA SENSOR
// ============================================================
void bacaSemuaSensor() {
  data.soilMV    = saringSoil(bacaMilivolt());
  data.soilValid  = true;                    // kalibrasi tetap di kode
  data.soilPersen = hitungKA(data.soilMV);   // kadar air (KA) %

  float totalT = 0, totalH = 0;
  data.jumlahOK = 0;
  for (int i = 0; i < 3; i++) {
    data.shtOK[i] = bacaSHT31(i, data.suhu[i], data.hum[i]);
    if (data.shtOK[i]) {
      totalT += data.suhu[i];
      totalH += data.hum[i];
      data.jumlahOK++;
    }
  }
  if (data.jumlahOK > 0) {
    data.rataSuhu = totalT / data.jumlahOK;
    data.rataHum  = totalH / data.jumlahOK;
  }

  data.berat = (fabs(beratSaring) < 0.5f) ? 0.0f : beratSaring;
  data.rpm   = hitungRPM();

  // Proteksi suhu berlebih (hysteresis: nyala >= 60 C, padam < 55 C)
  float tmax = -100;
  for (int i = 0; i < 3; i++) if (data.shtOK[i] && data.suhu[i] > tmax) tmax = data.suhu[i];
  if (tmax >= SUHU_BAHAYA) overheat = true;
  else if (tmax < SUHU_AMAN) overheat = false;

  terapkanAktuator();
  publishSnapshot();
}


// ============================================================
//  SERIAL MONITOR
// ============================================================
void tampilkanSerial() {
  Serial.printf("\n========== Pembacaan #%lu ==========\n", nomorBaca);

  if (data.soilValid) {
    Serial.printf("Gabah     : %4d mV | %5.1f %%   | %s\n",
                  data.soilMV, data.soilPersen, statusGabah(data.soilPersen));
  } else {
    Serial.printf("Gabah     : %4d mV | belum dikalibrasi\n", data.soilMV);
  }

  for (int i = 0; i < 3; i++) {
    if (data.shtOK[i]) {
      Serial.printf("SHT31 #%d  : %5.2f C | %5.2f %%RH\n", i + 1, data.suhu[i], data.hum[i]);
    } else {
      Serial.printf("SHT31 #%d  : GAGAL dibaca, cek kabel SDA/SCL\n", i + 1);
    }
  }

  if (data.jumlahOK > 0) {
    Serial.printf("Rata-rata : %5.2f C | %5.2f %%RH (%d sensor)\n",
                  data.rataSuhu, data.rataHum, data.jumlahOK);
  }

  if (!hxOK) {
    Serial.println("Berat     : HX711 tidak terdeteksi");
  } else if (data.berat > BERAT_MAKS) {
    Serial.printf("Berat     : %.1f g  (MELEBIHI 1 kg!)\n", data.berat);
  } else {
    Serial.printf("Berat     : %.1f g\n", data.berat);
  }

  Serial.printf("Putaran   : %.1f RPM (total pulsa %lu)\n", data.rpm, (unsigned long)totalPulsa);
  Serial.printf("Cloud     : %s\n", teksCloud());
}


// ============================================================
//  LCD TFT  (landscape 320 x 240)
// ============================================================
void teksDi(int x, int y, uint8_t ukuran, uint16_t warna, const char* s) {
  tft.setTextSize(ukuran);
  tft.setTextColor(warna, C_BG);
  tft.setCursor(x, y);
  tft.print(s);
}

int panelTampil = -1;   // isi panel kanan yang sedang tampil

void gambarTemplate() {
  tft.fillScreen(C_BG);

  // Header
  tft.fillRect(0, 0, 320, 24, C_HEADER);
  tft.setTextSize(2);
  tft.setTextColor(C_TEKS);
  tft.setCursor(8, 4);
  tft.print("PENGERING GABAH");

  // Panel kiri: kelembapan gabah
  tft.drawRoundRect(4, 28, 154, 80, 6, C_BORDER);
  teksDi(12, 34, 1, C_LABEL, "KELEMBAPAN GABAH");
  tft.drawRect(12, 94, 138, 9, C_BORDER);

  // Panel kanan: tombol MULAI SESI / info sesi (digambar updateLCDBerat)
  panelTampil = -1;

  // Panel bawah: SHT31
  tft.drawRoundRect(4, 114, 312, 98, 6, C_BORDER);
  teksDi(12, 120, 1, C_LABEL, "SENSOR UDARA");
  teksDi(142, 120, 1, C_LABEL, "SUHU (C)");
  teksDi(254, 120, 1, C_LABEL, "RH (%)");

  for (int i = 0; i < 3; i++) {
    char label[8];
    snprintf(label, sizeof(label), "SHT #%d", i + 1);
    teksDi(12, 132 + i * 18, 2, C_TEKS, label);
  }

  tft.drawFastHLine(12, 187, 296, C_BORDER);
  teksDi(12, 192, 2, C_RATA, "RATA2");

  // Panel bawah: putaran drum (speed sensor)
  tft.drawRoundRect(4, 215, 312, 25, 6, C_BORDER);
  teksDi(12, 224, 1, C_LABEL, "PUTARAN DRUM");
  teksDi(188, 220, 2, C_TEKS, "RPM");
}

void isiBar(int x, int y, int lebarPenuh, float persen, uint16_t warna) {
  int lebar = (int)(lebarPenuh * constrain(persen, 0.0f, 100.0f) / 100.0f);
  tft.fillRect(x, y, lebar, 7, warna);
  tft.fillRect(x + lebar, y, lebarPenuh - lebar, 7, C_BG);
}

void updateLCDGabah() {
  char buf[16];

  snprintf(buf, sizeof(buf), "%4dmV", data.soilMV);
  teksDi(114, 78, 1, C_LABEL, buf);

  if (data.soilValid) {
    uint16_t warna = warnaStatus(data.soilPersen);
    snprintf(buf, sizeof(buf), "%5.1f%%", data.soilPersen);
    teksDi(12, 46, 3, C_TEKS, buf);
    snprintf(buf, sizeof(buf), "%-6s", statusGabah(data.soilPersen));
    teksDi(12, 74, 2, warna, buf);
    isiBar(13, 95, 136, data.soilPersen, warna);
  } else {
    teksDi(12, 46, 3, C_LABEL, " --.-%");
    teksDi(12, 74, 2, ILI9341_ORANGE, "BELUM ");
    isiBar(13, 95, 136, 0, C_BG);
  }
}

// Panel kanan: 0 = tombol MULAI SESI, 1 = menunggu, 2 = sesi berjalan
void updateLCDBerat() {
  char buf[20];
  int mau = sesiAktif ? 2 : (mintaSesi ? 1 : 0);

  if (mau != panelTampil) {
    panelTampil = mau;
    tft.fillRoundRect(162, 28, 154, 80, 6, mau == 0 ? C_HEADER : C_BG);
    tft.drawRoundRect(162, 28, 154, 80, 6, mau == 0 ? C_TEKS : C_BORDER);
    if (mau == 0) {
      tft.setTextSize(3);
      tft.setTextColor(C_TEKS);
      tft.setCursor(194, 42);
      tft.print("MULAI");
      tft.setCursor(203, 72);
      tft.print("SESI");
    } else {
      teksDi(170, 34, 1, C_LABEL, mau == 2 ? "SESI BERJALAN" : "MENYIAPKAN SESI");
      teksDi(170, 96, 1, C_LABEL, "ketuk = hentikan");
    }
  }

  if (mau == 0) return;
  snprintf(buf, sizeof(buf), "%6.1f g", beratSesi);
  teksDi(170, 52, 2, C_TEKS, buf);
  if (mau == 2)                    snprintf(buf, sizeof(buf), "%-22s", "berat gabah");
  else if (errSesi != 0)           snprintf(buf, sizeof(buf), "GAGAL kirim (%d)     ", errSesi);
  else                             snprintf(buf, sizeof(buf), "%-22s", "baca KA & kirim...");
  teksDi(170, 76, 1, errSesi != 0 && mau == 1 ? C_GAGAL : C_LABEL, buf);
}

void updateLCDSHT() {
  char buf[12];

  for (int i = 0; i < 3; i++) {
    int y = 132 + i * 18;
    if (data.shtOK[i]) {
      snprintf(buf, sizeof(buf), "%6.2f", data.suhu[i]);
      teksDi(118, y, 2, C_TEKS, buf);
      snprintf(buf, sizeof(buf), "%6.2f", data.hum[i]);
      teksDi(218, y, 2, C_TEKS, buf);
    } else {
      teksDi(118, y, 2, C_GAGAL, " GAGAL");
      teksDi(218, y, 2, C_GAGAL, "  ----");
    }
  }

  if (data.jumlahOK > 0) {
    snprintf(buf, sizeof(buf), "%6.2f", data.rataSuhu);
    teksDi(118, 192, 2, C_RATA, buf);
    snprintf(buf, sizeof(buf), "%6.2f", data.rataHum);
    teksDi(218, 192, 2, C_RATA, buf);
  } else {
    teksDi(118, 192, 2, C_GAGAL, "  ----");
    teksDi(218, 192, 2, C_GAGAL, "  ----");
  }
}

void updateLCDPutaran() {
  char buf[12];
  bool berputar = data.rpm > 0;

  snprintf(buf, sizeof(buf), "%6.1f", data.rpm);
  teksDi(110, 220, 2, berputar ? ILI9341_GREEN : C_TEKS, buf);
  teksDi(250, 224, 1, berputar ? ILI9341_GREEN : C_LABEL, berputar ? "BERPUTAR" : "DIAM    ");

  // Indikator "hidup" di pojok kanan atas, berkedip tiap update
  kedip = !kedip;
  tft.fillCircle(306, 12, 5, kedip ? ILI9341_GREEN : C_HEADER);

  // Status koneksi Firebase di header
  CloudState cs = cloudState;
  tft.setTextSize(1);
  tft.setTextColor(cs == CL_KIRIM ? ILI9341_GREEN : (cs == CL_ERR ? ILI9341_RED : C_TEKS), C_HEADER);
  tft.setCursor(222, 9);
  tft.print(teksCloud());
}

void tampilkanLCD() {
  updateLCDGabah();
  updateLCDBerat();
  updateLCDSHT();
  updateLCDPutaran();
}


// ============================================================
//  TOUCHSCREEN (XPT2046): menu, kalibrasi touch, tes coret
// ============================================================
bool dalamTombol(const Tombol& t, int x, int y) {
  return x >= t.x && x < t.x + t.w && y >= t.y && y < t.y + t.h;
}

void gambarTombol(const Tombol& t, uint16_t warna) {
  tft.fillRoundRect(t.x, t.y, t.w, t.h, 8, warna);
  tft.drawRoundRect(t.x, t.y, t.w, t.h, 8, C_TEKS);
  int lebarTeks = strlen(t.teks) * 12;
  tft.setTextSize(2);
  tft.setTextColor(C_TEKS);
  tft.setCursor(t.x + (t.w - lebarTeks) / 2, t.y + (t.h - 16) / 2);
  tft.print(t.teks);
}

// Kedipkan tombol hijau sebentar sebagai tanda ditekan
void tombolDitekan(const Tombol& t) {
  gambarTombol(t, ILI9341_DARKGREEN);
  delay(150);
}

// Tulis teks di tengah layar (lebar 320)
void teksTengah(int y, uint8_t ukuran, uint16_t warna, const char* s) {
  int lebar = strlen(s) * 6 * ukuran;
  teksDi((320 - lebar) / 2, y, ukuran, warna, s);
}

void tampilPesan(const char* judul, const char* detail, uint16_t warna) {
  tft.fillScreen(C_BG);
  teksTengah(100, 2, warna, judul);
  teksTengah(130, 1, C_LABEL, detail);
}

// ---------- Kalibrasi touch (disimpan di flash) ----------
void muatKalTouch() {
  prefsTouch.begin("touch", false);
  tc.ok = prefsTouch.isKey("aKiri");
  if (tc.ok) {
    tc.tukar  = prefsTouch.getBool("tukar", false);
    tc.aKiri  = prefsTouch.getInt("aKiri");
    tc.aKanan = prefsTouch.getInt("aKanan");
    tc.bAtas  = prefsTouch.getInt("bAtas");
    tc.bBawah = prefsTouch.getInt("bBawah");
  }
}

void simpanKalTouch() {
  prefsTouch.putBool("tukar", tc.tukar);
  prefsTouch.putInt("aKiri",  tc.aKiri);
  prefsTouch.putInt("aKanan", tc.aKanan);
  prefsTouch.putInt("bAtas",  tc.bAtas);
  prefsTouch.putInt("bBawah", tc.bBawah);
}

void infoTouch() {
  if (!tc.ok) {
    Serial.println(">> Touch  : belum dikalibrasi (tahan layar 2 detik / ketik touch)");
    return;
  }
  Serial.printf(">> Touch  : tukar sumbu %s | X: %d -> %d | Y: %d -> %d\n",
                tc.tukar ? "YA" : "TIDAK", tc.aKiri, tc.aKanan, tc.bAtas, tc.bBawah);
}

// Baca titik sentuh dalam koordinat layar 320x240 (perlu kalibrasi)
bool bacaTouch(int& x, int& y) {
  if (!tc.ok || !ts.touched()) return false;
  TS_Point p = ts.getPoint();
  if (p.z < TEKANAN_MIN) return false;

  int a = tc.tukar ? p.y : p.x;
  int b = tc.tukar ? p.x : p.y;
  x = 20 + (long)(a - tc.aKiri) * 280 / (tc.aKanan - tc.aKiri);
  y = 20 + (long)(b - tc.bAtas) * 200 / (tc.bBawah - tc.bAtas);
  x = constrain(x, 0, 319);
  y = constrain(y, 0, 239);
  return true;
}

// Status sentuhan dengan peredam getar (debounce)
void updateTouch() {
  int x, y;
  bool ada = bacaTouch(x, y);
  bool sebelumnya = st.ditekan;
  if (ada) {
    st.x = x;
    st.y = y;
    waktuSentuhTerakhir = millis();
  }
  st.adaTitikBaru = ada;
  st.ditekan      = ada || (sebelumnya && millis() - waktuSentuhTerakhir < 80);
  st.baruDitekan  = st.ditekan && !sebelumnya;
}

// Tunggu sampai jari benar-benar diangkat (maks 5 detik)
void tungguLepas() {
  unsigned long mulai = millis();
  unsigned long bebas = millis();
  while (millis() - bebas < 100 && millis() - mulai < 5000) {
    if (ts.touched()) bebas = millis();
    delay(5);
  }
  st.ditekan = false;
  st.baruDitekan = false;
  st.adaTitikBaru = false;
  garisX = -1;
}

void gambarTanda(int x, int y, uint16_t warna) {
  tft.drawFastHLine(x - 12, y, 25, warna);
  tft.drawFastVLine(x, y - 12, 25, warna);
  tft.drawCircle(x, y, 7, warna);
}

// Hasil: 1 = berhasil, 0 = ulangi titik ini, -1 = waktu habis
int ambilTitikKalibrasi(int sx, int sy, int nomor, int& rx, int& ry) {
  char buf[40];
  tft.fillScreen(C_BG);
  teksTengah(84, 2, C_TEKS, "KALIBRASI TOUCH");
  snprintf(buf, sizeof(buf), "Sentuh & tahan tanda + (%d/4)", nomor);
  teksTengah(112, 1, C_LABEL, buf);
  teksTengah(128, 1, C_LABEL, "Pakai stylus / ujung kuku supaya tepat");
  gambarTanda(sx, sy, ILI9341_RED);

  unsigned long mulai = millis();
  while (!ts.touched()) {
    if (millis() - mulai > 30000) return -1;
    bacaBerat();
    delay(5);
  }
  delay(80);   // abaikan sentuhan awal yang belum stabil

  long jumlahX = 0, jumlahY = 0;
  int n = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 500) {
    if (ts.touched()) {
      TS_Point p = ts.getPoint();
      if (p.z >= TEKANAN_MIN) {
        jumlahX += p.x;
        jumlahY += p.y;
        n++;
      }
    }
    delay(10);
  }

  if (n < 10) {   // ditekan terlalu sebentar / terlalu lemah
    tungguLepas();
    return 0;
  }

  rx = jumlahX / n;
  ry = jumlahY / n;
  gambarTanda(sx, sy, ILI9341_GREEN);
  tungguLepas();
  return 1;
}

void jalankanKalibrasiTouch() {
  const int px[4] = { 20, 300,  20, 300 };
  const int py[4] = { 20,  20, 220, 220 };
  int rx[4], ry[4];

  tungguLepas();
  for (int i = 0; i < 4; i++) {
    int hasil;
    do {
      hasil = ambilTitikKalibrasi(px[i], py[i], i + 1, rx[i], ry[i]);
    } while (hasil == 0);

    if (hasil < 0) {
      tampilPesan("DIBATALKAN", "Tidak ada sentuhan selama 30 detik", ILI9341_ORANGE);
      delay(1500);
      keUtama();
      return;
    }
  }

  // Cari sumbu mentah mana yang berubah saat bergeser ke kanan layar
  long ubahRawX = labs((long)(rx[1] + rx[3]) - (rx[0] + rx[2]));
  long ubahRawY = labs((long)(ry[1] + ry[3]) - (ry[0] + ry[2]));

  KalTouch baru;
  baru.tukar = ubahRawY > ubahRawX;
  int a[4], b[4];
  for (int i = 0; i < 4; i++) {
    a[i] = baru.tukar ? ry[i] : rx[i];
    b[i] = baru.tukar ? rx[i] : ry[i];
  }
  baru.aKiri  = (a[0] + a[2]) / 2;
  baru.aKanan = (a[1] + a[3]) / 2;
  baru.bAtas  = (b[0] + b[1]) / 2;
  baru.bBawah = (b[2] + b[3]) / 2;

  if (abs(baru.aKanan - baru.aKiri) < 500 || abs(baru.bBawah - baru.bAtas) < 500) {
    tampilPesan("KALIBRASI GAGAL", "Titik sentuh tidak konsisten, ulangi", C_GAGAL);
    Serial.println(">> Kalibrasi touch gagal, data lama tetap dipakai.");
    delay(2000);
    keUtama();
    return;
  }

  baru.ok = true;
  tc = baru;
  simpanKalTouch();
  infoTouch();

  tampilPesan("KALIBRASI TERSIMPAN", "Lanjut tes coret layar...", ILI9341_GREEN);
  delay(1200);
  bukaTesCoret();
}

// ---------- Menu ----------
void bukaMenu() {
  mode = MODE_MENU;
  waktuMenu = millis();

  tft.fillScreen(C_BG);
  tft.fillRect(0, 0, 320, 24, C_HEADER);
  tft.setTextSize(2);
  tft.setTextColor(C_TEKS);
  tft.setCursor(8, 4);
  tft.print("MENU LAYAR");

  gambarTombol(tbKalibrasi, C_HEADER);
  gambarTombol(tbStatus,    C_HEADER);
  gambarTombol(tbKembali,   C_BORDER);
  teksTengah(226, 1, C_LABEL, "Kembali otomatis setelah 20 detik");

  tungguLepas();
}

void loopMenu() {
  updateTouch();

  if (st.baruDitekan) {
    waktuMenu = millis();
    if (dalamTombol(tbKalibrasi, st.x, st.y)) {
      tombolDitekan(tbKalibrasi);
      jalankanKalibrasiTouch();
      return;
    }
    if (dalamTombol(tbStatus, st.x, st.y)) {
      tombolDitekan(tbStatus);
      bukaStatus();
      return;
    }
    if (dalamTombol(tbKembali, st.x, st.y)) {
      tombolDitekan(tbKembali);
      tungguLepas();
      keUtama();
      return;
    }
  }

  if (millis() - waktuMenu > 20000) keUtama();
}

// ---------- Tes coret ----------
void gambarSisi(int i) {
  uint16_t w = sisiOK[i] ? ILI9341_GREEN : ILI9341_RED;
  switch (i) {
    case 0: tft.fillRect(0,   0,   320, 4,   w); break;   // atas
    case 1: tft.fillRect(0,   236, 320, 4,   w); break;   // bawah
    case 2: tft.fillRect(0,   0,   4,   240, w); break;   // kiri
    case 3: tft.fillRect(316, 0,   4,   240, w); break;   // kanan
  }
}

void updateStatusSisi() {
  char buf[48];
  snprintf(buf, sizeof(buf), "Atas:%s  Bawah:%s  Kiri:%s  Kanan:%s",
           sisiOK[0] ? "OK" : "--", sisiOK[1] ? "OK" : "--",
           sisiOK[2] ? "OK" : "--", sisiOK[3] ? "OK" : "--");
  teksTengah(150, 1, C_TEKS, buf);

  if (sisiOK[0] && sisiOK[1] && sisiOK[2] && sisiOK[3]) {
    teksTengah(166, 2, ILI9341_GREEN, "SEMUA SISI BISA DICORET");
  }
}

void gambarLayarCoret() {
  tft.fillScreen(C_BG);
  for (int i = 0; i < 4; i++) gambarSisi(i);
  teksTengah(50, 1, C_LABEL, "Coret sampai menyentuh SEMUA tepi layar");
  teksTengah(64, 1, C_LABEL, "Tepi merah berubah hijau jika tercapai");
  gambarTombol(tbHapus,   C_BORDER);
  gambarTombol(tbSelesai, C_HEADER);
  updateStatusSisi();
}

void bukaTesCoret() {
  mode = MODE_CORET;
  for (int i = 0; i < 4; i++) sisiOK[i] = false;
  gambarLayarCoret();
  tungguLepas();
}

void cekSisi(int x, int y) {
  bool berubah = false;
  if (y <= 6   && !sisiOK[0]) { sisiOK[0] = true; berubah = true; }
  if (y >= 233 && !sisiOK[1]) { sisiOK[1] = true; berubah = true; }
  if (x <= 6   && !sisiOK[2]) { sisiOK[2] = true; berubah = true; }
  if (x >= 313 && !sisiOK[3]) { sisiOK[3] = true; berubah = true; }

  if (berubah) {
    for (int i = 0; i < 4; i++) gambarSisi(i);
    updateStatusSisi();
  }
}

void loopCoret() {
  updateTouch();

  if (!st.adaTitikBaru) {
    if (!st.ditekan) garisX = -1;   // jari diangkat: goresan selesai
    return;
  }

  int x = st.x;
  int y = st.y;

  if (st.baruDitekan) {
    if (dalamTombol(tbHapus, x, y)) {
      tombolDitekan(tbHapus);
      tungguLepas();
      bukaTesCoret();
      return;
    }
    if (dalamTombol(tbSelesai, x, y)) {
      tombolDitekan(tbSelesai);
      tungguLepas();
      keUtama();
      return;
    }
    garisX = -1;   // goresan baru
  }

  // Sambung ke titik sebelumnya (lompatan jauh dianggap gangguan)
  if (garisX >= 0 && abs(x - garisX) < 40 && abs(y - garisY) < 40) {
    tft.drawLine(garisX, garisY, x, y, C_TEKS);
  }
  tft.fillCircle(x, y, 1, C_TEKS);
  garisX = x;
  garisY = y;

  cekSisi(x, y);

  char buf[24];
  snprintf(buf, sizeof(buf), "X:%3d  Y:%3d", x, y);
  teksTengah(196, 1, C_LABEL, buf);
}

// ---------- Layar cek status sensor ----------
void barisStatus(int baris, const char* label, const char* nilai, uint16_t warna) {
  int y = 32 + baris * 20;
  char buf[16];
  snprintf(buf, sizeof(buf), "%-12s", nilai);
  teksDi(8, y, 2, C_LABEL, label);
  teksDi(170, y, 2, warna, buf);
}

void updateLayarStatus() {
  char buf[24];

  // Lama alat menyala (pojok kanan atas)
  unsigned long dtk = millis() / 1000;
  snprintf(buf, sizeof(buf), "nyala %02lu:%02lu:%02lu", dtk / 3600, (dtk / 60) % 60, dtk % 60);
  tft.setTextSize(1);
  tft.setTextColor(C_TEKS, C_HEADER);
  tft.setCursor(228, 9);
  tft.print(buf);

  if (data.soilValid) {
    snprintf(buf, sizeof(buf), "OK %dmV", data.soilMV);
    barisStatus(0, "Sensor gabah", buf, ILI9341_GREEN);
  } else {
    barisStatus(0, "Sensor gabah", "BELUM KAL", ILI9341_ORANGE);
  }

  for (int i = 0; i < 3; i++) {
    char label[12];
    snprintf(label, sizeof(label), "SHT31 #%d", i + 1);
    barisStatus(1 + i, label, data.shtOK[i] ? "OK" : "GAGAL",
                data.shtOK[i] ? ILI9341_GREEN : C_GAGAL);
  }

  barisStatus(4, "Load cell", hxOK ? "OK" : "ERROR", hxOK ? ILI9341_GREEN : C_GAGAL);

  snprintf(buf, sizeof(buf), "%lu pulsa", (unsigned long)totalPulsa);
  barisStatus(5, "Speed sensor", buf, data.rpm > 0 ? ILI9341_GREEN : C_TEKS);

  barisStatus(6, "Touch", tc.ok ? "TERKALIBRASI" : "BELUM", tc.ok ? ILI9341_GREEN : ILI9341_ORANGE);

  snprintf(buf, sizeof(buf), "#%lu", nomorBaca);
  barisStatus(7, "Pembacaan", buf, C_TEKS);
}

void bukaStatus() {
  mode = MODE_STATUS;

  tft.fillScreen(C_BG);
  tft.fillRect(0, 0, 320, 24, C_HEADER);
  tft.setTextSize(2);
  tft.setTextColor(C_TEKS);
  tft.setCursor(8, 4);
  tft.print("STATUS SENSOR");

  gambarTombol(tbTutupStatus, C_BORDER);
  updateLayarStatus();
  tungguLepas();
}

void loopStatus() {
  updateTouch();

  if (st.baruDitekan && dalamTombol(tbTutupStatus, st.x, st.y)) {
    tombolDitekan(tbTutupStatus);
    tungguLepas();
    keUtama();
    return;
  }

  // Data tetap diperbarui tiap 2 detik selama layar status dibuka
  if (millis() - waktuTerakhir >= INTERVAL_MS) {
    waktuTerakhir = millis();
    nomorBaca++;
    bacaSemuaSensor();
    tampilkanSerial();
    updateLayarStatus();
  }
}

// ---------- Kembali ke layar utama ----------
void keUtama() {
  mode = MODE_UTAMA;
  mulaiTekan = 0;
  gambarTemplate();
  waktuTerakhir = 0;   // langsung isi data tanpa menunggu 2 detik
}


// ============================================================
//  PENGISIAN GABAH: timbang -> TAMBAH LAGI / SETUJU -> katup buka-tutup
// ============================================================
const float BERAT_MIN_ISI = 5.0f;   // gram, di bawah ini dianggap kosong

const Tombol tbTambah     = {  8, 150, 148, 44, "TAMBAH LAGI" };
const Tombol tbSetuju     = { 164, 150, 148, 44, "SETUJU" };
const Tombol tbBatal      = { 100, 200, 120, 36, "BATAL" };
const Tombol tbTutupLagi  = { 60, 170, 200, 46, "TUTUP LAGI" };
const Tombol tbYaStop     = { 30, 140, 120, 50, "YA" };
const Tombol tbTidakStop  = { 170, 140, 120, 50, "TIDAK" };

float         totalIsi = 0;      // akumulasi gabah yang sudah masuk drum
float         beratIsi = 0;      // berat takaran yang sedang dijatuhkan
bool          isiSelesai = false;
bool          katupMacet = false;
unsigned long waktuAngka = 0, waktuStop = 0;

void judulLayar(const char* judul) {
  tft.fillScreen(C_BG);
  tft.fillRect(0, 0, 320, 24, C_HEADER);
  tft.setTextSize(2);
  tft.setTextColor(C_TEKS);
  tft.setCursor(8, 4);
  tft.print(judul);
}

// Nol-kan penampung lalu tampilkan layar timbang
void layarIsi() {
  mode = MODE_ISI;
  judulLayar("ISI GABAH");
  teksTengah(100, 2, ILI9341_ORANGE, "Menimbang nol...");
  teksTengah(130, 1, C_LABEL, "Jangan diisi dulu");
  tare();

  judulLayar("ISI GABAH");
  teksTengah(36, 1, C_LABEL, "Masukkan gabah ke penampung");
  char buf[40];
  snprintf(buf, sizeof(buf), "Total di drum: %.1f g", totalIsi);
  teksTengah(122, 1, C_RATA, buf);
  gambarTombol(tbTambah, C_HEADER);
  gambarTombol(tbSetuju, ILI9341_DARKGREEN);
  gambarTombol(tbBatal,  C_BORDER);
  waktuAngka = 0;
  tungguLepas();
}

void mulaiIsi() {
  if (sesiAktif || mintaSesi) { Serial.println(">> Masih ada sesi berjalan."); return; }
  if (!hxOK) { Serial.println(">> HX711 tidak terdeteksi, tidak bisa menimbang."); return; }
  totalIsi = 0;
  layarIsi();
}

void jatuhkanGabah(bool selesai) {
  if (beratSaring < BERAT_MIN_ISI) {
    teksTengah(136, 1, C_GAGAL, "Penampung masih kosong");
    return;
  }
  beratIsi = beratSaring;
  isiSelesai = selesai;
  katupMacet = false;
  mode = MODE_KATUP;
  judulLayar("MENGISI DRUM");
  char buf[32];
  snprintf(buf, sizeof(buf), "%.1f g", beratIsi);
  teksTengah(70, 4, C_TEKS, buf);
  teksTengah(130, 1, C_LABEL, "Katup buka 5 detik lalu menutup");
  hasilSiklus = 0;
  perintahKatup = 4;
}

void loopIsi() {
  if (millis() - waktuAngka >= 300) {
    waktuAngka = millis();
    char buf[16];
    snprintf(buf, sizeof(buf), "%7.1f g", beratSaring);
    teksTengah(66, 4, beratSaring > BERAT_MAKS ? C_GAGAL : C_TEKS, buf);
  }

  updateTouch();
  if (!st.baruDitekan) return;
  if (dalamTombol(tbTambah, st.x, st.y)) {
    tombolDitekan(tbTambah);
    jatuhkanGabah(false);
  } else if (dalamTombol(tbSetuju, st.x, st.y)) {
    tombolDitekan(tbSetuju);
    // SETUJU saat penampung kosong = pakai total yang sudah masuk
    if (beratSaring < BERAT_MIN_ISI && totalIsi > 0) selesaiIsi();
    else jatuhkanGabah(true);
  } else if (dalamTombol(tbBatal, st.x, st.y)) {
    tombolDitekan(tbBatal);
    tungguLepas();
    keUtama();
  }
}

void selesaiIsi() {
  beratSesi = totalIsi;
  errSesi = 0;
  waktuKirimSesi = millis() + 12000;   // beri waktu sensor KA membaca gabah di drum
  mintaSesi = true;
  tungguLepas();
  keUtama();
}

void loopKatup() {
  if (!katupMacet) {
    if (hasilSiklus == 0) return;
    if (hasilSiklus == 1) {
      totalIsi += beratIsi;
      if (isiSelesai) selesaiIsi();
      else layarIsi();
      return;
    }
    katupMacet = true;
    teksTengah(148, 2, C_GAGAL, "KATUP BELUM TERTUTUP");
    gambarTombol(tbTutupLagi, C_HEADER);
    return;
  }

  updateTouch();
  if (st.baruDitekan && dalamTombol(tbTutupLagi, st.x, st.y)) {
    tombolDitekan(tbTutupLagi);
    tungguLepas();
    katupMacet = false;
    tft.fillRect(0, 144, 320, 90, C_BG);
    hasilSiklus = 0;
    perintahKatup = 4;
  }
}

void bukaKonfirmasiStop() {
  mode = MODE_STOP;
  waktuStop = millis();
  judulLayar("SESI");
  teksTengah(80, 2, C_TEKS, "Hentikan sesi?");
  gambarTombol(tbYaStop, ILI9341_RED);
  gambarTombol(tbTidakStop, C_BORDER);
  tungguLepas();
}

void loopStop() {
  updateTouch();
  if (st.baruDitekan && dalamTombol(tbYaStop, st.x, st.y)) {
    tombolDitekan(tbYaStop);
    if (mintaSesi) { mintaSesi = false; beratSesi = 0; }
    else mintaStop = true;
    sesiAktif = false;           // relay langsung mati
    tungguLepas();
    keUtama();
  } else if ((st.baruDitekan && dalamTombol(tbTidakStop, st.x, st.y)) || millis() - waktuStop > 10000) {
    tungguLepas();
    keUtama();
  }
}

// Ketukan singkat di panel kanan layar utama
void ketukPanel(int x, int y) {
  if (x < 162 || x > 316 || y < 28 || y > 108) return;
  if (sesiAktif || mintaSesi) bukaKonfirmasiStop();
  else mulaiIsi();
}


// ============================================================
//  SETUP & LOOP
// ============================================================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  delay(1000);

  // Relay dipastikan MATI sejak awal booting
  int pinRelay[3] = { RELAY_HEATER, RELAY_FAN, RELAY_MOTOR };
  for (int i = 0; i < 3; i++) {
    if (pinRelay[i] >= 0) { pinMode(pinRelay[i], OUTPUT); tulisRelay(pinRelay[i], false); }
  }

  // CS touch HIGH dulu supaya tidak mengganggu SPI saat LCD dimulai
  pinMode(TOUCH_CS, OUTPUT);
  digitalWrite(TOUCH_CS, HIGH);

  // LCD TFT
  SPI.begin(TFT_SCK, TFT_MISO, TFT_MOSI, TFT_CS);
  tft.begin(27000000);
  tft.setRotation(1);               // ukuran gambar 320 x 240
  uint8_t arah = ARAH_LCD;
  tft.sendCommand(ILI9341_MADCTL, &arah, 1);   // arah & warna sesuai modul ini
  gambarTemplate();

  Serial.println("\n=== Monitoring Pengering Gabah (ESP32-S3) ===");

  // Touchscreen (berbagi jalur SPI dengan LCD)
  ts.begin(SPI);
  muatKalTouch();
  infoTouch();

  // Sensor gabah
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_SOIL, ADC_11db);
  infoGabah();

  // SHT31
  Wire.begin(sht[0].sda, sht[0].scl, 100000);
  cekSensorSHT();

  // Load cell
  setupTimbangan();

  // Speed sensor
  setupSpeed();

  // Katup tabung gabah
  setupKatup();

  // WiFi + Firebase (berjalan di task terpisah)
  setupCloud();

  bantuan();
}

void loop() {
  bacaBerat();        // HX711 dibaca terus supaya filter berat tetap halus
  prosesSerial();
  terapkanAktuator();   // relay ikut status sesi & perintah dashboard

  switch (mode) {
    case MODE_MENU:  loopMenu();  return;
    case MODE_CORET: loopCoret(); return;
    case MODE_STATUS: loopStatus(); return;
    case MODE_ISI:    loopIsi();    return;
    case MODE_KATUP:  loopKatup();  return;
    case MODE_STOP:   loopStop();   return;
    default: break;
  }

  // --- Layar utama: tahan layar 2 detik untuk membuka menu ---
  static int ketukX = -1, ketukY = -1;
  if (ts.touched()) {
    int tx, ty;
    if (bacaTouch(tx, ty)) { ketukX = tx; ketukY = ty; }
    if (mulaiTekan == 0) {
      mulaiTekan = millis();
    } else if (millis() - mulaiTekan >= 2000) {
      mulaiTekan = 0;
      if (tc.ok) bukaMenu();
      else       jalankanKalibrasiTouch();
      return;
    }
  } else {
    if (mulaiTekan != 0 && millis() - mulaiTekan < 1000 && ketukX >= 0) {
      int x = ketukX, y = ketukY;
      mulaiTekan = 0;
      ketukX = -1;
      ketukPanel(x, y);
      return;
    }
    mulaiTekan = 0;
    ketukX = -1;
  }

  if (millis() - waktuTerakhir < INTERVAL_MS) return;
  waktuTerakhir = millis();
  nomorBaca++;

  bacaSemuaSensor();
  tampilkanSerial();
  tampilkanLCD();
}