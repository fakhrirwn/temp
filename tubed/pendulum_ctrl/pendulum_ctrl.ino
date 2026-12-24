/* =========================================================================
   TUBES EL4031 - INVERTED PENDULUM ON CART
   Board: ESP32 (DevKit / WROOM-32). Juga bisa dipakai di Arduino Mega 2560;
   pin-nya otomatis dipilih dari blok yang sesuai di bagian 1.

   Arduino IDE untuk ESP32: File > Preferences > Additional boards manager URLs:
     https://espressif.github.io/arduino-esp32/package_esp32_index.json
   lalu Tools > Board > Boards Manager > cari "esp32" (Espressif) > Install.
   Pilih board "ESP32 Dev Module" dan port-nya, lalu Upload.

   PERINTAH lewat Serial (115200 baud, akhiri dengan Enter / newline):
     x             STOP: motor mati, kembali ke mode diam (data tetap dikirim)
     s 170 300     uji step: PWM +170 selama 300 ms (identifikasi motor)
     s -170 300    uji step: PWM -170 selama 300 ms
                   (motor kit punya deadzone besar, ~45% duty: PWM < ~115 belum
                    menggerakkan cart. Rel hanya +-13.9 cm, jadi step pendek saja.)
     d 1 | d -1    cari deadzone: PWM naik pelan sampai cart bergerak 3 mm
     c1 | c2 | c3  closed loop. c1 = kecepatan dari beda mundur (Controller 1)
                                c2 = observer orde penuh  (Controller 2a)
                                c3 = observer orde minimum (Controller 2b)
                   Setelah perintah, ANGKAT pendulum pelan ke posisi tegak.
                   Kontrol aktif otomatis saat |theta| < 5 deg.
     r 0.04        referensi posisi cart [m] saat closed loop (maks +-0.05)
     w1 | w2 | w3  SWING-UP OTOMATIS: pendulum diayun dari bawah, ditangkap di atas,
                   lalu dijaga dengan controller 1/2/3. Kalau jatuh lagi (> 25 deg),
                   otomatis diayun ulang (maks SW_TRIES kali). Mulai dari pendulum
                   menggantung diam dan cart di tengah.
     ws            tampilkan parameter swing-up
     ws U lead PZ XW E0 KE W0SQ   ubah parameter swing-up tanpa upload ulang
                   (boleh sebagian, mis. "ws 0.9 0.06" hanya mengubah U dan lead)
     wc deg w F    ubah gerbang tangkap: |theta|<deg, |thetadot|<w, |F_LQR|<F
     m             ganti tampilan: data CSV 100x/detik (default, untuk log_serial.py)
                   <-> status mudah dibaca 2x/detik (untuk cek sensor di Serial Monitor)
     z             NOL-kan encoder sekarang (hanya saat mode diam). Pendulum harus
                   menggantung diam dan cart di tengah rel.

   OUTPUT CSV tiap 10 ms (baris diawali '#' = pesan/komentar):
     t_ms,x_m,th_rad,u_pwm,F_N,mode,xd_hat,thd_hat,r_m,E
     mode: 0 diam, 1 step, 2 deadzone, 3 closed loop menunggu, 4 closed loop aktif,
           5 swing-up
     E   : energi pendulum ternormalisasi (0 = cukup untuk sampai tegak, -2 = diam
           menggantung). Selalu dihitung, jadi bisa dipakai cek SW_W0SQ (lihat bagian 6).

   PENTING:
   - Encoder di-NOL-kan saat board menyala/reset dan saat perintah 'z'
     (log_serial.py mengirim 'z' otomatis di awal). Saat itu pendulum HARUS
     menggantung diam dan cart di TENGAH rel.
   - Konvensi tanda (sama dengan model): x positif ke KANAN, theta = 0 tegak,
     theta positif kalau pendulum miring ke KANAN, PWM positif mendorong cart
     ke KANAN. Cek dulu dengan mode diam, perbaiki dengan *_SIGN di bawah.
   ========================================================================= */
#include <Arduino.h>
#include <math.h>
#include <stdlib.h>

// ---------------- 1. PIN (sesuaikan dengan wiring kit) ----------------
#if defined(ARDUINO_ARCH_ESP32)
// ===== ESP32 =====  <- blok ini yang dipakai kalau board-nya ESP32
// Pin di bawah = wiring kit yang sudah dites kelompok (kode uji 2 Des: motor bisa bergerak,
// encoder terbaca). Kit lain bisa beda; kalau pindah kit, cek ulang kabelnya.
// Encoder kit: OMRON E6B2-CWZ6C (600 P/R dan 1000 P/R; uji sudut 2 Des menunjukkan encoder
// pendulum 1000 P/R, cek label/uji 20 cm untuk cart). E6B2-CWZ6C keluarannya
// NPN OPEN COLLECTOR (hitam = A, putih = B,
// oranye = Z tidak dipakai, coklat = +5..24 V, biru = 0 V). Open collector hanya menarik
// sinyal ke 0 V, jadi butuh pull-up: firmware menyalakan pull-up internal ESP32 (ke 3.3 V).
// Lebih mantap tambah resistor 4.7k-10k dari A dan B ke 3.3 V. JANGAN pull-up ke 5 V:
// pin ESP32 tidak tahan 5 V. GPIO 34-39 tidak punya pull-up internal (tidak dipakai di sini).
const uint8_t ENC_TH_A = 23, ENC_TH_B = 22;   // encoder pendulum (ENCB1, ENCB2)
const uint8_t ENC_X_A  = 27, ENC_X_B  = 26;   // encoder cart (ENCA1, ENCA2)
// Motor di CHANNEL B L298N. Wiring terukur 2 Des: GPIO 21 -> ENB, GPIO 19 -> IN3, GPIO 18 -> IN4.
// (Kode uji lama menganggap 18 = enable, 19/21 = arah -> arah positif mematikan ENB, jadi
//  cart hanya bisa bergerak ke satu arah.)
const uint8_t PIN_PWM  = 25;                  // L298N ENA (PWM)
const uint8_t PIN_IN1  = 18, PIN_IN2  = 19;   // L298N IN3, IN4
// (wiring kit lain yang pernah tercatat: pendulum 33/32, cart 39/36, ENA 25, IN1 26, IN2 27)
#else
// ===== Arduino Mega 2560 =====  (pin interrupt: 2, 3, 18, 19, 20, 21)
const uint8_t ENC_TH_A = 2,  ENC_TH_B = 3;
const uint8_t ENC_X_A  = 18, ENC_X_B  = 19;
const uint8_t PIN_PWM  = 5;
const uint8_t PIN_IN1  = 6,  PIN_IN2  = 7;
#endif

// ---------------- 2. KALIBRASI SENSOR ----------------
// Firmware ini membaca encoder x4 (semua tepi kedua kanal), jadi count = 4 x P/R.
const float TH_COUNTS_PER_REV = 4000.0f;  // pendulum: TERUKUR di kit (2 Des) ~4000 count/putaran
                                          // = 1000 P/R x 4 (bukan 600). CEK: mendatar kanan +90,
                                          // tegak 0, mendatar kiri -90.
const float X_M_PER_COUNT     = 4.2013e-5f; // cart: 600 P/R x 4 = 2400 count/putaran poros,
                                          // 27.5 cm per 981.84 deg poros. Uji 2 Des: dengan
                                          // anggapan 1000 P/R, ujung-ke-ujung rel terbaca 16.37 cm
                                          // (rasio ~0.6) -> encoder cart 600 P/R, rel ~27.3 cm.
                                          // Kalibrasi: geser cart tepat 0.200 m, lalu
                                          // X_M_PER_COUNT = 0.200 / jumlah count
// Tanda -1 di bawah = arah hitung sama dengan kode uji kelompok (decoder x4 di sini
// menghitung terbalik dari ISR x1 di sana). Tetap cek dengan langkah di README.
const int ENC_TH_SIGN = +1;   // ujung bawah pendulum digeser ke kanan -> th turun dari 3.14 (terukur)
const int ENC_X_SIGN  = -1;   // dorong cart ke kanan        -> x harus naik
const int MOTOR_SIGN  = -1;   // "s 80"                      -> cart harus ke kanan

// ---------------- 3. AKTUATOR (isi dari identifikasi_motor.m) ----------------
    const float ALPHA_POS    = 0.11635f;  // N/PWM arah + (0.002327 m/s/PWM x b 50, uji step 9 Des)
    const float ALPHA_NEG    = 0.07570f;  // N/PWM arah - (0.001514 m/s/PWM x b 50)
    const int   PWM_DZ_POS   = 132;       // kompensasi deadzone (statis ~130, kinetik ~150)
    const int   PWM_DZ_NEG   = 132;
    const int   PWM_MAX      = 255;    // batas PWM (<= 255). Deadzone motor kit besar, jadi
                                   // gaya efektif hanya dari PWM di atas deadzone.

// ---------------- 4. BATAS KESELAMATAN ----------------
const float X_LIMIT   = 0.10f;                 // [m] dari tengah rel. Rel kit hanya +-13.9 cm
                                               // sampai mentok; sisa ~4 cm untuk pengereman.
const float TH_ENGAGE = 5.0f  * PI / 180.0f;   // kontrol mulai jika |theta| < ini
const float TH_KILL   = 25.0f * PI / 180.0f;   // motor mati jika |theta| > ini

// ---------------- 5. GAIN: TEMPEL dari output blok_firmware_lqr.m ----------------
// Default: LQR L2 kelompok, dihitung dengan PERKIRAAN AWAL kit (gesekan 5.4 N.s/m,
// deadzone 45% duty) dan observer dipercepat (-25..-34). Lolos simulasi plant mirip kit.
// WAJIB diganti setelah identifikasi motor: isi p.z, hw.alpha, hw.pwm_dz di
// blok_firmware_lqr.m, jalankan, lalu tempel bloknya ke sini.
// (Desain alternatif servo + integrator: output tubes_pendulum_design.m bagian 10.)
// desain kelompok: LQR Q=diag(120, 32.99, 109.4, 4) R=0.0132, b=50, observer [-40, -44, -48, -52] / [-40, -45]
const float Ts = 0.0100f;
const float K[4] = {-51.066725f, -106.093405f, -171.650658f, -25.820422f};  // [x xdot th thdot]
const float kI = 0.000000f;
const float Nbar = -51.066725f;
const float PhiLC[4][4] = {{0.8297029f, 0.0054342f, -0.0190204f, -0.0000004f}, {-13.7395521f, 0.2527478f, 1.3180861f, -0.0001176f}, {-1.8150347f, 0.0214116f, 0.4423580f, 0.0100097f}, {31.5797670f, 3.5063646f, -16.4106501f, 1.0028517f}};
const float Lf[4][2] = {{0.1702971f, 0.0189028f}, {13.7395521f, -1.3373486f}, {1.8150347f, 0.5604937f}, {-31.5797670f, 16.9612328f}};
const float Gam[4][1] = {{0.0000913f}, {0.0149450f}, {-0.0004282f}, {-0.0701273f}};
const float Fo[2][2] = {{0.4493290f, 0.0000000f}, {-0.0000000f, 0.4965853f}};
const float Lr[2][2] = {{-36.1221454f, -0.0133119f}, {445.8776182f, 50.5968783f}};
const float Go[2][2] = {{36.1221454f, -0.0101616f}, {-445.8776182f, -50.1381366f}};
const float Ho[2][1] = {{0.0182378f}, {-0.0891755f}};

// ------------------------------------------------------------------------------

// ---------------- 6. SWING-UP (bisa diubah lewat perintah 'ws' / 'wc') ----------------
// Cara kerja (kontrol energi, motor dianggap sumber KECEPATAN karena gesekannya besar):
//  - Cart didorong penuh berlawanan arah simpangan pendulum, dan arahnya dibalik saat
//    pendulum lewat titik bawah (saat itu pendulum paling cepat -> pompa paling efektif).
//    SW_LEAD memajukan saat pembalikan untuk menutupi lag motor (~0.1 s).
//  - Pompa hanya aktif dalam SW_PZ derajat dari titik bawah. Di luar itu cart DIREM
//    (mode brake L298N). Mengerem saat pendulum naik di setengah atas justru menambah
//    energi, dan cart yang diam tidak ikut terseret ayunan (tidak membuang energi).
//  - Dinding lunak +-SW_XW: cart direm sebelum melewatinya (rel kit hanya +-13.9 cm).
//  - "Dosis" energi: pompa mengecil saat E mendekati SW_E0, supaya pendulum tiba di
//    atas dengan pelan. Gerbang tangkap memastikan LQR tidak langsung saturasi.
float SW_U     = 1.00f;   // amplitudo pompa (0..1 dari rentang PWM di atas deadzone)
float SW_LEAD  = 0.05f;   // [s] lead pembalikan arah
float SW_PZ    = 110.0f;  // [deg] zona pompa dari titik bawah
float SW_XW    = 0.06f;   // [m] dinding lunak cart saat swing
float SW_E0    = 0.012f;   // target energi (sedikit di atas 0 untuk menutup rugi-rugi)
float SW_KE    = 6.0f;    // gain dosis energi
float SW_W0SQ  = 46.7f;   // m2 g l / J [1/s^2]. Ukur: periode ayunan kecil T (pendulum
                          // menggantung, cart dipegang) -> SW_W0SQ = (2 pi / T)^2.
                          // Cek: ayun pendulum dengan tangan, kolom E harus ~konstan.
float SW_CATCH = 10.0f;   // [deg] gerbang tangkap: |theta| < ini
float SW_CW    = 1.5f;    // [rad/s] gerbang tangkap: |thetadot| < ini
float SW_CU    = 30.0f;    // [N] gerbang tangkap: |gaya LQR| < ini (tidak langsung saturasi)
const float SW_TSTOP   = 0.06f;  // [s] prediksi jarak pengereman untuk dinding lunak
const float SW_VF      = 0.5f;   // filter kecepatan (0..1), dipakai swing & log E
const float SW_VLAG    = Ts * (1.0f - SW_VF) / SW_VF + 0.5f * Ts;  // lag turunan berfilter [s]
const int   SW_TRIES   = 10;     // maks berapa kali diayun ulang setelah jatuh
const unsigned long SW_TIMEOUT_MS = 30000UL;  // berhenti kalau tidak tertangkap
// ------------------------------------------------------------------------------

const unsigned long TS_US = 10000UL;   // harus sama dengan Ts

// ----- lapisan perangkat keras (beda antara ESP32 dan Mega) -----
#if defined(ARDUINO_ARCH_ESP32)
  #define ISR_ATTR  IRAM_ATTR
  #define QDEC_ATTR DRAM_ATTR
  portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
  #define ENC_LOCK_ISR()   portENTER_CRITICAL_ISR(&encMux)
  #define ENC_UNLOCK_ISR() portEXIT_CRITICAL_ISR(&encMux)
  #define ENC_LOCK()       portENTER_CRITICAL(&encMux)
  #define ENC_UNLOCK()     portEXIT_CRITICAL(&encMux)
  const uint32_t PWM_FREQ = 1000;    // 1 kHz: frekuensi yang cocok untuk L298N (sama dgn analogWrite)
  const uint8_t  PWM_BITS = 8;       // duty 0..255, sama dengan skala PWM di MATLAB
  const uint8_t  PWM_CH   = 0;       // hanya dipakai core ESP32 versi 2.x
  void pwmBegin() {
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PIN_PWM, PWM_FREQ, PWM_BITS);
  #else
    ledcSetup(PWM_CH, PWM_FREQ, PWM_BITS);
    ledcAttachPin(PIN_PWM, PWM_CH);
  #endif
  }
  void pwmWrite(int duty) {
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(PIN_PWM, duty);
  #else
    ledcWrite(PWM_CH, duty);
  #endif
  }
#else
  #define ISR_ATTR
  #define QDEC_ATTR
  #define ENC_LOCK_ISR()
  #define ENC_UNLOCK_ISR()
  #define ENC_LOCK()       noInterrupts()
  #define ENC_UNLOCK()     interrupts()
  void pwmBegin() {}
  void pwmWrite(int duty) { analogWrite(PIN_PWM, duty); }
#endif

// ----- encoder (dekode kuadratur x4) -----
volatile long cntTh = 0, cntX = 0;
volatile uint8_t stTh = 0, stX = 0;
QDEC_ATTR const int8_t QDEC[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void ISR_ATTR isrTh() {
  uint8_t s = (digitalRead(ENC_TH_A) << 1) | digitalRead(ENC_TH_B);
  ENC_LOCK_ISR();
  cntTh += QDEC[(stTh << 2) | s];
  stTh = s;
  ENC_UNLOCK_ISR();
}
void ISR_ATTR isrX() {
  uint8_t s = (digitalRead(ENC_X_A) << 1) | digitalRead(ENC_X_B);
  ENC_LOCK_ISR();
  cntX += QDEC[(stX << 2) | s];
  stX = s;
  ENC_UNLOCK_ISR();
}

// ----- state program -----
enum { M_IDLE = 0, M_STEP = 1, M_DZ = 2, M_CL_WAIT = 3, M_CL_RUN = 4, M_SWING = 5 };
int mode = M_IDLE;
int ctrl = 3;                 // 1 = beda mundur, 2 = observer penuh, 3 = observer minimum
int pwmOut = 0;               // PWM terakhir yang dikirim (bertanda)
float Fapp = 0;               // gaya yang dianggap diberikan [N]
float r_ref = 0;              // referensi posisi cart [m]
float xi = 0;                 // integrator servo
float xprev = 0, thprev = 0;  // untuk beda mundur & observer orde minimum
float uprev = 0;              // gaya sampel sebelumnya
float xh[4] = {0, 0, 0, 0};   // estimasi observer orde penuh
float xb[2] = {0, 0};         // estimasi observer orde minimum [xdot, thdot]
float xd_hat = 0, thd_hat = 0;
bool justEngaged = false;
// swing-up
bool autoSwing = false;       // true: jatuh dari closed loop -> diayun ulang
int  swTries = 0;
unsigned long swT0 = 0;
float xdF = 0, thdF = 0;      // kecepatan berfilter (selalu diperbarui tiap sampel)
float xpS = 0, thpS = 0;      // sampel sebelumnya untuk xdF, thdF
float Esw = -2;               // energi ternormalisasi

// ----- input observer ditunda (jeda motor) -----
const int OBS_DELAY_MAX = 10;
int   obsDelay = 6;                        // [sampel]; ubah lewat perintah "od N"
float FappHist[OBS_DELAY_MAX + 2] = {0};   // [0] = Fapp terbaru, [i] = i sampel sebelumnya
void pushFapp(float f) {
  for (int i = OBS_DELAY_MAX + 1; i > 0; i--) FappHist[i] = FappHist[i - 1];
  FappHist[0] = f;
}


int stepPwm = 0; unsigned long stepDur = 600, stepT0 = 0;
int dzPwm = 0, dzDir = 1; float dzX0 = 0; unsigned long dzLast = 0;

unsigned long tNext = 0, t0ms = 0;
bool csvOn = true;            // false: tampilkan status mudah dibaca (perintah 'm')
unsigned long tStat = 0;
char buf[32]; uint8_t blen = 0;

// ----- aktuator -----
void setMotor(int pwm) {
  pwm = constrain(pwm, -PWM_MAX, PWM_MAX);
  pwmOut = pwm;
  int p = pwm * MOTOR_SIGN;
  digitalWrite(PIN_IN1, p > 0 ? HIGH : LOW);
  digitalWrite(PIN_IN2, p < 0 ? HIGH : LOW);
  pwmWrite(p >= 0 ? p : -p);
}

// rem: L298N dengan ENA penuh dan IN1 = IN2 -> kedua terminal motor dihubung singkat
// (fast motor stop). Beda dengan setMotor(0) yang membiarkan motor bebas (coast).
void setBrake() {
  pwmOut = 0;
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  pwmWrite(PWM_MAX);
}

// gaya [N] -> PWM (kompensasi deadzone). Return true jika saturasi.
bool applyForce(float F) {
  float alpha = (F >= 0) ? ALPHA_POS : ALPHA_NEG;
  float pw    = F / alpha;
  float pwMax = (float)(PWM_MAX - (pw >= 0 ? PWM_DZ_POS : PWM_DZ_NEG));
  bool  sat   = fabs(pw) > pwMax;
  pw = constrain(pw, -pwMax, pwMax);
  int cmd = 0;
  if (pw > 0.5f)       cmd = (int)(pw + 0.5f) + PWM_DZ_POS;
  else if (pw < -0.5f) cmd = (int)(pw - 0.5f) - PWM_DZ_NEG;
  setMotor(cmd);
  Fapp = pw * alpha;          // gaya yang dipakai observer
  return sat;

}

void stopAll(const char *msg) {
  setMotor(0);
  Fapp = 0;
  mode = M_IDLE;
  autoSwing = false;
  Serial.println(msg);
}

float wrapPi(float a) { return atan2(sin(a), cos(a)); }

// masuk closed loop dari state sekarang (dipakai saat diangkat tangan & saat swing-up menangkap)
void engage(float x, float th, float xd, float thd) {
  mode = M_CL_RUN;  justEngaged = true;
  xi = 0;  uprev = 0;
  xprev = x - xd * Ts;  thprev = th - thd * Ts;     // beda mundur langsung benar di sampel pertama
  xh[0] = x; xh[1] = xd; xh[2] = th; xh[3] = thd;   // init observer dari pengukuran
  xb[0] = xd; xb[1] = thd;
  for (int i = 0; i < OBS_DELAY_MAX + 2; i++) FappHist[i] = 0;
}

// ----- sensor -----
void readSensors(float &x, float &th) {
  ENC_LOCK();
  long cx = cntX, ct = cntTh;
  ENC_UNLOCK();
  x = ENC_X_SIGN * cx * X_M_PER_COUNT;
  // nol encoder = pendulum menggantung (theta = pi). Geser ke "nol = tegak", wrap ke (-pi, pi]
  float a = ENC_TH_SIGN * ct * (2.0f * PI / TH_COUNTS_PER_REV) + PI;
  th = atan2(sin(a), cos(a));
}

void controlStep(float x, float th);

// ----- satu langkah swing-up -----
void swingStep(float x, float th) {
  if (millis() - swT0 > SW_TIMEOUT_MS) { stopAll("#SWING_TIMEOUT"); return; }
  // gerbang tangkap: dekat tegak, tidak terlalu cepat, dan LQR tidak langsung saturasi
  if (fabs(th) < SW_CATCH * PI / 180.0f && fabs(thdF) < SW_CW) {
    float Fl = -(K[0]*x + K[1]*xdF + K[2]*th + K[3]*thdF);
    if (fabs(Fl) < SW_CU) {
      engage(x, th, xdF, thdF);
      Serial.println(F("#CAUGHT"));
      controlStep(x, th);
      return;
    }
  }
  float thdC = thdF + SW_VLAG * SW_W0SQ * sin(th);         // koreksi lag turunan berfilter
  float ge   = constrain(SW_KE * (SW_E0 - Esw), 0.0f, 1.0f); // dosis energi
  float thl  = th + SW_LEAD * thdC;                          // sudut "masa depan"
  float sp   = (sin(thl) >= 0) ? 1.0f : -1.0f;
  if (fabs(wrapPi(th - PI)) < 0.03f && fabs(thdC) < 0.3f) ge = 1.0f;   // mulai dari diam
  float u = -SW_U * ge * sp;                                  // + = dorong ke kanan
  if (fabs(wrapPi(thl - PI)) > SW_PZ * PI / 180.0f) u = 0;   // di luar zona pompa: rem
  float xp = x + xdF * SW_TSTOP;                              // dinding lunak
  if ((u > 0 && xp > SW_XW) || (u < 0 && xp < -SW_XW)) u = 0;
  if (fabs(u) < 0.02f) {
    setBrake();  Fapp = 0;
  } else {
    int dz = (u > 0) ? PWM_DZ_POS : PWM_DZ_NEG;
    int pw = dz + (int)((PWM_MAX - dz) * fabs(u) + 0.5f);
    setMotor(u > 0 ? pw : -pw);
    Fapp = (u > 0 ? 1 : -1) * (pw - dz) * (u > 0 ? ALPHA_POS : ALPHA_NEG);
  }
  xprev = x;  thprev = th;  xd_hat = xdF;  thd_hat = thdF;
}

// ----- satu langkah kendali closed loop -----
void controlStep(float x, float th) {
  if (mode == M_CL_WAIT) {
    setMotor(0); Fapp = 0;
    xd_hat = 0; thd_hat = 0;
    if (fabs(th) < TH_ENGAGE && fabs(x) < X_LIMIT) {
      engage(x, th, 0, 0);
      Serial.println(F("#ENGAGED"));
    } else {
      return;
    }
  }
  if (fabs(x) > X_LIMIT) { stopAll("#KILL (batas posisi)"); return; }
  if (fabs(th) > TH_KILL) {
    if (autoSwing && swTries < SW_TRIES) {         // jatuh -> ayun ulang
      swTries++;  mode = M_SWING;  swT0 = millis();
      Serial.print(F("#RESWING,")); Serial.println(swTries);
      swingStep(x, th);
    } else {
      stopAll("#KILL (batas sudut)");
    }
    return;
  }

  float s[4];
  if (ctrl == 1) {                       // Controller 1: beda mundur
    s[0] = x;  s[1] = (x - xprev) / Ts;  s[2] = th;  s[3] = (th - thprev) / Ts;
  } else if (ctrl == 2) {                // Controller 2a: observer orde penuh (prediction)
    for (int i = 0; i < 4; i++) s[i] = xh[i];
  } else {                               // Controller 2b: observer orde minimum
    if (!justEngaged) {                  // xb(k) = Fo xb(k-1) + Lr y(k) + Go y(k-1) + Ho u(k-1)
      float n0 = Fo[0][0]*xb[0] + Fo[0][1]*xb[1] + Lr[0][0]*x + Lr[0][1]*th
               + Go[0][0]*xprev + Go[0][1]*thprev + Ho[0][0]*FappHist[obsDelay];
      float n1 = Fo[1][0]*xb[0] + Fo[1][1]*xb[1] + Lr[1][0]*x + Lr[1][1]*th
               + Go[1][0]*xprev + Go[1][1]*thprev + Ho[1][0]*FappHist[obsDelay];
      xb[0] = n0;  xb[1] = n1;
    }
    s[0] = x;  s[1] = xb[0];  s[2] = th;  s[3] = xb[1];
  }

  // hukum kendali: F = -K xhat + Nbar r + kI xi
  //   desain LQR + precompensation (dokumen kelompok): kI = 0, Nbar = K[0]
  //   desain servo tipe-1 (integrator):                 Nbar = 0, kI != 0
  float F = -(K[0]*s[0] + K[1]*s[1] + K[2]*s[2] + K[3]*s[3]) + Nbar * r_ref + kI * xi;
  bool sat = applyForce(F);
  if (!sat) xi += Ts * (r_ref - x);      // anti-windup: tahan integrator saat saturasi

      pushFapp(Fapp);                        // simpan gaya sampel ini
  if (ctrl == 2) {                       // xh(k+1) = (Phi - Lf C) xh + Lf y + Gam u(k - obsDelay)
    float n[4];
    for (int i = 0; i < 4; i++) {
      n[i] = PhiLC[i][0]*xh[0] + PhiLC[i][1]*xh[1] + PhiLC[i][2]*xh[2] + PhiLC[i][3]*xh[3]
           + Lf[i][0]*x + Lf[i][1]*th + Gam[i][0]*FappHist[obsDelay];
    }
    for (int i = 0; i < 4; i++) xh[i] = n[i];
  }
  xprev = x;  thprev = th;  uprev = Fapp;  justEngaged = false;
  xd_hat = s[1];  thd_hat = s[3];
}



// ----- satu periode sampling -----
void tick() {
  float x, th;
  readSensors(x, th);
  unsigned long tms = millis() - t0ms;

  // kecepatan berfilter + energi pendulum (selalu, juga untuk log)
  xdF  += SW_VF * ((x - xpS) / Ts - xdF);
  thdF += SW_VF * (wrapPi(th - thpS) / Ts - thdF);
  xpS = x;  thpS = th;
  { float thdC = thdF + SW_VLAG * SW_W0SQ * sin(th);
    Esw = thdC * thdC / (2.0f * SW_W0SQ) + cos(th) - 1.0f; }

  // batas rel: untuk uji step/deadzone hanya dicek ke arah gerak, jadi cart boleh
  // mulai dari ujung kiri/kanan rel supaya jarak tempuhnya panjang
  bool hitLimit =
      (mode == M_STEP && ((x >  X_LIMIT && stepPwm > 0) || (x < -X_LIMIT && stepPwm < 0))) ||
      (mode == M_DZ   && ((x >  X_LIMIT && dzDir   > 0) || (x < -X_LIMIT && dzDir   < 0))) ||
      ((mode == M_CL_RUN || mode == M_SWING) && fabs(x) > X_LIMIT);
  if (hitLimit) stopAll("#LIMIT (cart di batas rel)");

  switch (mode) {
    case M_STEP: {
      unsigned long el = millis() - stepT0;
      if (el < 200)                       setMotor(0);
      else if (el < 200 + stepDur)        setMotor(stepPwm);
      else if (el < 200 + stepDur + 1500) setMotor(0);
      else stopAll("#STEP_DONE");
      Fapp = pwmOut * (pwmOut >= 0 ? ALPHA_POS : ALPHA_NEG);
      break;
    }
    case M_DZ:
      if (fabs(x - dzX0) > 0.003f) {
        Serial.print(F("#DEADZONE,")); Serial.println(abs(pwmOut));
        stopAll("#DZ_DONE");
      } else if (millis() - dzLast >= 50) {
        dzLast = millis();
        dzPwm += dzDir;
        if (abs(dzPwm) > PWM_MAX) stopAll("#DZ_FAIL (tidak bergerak)");
        else setMotor(dzPwm);
      }
      break;
    case M_CL_WAIT:
    case M_CL_RUN:
      controlStep(x, th);
      break;
    case M_SWING:
      swingStep(x, th);
      break;
    default:
      setMotor(0); Fapp = 0;
      break;
  }

  if (!csvOn) {                   // mode status: 2x per detik, satuan cm & derajat
    if (millis() - tStat >= 500) {
      tStat = millis();
      Serial.print(F("#x="));      Serial.print(x * 100.0f, 2);
      Serial.print(F(" cm  th=")); Serial.print(th * 180.0f / PI, 1);
      Serial.print(F(" deg  mode=")); Serial.print(mode);
      Serial.print(F("  pwm="));   Serial.print(pwmOut);
      Serial.print(F("  E="));     Serial.println(Esw, 2);
    }
    return;
  }
  // log CSV
  Serial.print(tms);              Serial.print(',');
  Serial.print(x, 4);             Serial.print(',');
  Serial.print(th, 4);            Serial.print(',');
  Serial.print(pwmOut);           Serial.print(',');
  Serial.print(Fapp, 3);          Serial.print(',');
  Serial.print(mode);             Serial.print(',');
  Serial.print(xd_hat, 3);        Serial.print(',');
  Serial.print(thd_hat, 3);       Serial.print(',');
  Serial.print(r_ref, 3);         Serial.print(',');
  Serial.println(Esw, 3);
}

// ----- perintah serial -----
void handleCmd(char *b) {
  char c = b[0];
  if (c == 'x') {
    stopAll("#STOP");
  } else if (c == 's') {
    char *e;
    long pw = strtol(b + 1, &e, 10);
    long d  = strtol(e, NULL, 10);
    stepPwm = constrain((int)pw, -PWM_MAX, PWM_MAX);
    stepDur = (d > 0) ? (unsigned long)d : 600UL;
    stepT0 = millis();  mode = M_STEP;
    Serial.print(F("#STEP,")); Serial.print(stepPwm); Serial.print(','); Serial.println(stepDur);
  } else if (c == 'd') {
    dzDir = (atoi(b + 1) < 0) ? -1 : 1;
    float x, th;  readSensors(x, th);
    dzX0 = x;  dzPwm = 0;  dzLast = millis();  mode = M_DZ;
    Serial.println(F("#DZ_START"));
  } else if (c == 'w' && b[1] == 's') {           // ws [U lead PZ XW E0 KE W0SQ]
    float *par[7] = {&SW_U, &SW_LEAD, &SW_PZ, &SW_XW, &SW_E0, &SW_KE, &SW_W0SQ};
    char *q = b + 2, *e;
    for (int i = 0; i < 7; i++) {
      float v = strtod(q, &e);
      if (e == q) break;
      *par[i] = v;  q = e;
    }
    SW_U = constrain(SW_U, 0.0f, 1.0f);  SW_XW = constrain(SW_XW, 0.02f, X_LIMIT - 0.02f);
    Serial.print(F("#SW,U=")); Serial.print(SW_U, 2);
    Serial.print(F(",lead=")); Serial.print(SW_LEAD, 3);
    Serial.print(F(",PZ=")); Serial.print(SW_PZ, 0);
    Serial.print(F(",XW=")); Serial.print(SW_XW, 3);
    Serial.print(F(",E0=")); Serial.print(SW_E0, 3);
    Serial.print(F(",KE=")); Serial.print(SW_KE, 1);
    Serial.print(F(",W0SQ=")); Serial.println(SW_W0SQ, 2);
  } else if (c == 'w' && b[1] == 'c') {           // wc [deg w F]
    float *par[3] = {&SW_CATCH, &SW_CW, &SW_CU};
    char *q = b + 2, *e;
    for (int i = 0; i < 3; i++) {
      float v = strtod(q, &e);
      if (e == q) break;
      *par[i] = v;  q = e;
    }
    Serial.print(F("#CATCH,deg=")); Serial.print(SW_CATCH, 1);
    Serial.print(F(",w=")); Serial.print(SW_CW, 2);
    Serial.print(F(",F=")); Serial.println(SW_CU, 2);
  } else if (c == 'w') {                          // w1 / w2 / w3
    int k = atoi(b + 1);
    ctrl = (k >= 1 && k <= 3) ? k : 1;
    float x, th;  readSensors(x, th);
    if (fabs(x) > SW_XW) {
      Serial.println(F("#SWING_DITOLAK (geser cart ke tengah dulu)"));
    } else {
      r_ref = 0;  autoSwing = true;  swTries = 0;  swT0 = millis();  mode = M_SWING;
      Serial.print(F("#SWING,ctrl=")); Serial.println(ctrl);
    }
  } else if (c == 'o' && b[1] == 'd') {          // od N : tunda input observer N sampel
    obsDelay = constrain(atoi(b + 2), 0, OBS_DELAY_MAX);
    Serial.print(F("#OBS_DELAY,")); Serial.println(obsDelay);
  } else if (c == 'c') {
    int k = atoi(b + 1);
    ctrl = (k >= 1 && k <= 3) ? k : 3;
    autoSwing = false;
    mode = M_CL_WAIT;
    Serial.print(F("#CL_WAIT,ctrl=")); Serial.println(ctrl);
  } else if (c == 'z') {
    if (mode == M_IDLE) {
      ENC_LOCK();  cntX = 0;  cntTh = 0;  ENC_UNLOCK();
      float x, th;  readSensors(x, th);  xpS = x;  thpS = th;  xdF = 0;  thdF = 0;
      Serial.println(F("#ZERO"));
    } else {
      Serial.println(F("#ZERO_DITOLAK (ketik x dulu)"));
    }
  } else if (c == 'm') {
    csvOn = !csvOn;
    if (csvOn) Serial.println(F("t_ms,x_m,th_rad,u_pwm,F_N,mode,xd_hat,thd_hat,r_m,E"));
    else       Serial.println(F("#STATUS (ketik m lagi untuk kembali ke CSV)"));
  } else if (c == 'r') {
    r_ref = constrain((float)atof(b + 1), -0.05f, 0.05f);
    Serial.print(F("#REF,")); Serial.println(r_ref, 3);
  }
}

void pollSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (blen) { buf[blen] = 0; handleCmd(buf); blen = 0; }
    } else if (blen < sizeof(buf) - 1) {
      buf[blen++] = c;
    }
  }
}

void setup() {
  // GPIO 34-39 (ESP32) tidak punya pull-up internal -> INPUT biasa
  const uint8_t encPins[4] = {ENC_TH_A, ENC_TH_B, ENC_X_A, ENC_X_B};
  for (int i = 0; i < 4; i++) pinMode(encPins[i], (encPins[i] >= 34 && encPins[i] <= 39) ? INPUT : INPUT_PULLUP);
  pinMode(PIN_PWM, OUTPUT);  pinMode(PIN_IN1, OUTPUT);  pinMode(PIN_IN2, OUTPUT);
  pwmBegin();
  setMotor(0);
  stTh = (digitalRead(ENC_TH_A) << 1) | digitalRead(ENC_TH_B);
  stX  = (digitalRead(ENC_X_A)  << 1) | digitalRead(ENC_X_B);
  attachInterrupt(digitalPinToInterrupt(ENC_TH_A), isrTh, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_TH_B), isrTh, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_X_A),  isrX,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_X_B),  isrX,  CHANGE);
  Serial.begin(115200);
  Serial.println(F("#READY"));
  Serial.println(F("t_ms,x_m,th_rad,u_pwm,F_N,mode,xd_hat,thd_hat,r_m,E"));
  { float x, th;  readSensors(x, th);  xpS = x;  thpS = th; }
  t0ms = millis();
  tNext = micros();
}

void loop() {
  pollSerial();
  if ((long)(micros() - tNext) >= 0) {
    tNext += TS_US;
    tick();
  }
}
