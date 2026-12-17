/*
 * =====================================================
 *   DC AMMETER - STM8S103F3P6 + ACS712 + LCD 16x2
 *   Toolchain : Sduino (SDCC)
 *   Versi     : 1.0
 * =====================================================
 *
 * Catatan desain (Sduino/SDCC, flash dan RAM STM8S103 kecil):
 *   - Semua hitungan integer / fixed-point (satuan uA), tanpa float
 *   - Gaya C murni, tanpa C++
 *
 * Hardware:
 *   - MCU     : STM8S103F3P6
 *   - Sensor  : ACS712-30A (ubah SENSITIVITY untuk varian lain)
 *   - Display : LCD 16x2 parallel 4-bit
 *   - Tombol  : 1 buah, cycling range
 *
 * Wiring LCD 4-bit:
 *   LCD RS   -> PD4  (pin 7 Sduino = D7)
 *   LCD EN   -> PD3  (pin 6 Sduino = D6)
 *   LCD D4   -> PC7  (pin 3 Sduino = D3)
 *   LCD D5   -> PC6  (pin 2 Sduino = D2)
 *   LCD D6   -> PB5  (pin 9 Sduino = D9... lihat pinmap)
 *   LCD D7   -> PB4  (pin 8 Sduino = D8)
 *   LCD RW   -> GND
 *   LCD VSS  -> GND
 *   LCD VDD  -> 3.3V (STM8S103 adalah 3.3V - JANGAN pakai 5V langsung)
 *   LCD V0   -> Potensiometer 10K
 *   LCD A    -> 3.3V via 100 ohm
 *   LCD K    -> GND
 *
 * Wiring ACS712:
 *   ACS712 VCC -> 5V  (sensor butuh 5V, OUT ke ADC via voltage divider!)
 *   ACS712 GND -> GND
 *   ACS712 OUT -> Voltage divider -> PA3 (ADC, pin A3 Sduino)
 *
 *   PENTING: STM8S103 ADC hanya tahan 3.3V max!
 *   ACS712 OUT = 0-5V, WAJIB pakai voltage divider:
 *   OUT ---[10K]--- ADC_PIN ---[22K]--- GND
 *   Tegangan di ADC = OUT * 22/(10+22) = OUT * 0.6875
 *   Faktor koreksi sudah diperhitungkan di UV_PER_LSB
 *
 * Wiring Tombol:
 *   Tombol -> PD2 (D5 Sduino), kaki lain ke GND (INPUT_PULLUP)
 *
 * Library yang dibutuhkan:
 *   - LiquidCrystal untuk Sduino. Pemanggilan LCD di file ini memakai gaya
 *     C-API (LiquidCrystal_print(lcd, ...)); cocokkan nama fungsinya dengan
 *     versi library Sduino yang terpasang.
 *
 * STATUS: belum dikompilasi dan belum diuji di hardware.
 * Nomor pin PIN_* di bawah adalah nomor pin Sduino dan HARUS dicek terhadap
 * pinmap board STM8S103F3P6 Anda sebelum dipakai.
 * =====================================================
 */

#include <Arduino.h>
#include <LiquidCrystal.h>

/* ── Pinout (Sduino digital pin numbers) ─────────────── */
#define PIN_LCD_RS   7      /* PD4 */
#define PIN_LCD_EN   6      /* PD3 */
#define PIN_LCD_D4   3      /* PC7 */
#define PIN_LCD_D5   2      /* PC6 */
#define PIN_LCD_D6   9      /* PB5 */
#define PIN_LCD_D7   8      /* PB4 */
#define PIN_SENSOR   A3     /* PA3 - sambung via voltage divider! */
#define PIN_BTN      5      /* PD2 - INPUT_PULLUP */

/* ── Kalibrasi ACS712 ────────────────────────────────── */
/*
 * SENSITIVITY dalam mV/A x 1000 (fixed-point, hindari float)
 *   ACS712-5A  : 185000  (185 mV/A)
 *   ACS712-20A : 100000  (100 mV/A)
 *   ACS712-30A :  66000  ( 66 mV/A)
 */
#define SENSITIVITY_UVA   66000L   /* uV/A -> 66mV/A = 66000 uV/A */

/*
 * Konversi 1 LSB ADC -> tegangan OUT asli ACS712 (sebelum voltage divider)
 *   VREF ADC = 3.3V (bukan 5V!), 10-bit : 1 LSB = 3300000 uV / 1023 = 3226 uV
 *   Divider 10K + 22K                   : OUT asli = tegangan ADC x 32/22
 *   UV_PER_LSB = 3300000 / 1023 x 32 / 22 = 4692 uV per LSB
 * Ubah nilai ini jika VREF atau resistor divider Anda berbeda.
 */
#define UV_PER_LSB    4692L
#define ADC_MAX       1023

/* ADC_ZERO: diukur otomatis saat kalibrasi */
static int  adc_zero     = 512;
static long noise_floor  = 0;    /* dalam mA x 1000 = uA */

/* ── Range Pengukuran (dalam mA) ─────────────────────── */
/* Sesuaikan dengan varian ACS712 yang dipakai             */
static const long RANGES_MA[] = {1000L, 5000L, 10000L, 20000L, 30000L};
#define NUM_RANGES  5
static int current_range = 2;   /* default: 10A */

/* ── Sampling & Filter ───────────────────────────────── */
#define SAMPLES      150
/*
 * ALPHA fixed-point: 0.20 -> ALPHA_FP=20, dibagi 100
 * filtered = (ALPHA_FP * raw + (100-ALPHA_FP) * prev) / 100
 */
#define ALPHA_FP     20
static long filtered_uA = 0;   /* arus terfilter dalam uA */

/* ── Debounce & Throttle ─────────────────────────────── */
#define DEBOUNCE_MS  220
#define DISPLAY_MS   200
static unsigned long last_debounce = 0;
static unsigned long last_display  = 0;

/* ── Karakter Custom LCD ─────────────────────────────── */
static uint8_t char_block[8] = {
  0b11111, 0b11111, 0b11111, 0b11111,
  0b11111, 0b11111, 0b11111, 0b11111
};
static uint8_t char_amp[8] = {
  0b01110, 0b10001, 0b10001, 0b11111,
  0b10001, 0b10001, 0b00000, 0b11111
};
static uint8_t char_arrow[8] = {
  0b00000, 0b00100, 0b00110, 0b11111,
  0b11111, 0b00110, 0b00100, 0b00000
};

/* ── LCD handle (Sduino C-API) ───────────────────────── */
LiquidCrystal_t *lcd;

/* ── Prototypes ──────────────────────────────────────── */
static void     calibrate_zero(void);
static long     read_current_uA(void);
static void     update_display(long current_uA);
static void     show_range_change(void);
static void     handle_button(void);
static void     lcd_print_current(long current_uA);
static void     lcd_print_long(long val);

/* helper: abs untuk long */
static long labs2(long x) { return x < 0 ? -x : x; }

/* ═══════════════════════════════════════════════════════
 *  SETUP
 * ═══════════════════════════════════════════════════════ */
void setup(void) {
  pinMode(PIN_BTN, INPUT_PULLUP);

  /* Init LCD C-API Sduino */
  lcd = LiquidCrystal(PIN_LCD_RS, PIN_LCD_EN,
                      PIN_LCD_D4, PIN_LCD_D5,
                      PIN_LCD_D6, PIN_LCD_D7);
  LiquidCrystal_begin(lcd, 16, 2);
  LiquidCrystal_createChar(lcd, 0, char_block);
  LiquidCrystal_createChar(lcd, 1, char_amp);
  LiquidCrystal_createChar(lcd, 2, char_arrow);

  /* Kalibrasi offset */
  calibrate_zero();

  /* Splash */
  LiquidCrystal_clear(lcd);
  LiquidCrystal_setCursor(lcd, 2, 0);
  LiquidCrystal_print(lcd, "DC AMMETER");
  LiquidCrystal_setCursor(lcd, 1, 1);
  LiquidCrystal_print(lcd, "ACS712-STM8");
  delay(1500);
  LiquidCrystal_clear(lcd);

  show_range_change();
  delay(800);
}

/* ═══════════════════════════════════════════════════════
 *  LOOP
 * ═══════════════════════════════════════════════════════ */
void loop(void) {
  long raw_uA = read_current_uA();

  /* Low-pass filter fixed-point: alpha=0.20 */
  filtered_uA = ((long)ALPHA_FP * raw_uA
                + (long)(100 - ALPHA_FP) * filtered_uA) / 100L;

  /* Kliping: tidak negatif, tidak melebihi range */
  long displayed_uA = filtered_uA;
  if (displayed_uA < 0)                        displayed_uA = 0;
  if (displayed_uA > RANGES_MA[current_range] * 1000L)
    displayed_uA = RANGES_MA[current_range] * 1000L;

  if (millis() - last_display >= DISPLAY_MS) {
    update_display(displayed_uA);
    last_display = millis();
  }

  handle_button();
}

/* ═══════════════════════════════════════════════════════
 *  KALIBRASI ZERO + NOISE FLOOR
 *  Jalankan TANPA arus (beban lepas dari IP+/IP-)
 * ═══════════════════════════════════════════════════════ */
static void calibrate_zero(void) {
  LiquidCrystal_clear(lcd);
  LiquidCrystal_setCursor(lcd, 0, 0);
  LiquidCrystal_print(lcd, "Kalibrasi...");
  LiquidCrystal_setCursor(lcd, 0, 1);
  LiquidCrystal_print(lcd, "Lepas beban!");
  delay(1200);

  /* Rata-rata 500 sampel untuk ADC_ZERO */
  long sum = 0;
  int  i;
  for (i = 0; i < 500; i++) {
    sum += analogRead(PIN_SENSOR);
    delayMicroseconds(200);
  }
  adc_zero = (int)(sum / 500L);

  /* Ukur noise floor dari sampel kedua */
  long sum2 = 0;
  for (i = 0; i < 500; i++) {
    sum2 += analogRead(PIN_SENSOR);
    delayMicroseconds(200);
  }
  long avg2   = sum2 / 500L;
  long diff   = labs2(avg2 - (long)adc_zero);

  /* diff (LSB) -> uV di OUT ACS712 -> mA */
  long uv_out = diff * UV_PER_LSB;
  long ma     = uv_out / (SENSITIVITY_UVA / 1000L);   /* uV / (mV/A) = mA */

  /* Simpan noise floor + margin 20mA */
  noise_floor = (ma + 20L) * 1000L;  /* dalam uA */

  /* Tampilkan hasil */
  LiquidCrystal_setCursor(lcd, 0, 1);
  LiquidCrystal_print(lcd, "Z=");
  lcd_print_long(adc_zero);
  LiquidCrystal_print(lcd, " N=");
  lcd_print_long(ma);
  LiquidCrystal_print(lcd, "mA");
  delay(1200);
}

/* ═══════════════════════════════════════════════════════
 *  BACA ARUS dalam uA (fixed-point)
 * ═══════════════════════════════════════════════════════ */
static long read_current_uA(void) {
  long sum = 0;
  int  i;
  for (i = 0; i < SAMPLES; i++) {
    sum += analogRead(PIN_SENSOR);
    delayMicroseconds(100);
  }

  long avg_adc = sum / SAMPLES;
  long diff    = avg_adc - (long)adc_zero;

  /* diff (LSB) -> uV di OUT ACS712 -> mA -> uA
   * (uV / (mV/A) = mA, lalu x1000 = uA; aman dari overflow 32-bit)
   */
  long uv_out  = diff * UV_PER_LSB;
  long uA      = (uv_out / (SENSITIVITY_UVA / 1000L)) * 1000L;

  /* Ambil nilai absolut (toleransi polaritas IP+/IP-) */
  if (uA < 0) uA = -uA;

  /* Kompensasi noise floor */
  uA = uA - noise_floor;
  if (uA < 0) uA = 0;

  /* Threshold sisa: 50mA = 50000 uA */
  if (uA < 50000L) uA = 0;

  return uA;
}

/* ═══════════════════════════════════════════════════════
 *  UPDATE DISPLAY LCD
 * ═══════════════════════════════════════════════════════ */
static void update_display(long current_uA) {
  /* Baris 0: nilai arus */
  LiquidCrystal_setCursor(lcd, 0, 0);
  LiquidCrystal_print(lcd, "I=");
  lcd_print_current(current_uA);
  LiquidCrystal_write(lcd, 1);   /* simbol A */
  LiquidCrystal_print(lcd, "     ");

  /* Baris 1: range + progress bar */
  LiquidCrystal_setCursor(lcd, 0, 1);
  LiquidCrystal_write(lcd, 2);   /* anak panah */

  long range_mA = RANGES_MA[current_range];
  long range_A  = range_mA / 1000L;
  if (range_A < 10) LiquidCrystal_print(lcd, " ");
  lcd_print_long(range_A);
  LiquidCrystal_print(lcd, "A ");

  /* Progress bar 10 karakter */
  long current_mA = current_uA / 1000L;
  int  fill = (int)(current_mA * 10L / range_mA);
  if (fill > 10) fill = 10;
  int b;
  for (b = 0; b < 10; b++) {
    if (b < fill) LiquidCrystal_write(lcd, 0);
    else          LiquidCrystal_print(lcd, ".");
  }
}

/* ═══════════════════════════════════════════════════════
 *  TAMPILAN KONFIRMASI GANTI RANGE
 * ═══════════════════════════════════════════════════════ */
static void show_range_change(void) {
  int i;
  LiquidCrystal_clear(lcd);

  /* Baris 0: range 0-2 */
  LiquidCrystal_setCursor(lcd, 0, 0);
  for (i = 0; i < 3; i++) {
    if (i == current_range) LiquidCrystal_write(lcd, 2);
    else                    LiquidCrystal_print(lcd, " ");
    lcd_print_long(RANGES_MA[i] / 1000L);
    LiquidCrystal_print(lcd, "A");
    if (i < 2) LiquidCrystal_print(lcd, " ");
  }

  /* Baris 1: range 3-4 + label */
  LiquidCrystal_setCursor(lcd, 0, 1);
  for (i = 3; i < NUM_RANGES; i++) {
    if (i == current_range) LiquidCrystal_write(lcd, 2);
    else                    LiquidCrystal_print(lcd, " ");
    lcd_print_long(RANGES_MA[i] / 1000L);
    LiquidCrystal_print(lcd, "A");
    if (i < NUM_RANGES - 1) LiquidCrystal_print(lcd, " ");
  }
  LiquidCrystal_setCursor(lcd, 9, 1);
  LiquidCrystal_print(lcd, " RANGE!");

  delay(900);
  LiquidCrystal_clear(lcd);
}

/* ═══════════════════════════════════════════════════════
 *  HANDLE TOMBOL: cycling range
 * ═══════════════════════════════════════════════════════ */
static void handle_button(void) {
  if (digitalRead(PIN_BTN) == LOW) {
    unsigned long now = millis();
    if (now - last_debounce > DEBOUNCE_MS) {
      last_debounce = now;
      current_range = (current_range + 1) % NUM_RANGES;
      filtered_uA   = 0;
      show_range_change();
    }
  }
}

/* ═══════════════════════════════════════════════════════
 *  HELPER: cetak arus dalam format A.mmm atau mA
 *  current_uA: nilai dalam mikro-Ampere
 * ═══════════════════════════════════════════════════════ */
static void lcd_print_current(long current_uA) {
  long mA  = current_uA / 1000L;
  long A   = mA / 1000L;
  long dec = mA % 1000L;   /* desimal setelah koma (3 digit) */

  if (A < 10) LiquidCrystal_print(lcd, " ");

  /* Cetak bagian integer */
  lcd_print_long(A);
  LiquidCrystal_print(lcd, ".");

  /* Cetak 3 digit desimal dengan leading zero */
  if (dec < 100) LiquidCrystal_print(lcd, "0");
  if (dec < 10)  LiquidCrystal_print(lcd, "0");
  lcd_print_long(dec);
}

/* ═══════════════════════════════════════════════════════
 *  HELPER: cetak bilangan long ke LCD (SDCC tidak punya itoa float)
 * ═══════════════════════════════════════════════════════ */
static void lcd_print_long(long val) {
  char buf[12];
  int  idx = 0;
  int  i;
  if (val == 0) {
    LiquidCrystal_print(lcd, "0");
    return;
  }
  if (val < 0) {
    LiquidCrystal_print(lcd, "-");
    val = -val;
  }
  while (val > 0 && idx < 11) {
    buf[idx++] = '0' + (char)(val % 10);
    val /= 10;
  }
  /* Balik string */
  for (i = 0; i < idx / 2; i++) {
    char tmp     = buf[i];
    buf[i]       = buf[idx - 1 - i];
    buf[idx-1-i] = tmp;
  }
  buf[idx] = '\0';
  LiquidCrystal_print(lcd, buf);
}
