[README (2).md](https://github.com/user-attachments/files/36477804/README.2.md)
# stm8-ammeter-acs712

Amperemeter DC berbasis **STM8S103F3P6** (Sduino) dengan sensor **ACS712**, LCD 16x2 parallel 4-bit, dan **satu tombol** untuk ganti range.

## Fitur

- Pengukuran arus DC dengan ACS712 (varian 5A / 20A / 30A)
- 5 range (1 / 5 / 10 / 20 / 30 A), ganti dengan satu tombol secara berputar
- Kalibrasi offset nol dan noise floor otomatis saat power-on
- Filter low-pass fixed-point, semua hitungan integer (satuan uA), tanpa float
- Progress bar pada baris kedua LCD

## Status

Kode **belum dikompilasi dan belum diuji di hardware**. Hal yang perlu dicek saat pertama dipakai:

1. Nomor pin `PIN_*` di bagian atas file terhadap pinmap board STM8S103F3P6 yang dipakai.
2. Nama fungsi LCD (`LiquidCrystal_print(lcd, ...)` dan sejenisnya) terhadap versi library LiquidCrystal untuk Sduino yang terpasang.

## Wiring

| Fungsi | Pin Sduino | Pin STM8 |
|---|---|---|
| LCD RS | 7 | PD4 |
| LCD EN | 6 | PD3 |
| LCD D4 | 3 | PC7 |
| LCD D5 | 2 | PC6 |
| LCD D6 | 9 | PB5 |
| LCD D7 | 8 | PB4 |
| Sensor ACS712 OUT (lewat divider) | A3 | PA3 |
| Tombol range (ke GND, INPUT_PULLUP) | 5 | PD2 |

LCD: RW ke GND, VSS ke GND, VDD ke 3.3V, V0 ke potensiometer 10K, A ke 3.3V lewat resistor, K ke GND.

ACS712: VCC ke 5V, GND ke GND, IP+ / IP- dipasang **seri** dengan jalur arus yang diukur.

## Voltage divider wajib

ADC STM8S103 hanya tahan 3.3V, sedangkan OUT ACS712 bisa sampai 5V.

```
ACS712 OUT ---[10K]---+--- PA3 (ADC)
                      |
                    [22K]
                      |
                     GND
```

Faktor pembagi sudah masuk ke konstanta `UV_PER_LSB` (4692 uV per LSB). Ubah konstanta itu kalau VREF atau nilai resistor berbeda.

## Ganti varian ACS712

Ubah `SENSITIVITY_UVA` di kode:

| Varian | SENSITIVITY_UVA |
|---|---|
| ACS712-5A | 185000L |
| ACS712-20A | 100000L |
| ACS712-30A | 66000L |

Sesuaikan juga `RANGES_MA[]` supaya range tertinggi tidak melebihi kapasitas sensor, misalnya untuk 5A: `{500L, 1000L, 2000L, 3000L, 5000L}`.

## Kalibrasi

Saat power-on, program mengukur offset nol dan noise floor. **Lepas beban dari IP+/IP-** sampai layar selesai menampilkan `Z=... N=...mA`, baru sambungkan beban.

## Pemakaian

Tekan tombol untuk pindah ke range berikutnya: 1A, 5A, 10A, 20A, 30A, lalu kembali ke 1A.
