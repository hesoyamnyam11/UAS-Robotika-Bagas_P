#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>
#include <webots/gps.h>
#include <stdio.h>
#include <stdbool.h>
#include <math.h>

// ============================================================================
// 1. PILIH MODE PERCOBAAN TUNING PID (Ubah 1, 2, atau 3 untuk demo tabel UAS)
//    1 = Percobaan 1: P saja  (KI = 0, KD = 0)
//    2 = Percobaan 2: P + D   (KI = 0)
//    3 = Percobaan 3: P + I + D Lengkap (Luwes & Center, BASE_SPEED 3.20)
// ============================================================================
#define MODE_TUNING         3

#if MODE_TUNING == 1
  #define NAMA_MODE         "Percobaan 1 (P saja)"
  #define KP                1.65
  #define KI                0.00
  #define KD                0.000
  #define SMOOTH_MOTOR      0.24
  #define MAX_DELTA_V       0.55
#elif MODE_TUNING == 2
  #define NAMA_MODE         "Percobaan 2 (P + D)"
  #define KP                1.50
  #define KI                0.00
  #define KD                0.025
  #define SMOOTH_MOTOR      0.28
  #define MAX_DELTA_V       0.50
#else
  #define NAMA_MODE         "Percobaan 3 (P + I + D Lengkap)"
  #define KP                1.40     // Halus di BASE 3.20, langsung menggigit di 4 mm
  #define KI                0.55     // Menjaga lengkungan center tanpa membanting saat keluar
  #define KD                0.025    // Meredam ayunan saat kembali ke tengah garis
  #define SMOOTH_MOTOR      0.30     // Transisi roda mengalir luwes
  #define MAX_DELTA_V       0.45
#endif

// ============================================================================
// 2. KONFIGURASI 5 SENSOR AKTIF (X = 0.000, Y = +/-0.014 / +/-0.008 / 0.000)
// ============================================================================
#define JUMLAH_SENSOR       5
#define IDX_TENGAH          (JUMLAH_SENSOR / 2)
#define MIN_SENSOR_SIMPANG  4        // Garis biasa = 3 aktif; perempatan/T-bar = 4-5 aktif

// ============================================================================
// 3. KALIBRASI SENSOR, KECEPATAN MOTOR, & PARAMETER FILTER
// ============================================================================
#define TIME_STEP           32       // Periode simulasi (ms)
#define DT                  0.032    // Periode sampling eksplisit (detik)
#define RAW_WHITE           825.0    // Pantulan lantai putih bersih -> bobot 0.00
#define RAW_BLACK           475.0    // Pantulan garis hitam pekat   -> bobot 1.00
#define THRESHOLD           660.0    // Ambang batas deteksi garis (<= 660 HITAM, > 660 PUTIH)

#define BASE_SPEED          3.20     // Kecepatan maju ideal agar tikungan luwes & center
#define RECOVERY_AREA_SPEED 2.80     // Kecepatan di dalam cabang Recovery
#define MAX_SPEED           6.28     // Batas maksimum roda E-puck (rad/s)
#define TURN_SPEED          2.10     // Kecepatan putar sigap di simpang (90 & 180 derajat)
#define REV_SPEED           2.00     // Kecepatan mundur menuju titik aman (Skenario F)
#define SEARCH_SPEED        1.60     // Kecepatan cari garis saat recovery darurat

#define I_LIMIT             0.35     // Maks i_term = +/-0.19 (bebas kebablasan saat keluar)
#define I_DECAY             0.96     // Peluruhan integral lembut selama tikungan
#define D_LIMIT             0.15     // Batas suku D agar tidak menendang balik
#define U_LIMIT             3.50     // Mengizinkan belok rapat hingga R ~ 2.2 cm
#define ALPHA_ATTACK        0.25     // Sigap saat mulai masuk tikungan
#define ALPHA_RELEASE       0.45     // Cepat kembali center saat keluar belokan
#define ALPHA_D             0.75     // Filter derivatif halus

// Durasi manuver (dalam langkah 32 ms)
#define CROSS_STEPS         11       // Melintas lurus perempatan '+' tanpa melambat
#define MIN_TURN_90         19       // Minimal ~58 derajat sebelum mengunci sensor tengah
#define MIN_UTURN_180       44       // Minimal ~135 derajat sebelum mengunci sensor tengah
#define COOLDOWN_SIMPANG    25       // Jeda ~0.80 detik agar 1 simpang tidak dihitung ganda
#define LOST_CONFIRM        4        // Konfirmasi 4 siklus semua putih = keluar jalur
#define PRINT_EVERY         6        // Cetak Console ~5 baris/detik

// ============================================================================
// 4. KOORDINAT GPS ZONA NAVIGASI (Sinkron dengan UAS_p3.png, 3.0 x 2.0 m)
// ============================================================================
#define REC_CABANG_X        0.61     // Titik cabang T masuk/keluar area Recovery
#define REC_CABANG_Y       -0.38
#define REC_BAR_X           1.12     // Titik palang T-Bar ujung area Recovery
#define REC_BAR_Y          -0.24
#define REC_BAR_STOP_X      1.095    // Batas X pengaman (sensor X = 0.000)
#define REC_AMAN_X          0.92     // Target X titik aman saat mundur
#define FINISH_X           -1.24     // Titik palang FINISH di sisi kiri bawah
#define FINISH_Y           -0.545

// Pembatas laju akselerasi roda (Slew-Rate Limiter)
static double limit_rate(double current, double target, double max_delta) {
  double delta = target - current;
  if (delta > max_delta)  delta = max_delta;
  if (delta < -max_delta) delta = -max_delta;
  return current + delta;
}

// Pengereman bertahap (khusus sebelum mundur di T-Bar dan saat berhenti di Finish)
static void rem_halus(WbDeviceTag left_motor, WbDeviceTag right_motor,
                      double *prev_l, double *prev_r) {
  while ((fabs(*prev_l) > 0.05 || fabs(*prev_r) > 0.05) &&
         wb_robot_step(TIME_STEP) != -1) {
    *prev_l = limit_rate(*prev_l, 0.0, 0.65);
    *prev_r = limit_rate(*prev_r, 0.0, 0.65);
    wb_motor_set_velocity(left_motor,  *prev_l);
    wb_motor_set_velocity(right_motor, *prev_r);
  }
  *prev_l = 0.0;
  *prev_r = 0.0;
  wb_motor_set_velocity(left_motor,  0.0);
  wb_motor_set_velocity(right_motor, 0.0);
}

// Hitung jarak Euclidean dari posisi GPS ke koordinat target
static double jarak_gps(const double *pos, double tx, double ty) {
  double dx = pos[0] - tx;
  double dy = pos[1] - ty;
  return sqrt((dx * dx) + (dy * dy));
}

// Baca ke-5 sensor garis aktif (menyimpan nilai desimal raw & bobot analog)
static int baca_sensor(WbDeviceTag sensors[], double raw_val[], double weight[], bool on_line[]) {
  int aktif = 0;
  for (int i = 0; i < JUMLAH_SENSOR; i++) {
    double raw = wb_distance_sensor_get_value(sensors[i]);
    raw_val[i] = raw;
    on_line[i] = (raw <= THRESHOLD);
    if (on_line[i]) aktif++;

    double w = (RAW_WHITE - raw) / (RAW_WHITE - RAW_BLACK);
    if (w < 0.0) w = 0.0;
    if (w > 1.0) w = 1.0;
    weight[i] = w;
  }
  return aktif;
}

// Manuver putar sigap tanpa jeda berhenti total di akhir agar langsung mengalir ke PID
static void eksekusi_putar(WbDeviceTag left_motor, WbDeviceTag right_motor,
                           WbDeviceTag sensors[], int arah, int min_steps) {
  int step_putar = 0;
  bool terkunci = false;
  double v_ki = (arah < 0) ? -TURN_SPEED :  TURN_SPEED;
  double v_ka = (arah < 0) ?  TURN_SPEED : -TURN_SPEED;

  while (!terkunci && wb_robot_step(TIME_STEP) != -1) {
    wb_motor_set_velocity(left_motor, v_ki);
    wb_motor_set_velocity(right_motor, v_ka);
    step_putar++;

    if (step_putar >= min_steps &&
        wb_distance_sensor_get_value(sensors[IDX_TENGAH]) <= THRESHOLD) {
      terkunci = true;
    }
  }
}

// Penjajaran singkat setelah putar kanan (memantau sensor kanan luar agar tidak over-rotate)
static void penjajaran_halus_kanan(WbDeviceTag left_motor, WbDeviceTag right_motor,
                                   WbDeviceTag sensors[]) {
  int step_lurus = 0;
  while (step_lurus < 8 &&
         wb_distance_sensor_get_value(sensors[IDX_TENGAH + 2]) <= THRESHOLD &&
         wb_robot_step(TIME_STEP) != -1) {
    wb_motor_set_velocity(left_motor,   0.95);
    wb_motor_set_velocity(right_motor, -0.95);
    step_lurus++;
  }
}

int main(int argc, char **argv) {
  wb_robot_init();

  // 1. Inisialisasi Motor Roda
  WbDeviceTag left_motor  = wb_robot_get_device("left wheel motor");
  WbDeviceTag right_motor = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);

  // 2. Inisialisasi 5 Sensor Garis (X = 0.000, Y = +/-0.014 / +/-0.008 / 0.000)
  const char *nama_sensor[JUMLAH_SENSOR] = {
    "sen_ki2",      // Sensor kiri luar   (X = 0.000, Y = +0.014)
    "sen_ki",       // Sensor kiri dalam  (X = 0.000, Y = +0.008)
    "sen_tg",       // Sensor tengah      (X = 0.000, Y =  0.000)
    "sen_ka",       // Sensor kanan dalam (X = 0.000, Y = -0.008)
    "sen_ka2"       // Sensor kanan luar  (X = 0.000, Y = -0.014)
  };

  // Bobot proporsional untuk jarak +/-8 mm & +/-14 mm
  const double bobot_posisi[JUMLAH_SENSOR] = {-2.20, -1.00, 0.00, 1.00, 2.20};

  WbDeviceTag sensors[JUMLAH_SENSOR];
  for (int i = 0; i < JUMLAH_SENSOR; i++) {
    sensors[i] = wb_robot_get_device(nama_sensor[i]);
    wb_distance_sensor_enable(sensors[i], TIME_STEP);
  }

  // 3. Inisialisasi GPS
  WbDeviceTag gps = wb_robot_get_device("gps");
  if (gps == 0) {
    printf("PERINGATAN: Node GPS 'gps' belum dipasang di E-puck -> extensionSlot!\n");
  } else {
    wb_gps_enable(gps, TIME_STEP);
  }

  // Stabilisasi awal 5 siklus
  for (int s = 0; s < 5 && wb_robot_step(TIME_STEP) != -1; s++) {}

  // Status misi navigasi & penghitung pengujian
  bool sudah_masuk_recovery  = false;
  bool sudah_uji_mundur      = false;
  bool sudah_keluar_recovery = false;
  bool selesai               = false;

  int jumlah_perempatan = 0;
  int cooldown_simpang  = 0;
  int lost_counter      = 0;
  int keluar_jalur_cnt  = 0;
  int arah_terakhir     = 0;
  int step              = 0;

  // Memori kendali PID & penghalus aktuator
  double err_filtered     = 0.0;
  double last_error       = 0.0;
  double integral         = 0.0;
  double d_filtered       = 0.0;
  double prev_left_speed  = 0.0;
  double prev_right_speed = 0.0;

  printf("==============================================================================================\n");
  printf(" PROJECT 3 UAS ROBOTIKA - %s\n", NAMA_MODE);
  printf(" Sensor Digunakan : 5 Sensor Garis IR (sen_ki2, sen_ki, sen_tg, sen_ka, sen_ka2) + GPS\n");
  printf(" Format Nilai IR  : Desimal Analog (Hitam ~%.1f | Ambang %.1f | Putih ~%.1f)\n",
         RAW_BLACK, THRESHOLD, RAW_WHITE);
  printf(" Parameter PID    : BASE=%.2f | KP=%.2f | KI=%.2f | KD=%.3f\n",
         BASE_SPEED, KP, KI, KD);
  printf("==============================================================================================\n");

  // 4. Loop Utama Simulasi
  while (wb_robot_step(TIME_STEP) != -1 && !selesai) {
    double raw_val[JUMLAH_SENSOR];
    double weight[JUMLAH_SENSOR];
    bool on_line[JUMLAH_SENSOR];
    int aktif = baca_sensor(sensors, raw_val, weight, on_line);

    const double *pos = (gps != 0) ? wb_gps_get_values(gps) : NULL;
    if (cooldown_simpang > 0) cooldown_simpang--;

    // ------------------------------------------------------------------------
    // A. ZONA GPS 1: MASUK CABANG RECOVERY / REVERSE AREA (Skenario D: BELOK KANAN)
    // ------------------------------------------------------------------------
    if (pos != NULL && !sudah_masuk_recovery &&
        jarak_gps(pos, REC_CABANG_X, REC_CABANG_Y) < 0.022) {
      printf("\n>>> [SKENARIO D | CABANG RECOVERY] GPS(%.2f, %.2f) -> BELOK KANAN 90 deg <<<\n",
             pos[0], pos[1]);

      eksekusi_putar(left_motor, right_motor, sensors, 1, MIN_TURN_90);
      penjajaran_halus_kanan(left_motor, right_motor, sensors);

      sudah_masuk_recovery = true;
      cooldown_simpang     = COOLDOWN_SIMPANG;
      err_filtered = last_error = integral = d_filtered = 0.0;
      prev_left_speed = prev_right_speed = 1.60;
      continue;
    }

    // Penjaga lurus 6.5 cm sebelum cabang Recovery agar sensor kanan tidak oleng terkena garis cabang
    if (pos != NULL && !sudah_masuk_recovery &&
        jarak_gps(pos, REC_CABANG_X, REC_CABANG_Y) < 0.065) {
      prev_left_speed  = limit_rate(prev_left_speed,  BASE_SPEED, MAX_DELTA_V);
      prev_right_speed = limit_rate(prev_right_speed, BASE_SPEED, MAX_DELTA_V);
      wb_motor_set_velocity(left_motor,  prev_left_speed);
      wb_motor_set_velocity(right_motor, prev_right_speed);
      step++;
      continue;
    }

    // ------------------------------------------------------------------------
    // B. ZONA GPS 2: PALANG T-BAR AREA RECOVERY (Skenario E & F: MUNDUR + PUTAR BALIK)
    // ------------------------------------------------------------------------
    if (pos != NULL && sudah_masuk_recovery && !sudah_uji_mundur &&
        jarak_gps(pos, REC_BAR_X, REC_BAR_Y) < 0.14 &&
        (aktif >= MIN_SENSOR_SIMPANG || pos[0] >= REC_BAR_STOP_X)) {
      printf("\n>>> [SKENARIO E/F | T-BAR RECOVERY] GPS(%.2f, %.2f) -> BERHENTI & MUNDUR <<<\n",
             pos[0], pos[1]);

      rem_halus(left_motor, right_motor, &prev_left_speed, &prev_right_speed);
      for (int s = 0; s < 4 && wb_robot_step(TIME_STEP) != -1; s++) {}

      // Mundur lurus halus menuju titik aman
      int step_mundur = 0;
      while (wb_robot_step(TIME_STEP) != -1) {
        prev_left_speed  = limit_rate(prev_left_speed,  -REV_SPEED, 0.35);
        prev_right_speed = limit_rate(prev_right_speed, -REV_SPEED, 0.35);
        wb_motor_set_velocity(left_motor,  prev_left_speed);
        wb_motor_set_velocity(right_motor, prev_right_speed);
        step_mundur++;

        const double *p_rev = wb_gps_get_values(gps);
        if (step_mundur % PRINT_EVERY == 0) {
          printf("t:%5.1fs | [MUNDUR]  | GPS(%+5.2f,%+5.2f) | L:%+5.2f R:%+5.2f | Menuju titik aman\n",
                 (step + step_mundur) * DT, p_rev[0], p_rev[1], prev_left_speed, prev_right_speed);
        }
        if (p_rev[0] <= REC_AMAN_X || step_mundur >= 60) {
          break;
        }
      }
      step += step_mundur;

      rem_halus(left_motor, right_motor, &prev_left_speed, &prev_right_speed);

      printf(">>> [SKENARIO F] Titik aman tercapai! Putar balik 180 deg keluar area recovery... <<<\n");
      eksekusi_putar(left_motor, right_motor, sensors, 1, MIN_UTURN_180);
      penjajaran_halus_kanan(left_motor, right_motor, sensors);

      sudah_uji_mundur = true;
      cooldown_simpang = COOLDOWN_SIMPANG;
      err_filtered = last_error = integral = d_filtered = 0.0;
      prev_left_speed = prev_right_speed = 1.60;
      continue;
    }

    // ------------------------------------------------------------------------
    // C. ZONA GPS 3: KELUAR CABANG RECOVERY KE JALUR UTAMA (BELOK KANAN 90 deg)
    // ------------------------------------------------------------------------
    if (pos != NULL && sudah_uji_mundur && !sudah_keluar_recovery &&
        aktif >= MIN_SENSOR_SIMPANG &&
        jarak_gps(pos, REC_CABANG_X, REC_CABANG_Y) < 0.10) {
      printf("\n>>> [NAVIGASI | KELUAR RECOVERY] GPS(%.2f, %.2f) -> BELOK KANAN ke jalur utama <<<\n",
             pos[0], pos[1]);

      int step_maju = 0;
      while (step_maju < 38 && wb_robot_step(TIME_STEP) != -1) {
        wb_motor_set_velocity(left_motor,  RECOVERY_AREA_SPEED);
        wb_motor_set_velocity(right_motor, RECOVERY_AREA_SPEED);
        step_maju++;

        const double *p_now = wb_gps_get_values(gps);
        if (p_now[1] <= REC_CABANG_Y + 0.010) {
          break;
        }
      }
      step += step_maju;

      eksekusi_putar(left_motor, right_motor, sensors, 1, MIN_TURN_90);
      penjajaran_halus_kanan(left_motor, right_motor, sensors);

      sudah_keluar_recovery = true;
      cooldown_simpang      = COOLDOWN_SIMPANG;
      err_filtered = last_error = integral = d_filtered = 0.0;
      prev_left_speed = prev_right_speed = 2.00;
      continue;
    }

    // ------------------------------------------------------------------------
    // D. ZONA GPS 4: GARIS FINISH (STOP OTOMATIS)
    // ------------------------------------------------------------------------
    if (pos != NULL && sudah_keluar_recovery &&
        aktif >= MIN_SENSOR_SIMPANG &&
        jarak_gps(pos, FINISH_X, FINISH_Y) < 0.14) {
      selesai = true;
      break;
    }

    // ------------------------------------------------------------------------
    // E. PERSIMPANGAN '+' DI JALUR UTAMA (Skenario D: LURUS TANPA MELAMBAT)
    // ------------------------------------------------------------------------
    if (aktif >= MIN_SENSOR_SIMPANG && cooldown_simpang == 0 && sudah_keluar_recovery) {
      jumlah_perempatan++;
      printf("\n>>> [SKENARIO D | PEREMPATAN #%d] GPS(%.2f, %.2f) -> Keputusan Navigasi: LURUS <<<\n",
             jumlah_perempatan, pos ? pos[0] : 0.0, pos ? pos[1] : 0.0);

      for (int c = 0; c < CROSS_STEPS && wb_robot_step(TIME_STEP) != -1; c++) {
        wb_motor_set_velocity(left_motor,  BASE_SPEED);
        wb_motor_set_velocity(right_motor, BASE_SPEED);
      }
      step += CROSS_STEPS;
      cooldown_simpang = COOLDOWN_SIMPANG;
      err_filtered = last_error = 0.0;
      prev_left_speed = prev_right_speed = BASE_SPEED;
      continue;
    }

    // ------------------------------------------------------------------------
    // F. RECOVERY DARURAT JIKA SEMUA SENSOR DI PUTIH (Skenario E)
    // ------------------------------------------------------------------------
    if (aktif == 0) {
      lost_counter++;
      if (lost_counter >= LOST_CONFIRM) {
        keluar_jalur_cnt++;
        printf(">>> [SKENARIO E | RECOVERY] Garis hilang! Mundur singkat & cari garis... <<<\n");

        int rev_step = 0;
        while (aktif == 0 && rev_step < 14 && wb_robot_step(TIME_STEP) != -1) {
          wb_motor_set_velocity(left_motor,  -1.50);
          wb_motor_set_velocity(right_motor, -1.50);
          aktif = baca_sensor(sensors, raw_val, weight, on_line);
          rev_step++;
        }
        while (aktif == 0 && wb_robot_step(TIME_STEP) != -1) {
          double vl = (arah_terakhir >= 0) ?  SEARCH_SPEED : -SEARCH_SPEED;
          double vr = (arah_terakhir >= 0) ? -SEARCH_SPEED :  SEARCH_SPEED;
          wb_motor_set_velocity(left_motor, vl);
          wb_motor_set_velocity(right_motor, vr);
          aktif = baca_sensor(sensors, raw_val, weight, on_line);
        }
        lost_counter = 0;
        continue;
      }
    } else {
      lost_counter = 0;
    }

    // ------------------------------------------------------------------------
    // G. KENDALI PID LUWES & CENTER (Skenario A, B, C)
    //    u(t) = KP*e(t) + KI*integral(e*dt) + KD*(de/dt)
    // ------------------------------------------------------------------------
    double weighted_sum = 0.0;
    double total_weight = 0.0;
    for (int i = 0; i < JUMLAH_SENSOR; i++) {
      weighted_sum += bobot_posisi[i] * weight[i];
      total_weight += weight[i];
    }

    double raw_error = (total_weight > 0.001) ? (weighted_sum / total_weight) : last_error;

    // Filter asimetris: sigap masuk tikungan, cepat kembali lurus saat di tengah garis
    bool attacking = (fabs(raw_error) > fabs(err_filtered)) ||
                     ((raw_error * err_filtered) < 0.0);
    double alpha_e = attacking ? ALPHA_ATTACK : ALPHA_RELEASE;
    err_filtered = ((1.0 - alpha_e) * raw_error) + (alpha_e * err_filtered);
    double e = err_filtered;

    if (fabs(e) < 0.03) e = 0.0;

    if (e < -0.10) arah_terakhir = -1;
    else if (e > 0.10) arah_terakhir = 1;

    // 1. Suku Proporsional (P)
    double p_term = KP * e;

    // 2. Suku Integral (I) - cepat meluruh saat kembali ke tengah
    if (fabs(raw_error) < 0.05) {
      integral *= 0.50;
    } else {
      if ((raw_error > 0.05 && integral < 0.0) || (raw_error < -0.05 && integral > 0.0)) {
        integral = 0.0;
      }
      integral = (integral * I_DECAY) + (e * DT);
    }
    if (integral > I_LIMIT)  integral = I_LIMIT;
    if (integral < -I_LIMIT) integral = -I_LIMIT;
    double i_term = KI * integral;

    // 3. Suku Derivatif (D) - meredam lembut tanpa menendang balik
    double d_raw = KD * ((e - last_error) / DT);
    d_filtered   = ((1.0 - ALPHA_D) * d_raw) + (ALPHA_D * d_filtered);
    double d_term = d_filtered;
    if (d_term > D_LIMIT)  d_term = D_LIMIT;
    if (d_term < -D_LIMIT) d_term = -D_LIMIT;

    double u = p_term + i_term + d_term;
    if (u > U_LIMIT)  u = U_LIMIT;
    if (u < -U_LIMIT) u = -U_LIMIT;
    last_error = e;

    // Kecepatan adaptif proporsional untuk BASE_SPEED 3.20
    double batas_kecepatan = (sudah_masuk_recovery && !sudah_keluar_recovery)
                             ? RECOVERY_AREA_SPEED : BASE_SPEED;
    double adaptive_base = batas_kecepatan - (0.70 * fabs(e));
    if (adaptive_base < 1.60) adaptive_base = 1.60;

    double target_left  = adaptive_base + u;
    double target_right = adaptive_base - u;

    if (target_left > MAX_SPEED)   target_left  = MAX_SPEED;
    if (target_left < -MAX_SPEED)  target_left  = -MAX_SPEED;
    if (target_right > MAX_SPEED)  target_right = MAX_SPEED;
    if (target_right < -MAX_SPEED) target_right = -MAX_SPEED;

    double smooth_left  = ((1.0 - SMOOTH_MOTOR) * target_left)  + (SMOOTH_MOTOR * prev_left_speed);
    double smooth_right = ((1.0 - SMOOTH_MOTOR) * target_right) + (SMOOTH_MOTOR * prev_right_speed);

    double left_speed  = limit_rate(prev_left_speed,  smooth_left,  MAX_DELTA_V);
    double right_speed = limit_rate(prev_right_speed, smooth_right, MAX_DELTA_V);

    prev_left_speed  = left_speed;
    prev_right_speed = right_speed;

    wb_motor_set_velocity(left_motor, left_speed);
    wb_motor_set_velocity(right_motor, right_speed);

    // Cetak telemetri berkala (nilai desimal asli tiap sensor, tanpa biner 0/1)
    if (step % PRINT_EVERY == 0) {
      printf("t:%5.1fs | [PID] | ki2:%5.1f ki:%5.1f tg:%5.1f ka:%5.1f ka2:%5.1f | GPS(%+5.2f,%+5.2f) | e:%+5.2f | P:%+5.2f I:%+5.2f D:%+5.2f | u:%+5.2f | L:%4.2f R:%4.2f\n",
             step * DT,
             raw_val[0], raw_val[1], raw_val[2], raw_val[3], raw_val[4],
             pos ? pos[0] : 0.0, pos ? pos[1] : 0.0,
             e, p_term, i_term, d_term, u, left_speed, right_speed);
    }
    step++;
  }

  // 5. Berhenti Halus di Finish & Cetak Ringkasan Uji UAS
  rem_halus(left_motor, right_motor, &prev_left_speed, &prev_right_speed);
  const double *p_end = (gps != 0) ? wb_gps_get_values(gps) : NULL;

  printf("\n==============================================================================================\n");
  printf(" >>> FINISH TERCAPAI! ROBOT BERHENTI OTOMATIS. <<<\n");
  printf(" Mode Tuning      : %s\n", NAMA_MODE);
  printf(" Sensor Digunakan : 5 Sensor Garis IR (sen_ki2, sen_ki, sen_tg, sen_ka, sen_ka2) + GPS\n");
  printf(" Parameter PID    : BASE = %.2f | KP = %.2f | KI = %.2f | KD = %.3f\n",
         BASE_SPEED, KP, KI, KD);
  printf(" Waktu Tempuh     : %.2f detik\n", step * DT);
  printf(" Posisi GPS Akhir : (%+.2f, %+.2f)\n", p_end ? p_end[0] : 0.0, p_end ? p_end[1] : 0.0);
  printf(" Perempatan '+'   : %d dilewati | Uji Mundur (Recovery): %s\n",
         jumlah_perempatan, sudah_uji_mundur ? "BERHASIL" : "BELUM");
  printf(" Keluar Jalur     : %d kali\n", keluar_jalur_cnt);
  printf("==============================================================================================\n");

  wb_robot_cleanup();
  return 0;
}