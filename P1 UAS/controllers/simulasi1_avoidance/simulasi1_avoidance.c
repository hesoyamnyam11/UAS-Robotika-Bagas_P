// ============================================================================
// BAGIAN 1: LIBRARY YANG DIBUTUHKAN
// ============================================================================
#include <webots/robot.h>           // Fungsi dasar siklus simulasi Webots
#include <webots/motor.h>           // Fungsi penggerak motor roda kiri & kanan
#include <webots/distance_sensor.h> // Fungsi pembacaan 3 sensor jarak
#include <webots/gps.h>             // Fungsi pembacaan koordinat GPS (X, Y)
#include <webots/compass.h>         // Fungsi pembacaan arah hadap robot (Compass)
#include <stdio.h>                  // Fungsi printf untuk tampilan Console
#include <math.h>                   // Fungsi matematika (sqrt, atan2, fabs)

// ============================================================================
// BAGIAN 2: KONSTANTA KECEPATAN, SENSOR, & KOORDINAT TUJUAN AKHIR
// ============================================================================
#define TIME_STEP        32         // Durasi 1 siklus simulasi (32 ms)
#define BASE_SPEED       3.5        // Kecepatan maju normal (rad/s)
#define TURN_SPEED       2.5        // Kecepatan putar di tempat saat menghindar
#define MAX_SPEED        6.28       // Batas kecepatan maksimum roda E-puck

#define THRESHOLD_DETECT 650.0      // Ambang mulai belok saat jarak ~8-9 cm
#define THRESHOLD_CLEAR  500.0      // Ambang selesai belok saat jarak aman > ~12 cm
#define CLEAR_FORWARD    12         // Langkah maju lurus sesaat setelah lolos halangan

// Sinkron dengan posisi Solid "solid" di Scene Tree (0.135, -0.802)
#define GOAL_X           0.135      // Koordinat X area tujuan akhir (meter)
#define GOAL_Y          -0.802      // Koordinat Y area tujuan akhir (meter)
#define GOAL_RADIUS      0.15       // Jarak toleransi dianggap sampai tujuan (15 cm)
#define K_HEADING        1.8        // Penguatan koreksi arah Compass menuju target
#define MAX_CORR         2.4        // Batas maksimum koreksi belok Compass

#define PI               3.14159265358979323846
#define PRINT_EVERY      5          // Cetak Console tiap 5 siklus agar rapi dibaca

// ============================================================================
// BAGIAN 3: FUNGSI BANTU NORMALISASI SUDUT (-PI sampai +PI)
// ============================================================================
static double normalisasi_sudut(double sudut) {
  while (sudut >  PI) sudut -= 2.0 * PI;
  while (sudut < -PI) sudut += 2.0 * PI;
  return sudut;
}

// ============================================================================
// BAGIAN 4: FUNGSI UTAMA - INISIALISASI MOTOR, 3 SENSOR, GPS, & COMPASS
// ============================================================================
int main(int argc, char **argv) {
  wb_robot_init();

  // 4.1 Inisialisasi Motor Roda E-puck
  WbDeviceTag left_motor  = wb_robot_get_device("left wheel motor");
  WbDeviceTag right_motor = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);

  // 4.2 Inisialisasi 3 Sensor Jarak pada turretSlot
  WbDeviceTag ds_kiri   = wb_robot_get_device("ds_kiri");
  WbDeviceTag ds_tengah = wb_robot_get_device("ds_tengah");
  WbDeviceTag ds_kanan  = wb_robot_get_device("ds_kanan");
  wb_distance_sensor_enable(ds_kiri, TIME_STEP);
  wb_distance_sensor_enable(ds_tengah, TIME_STEP);
  wb_distance_sensor_enable(ds_kanan, TIME_STEP);

  // 4.3 Inisialisasi GPS dan Compass pada extensionSlot
  WbDeviceTag gps     = wb_robot_get_device("gps");
  WbDeviceTag compass = wb_robot_get_device("compass");
  wb_gps_enable(gps, TIME_STEP);
  wb_compass_enable(compass, TIME_STEP);

  // Variabel status navigasi
  int sedang_belok = 0;  // 0 = bebas, 1 = kunci putar kanan, -1 = kunci putar kiri
  int maju_lepas   = 0;  // Penghitung maju lurus sesaat setelah lolos rintangan
  int step         = 0;

  // ==========================================================================
  // BAGIAN 5: LOOP UTAMA - BACA SENSOR, GPS, COMPASS, & CEK TUJUAN AKHIR
  // ==========================================================================
  while (wb_robot_step(TIME_STEP) != -1) {
    double val_kiri   = wb_distance_sensor_get_value(ds_kiri);
    double val_tengah = wb_distance_sensor_get_value(ds_tengah);
    double val_kanan  = wb_distance_sensor_get_value(ds_kanan);

    const double *pos = wb_gps_get_values(gps);
    const double *cmp = wb_compass_get_values(compass);

    // Hitung jarak Euclidean ke titik tujuan
    double dx = GOAL_X - pos[0];
    double dy = GOAL_Y - pos[1];
    double jarak_tujuan = sqrt((dx * dx) + (dy * dy));

    // 5.1 Cek apakah robot sudah masuk ke dalam area tujuan akhir
    if (jarak_tujuan < GOAL_RADIUS) {
      wb_motor_set_velocity(left_motor, 0.0);
      wb_motor_set_velocity(right_motor, 0.0);
      printf("\n================================================================\n");
      printf(" >>> TUJUAN AKHIR TERCAPAI! ROBOT BERHENTI OTOMATIS. <<<\n");
      printf(" Waktu Tempuh : %.2f detik\n", step * (TIME_STEP / 1000.0));
      printf(" Posisi Akhir : GPS(%+.2f, %+.2f) | Jarak: %.2f m\n",
             pos[0], pos[1], jarak_tujuan);
      printf("================================================================\n");
      break;
    }

    // Hitung arah hadap robot (ENU Webots R2025a: North = +Y)
    double heading      = atan2(cmp[0], cmp[1]);
    double sudut_target = atan2(dy, dx);
    double sudut_error  = normalisasi_sudut(sudut_target - heading);

    int ada_kiri   = (val_kiri   > THRESHOLD_DETECT);
    int ada_tengah = (val_tengah > THRESHOLD_DETECT);
    int ada_kanan  = (val_kanan  > THRESHOLD_DETECT);

    // ========================================================================
    // BAGIAN 6: LOGIKA PENGHINDARAN RINTANGAN (HISTERESIS & ANTI-STUCK)
    // ========================================================================
    if (sedang_belok != 0) {
      // Tetap putar ke arah yang sama sampai ketiga sensor bebas (< 500)
      if (val_kiri < THRESHOLD_CLEAR && val_tengah < THRESHOLD_CLEAR && val_kanan < THRESHOLD_CLEAR) {
        sedang_belok = 0;
        maju_lepas   = CLEAR_FORWARD; // Maju lurus sesaat agar benar-benar melewati balok
      }
    } else {
      // Cek apakah ada halangan masuk ambang deteksi (> 650)
      if (ada_tengah || (ada_kiri && ada_kanan)) {
        sedang_belok = (val_kiri >= val_kanan) ? 1 : -1;
        maju_lepas   = 0;
      } else if (ada_kiri) {
        sedang_belok = 1;   // Kunci putar kanan
        maju_lepas   = 0;
      } else if (ada_kanan) {
        sedang_belok = -1;  // Kunci putar kiri
        maju_lepas   = 0;
      }
    }

    // ========================================================================
    // BAGIAN 7: PENENTUAN KECEPATAN MOTOR (MENGHINDAR VS MENUJU TUJUAN)
    // ========================================================================
    double left_speed  = BASE_SPEED;
    double right_speed = BASE_SPEED;

    if (sedang_belok != 0) {
      // Prioritas 1: Menghindar rintangan (putar di tempat)
      left_speed  =  sedang_belok * TURN_SPEED;
      right_speed = -sedang_belok * TURN_SPEED;
    } else if (maju_lepas > 0) {
      // Prioritas 2: Maju lurus sesaat setelah lolos halangan
      left_speed  = BASE_SPEED;
      right_speed = BASE_SPEED;
      maju_lepas--;
    } else {
      // Prioritas 3: Jalur aman -> arahkan robot menuju target pakai Compass
      double koreksi = K_HEADING * sudut_error;
      if (koreksi >  MAX_CORR) koreksi =  MAX_CORR;
      if (koreksi < -MAX_CORR) koreksi = -MAX_CORR;

      // sudut_error > 0 berarti target di kiri (L lebih pelan, R lebih cepat)
      left_speed  = BASE_SPEED - koreksi;
      right_speed = BASE_SPEED + koreksi;

      if (left_speed  >  MAX_SPEED) left_speed  =  MAX_SPEED;
      if (left_speed  < -MAX_SPEED) left_speed  = -MAX_SPEED;
      if (right_speed >  MAX_SPEED) right_speed =  MAX_SPEED;
      if (right_speed < -MAX_SPEED) right_speed = -MAX_SPEED;
    }

    wb_motor_set_velocity(left_motor, left_speed);
    wb_motor_set_velocity(right_motor, right_speed);

    // Cetak telemetri berkala ke Console
    if (step % PRINT_EVERY == 0) {
      printf("t:%5.1fs | Kiri:%5.1f Tengah:%5.1f Kanan:%5.1f | GPS(%+5.2f,%+5.2f) | Jarak:%4.2fm | Err:%+.2f | Belok:%2d\n",
             step * (TIME_STEP / 1000.0),
             val_kiri, val_tengah, val_kanan,
             pos[0], pos[1], jarak_tujuan, sudut_error, sedang_belok);
    }
    step++;
  }

  // ==========================================================================
  // BAGIAN 8: PENUTUP PROGRAM
  // ==========================================================================
  wb_robot_cleanup();
  return 0;
}