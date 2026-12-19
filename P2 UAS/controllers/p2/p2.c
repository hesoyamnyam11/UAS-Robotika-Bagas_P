#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>
#include <stdio.h>
#include <stdbool.h>

// ============================================================================
// KONSTANTA SISTEM & PENGATURAN KECEPATAN MOTOR (NON-PID, 3 SENSOR)
// ============================================================================
#define TIME_STEP      32      // Durasi 1 langkah simulasi (ms)
#define THRESHOLD      660.0   // Ambang batas: <= 660 HITAM, > 660 PUTIH

#define BASE_SPEED     3.30    // Kecepatan maju lurus
#define TURN_SLOW      1.70    // Kecepatan roda dalam saat belok terkendali (110 / 011)
#define SHARP_OUTER    3.20    // Kecepatan roda luar saat koreksi tajam (100 / 001)
#define SHARP_INNER   -0.60    // Kecepatan roda dalam saat koreksi tajam di tikungan R=10cm
#define SEARCH_SPEED   1.80    // Kecepatan putar saat mencari garis hilang (000)

#define PRINT_EVERY    6       // Cetak Console tiap 6 siklus (~5x/detik agar mudah dibaca)

int main(int argc, char **argv) {
  wb_robot_init();

  // 1. Inisialisasi Motor Roda
  WbDeviceTag left_motor  = wb_robot_get_device("left wheel motor");
  WbDeviceTag right_motor = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);

  // 2. Inisialisasi 3 Sensor Garis Lantai
  WbDeviceTag sen_ki = wb_robot_get_device("sen_ki");
  WbDeviceTag sen_tg = wb_robot_get_device("sen_tg");
  WbDeviceTag sen_ka = wb_robot_get_device("sen_ka");
  wb_distance_sensor_enable(sen_ki, TIME_STEP);
  wb_distance_sensor_enable(sen_tg, TIME_STEP);
  wb_distance_sensor_enable(sen_ka, TIME_STEP);

  int arah_terakhir = 1; // Memori arah belok terakhir: -1 = kiri, 1 = kanan
  int step = 0;

  // 3. Loop Utama Simulasi
  while (wb_robot_step(TIME_STEP) != -1) {
    double v_ki = wb_distance_sensor_get_value(sen_ki);
    double v_tg = wb_distance_sensor_get_value(sen_tg);
    double v_ka = wb_distance_sensor_get_value(sen_ka);

    bool ki = (v_ki <= THRESHOLD);
    bool tg = (v_tg <= THRESHOLD);
    bool ka = (v_ka <= THRESHOLD);

    double left_speed  = 0.0;
    double right_speed = 0.0;
    const char *aksi   = "";

    // --- LOGIKA 6 KONDISI SENSOR LINE FOLLOWER DASAR ---
    if (!ki && tg && !ka) {
      // Kondisi 1: Hanya sensor tengah mendeteksi garis -> Bergerak lurus
      left_speed  = BASE_SPEED;
      right_speed = BASE_SPEED;
      aksi = "LURUS";
    } else if (ki && tg && !ka) {
      // Kondisi 2: Sensor kiri dan tengah -> Belok kiri terkendali
      left_speed  = TURN_SLOW;
      right_speed = BASE_SPEED;
      arah_terakhir = -1;
      aksi = "BELOK KIRI TERKENDALI";
    } else if (!ki && tg && ka) {
      // Kondisi 3: Sensor kanan dan tengah -> Belok kanan terkendali
      left_speed  = BASE_SPEED;
      right_speed = TURN_SLOW;
      arah_terakhir = 1;
      aksi = "BELOK KANAN TERKENDALI";
    } else if (ki && !tg && !ka) {
      // Kondisi 4: Hanya sensor kiri -> Koreksi arah ke kiri (tikungan tajam)
      left_speed  = SHARP_INNER;
      right_speed = SHARP_OUTER;
      arah_terakhir = -1;
      aksi = "KOREKSI KIRI";
    } else if (!ki && !tg && ka) {
      // Kondisi 5: Hanya sensor kanan -> Koreksi arah ke kanan (tikungan tajam)
      left_speed  = SHARP_OUTER;
      right_speed = SHARP_INNER;
      arah_terakhir = 1;
      aksi = "KOREKSI KANAN";
    } else if (ki && tg && ka) {
      // Kondisi cadangan jika ketiganya membaca hitam sesaat -> Maju pelan
      left_speed  = BASE_SPEED * 0.7;
      right_speed = BASE_SPEED * 0.7;
      aksi = "SEMUA HITAM (MAJU)";
    } else {
      // Kondisi 6: Semua sensor di putih (000) -> Pencarian garis (recovery)
      left_speed  = (arah_terakhir < 0) ? -SEARCH_SPEED :  SEARCH_SPEED;
      right_speed = (arah_terakhir < 0) ?  SEARCH_SPEED : -SEARCH_SPEED;
      aksi = "RECOVERY (CARI GARIS)";
    }

    wb_motor_set_velocity(left_motor, left_speed);
    wb_motor_set_velocity(right_motor, right_speed);

    // Cetak telemetri rapi ke Console untuk pemantauan & presentasi
    if (step % PRINT_EVERY == 0) {
      printf("t:%5.1fs | Raw[%5.1f %5.1f %5.1f] | S:%d%d%d | L:%+5.2f R:%+5.2f | %s\n",
             step * (TIME_STEP / 1000.0),
             v_ki, v_tg, v_ka, ki, tg, ka,
             left_speed, right_speed, aksi);
    }
    step++;
  }

  wb_robot_cleanup();
  return 0;
}