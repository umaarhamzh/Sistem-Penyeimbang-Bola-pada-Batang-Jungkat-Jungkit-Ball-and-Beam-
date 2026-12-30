#include <Servo.h>

Servo servo;

// =====================================
// KONFIGURASI PIN
// =====================================
const byte TRIG = 7;
const byte ECHO = 6;
const byte SERVO_PIN = 9;

// =====================================
// PARAMETER PID
// =====================================
float Kp = 3.2;
float Ki = 0.08;
float Kd = 0.95;

// =====================================
// KONFIGURASI SERVO
// =====================================
const int netral = 90;
const int sudutMin = 60;
const int sudutMax = 120;
const int arah = 1;

// =====================================
// KONFIGURASI SENSOR
// =====================================
float setpoint = 6.0;

const float jarakMin = 2.0;
const float jarakMax = 21.0;

const float ujungKiri = 3.0;
const float ujungKanan = 11.0;

const float toleransi = 0.35;
const float waktuPrediksi = 0.15;

const unsigned long interval = 65;

// =====================================
// VARIABEL PID
// =====================================
float posisi = 0;
float posisiLalu = 0;
float kecepatan = 0;
float integral = 0;
float error = 0;
float outputPID = 0;

unsigned long waktuLalu = 0;
unsigned long waktuValid = 0;
unsigned long waktuHilang = 0;
unsigned long waktuDiam = 0;
unsigned long waktuJauh = 0;

bool pertama = true;
bool hilang = false;
bool diam = false;
bool jauh = false;

int arahTerakhir = -1;

// =====================================
// MEMBACA SENSOR HC-SR04
// =====================================
float bacaJarak() {

  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG, LOW);

  unsigned long durasi =
    pulseIn(ECHO, HIGH, 10000UL);

  if (durasi == 0) {
    return -1;
  }

  return durasi * 0.0343 / 2.0;
}

// =====================================
// MENGGERAKKAN SERVO
// =====================================
void gerakServo(float koreksi) {

  koreksi = constrain(koreksi, -30.0, 30.0);

  int sudut = netral + round(arah * koreksi);

  sudut = constrain(
    sudut,
    sudutMin,
    sudutMax
  );

  servo.write(sudut);
}

// =====================================
// RESET PID
// =====================================
void resetPID() {

  integral = 0;
  kecepatan = 0;
  pertama = true;
  diam = false;
}

// =====================================
// KALIBRASI OTOMATIS
// =====================================
void kalibrasi() {

  float data[15];
  int jumlah = 0;

  Serial.println("Kalibrasi titik tengah");

  for (int i = 0; i < 15; i++) {

    float jarak = bacaJarak();

    if (jarak >= 4.0 && jarak <= 10.0) {

      data[jumlah] = jarak;
      jumlah++;
    }

    delay(65);
  }

  if (jumlah >= 10) {

    for (int i = 0; i < jumlah - 1; i++) {

      for (int j = i + 1; j < jumlah; j++) {

        if (data[i] > data[j]) {

          float temp = data[i];
          data[i] = data[j];
          data[j] = temp;
        }
      }
    }

    if (data[jumlah - 2] - data[1] < 0.8) {

      setpoint = data[jumlah / 2];

      Serial.println("Kalibrasi berhasil");

    } else {

      Serial.println("Data kalibrasi tidak stabil");
    }

  } else {

    Serial.println("Menggunakan target default");
  }

  Serial.print("Setpoint: ");
  Serial.println(setpoint);
}

// =====================================
// SETUP
// =====================================
void setup() {

  Serial.begin(115200);

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  servo.attach(SERVO_PIN);
  servo.write(netral);

  Serial.println("BALL AND BEAM PID");
  Serial.println("Tahan bola di tengah");

  delay(3000);

  kalibrasi();

  waktuLalu = millis();
  waktuValid = millis();

  Serial.println("PID AKTIF");
}

// =====================================
// PROGRAM UTAMA
// =====================================
void loop() {

  unsigned long sekarang = millis();

  if (sekarang - waktuLalu < interval) {
    return;
  }

  waktuLalu = sekarang;

  float jarak = bacaJarak();

  Serial.print("Jarak: ");
  Serial.print(jarak);
  Serial.print(" | ");

  // ===================================
  // SENSOR TIDAK VALID
  // ===================================
  if (jarak < jarakMin || jarak > jarakMax) {

    if (!hilang) {

      waktuHilang = sekarang;
      hilang = true;
    }

    if (jarak > 0 && jarak < 2.0) {

      arahTerakhir = -1;
    }

    unsigned long lamaHilang =
      sekarang - waktuHilang;

    if (lamaHilang < 250) {

      gerakServo(arahTerakhir * 25);

    } else if (lamaHilang < 450) {

      gerakServo(arahTerakhir * 12);

    } else {

      gerakServo(0);
    }

    resetPID();

    Serial.print("PEMULIHAN | Servo: ");
    Serial.println(servo.read());

    return;
  }

  hilang = false;

  // ===================================
  // PENANGANAN UJUNG PALING KANAN
  // ===================================
  if (jarak >= 16.0) {

    if (!jauh) {

      jauh = true;
      waktuJauh = sekarang;
    }

    arahTerakhir = 1;

    unsigned long lamaJauh =
      sekarang - waktuJauh;

    if (lamaJauh < 300) {

      gerakServo(30);

    } else if (lamaJauh < 600) {

      gerakServo(18);

    } else if (lamaJauh < 900) {

      gerakServo(8);

    } else {

      gerakServo(0);
    }

    resetPID();

    Serial.print("UJUNG KANAN | Servo: ");
    Serial.println(servo.read());

    return;
  }

  // Kurangi dorongan saat keluar dari ujung
  bool keluarDariJauh = jauh;

  jauh = false;

  // ===================================
  // MENGHITUNG WAKTU
  // ===================================
  float dt =
    (sekarang - waktuValid) / 1000.0;

  waktuValid = sekarang;

  if (pertama) {

    posisi = jarak;
    posisiLalu = jarak;

    kecepatan = 0;
    dt = 0.065;

    pertama = false;
  }

  // ===================================
  // FILTER POSISI
  // ===================================
  posisi = 0.82 * jarak
         + 0.18 * posisi;

  // ===================================
  // KECEPATAN BOLA
  // ===================================
  float perubahan =
    (posisi - posisiLalu) / dt;

  perubahan = constrain(
    perubahan,
    -60.0,
    60.0
  );

  kecepatan = 0.70 * perubahan
            + 0.30 * kecepatan;

  posisiLalu = posisi;

  // ===================================
  // ERROR POSISI
  // ===================================
  error = posisi - setpoint;

  if (error > 0.5) {

    arahTerakhir = 1;

  } else if (error < -0.5) {

    arahTerakhir = -1;
  }

  // ===================================
  // ADAPTIVE PROPORTIONAL
  // ===================================
  float KpAktif = Kp;

  if (abs(error) < 1.0) {

    KpAktif = 2.0;

  } else if (abs(error) < 2.5) {

    KpAktif = 2.7;
  }

  float P = KpAktif * error;

  // ===================================
  // INTEGRAL
  // ===================================
  if (abs(error) < 2.0 &&
      abs(kecepatan) < 2.0) {

    integral += Ki * error * dt;

    integral = constrain(
      integral,
      -3.0,
      3.0
    );

  } else {

    integral *= 0.90;
  }

  // ===================================
  // DERIVATIVE / PENGEREMAN
  // ===================================
  float D = Kd * kecepatan;

  D = constrain(D, -23.0, 23.0);

  // ===================================
  // OUTPUT PID
  // ===================================
  outputPID = P + integral + D;

  // ===================================
  // PREDIKSI POSISI BOLA
  // ===================================
  float prediksiError =
    error + kecepatan * waktuPrediksi;

  bool menujuTengah =
    (error * kecepatan < 0);

  bool akanMelewatiTengah =
    (error * prediksiError <= 0);

  // ===================================
  // KOREKSI UJUNG PAPAN
  // ===================================
  if (posisi >= ujungKanan &&
      kecepatan >= -2.0) {

    outputPID = 30;
    integral = 0;
    Serial.print("KANAN | ");

  } else if (posisi <= ujungKiri &&
             kecepatan <= 2.0) {

    outputPID = -30;
    integral = 0;
    Serial.print("KIRI | ");
  }

  // ===================================
  // PENGEREMAN PREDIKTIF
  // ===================================
  if (menujuTengah &&
      abs(kecepatan) > 4.0) {

    // Kurangi dorongan menuju tengah
    if (outputPID * error > 0) {

      outputPID *= 0.55;
    }

    // Rem sebelum melewati tengah
    if (akanMelewatiTengah) {

      outputPID = 1.05 * kecepatan;

      outputPID = constrain(
        outputPID,
        -22.0,
        22.0
      );

      integral = 0;

      Serial.print("BRAKING | ");
    }
  }

  // ===================================
  // PENGEREMAN DEKAT TITIK TENGAH
  // ===================================
  if (abs(error) < 1.2 &&
      abs(kecepatan) > 3.0) {

    outputPID = 0.95 * kecepatan;

    outputPID = constrain(
      outputPID,
      -18.0,
      18.0
    );

    Serial.print("SOFT BRAKE | ");
  }

  // ===================================
  // KOMPENSASI BOLA TERSENDAT
  // ===================================
  if (abs(error) > 0.7 &&
      abs(kecepatan) < 1.2) {

    if (!diam) {

      diam = true;
      waktuDiam = sekarang;
    }

    unsigned long lamaDiam =
      sekarang - waktuDiam;

    float tambahan = 0;

    if (lamaDiam > 800) {

      tambahan = 9;

    } else if (lamaDiam > 450) {

      tambahan = 6;

    } else if (lamaDiam > 250) {

      tambahan = 3;
    }

    if (error > 0) {

      outputPID += tambahan;

    } else {

      outputPID -= tambahan;
    }

  } else {

    diam = false;
  }

  // ===================================
  // STABILISASI TITIK TENGAH
  // ===================================
  if (abs(error) <= toleransi &&
      abs(kecepatan) < 1.2) {

    outputPID = integral;

    diam = false;

    Serial.print("STABIL | ");
  }

  // ===================================
  // TRANSISI DARI UJUNG KANAN
  // ===================================
  if (keluarDariJauh) {

    outputPID = 0;
    integral = 0;
  }

  // ===================================
  // BATAS OUTPUT SERVO
  // ===================================
  outputPID = constrain(
    outputPID,
    -30.0,
    30.0
  );

  gerakServo(outputPID);

  // ===================================
  // SERIAL MONITOR
  // ===================================
  Serial.print("Target: ");
  Serial.print(setpoint);

  Serial.print(" | Error: ");
  Serial.print(error);

  Serial.print(" | V: ");
  Serial.print(kecepatan);

  Serial.print(" | PID: ");
  Serial.print(outputPID);

  Serial.print(" | Servo: ");
  Serial.println(servo.read());
}