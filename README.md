# Simulasi Robot Self-Balancing 3-Layer (Webots)

Proyek ini merupakan simulasi **robot self-balancing 3-layer** berbasis **Webots (R2027a)** dengan controller Python `Supervisor` yang mengacu pada desain fisik [Arduino Self-Balancing Robot (Instructables)](https://www.instructables.com/Arduino-Self-Balancing-Robot-1/). Model rakitan mekanik 3D diekspor dari **Blender 5.2** (`.obj` + `.mtl`) dan dikonfigurasi dengan fisika *rigid-body*, engsel putar (*hinge*), encoder roda, sensor IMU/Gyro (MPU-6050), serta sensor ultrasonik penghindar halangan (US-020).

## 1. Struktur Direktori

```
SelfBalancing/
├── README.md
├── LAPORAN_DAN_SKRIP_VIDEO.md          # Kerangka Laporan SKM & Skrip Video (2-7 menit)
├── controllers/
│   └── my_controller/
│       ├── my_controller.py            # Controller PID + Damping Roda + US-020 + Auto-Reset
│       └── plot_telemetry.py           # Generator grafik respons PID dari telemetry_pid.csv
└── worlds/
    ├── SelfBalancingrobot.wbt          # File world utama Webots
    ├── robot_body.obj                  # Sasis 3-layer, PCB, spacer, US-020, baterai, dudukan N20
    ├── robot_body.mtl
    ├── wheel_left.obj                  # Roda kiri (42x19 mm)
    ├── wheel_left.mtl
    ├── wheel_right.obj                 # Roda kanan (42x19 mm)
    └── wheel_right.mtl
```

## 2. Spesifikasi Hardware & Fisika

* **Sasis:** Tumpukan 3-layer PCB prototype (4×6 cm) yang dihubungkan dengan spacer nilon 25 mm.
* **Layer 1 (Bawah):** Dua motor gear micro metal N20 (200 RPM), driver motor DRV8833.
* **Layer 2 (Tengah):** Arduino Pro Mini, IMU/Gyro MPU-6050 (GY-521).
* **Layer 3 (Atas):** Sensor ultrasonik US-020 (menghadap `+X`), dudukan baterai & sel baterai 18650.
* **Roda:** Diameter 42 mm × lebar 19 mm (`radius = 0.021 m`, `height = 0.019 m`), terpasang pada `y = ±0.0415 m`, `z = 0.021 m`.
* **Fisika Bodi:** `mass = 0.28 kg`, `centerOfMass = [0, 0, 0.052]`, bounding box `0.042 × 0.062 × 0.072 m`.
* **Fisika Roda:** `mass = 0.03 kg` per roda, silinder bounding diputar `90°` pada sumbu X (`rotation 1 0 0 1.5708`).
* **Langkah Waktu Fisika:** `basicTimeStep 8` (8 ms).

## 3. Arsitektur Kendali PID pada Aktuator (`my_controller.py`)

Aktuator motor kiri dan kanan dikendalikan oleh **PID Controller** berbasis sudut kemiringan (*pitch*) yang dipadukan dengan *wheel velocity damping* agar robot stabil di posisi barunya dan dapat menghindar saat mendeteksi halangan:

$$
e(t) = \theta(t) - \theta_{\text{setpoint}}
$$

$$
v_{\text{cmd}}(t) = K_p \cdot e(t) + K_i \int e(t)\,dt + K_d \cdot \dot{\theta}(t) + K_{\text{wheel\_vel}} \cdot (v_{\text{wheel}} - v_{\text{target}})
$$

* **`Kp = 95.0` (Proportional):** Memberikan koreksi sebanding dengan besar sudut kemiringan ($\theta$ dari `imu.getRollPitchYaw()[1]`) agar bodi segera kembali tegak.
* **`Ki = 15.0` (Integral + Anti-Windup):** Mengakumulasi error sudut dari waktu ke waktu (dibatasi `INTEGRAL_LIMIT = 0.30`) untuk menghilangkan *steady-state error* (kemiringan statis akibat pergeseran titik berat).
* **`Kd = 5.5` (Derivative):** Meredam kecepatan jatuh dan osilasi menggunakan laju sudut langsung dari giroskop ($\dot{\theta}$ dari `gyro.getValues()[1]`).
* **`K_wheel_vel = 1.8` (Velocity Damping):** Menjaga kecepatan roda mengikuti `target_vel` agar robot tidak terus melaju saat menyeimbangkan diri.
* **Penghindar Halangan (US-020):** Jika `us020.getValue() < 0.30 m`, maka `target_vel = -6.0 rad/s` sehingga robot memiringkan bodi ke belakang dan mundur hingga aman.
* **Safety Cut-Off & Auto-Reset:** Karena jari-jari roda 21 mm lebih kecil dari tonjolan dudukan baterai 18650 di Layer 3, jika robot jatuh (`|pitch| > 0.78 rad` / `~45°`), motor dimatikan dan `Supervisor` mereset posisi robot secara otomatis setelah 1,5 detik.

## 4. Perbaikan Teknis di Webots

1. **Perbaikan Offset World-Space Blender:** Setiap `CadShape` roda menggunakan offset `Pose` kebalikan (`0, ±0.0415, -0.021`) agar tampilan visual roda sejajar dengan poros engsel motor.
2. **Respons Motor:** `RotationalMotor` menggunakan `acceleration -1` (respons torsi cepat), `maxTorque 10`, dan `maxVelocity 45`.
3. **Collider Roda Mendatar:** `boundingObject` silinder diputar `1.5708 rad` pada sumbu X agar roda menggelinding normal.

## 5. Cara Pengujian & Membuat Grafik Respons PID

1. Buka `worlds/SelfBalancingrobot.wbt` di Webots dan jalankan simulasi.
2. **Uji Gangguan (Disturbance Rejection):** Tahan `Alt + Klik Kiri` lalu seret bodi atas ke depan/belakang; robot akan memulihkan keseimbangan.
3. **Uji Penghindar Halangan (US-020):** Aktifkan `View -> Optional Rendering -> Show DistanceSensor Rays`, tambahkan `WoodenBox`, lalu geser ke depan sensor pada jarak `< 0.30 m`.
4. **Cetak Grafik PID untuk Laporan:** Setelah simulasi berjalan beberapa detik, hentikan simulasi (data otomatis tersimpan di `controllers/my_controller/telemetry_pid.csv`), lalu jalankan:
   ```bash
   python controllers/my_controller/plot_telemetry.py
   ```
   Grafik akan tersimpan di `controllers/my_controller/pid_response.png`.
