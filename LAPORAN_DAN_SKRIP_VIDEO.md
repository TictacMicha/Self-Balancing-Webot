# Final Report & Skrip Video — Tugas Besar SKM
## Robot Self-Balancing 3-Layer Berbasis PID (Hardware Real & Simulasi Webots)

> **Deadline Pengumpulan:** Rabu, 30 Desember 2026, pukul 11.30 (Upload ke LMS Pekan ke-15)  
> **Checklist Wajib sebelum Submit:**
> - [ ] Isi Nomor Kelompok, Nama Lengkap, dan NIM seluruh anggota
> - [ ] Rekam video berdurasi **2–7 menit** (rekomendasi ideal: **4–5 menit**) dengan perkenalan di awal video
> - [ ] Upload video ke Google Drive & set akses ke **Anyone with the link (Viewer)**
> - [ ] Tempelkan link Google Drive pada bagian bawah ini
> - [ ] Export laporan ke PDF dan upload ke LMS Pekan ke-15

---

## BAGIAN A: TEMPLATE LAPORAN AKHIR SKM

### Identitas Kelompok
* **Nomor Kelompok:** `[Isi Nomor Kelompok]`
* **Anggota Kelompok:**
  1. `[Nama Lengkap 1]` — `[NIM 1]`
  2. `[Nama Lengkap 2]` — `[NIM 2]`
  3. `[Nama Lengkap 3]` — `[NIM 3]` *(hapus/tambah sesuai jumlah anggota)*
* **Link Video Presentasi (Google Drive):** `[Tempelkan Link Google Drive di sini — pastikan dapat dilihat/viewed]`
* **Link Repository Simulasi Webots:** https://github.com/TictacMicha/Self-Balancing-Webot

---

### 1. Latar Belakang

Sistem *inverted pendulum* (pendulum terbalik) merupakan salah satu permasalahan klasik yang bersifat tidak stabil secara alami (*inherently unstable*) dalam bidang Sistem Kendali Mekanik (SKM). Robot *self-balancing* roda dua adalah implementasi nyata dari *inverted pendulum* bergerak: tanpa kendali aktif, bodi robot akan langsung jatuh ke depan atau ke belakang akibat gaya gravitasi.

Untuk menjaga robot tetap tegak pada sudut target ($\theta_{\text{setpoint}} = 0^\circ$), dibutuhkan sistem kendali lup tertutup (*closed-loop control*) yang mampu membaca kemiringan bodi secara *real-time* dan segera menggerakkan aktuator motor roda ke arah jatuhnya bodi agar titik tumpu roda selalu berada di bawah pusat massa (*center of mass*). Proyek ini mengimplementasikan robot *self-balancing* 3-layer berdasarkan desain *Arduino Self-Balancing Robot* (MPU-6050, Arduino Pro Mini, driver DRV8833, motor N20, sensor ultrasonik US-020, dan baterai 18650) serta dilengkapi simulasi fisika 3D di Webots untuk validasi sistem kendali PID.

---

### 2. Spesifikasi Komponen Hardware (Alat Real)

| Layer | Komponen | Fungsi Utama |
| :--- | :--- | :--- |
| **Layer 1 (Bawah)** | 2× Motor DC Gear Micro Metal N20 (200 RPM) + Roda 42×19 mm | Aktuator penggerak roda kiri dan kanan |
| **Layer 1 (Bawah)** | Driver Motor DRV8833 | Mengatur arah putaran dan kecepatan motor (PWM) dari mikrokontroler |
| **Layer 2 (Tengah)** | Arduino Pro Mini | Mikrokontroler utama pemroses algoritma PID |
| **Layer 2 (Tengah)** | Sensor IMU MPU-6050 (GY-521) | Membaca sudut kemiringan (*pitch*) & kecepatan sudut (*gyro rate*) |
| **Layer 3 (Atas)** | Sensor Ultrasonik US-020 | Mendeteksi halangan di depan robot (`< 30 cm`) |
| **Layer 3 (Atas)** | Baterai 18650 + Holder | Sumber catu daya utama sistem |
| **Struktur** | 3× PCB Prototype 4×6 cm + Spacer Nilon 25 mm | Rangka 3-layer agar pusat massa simetris dan mudah dirakit |

---

### 3. Penjelasan Kendali PID pada Aktuator

#### 3.1 Konsep Lup Tertutup (*Closed-Loop*)
Sensor IMU (MPU-6050) mengukur sudut kemiringan bodi aktual $\theta(t)$ dan kecepatan sudut $\dot{\theta}(t)$. Mikrokontroler menghitung selisih sudut terhadap posisi tegak (*setpoint* $\theta_{\text{ref}} = 0^\circ$):

$$
e(t) = \theta(t) - \theta_{\text{ref}}
$$

Sinyal error $e(t)$ diproses oleh pengendali **PID (Proportional–Integral–Derivative)** untuk menghasilkan sinyal kendali $u(t)$ berupa **kecepatan/PWM dan arah putaran** bagi aktuator motor DC kiri dan kanan melalui driver DRV8833:

$$
u(t) = K_p \cdot e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d \cdot \frac{de(t)}{dt}
$$

```
                   +-------+        +-----------+        +-------------+
Setpoint (0 deg)-->|  (+)  |--e(t)->|    PID    |--u(t)->| Driver +    |---> Sudut Pitch
                   |  (-)  |        | (Kp,Ki,Kd)| (PWM/  | Motor N20   |       Aktual
                   +-------+        +-----------+  Vel)  +-------------+          |
                       ^                                                          |
                       |____________________ Sensor MPU-6050 _____________________|
```

#### 3.2 Peran Masing-Masing Parameter PID pada Aktuator Motor
1. **Proportional ($K_p$):**
   - Menghasilkan torsi/kecepatan motor yang sebanding dengan besar sudut kemiringan saat ini.
   - Jika robot miring ke depan ($e > 0$), motor diputar maju agar roda mengejar pusat massa.
   - *Efek tuning:* $K_p$ terlalu kecil membuat robot lambat merespons dan jatuh; $K_p$ terlalu besar membuat robot berosilasi hebat (*overshoot*).
2. **Integral ($K_i$):**
   - Mengakumulasi error sudut dari waktu ke waktu untuk menghilangkan *steady-state error* (misalnya akibat pergeseran sedikit titik berat baterai atau ketidakseimbangan mekanik).
   - Diberi pembatasan (*anti-windup*) agar nilai integral tidak menumpuk berlebihan ketika robot sempat miring ekstrem atau jatuh.
3. **Derivative ($K_d$):**
   - Merespons laju perubahan sudut ($\dot{\theta}$ langsung dari giroskop MPU-6050) untuk memberikan efek redaman (*damping*).
   - Mencegah *overshoot* saat robot kembali mendekati $0^\circ$ sehingga gerakannya halus dan tidak bergetar liar.

#### 3.3 Implementasi pada Simulasi Webots (Validasi Parameter)
Pada simulasi Webots (`controllers/my_controller/my_controller.py`), hukum kendali PID pada aktuator motor diterapkan dengan parameter:
* `Kp = 95.0`, `Ki = 15.0` (`INTEGRAL_LIMIT = 0.30`), `Kd = 5.5`
* Ditambah *wheel velocity damping* (`K_wheel_vel = 1.8`) agar kecepatan roda tetap terkendali dan mampu merespons perintah mundur (`target_vel = -6.0 rad/s`) ketika sensor ultrasonik US-020 mendeteksi halangan pada jarak `< 0.30 m`.

---

### 4. Pengujian (Alat/Komponen Real & Validasi Simulasi)

#### 4.1 Pengujian Komponen Real
*(Isi kolom "Hasil Pengamatan" sesuai hasil tes alat fisik kelompok kalian)*

| No | Pengujian Komponen Real | Prosedur Uji | Hasil yang Diharapkan | Hasil Pengamatan |
| :--- | :--- | :--- | :--- | :--- |
| 1 | Catu Daya & Wiring | Ukur tegangan baterai 18650 & jalur power ke Arduino/DRV8833 | Tegangan stabil, LED indikator Arduino menyala | `[Isi hasil uji]` |
| 2 | Sensor MPU-6050 | Miringkan bodi robot ke depan/belakang, pantau Serial Monitor | Nilai sudut *pitch* berubah akurat (±0° saat tegak) | `[Isi hasil uji]` |
| 3 | Aktuator Motor N20 + DRV8833 | Berikan input PWM maju & mundur dari Arduino | Kedua roda berputar sinkron sesuai arah & kecepatan PWM | `[Isi hasil uji]` |
| 4 | Sensor Ultrasonik US-020 | Letakkan penghalang pada jarak 10–30 cm di depan sensor | Jarak terbaca akurat di Serial Monitor | `[Isi hasil uji]` |
| 5 | Uji Keseimbangan PID (Terintegrasi) | Letakkan robot tegak di lantai datar & beri dorongan ringan | Robot berusaha menyeimbangkan diri merespons kemiringan | `[Isi hasil uji]` |

#### 4.2 Validasi Simulasi Webots
* **Uji Gangguan (*Disturbance Rejection*):** Saat bodi atas didorong di simulasi (`Alt + Klik Kiri`), aktuator roda merespons instan dan mengembalikan *pitch* mendekati $0^\circ$.
* **Uji Penghindar Halangan (US-020):** Saat objek didekatkan `< 0.30 m`, robot memiringkan bodi sedikit ke belakang dan bergerak mundur dengan stabil.
* **Grafik Respons PID:** *(Sisipkan gambar `controllers/my_controller/pid_response.png` hasil dari menjalankan `plot_telemetry.py`)*

---

### 5. Kesimpulan
1. Sistem kendali PID berhasil diterapkan untuk mengendalikan aktuator motor DC pada robot *self-balancing* 3-layer berdasarkan umpan balik sudut dan kecepatan sudut dari sensor IMU MPU-6050.
2. Kombinasi parameter $K_p$ (koreksi kemiringan), $K_i$ (penghilang *steady-state error* dengan *anti-windup*), dan $K_d$ (peredam osilasi berbasis giroskop) menentukan kestabilan robot terhadap gangguan luar.
3. Pengujian komponen fisik dan validasi simulasi Webots menunjukkan sistem dapat menjaga keseimbangan sekaligus menghindari halangan menggunakan sensor ultrasonik US-020.

---
---

## BAGIAN B: SKRIP VIDEO PRESENTASI (TARGET DURASI: 4–5 MENIT)

> **Aturan Video:** Durasi **2–7 menit**, tidak on-site, wajib ada **perkenalan + identitas** di awal, lalu **Latar Belakang**, **Penjelasan PID pada Aktuator**, dan **Pengujian Alat/Komponen Real** (plus bonus singkat simulasi Webots).

### 1. Pembukaan & Perkenalan (`0:00 – 0:35` | ~35 detik)
* **Visual:** Tampilkan wajah anggota kelompok (atau slide pembuka berisi Judul Proyek, Nomor Kelompok, Nama Lengkap, dan NIM).
* **Narasi:**
  > "Halo, selamat pagi/siang/sore Bapak/Ibu dosen dan teman-teman. Kami dari Kelompok `[Nomor Kelompok]` mata kuliah Sistem Kendali Mekanik. Perkenalkan saya `[Nama Lengkap, NIM]`, bersama rekan saya `[Nama Lengkap 2, NIM 2]` dan `[Nama Lengkap 3, NIM 3]`. Pada video laporan akhir ini, kami akan mempresentasikan proyek kami yaitu **Robot Self-Balancing 3-Layer Berbasis Kendali PID**."

### 2. Latar Belakang (`0:35 – 1:15` | ~40 detik)
* **Visual:** Tampilkan foto/video robot fisik tampak dekat & diagram singkat konsep *inverted pendulum*.
* **Narasi:**
  > "Robot *self-balancing* roda dua adalah penerapan nyata dari sistem *inverted pendulum*, yaitu sistem yang secara alami tidak stabil dan akan jatuh akibat gravitasi jika tidak dikendalikan. Tujuan proyek ini adalah merancang robot 3-layer menggunakan Arduino Pro Mini, sensor IMU MPU-6050, driver motor DRV8833, dua motor DC N20, serta sensor ultrasonik US-020, agar robot mampu berdiri tegak secara otomatis, menahan gangguan, dan menghindari halangan."

### 3. Penjelasan PID pada Aktuator (`1:15 – 2:45` | ~90 detik)
* **Visual:** Tampilkan blok diagram lup tertutup, rumus PID, dan potongan kode/grafik `pid_response.png` dari Webots.
* **Narasi:**
  > "Inti dari kestabilan robot ini adalah **kendali PID pada aktuator motor DC**.
  > Pertama, sensor MPU-6050 membaca sudut kemiringan (*pitch*) robot secara *real-time*. Sudut ini dibandingkan dengan *setpoint* $0^\circ$ untuk menghasilkan nilai *error*.
  > Selanjutnya, mikrokontroler menghitung tiga komponen PID untuk menghasilkan sinyal kecepatan atau PWM ke driver DRV8833 dan kedua motor N20:
  > - **Proportional ($K_p$):** memberikan dorongan motor sebanding dengan besar kemiringan. Jika robot condong ke depan, motor langsung berputar maju untuk menangkap pusat massa.
  > - **Integral ($K_i$):** mengakumulasi *error* sudut dari waktu ke waktu untuk menghilangkan kemiringan statis (*steady-state error*), dilengkapi *anti-windup* agar tidak meluap saat robot jatuh.
  > - **Derivative ($K_d$):** memanfaatkan pembacaan kecepatan sudut dari giroskop untuk meredam laju jatuh dan mengurangi osilasi agar robot tidak bergetar berlebihan.
  >
  > Hasil penjumlahan sinyal P, I, dan D inilah yang menentukan arah putaran dan besar kecepatan aktuator motor secara *real-time*."

### 4. Pengujian Alat/Komponen Real + Validasi Simulasi (`2:45 – 4:30` | ~105 detik)
* **Visual:**
  1. *(Utama — wajib ada!)* Rekaman kamera langsung **komponen & alat real**: tunjukkan susunan 3-layer (motor N20 + DRV8833 di bawah, Arduino Pro Mini + MPU-6050 di tengah, US-020 + baterai 18650 di atas), tunjukkan Serial Monitor pembacaan MPU-6050 / respons putaran motor saat bodi dimiringkan ke depan dan belakang, lalu uji keseimbangan di lantai.
  2. *(Nilai tambah — ~20–30 detik)* Screen recording singkat **simulasi Webots**: tunjukkan robot menyeimbangkan diri saat didorong (`Alt + Klik Kiri`) dan mundur saat ada halangan di depan sensor US-020, lalu tunjukkan grafik respons PID (`pid_response.png`).
* **Narasi:**
  > "Sekarang kita masuk ke tahap pengujian alat dan komponen real.
  > Di sini terlihat susunan mekanik 3-layer: pada layer bawah terdapat dua motor N20 dan driver DRV8833, layer tengah berisi Arduino Pro Mini dan sensor MPU-6050, dan layer atas berisi baterai 18650 serta sensor ultrasonik US-020.
  > Pertama, saat bodi dimiringkan ke depan, sensor MPU-6050 membaca sudut positif dan aktuator motor langsung berputar maju; sebaliknya saat miring ke belakang, motor berputar mundur. Ini membuktikan arah kendali PID pada aktuator sudah benar.
  > Berikutnya adalah pengujian keseimbangan secara langsung di permukaan datar `[jelaskan hasil aktual alat kalian: apakah sudah stabil, berapa lama bertahan, atau kendala tuning yang ditemui]`.
  > Sebagai validasi tambahan, kami juga membangun simulasi fisika 3D-nya di Webots dengan dimensi dan massa yang sama. Terlihat pada simulasi dan grafik respons PID, saat diberi gangguan dorongan, sudut *pitch* segera kembali menuju $0^\circ$, dan saat sensor US-020 mendeteksi halangan di bawah 30 cm, robot mundur dengan stabil."

### 5. Penutup (`4:30 – 4:50` | ~20 detik)
* **Visual:** Slide penutup / wajah anggota kelompok.
* **Narasi:**
  > "Demikian presentasi laporan akhir proyek Robot Self-Balancing Berbasis PID dari Kelompok `[Nomor Kelompok]`. Terima kasih atas perhatiannya, sampai jumpa."
