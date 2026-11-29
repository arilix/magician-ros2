# Dokumentasi Lengkap — Dobot Magician + ROS 2

Dokumen ini mencakup semuanya: tujuan proyek, perangkat keras, arsitektur, instalasi, cara menjalankan, UI monitor
dan kontrol, mode aman, referensi topik/service/action, daftar perubahan, hasil uji, masalah yang ditemui beserta
solusinya, dan batasan yang masih ada.

- Ringkasan singkat: [`README.md`](../README.md)
- Langkah demi langkah: [`PANDUAN_DOBOT.md`](PANDUAN_DOBOT.md)
- README asli repo (dokumentasi upstream, utuh): [`UPSTREAM_README.md`](UPSTREAM_README.md)
- Tutorial simulasi dan visualisasi: [`TUTORIAL_SIMULATION_AND_VISUALIZATION.md`](TUTORIAL_SIMULATION_AND_VISUALIZATION.md)
- README per paket (tetap di foldernya masing-masing): `dobot_real_control/README.md`, `dobot_visualization_tools_v2/README.md`, `dobot_gazebo/README.md`,
  `dobot_hand_teleop/README.md`

## Daftar isi

1. [Tentang proyek](#1-tentang-proyek)
2. [Perangkat keras dan lingkungan](#2-perangkat-keras-dan-lingkungan)
3. [Arsitektur](#3-arsitektur)
4. [Instalasi dari nol](#4-instalasi-dari-nol)
5. [Menjalankan robot asli](#5-menjalankan-robot-asli)
6. [UI monitor dan kontrol](#6-ui-monitor-dan-kontrol)
7. [Gripper dan suction cup (pneumatik)](#7-gripper-dan-suction-cup-pneumatik)
8. [Mode aman](#8-mode-aman)
9. [Cara lain menggerakkan robot](#9-cara-lain-menggerakkan-robot)
10. [Referensi topik, service, action, parameter](#10-referensi-topik-service-action-parameter)
11. [Daftar perubahan pada fork ini](#11-daftar-perubahan-pada-fork-ini)
12. [Pengujian dan status verifikasi](#12-pengujian-dan-status-verifikasi)
13. [Troubleshooting](#13-troubleshooting)
14. [Batasan yang diketahui](#14-batasan-yang-diketahui)
15. [Struktur direktori](#15-struktur-direktori)
16. [Lisensi dan atribusi](#16-lisensi-dan-atribusi)

---

## 1. Tentang proyek

Proyek ini adalah stack kontrol **ROS 2 Humble** untuk lengan robot **Dobot Magician** (4 derajat kebebasan plus
gripper pneumatik). Repo ini adalah fork dari [`jkaniuka/magician_ros2`](https://github.com/jkaniuka/magician_ros2)
(lisensi MIT) lewat [`yani-rl-ai/magician_ros2`](https://github.com/yani-rl-ai/magician_ros2).

Isi fork ini, di atas stack upstream:

| Paket / berkas | Fungsi |
|---|---|
| `dobot_gazebo` | Simulasi Gazebo Fortress dengan `ros2_control`, digerakkan slider rqt, plus GUI matriks FK |
| `dobot_visualization_tools_v2` | Monitor forward kinematics dengan mesh URDF, rumus langsung, cross-check, dan **reachable region** di RViz (v2: flange, v3: ujung gripper, dipotong di meja) |
| `dobot_hand_teleop` | Teleoperasi pose tangan (MediaPipe + webcam) untuk robot simulasi, dengan kubus 20 mm untuk diambil |
| `dobot_real_control` | Slider rqt dan slider gripper untuk **robot asli** lewat action server PTP, dengan mode aman |
| `dobot_driver/dobot_driver/port.py` | Mencari port serial robot bila bukan `/dev/ttyUSB0` |

Pekerjaan pada sesi ini menambahkan: panel kontrol langsung di jendela monitor (slider sendi, gripper, suction,
tombol motion dan STOP), tema terang/gelap, layanan gripper setengah langkah, dan perbaikan lingkungan agar stack bisa
berjalan di mesin ini. Rinciannya ada di [bagian 11](#11-daftar-perubahan-pada-fork-ini).

---

## 2. Perangkat keras dan lingkungan

### Perangkat keras

| Komponen | Keterangan |
|---|---|
| Robot | Dobot Magician dengan gripper pneumatik di ujung lengan |
| Koneksi | USB, chip Silicon Labs CP210x (`ID 10c4:ea60`), muncul sebagai `/dev/ttyUSB*` |
| Komputer | Laptop Ubuntu 22.04.5 LTS, kernel Linux 6.8 |
| Catu daya | Adaptor bawaan robot |

### Perangkat lunak yang dipakai di mesin ini

| Komponen | Versi / catatan |
|---|---|
| OS | Ubuntu 22.04.5 LTS |
| ROS | ROS 2 Humble (`/opt/ros/humble`) |
| Python | 3.10.12 |
| NumPy | 2.2.6 di pip user (dibutuhkan paket lain), **NumPy 1.26.4 terpisah** untuk ROS (lihat bagian 4) |
| pyserial | 3.5 |
| GUI | PyQt5, PyOpenGL, RViz2, rqt |

### Catatan fisik penting

- Tool yang terpasang harus sesuai variabel `MAGICIAN_TOOL`: `none`, `pen`, `suction_cup`, `gripper`,
  `extended_gripper`. Di mesin ini dipakai `gripper`.
- Gripper dan suction cup memakai pompa udara yang sama. Gripper hanya punya dua keadaan (buka/tutup) dan **tidak ada
  sensor posisi rahang**. Suction cup juga hanya hidup/mati.
- Encoder di basis bersifat inkremental: setelah robot dinyalakan, ia tidak tahu posisi aslinya. **Homing wajib**
  dijalankan pertama kali.

---

## 3. Arsitektur

### Paket stack upstream

| Paket | Fungsi |
|---|---|
| `dobot_bringup` | Launch file dan konfigurasi parameter (YAML) |
| `dobot_control_panel` | Plugin RQT untuk mengontrol robot (jog, parameter, end effector) |
| `dobot_demos` | Skrip contoh: gripper, suction, homing, point-to-point, pick-and-place |
| `dobot_description` | URDF Dobot Magician dengan mesh |
| `dobot_diagnostics` | Agregasi dan analisis status alarm |
| `dobot_driver` | Antarmuka Python tingkat rendah lewat port serial |
| `dobot_end_effector` | Service server untuk gripper dan suction cup |
| `dobot_homing` | Prosedur homing motor stepper |
| `dobot_kinematics` | Kinematika maju/mundur untuk memvalidasi trajektori |
| `dobot_motion` | Action server gerak (PTP interpolasi sendi / linear) |
| `dobot_msgs` | Definisi pesan, service, action |
| `dobot_state_updater` | Node yang rutin membaca status robot (sudut sendi, posisi TCP, alarm) |
| `dobot_visualization_tools` | Marker RViz (trajektori, jangkauan, FOV kamera, marker interaktif) |

### Alur kontrol untuk robot asli

```
Jendela monitor (bar slider)  ─┐
rqt joint sliders             ─┴─ /arm_controller/joint_trajectory ─> arm_bridge ─ /PTP_action (MOVJ_ANGLE, derajat) ─> PTP server ─> robot
Jendela monitor / rqt         <─ /arm_controller/controller_state ─ arm_bridge <──── /joint_states (robot asli, 20 Hz)
Monitor + RViz                <──── /joint_states ───────────────────────────────────────────────────────────── robot

Gripper (slider monitor) ─ /dobot_gripper_service atau /dobot_gripper_move_service ─> gripper_server ─> robot
Suction (slider monitor) ─ /dobot_suction_cup_service ─────────────────────────────> suction_cup_server ─> robot
```

`arm_bridge` (paket `dobot_real_control`) berperan sebagai "controller palsu" untuk rqt dan monitor. Ia menerjemahkan
posisi slider menjadi goal `/PTP_action` dengan lapisan pengaman (lihat [bagian 8](#8-mode-aman)). Semua kontrol dari
jendela monitor melewati jalur yang sama dengan slider rqt, sehingga batas aman, batas meja, dan batas kecepatan
tetap berlaku.

### Konvensi sudut J3

- Di URDF, rqt, dan monitor, **J3 relatif terhadap J2** (`J3 = θ3 − J2`).
- API Dobot memakai **θ3 = J2 + J3** (absolut dari horizontal). Bridge mengonversinya.
- TCP driver adalah ujung forearm (flange tanpa offset). Monitor v3 memakai **ujung gripper**, 104,8 mm di bawah flange.
  Selisih sekitar (60, 0, −104,8) mm pada panel cross-check itu normal.

---

## 4. Instalasi dari nol

Semua langkah ini sudah dikerjakan di mesin ini. Berikut urutan lengkapnya supaya bisa diulang.

### 4.1 Prasyarat

- Ubuntu 22.04 dengan ROS 2 Humble, versi **Desktop Install** (`sudo apt install ros-humble-desktop`).
- User ada di grup `dialout` agar bisa membuka port serial tanpa `sudo`:
  ```bash
  id -nG                                  # pastikan ada "dialout"
  sudo usermod -a -G dialout $USER        # bila belum, lalu logout/login ulang
  ```

### 4.2 Clone repo

```bash
cd ~/Documents/Dobot
git clone https://github.com/yani-rl-ai/magician_ros2.git
```

### 4.3 Paket apt

```bash
sudo apt install -y \
  ros-humble-tf-transformations ros-humble-diagnostic-aggregator ros-humble-rqt-robot-monitor \
  ros-humble-rqt-joint-trajectory-controller ros-humble-joint-state-publisher-gui python3-pykdl
```

| Paket | Dibutuhkan oleh |
|---|---|
| `ros-humble-tf-transformations` | `PTP_server`, `trajectory_validator_server` (error `No module named 'tf_transformations'` bila tidak ada) |
| `ros-humble-rqt-joint-trajectory-controller` | Slider rqt untuk robot asli |
| `ros-humble-diagnostic-aggregator`, `ros-humble-rqt-robot-monitor` | Tampilan diagnostik alarm (tidak wajib) |
| `ros-humble-joint-state-publisher-gui` | Visualisasi tanpa robot |
| `python3-pykdl` | Kinematika |

### 4.4 Paket Python (terpisah dari pip user)

**Masalah:** pip user di mesin ini memiliki NumPy 2.2.6 (dipakai `mediapipe`). `tf_transformations` memakai
`np.maximum_sctype` yang dihapus di NumPy 2.0, sehingga `PTP_server` dan `trajectory_validator_server` gagal start.

**Solusi:** NumPy 1.26.4 dan dependensi lain dipasang di folder sendiri, lalu `PYTHONPATH` diarahkan ke sana lewat
`env.sh`. Pip user tidak diubah.

```bash
pip3 install --user --no-deps transforms3d==0.4.1
pip3 install --target ~/Documents/Dobot/np126 numpy==1.26.4
pip3 install --target ~/Documents/Dobot/np126 --no-deps pybullet PyOpenGL
```

| Paket | Alasan |
|---|---|
| `numpy==1.26.4` | Kompatibel dengan `tf_transformations` |
| `transforms3d==0.4.1` | Versi apt 0.3.1 tidak cocok dengan NumPy baru |
| `pybullet` | Dibutuhkan `trajectory_validator_server` (deteksi tabrakan) |
| `PyOpenGL` | Dibutuhkan monitor untuk tampilan 3D (error `No module named 'OpenGL'`) |

### 4.5 Build

```bash
cd ~/Documents/Dobot/magician_ros2
source /opt/ros/humble/setup.bash
colcon build --packages-select \
  dobot_msgs dobot_driver dobot_bringup dobot_motion dobot_homing dobot_state_updater dobot_kinematics \
  dobot_end_effector dobot_diagnostics dobot_description dobot_real_control dobot_visualization_tools_v2
```

Setelah mengubah `dobot_msgs` (misalnya menambah service), build ulang `dobot_msgs` dan paket yang memakainya.

### 4.6 File lingkungan `env.sh`

Letakkan di `~/Documents/Dobot/env.sh`:

```bash
#!/bin/bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
export MAGICIAN_TOOL=gripper          # none | pen | suction_cup | gripper | extended_gripper
# export DOBOT_PORT=/dev/ttyUSB1      # hanya jika ada lebih dari satu /dev/ttyUSB*
source /opt/ros/humble/setup.bash
source /home/arilix/Documents/Dobot/magician_ros2/install/setup.bash
export PYTHONPATH=/home/arilix/Documents/Dobot/np126:$PYTHONPATH
```

Pakai di setiap terminal baru:

```bash
source ~/Documents/Dobot/env.sh
```

`ROS_LOCALHOST_ONLY=1` **wajib** untuk launch robot asli. Tanpa itu, komputer lain di jaringan bisa mengirim
`/arm_controller/joint_trajectory` dan menggerakkan robot; launch file menolak berjalan tanpanya.

---

## 5. Menjalankan robot asli

### 5.1 Persiapan fisik

1. Colok USB robot langsung ke port laptop (jangan lewat hub), lalu nyalakan robot.
2. Kosongkan area kerja lengan.
3. Jangan menarik lengan dengan tangan (tombol unlock) saat mode gerak aktif; lengan akan kembali ke nilai slider.

### 5.2 Cek koneksi USB

```bash
ls /dev/ttyUSB*
lsusb | grep -i silicon
journalctl -k --since "-2min" | grep -E "cp210x|disconnect"
```

Bila ada `USB disconnect` berulang, atasi dulu penyebabnya (lihat [bagian 13](#13-troubleshooting)).

### 5.3 Launch

```bash
source ~/Documents/Dobot/env.sh
ros2 launch dobot_real_control real_robot_sliders.launch.py          # mode baca saja, robot TIDAK bergerak
ros2 launch dobot_real_control real_robot_sliders.launch.py motion:=true   # gerak langsung aktif
```

Yang terbuka: **monitor FK / dashboard** (dengan kontrol) dan **RViz**. rqt hanya terbuka dengan `rqt:=true`; bila rqt dan dashboard
dipakai bersamaan, nilai slider rqt yang lama bisa terbaca bridge sebagai perintah (mis. J2 turun sendiri ke batas bawah). Bringup stack (driver, PTP server,
homing, validator, state updater, gripper, suction, diagnostik) ikut dijalankan karena `bringup:=true` secara default.

Argumen launch:

| Argumen | Default | Arti |
|---|---|---|
| `motion` | `false` | Aktifkan gerak saat start |
| `velocity_ratio` | `0.3` | Kecepatan tertinggi (0,01 sampai 1) |
| `clearance` | `15.0` | Jarak minimum ujung gripper di atas meja (mm) |
| `tool` | `gripper` | Nilai `MAGICIAN_TOOL` |
| `rqt` | `false` | Buka juga slider rqt (dashboard sudah bisa menggerakkan robot, jadi rqt tidak perlu) |
| `rviz`, `region` | `true` | Buka RViz, publikasikan reachable region |
| `bringup` | `true` | Jalankan stack bringup juga |
| `allow_network` | `false` | Izinkan tanpa `ROS_LOCALHOST_ONLY` (tidak disarankan) |
| `safety_config` | (bawaan) | YAML batas aman lain |

### 5.4 Urutan aman pada gerakan pertama

1. Cek status: `ros2 topic echo --once /arm_bridge/status`. Harus berisi `alarms=[]` dan `protection=ready`.
2. Baca posisi: `ros2 topic echo --once /joint_states --field position`.
3. **Homing** bila robot baru dinyalakan (pose terlipat). Lengan bergerak ke (150, 0, 100) mm:
   ```bash
   ros2 service call /dobot_homing_service dobot_msgs/srv/ExecuteHomingProcedure
   ```
4. Aktifkan gerak: toggle **Motion** di monitor (menyalakan memakai dialog konfirmasi), atau
   ```bash
   ros2 service call /arm_bridge/enable std_srvs/srv/SetBool "{data: true}"
   ```
   Service ini menolak bila ada alarm, pose di luar rentang validator, `/PTP_action` tidak ada, atau
   `no fresh /joint_states from the robot` (koneksi USB putus).
5. Gerakkan **satu sendi, sedikit, dan pelan**.

### 5.5 Berhenti

- Tombol **STOP** di monitor, atau
  ```bash
  ros2 service call /arm_bridge/stop std_srvs/srv/Trigger
  ```
  (membatalkan goal yang berjalan dan mematikan mode gerak).
- Atau matikan saklar robot.
- Menutup stack: `Ctrl+C` di terminal launch, lalu periksa proses sisa:
  ```bash
  pgrep -af "homing_server|trajectory_validator|PTP_server|state_publisher|gripper_server|suction_cup_server"
  ```
  Hentikan sisanya dengan `kill <pid>` sebelum launch ulang, karena proses sisa memegang port serial.

---

## 5a. Simulasi tanpa robot

Untuk mencoba dashboard saat tidak di lab:

1. **Robot palsu** (`dobot_real_control/test/fake_dobot.py`) menyediakan `/joint_states`, `/dobot_alarms`, `/PTP_action`, layanan gripper
   penuh, layanan gripper sebagian (`/dobot_gripper_move_service`), dan layanan suction. Perubahan pada fork ini menambahkan dua layanan
   terakhir. Parameter: `initial` (θ1, θ2, θ3 absolut, θ4 dalam derajat), `alarms` (jangan diberi `[]`, hilangkan saja), `reject`, `grip_initial`.
   ```bash
   python3 dobot_real_control/test/fake_dobot.py --ros-args -p initial:="[0.0, 20.0, 30.0, 0.0]"
   ros2 launch dobot_real_control real_robot_sliders.launch.py bringup:=false
   ```
   Lalu nyalakan toggle **Motion** di dashboard dan seret bar. Gerak lewat `arm_bridge` dengan batas yang sama seperti robot asli.
2. **Hanya melihat model 3D**: `ros2 launch dobot_description display.launch.py DOF:=4 tool:=gripper gui:=true` (RViz + slider
   `joint_state_publisher_gui`; tidak memakai batas aman).
3. **Dashboard baca-saja** terhadap sumber apa pun yang memublikasikan `/joint_states`:
   `ros2 run dobot_visualization_tools_v2 dobot_fk_monitor --ros-args -p tcp_from_gripper:=true -p show_region:=true`.

Diuji dengan robot palsu: seretan bar J1 ke 30° menghasilkan 29,81°; seretan melewati ujung bar berhenti di **88,0°** (batas aman),
dan goal tercatat di log robot palsu. Robot palsu tidak punya batas mekanik, suara motor, atau sensor, sehingga tidak membuktikan
apa pun tentang unit fisik. Gazebo (`dobot_gazebo`) belum disiapkan di mesin ini (paket `ros_gz` dan `gz_ros2_control` tidak terpasang).

## 6. UI monitor dan kontrol

Jendela **Dobot Magician · Forward Kinematics** (paket `dobot_visualization_tools_v2`, node `dobot_fk_monitor`).
Bila dijalankan dengan `control:=true` (otomatis dari `real_robot_sliders.launch.py`), jendela ini juga bisa
menggerakkan robot. Tanpa `control`, ia murni pembaca dan tidak pernah mengirim perintah.

### 6.1 Tata letak

Tiga kolom yang mengisi seluruh jendela dari atas sampai bawah, tanpa strip kosong dan tanpa scroll pada layar 1080p
(tinggi tiap kartu dibagi sesuai isinya; scroll hanya muncul bila layar jauh lebih kecil).

| Area | Isi |
|---|---|
| Header | Judul, lencana **LIVE n Hz / NO DATA / FROZEN**, tombol **Freeze**, **Set reference**, tombol **Parameters** (membuka sidebar), dan toggle **Light / Dark** |
| Kolom kiri | Kartu **Joints** (J1–J4, plus Gripper dan Suction bila kontrol aktif), kartu **Control** (ringkas, satu baris), kartu **TCP position** (X, Y, Z, r, plus nilai Gripper dalam % dan Suction ON/OFF bila kontrol aktif) |
| Kolom tengah | **Rumus FK** dengan nilai langsung (①–⑤ kinematika; ⑥ pneumatik bila kontrol aktif) dan kartu **matriks transformasi** |
| Kolom kanan | **Side view** (bidang ρ–z), **Top view** (bidang x–y) dengan model robot dari mesh URDF dan reachable region, dan panel **Cross-check** (FK vs topik driver vs rantai URDF) |
| **Sidebar** Parameters & connection | Tersembunyi secara default dan tidak memakai ruang; tombol **Parameters** di header membukanya sebagai panel selebar 360 px di kanan. Isi, per bagian: *Arm geometry* (L1, L2, H, dx, dz), *Joints* (mode J3, satuan, preset batas), *Connection* (topik sendi, topik TCP, nama sendi, Apply topics), *Display* (jejak TCP, region) |

Agar tidak ada ruang terbuang: baris-baris di kartu Joints dan TCP membagi tinggi kartunya, dan jarak antarbaris pada rumus FK
menyesuaikan diri (lebih longgar bila bagian ⑥ tidak ada) supaya kartunya selalu terisi. Jejak TCP dan reachable region dapat disembunyikan.

### 6.2 Kartu Joints

Setiap baris sendi menampilkan nilai (derajat dan radian), panah naik/turun, selisih dari referensi, kecepatan, dan
bar **Position within limits** (rentang batas sendi dengan tanda nol).

**Bar itu adalah slider.** Seret bulatan untuk menggerakkan sendi:

- Aktif hanya bila **motion ON**, jendela berlangganan `joint_states`, dan preset batas adalah `URDF`.
  Di luar itu bar bersifat baca saja.
- Saat diseret, bar menampilkan target dan cincin kecil di posisi asli robot.
- Perintah dikirim sampai sekitar 16 kali per detik saat diseret, dan sekali lagi saat dilepas.
- Target dijepit ke batas sendi dari URDF (yaitu batas aman), lalu `arm_bridge` menjepitnya lagi.
- Robot bergerak pelan (kecepatan dibatasi); seretan jauh terasa lambat.

Dua baris tambahan muncul bila kontrol aktif: **Gripper** dan **Suction** (lihat [bagian 7](#7-gripper-dan-suction-cup-pneumatik)).

### 6.2a Perbedaan J2 dan J3

Keduanya bergerak di bidang vertikal yang sama, sehingga angkanya tampak mirip, tetapi sendinya berbeda:

| | J2 | J3 |
|---|---|---|
| Bagian | Lengan belakang (bahu), panjang L1 = 135 mm | Lengan depan (siku), panjang L2 = 147 mm |
| Diukur dari | **Vertikal** | **Relatif terhadap J2** di monitor/URDF (`J3 = θ3 − J2`); API Dobot memakai θ3 absolut dari horizontal |
| Efek | Memutar seluruh lengan: jangkauan dan tinggi | Menekuk siku: mengubah arah lengan depan |
| Rentang aman | 2° … 83° | −13° … 68° (θ3 = J2 + J3: −8° … 68°) |

Dari rumus di monitor: `ρ = L1·sin(J2) + L2·cos(θ3) + dx` dan `z = H + L1·cos(J2) − L2·sin(θ3) + dz`. J2 yang
membesar mencondongkan lengan belakang ke depan. θ3 yang membesar mengarahkan lengan depan ke bawah. Karena J3 relatif,
mengubah J2 sendirian di tampilan relatif ikut memutar lengan depan; untuk mengangkat lengan sambil menjaga
arah lengan depan tetap, J2 dan J3 harus diubah bersama (θ3 tetap).

### 6.2b Nilai pneumatik di kartu TCP dan di rumus

Bila kontrol aktif, nilai pneumatik tampil di tiga tempat (semuanya perkiraan dari **perintah terakhir**, bukan hasil ukur):

| Tempat | Isi |
|---|---|
| Baris Gripper/Suction di kartu **Joints** | Slider dan teks perintah terakhir dengan jamnya |
| Baris Gripper (%) dan Suction (ON/OFF) di kartu **TCP position** | Angka besar seperti X, Y, Z; `—` bila belum ada perintah |
| Bagian **⑥ Pneumatics** di kartu **Forward-kinematics formulas** | `g` = bukaan gripper 0 % (tertutup) … 100 % (terbuka); untuk gerak sebagian, rumus waktu pulsa `t_pulse = |Δg|·T_full`, misalnya `0.40·0.50 s = 0.20 s`; lalu `g = 40 % (estimated)` dan `suction = ON/OFF` |

### 6.3 Kartu Control

Satu baris status dan dua tombol:

- Status: `Motion ON · following J1,J2,J3,J4,gripper · goal idle`. Bila ada alarm, tampil `ALARMS [...]` berwarna
  merah. Bila motion mati: `Motion OFF (read only)`. Bila bridge tidak terdengar:
  `arm_bridge: no status (is the real_robot_sliders launch running?)`.
- Toggle **Motion** (Disable / Enable). Saat diubah ke Enable, muncul dialog konfirmasi: area sekitar lengan harus kosong
  dan lengan harus di dalam rentang aman (homing sudah dilakukan).
- **STOP** (merah): membatalkan goal dan mematikan mode gerak.
- Pesan tambahan hanya muncul bila perintah **ditolak** (misalnya `motion ON refused: ...`). Perintah yang berhasil
  tidak menampilkan teks.

### 6.4 Bagaimana perintah sampai ke robot

Monitor memublikasikan `trajectory_msgs/JointTrajectory` ke `/arm_controller/joint_trajectory` dengan 5 sendi
(`magician_joint_1..4` dan `magician_joint_prismatic_l`). `arm_bridge` hanya mengikuti slider yang **cocok dengan pose
robot** atau yang **sudah digerakkan**; nilai lama yang jauh dari robot diabaikan agar lengan tidak melompat.
Karena itu monitor mengirim dalam dua fase:

1. **Sinkronisasi (0,3 detik):** mempublikasikan pose robot saat ini, supaya bridge menganggap semua slider "cocok".
2. **Burst (1,6 detik, 10 Hz):** mengulang target. Bridge baru mengirim goal setelah nilai diam sekitar 0,25 detik.

Target baru yang datang saat burst masih berjalan tidak mengulang fase sinkronisasi. Target dihitung dari target
sebelumnya selama masih berjalan, lalu dari pose sekarang. Konstanta ada di `monitor.py`: `SYNC_S`, `BURST_S`,
`BURST_PERIOD_MS`.

### 6.6 Tema terang dan gelap

- Toggle **Light / Dark** di kanan atas (biru = Dark). Pilihan disimpan lewat `QSettings('dobot_tools', 'fk_monitor')`
  (kunci `mode`) dan dipakai pada sesi berikutnya. Bawaan: gelap.
- Saat diganti, jendela dibuat ulang (berkedip sebentar). Model robot dan status Freeze dipertahankan.
- Gaya: permukaan netral, satu warna aksen biru, warna hanya untuk arti tertentu (batas, alarm, hidup/mati data).
  Tidak ada warna pelangi per sendi, efek neon, atau huruf kapital berspasi.
- Semua warna ada di `theme.py` (`PALETTES['dark']` dan `PALETTES['light']`); `set_mode()` menulis ulang atribut modul.

### 6.7 Menjalankan monitor sendiri

Dari launch utama monitor sudah ikut. Untuk menjalankannya terpisah (mis. setelah mengubah kodenya):

```bash
source ~/Documents/Dobot/env.sh
ros2 run dobot_visualization_tools_v2 dobot_fk_monitor --ros-args \
  -r __node:=dobot_fk_monitor_v3 -p tcp_from_gripper:=true -p show_region:=true -p control:=true
```

Parameter node monitor:

| Parameter | Default | Arti |
|---|---|---|
| `joint_topic` | `joint_states` | Topik sendi |
| `tcp_topic` | `dobot_TCP` | TCP dari driver (untuk cross-check) |
| `joint_names` | kosong | Nama sendi, kosong = otomatis |
| `joint_units` | `rad` | Satuan sendi |
| `j3_mode` | relatif | Konvensi J3 |
| `base_frame`, `tcp_frame` | `magician_base_link`, `magician_link_gripper_core` | Frame URDF |
| `tcp_from_gripper` | `false` | TCP = titik terendah gripper (v3) |
| `show_region` | `false` | Gambar reachable region |
| `ground_margin_mm` | `0.0` | Jarak ekstra di atas meja |
| `l1`, `l2`, `h`, `dx`, `dz` | dari `ArmParams` | Parameter lengan |
| `control` | `false` | Aktifkan kontrol robot asli |
| `gripper_full_stroke_s` | `0.5` | Waktu pompa untuk satu langkah gripper penuh (detik) |

### 6.8 Pemuatan model robot

Monitor berlangganan `/robot_description` yang bersifat *latched*. Pelanggan yang datang belakangan kadang tidak
menerima pesan itu. Karena itu jendela berlangganan ulang **setiap 4 detik** sampai model diterima; log mencatat
`no /robot_description yet: subscribing again`, lalu `robot description received` dan `robot model loaded: 8 meshes`.
Selama menunggu, tampil teks "Loading robot model …" dan batas sendi sementara memakai nilai bawaan stack.

---

## 7. Gripper dan suction cup (pneumatik)

Keduanya memakai pompa udara dan **tidak punya sensor**. Teks dan posisi slider selalu menunjukkan **perintah
terakhir**, bukan keadaan terukur. Kalau rahang atau pompa diubah dari tempat lain, slider tidak ikut berubah.

### 7.1 Slider Gripper (kontinu, perkiraan)

Seret bulatan lalu lepas di mana saja antara **Closed** dan **Open**:

| Posisi dilepas | Tindakan |
|---|---|
| ≥ 97% | Buka penuh (`/dobot_gripper_service`, `open`) |
| ≤ 3% | Tutup penuh (`/dobot_gripper_service`, `close`) |
| Di antaranya | Pulsa berwaktu (`/dobot_gripper_move_service`): pompa menyala selama `|selisih| × gripper_full_stroke_s`, lalu mati |
| Selisih < 3% dari perkiraan sekarang | Diabaikan |

Posisi di antara adalah **perkiraan berbasis waktu**, dihitung dari posisi perkiraan terakhir:

- Bila posisi belum diketahui (belum ada perintah), gripper **menutup penuh dulu** sebagai acuan, lalu membuka
  sebagian sesuai target.
- Teks menampilkan, misalnya, `about 40 % open (estimated) at 18:52:39`.
- Perkiraan meleset bila rahang menjepit benda, terhalang, atau diubah di luar jendela. Buka atau tutup penuh untuk
  mereset acuan.
- Nilai `gripper_full_stroke_s` bawaan 0,5 detik adalah tebakan dari latensi di kode `gripper_server`. Kalau 50%
  terlihat jauh dari separuh, sesuaikan: `-p gripper_full_stroke_s:=0.35`.
- Bergantung pada asumsi bahwa rahang tetap di tempat setelah pompa dimatikan. **Asumsi ini belum diverifikasi.**

Gripper memakai layanan langsung, sehingga **berfungsi walau motion mati**. Tidak bentrok dengan slider gripper di
`arm_bridge`, karena monitor tidak mengubah nilai sendi gripper pada pesan trajektori (dikirim sama dengan nilai
sekarang).

### 7.2 Toggle Suction (Off / On)

Klik toggle **Off / On** di baris Suction (kartu Joints); tiap klik membalik keadaannya. Memanggil `/dobot_suction_cup_service`.
Abu-abu di tengah = belum ada perintah. Layanan ini hanya
menerima `enable_suction` true/false, jadi **kekuatan hisap tidak bisa diatur**. Pakai hanya bila tool suction
terpasang (`MAGICIAN_TOOL=suction_cup`).

### 7.2a Kenapa gripper kadang menutup sendiri setelah dibuka sebagian (sudah diperbaiki)

`arm_bridge` punya logika bawaan: slider gripper adalah saklar buka/tutup dengan zona mati (di atas 10 mm = open, di bawah
3,5 mm = close), dan ia membandingkan perintah terakhirnya dengan posisi rahang. Saat dashboard membuka gripper sebagian
sampai lewat separuh, bridge membaca rahang sebagai "open" padahal masih menyimpan perintah "close", lalu **mengirim CLOSE
sendiri**. Terbukti di simulasi: setiap geseran sebagian ke arah buka diikuti log `gripper CLOSE` dari bridge.

Perbaikan: parameter `gripper_slider` pada `arm_bridge` (default `true`, perilaku lama). `real_robot_sliders.launch.py`
mengaturnya `false` kecuali `rqt:=true`, sehingga dashboard memegang pneumatik sendiri. Setelah itu log bridge tidak lagi
memuat perintah gripper. **Pada robot fisik** penyebabnya bisa berbeda (pompa langsung dimatikan setelah dorongan sehingga
rahang mengendur); itu belum diuji.

### 7.3 Layanan terkait

| Layanan | Tipe | Isi |
|---|---|---|
| `/dobot_gripper_service` | `dobot_msgs/srv/GripperControl` | `gripper_state` (`open`/`close`), `keep_compressor_running` (bool) |
| `/dobot_gripper_move_service` | `dobot_msgs/srv/GripperMove` *(baru)* | `direction` (`open`/`close`), `duration_s` (0,02 sampai 1,0) |
| `/dobot_suction_cup_service` | `dobot_msgs/srv/SuctionCupControl` | `enable_suction` (bool) |

Perilaku `GripperControl`: menyalakan pompa, menunggu 0,5 detik, lalu bila `keep_compressor_running` false pompa
dimatikan. `GripperMove`: menyalakan pompa ke satu arah selama `duration_s`, lalu mematikannya. Konvensi driver:
`set_end_effector_gripper(enable, state)` dengan `state=True` untuk menutup.

Contoh dari terminal:

```bash
ros2 service call /dobot_gripper_service dobot_msgs/srv/GripperControl "{gripper_state: 'open', keep_compressor_running: false}"
ros2 service call /dobot_gripper_move_service dobot_msgs/srv/GripperMove "{direction: 'open', duration_s: 0.2}"
ros2 service call /dobot_suction_cup_service dobot_msgs/srv/SuctionCupControl "{enable_suction: true}"
```

---

## 8. Mode aman

Servo yang dipaksa ke batas mekaniknya bisa merusak gigi. Rentang resmi Magician berbeda antar sumber, sehingga
bawaannya adalah **rentang tersempit dikurangi margin 2°** (`dobot_real_control/config/safety.yaml`):

| Sendi | Batas stack / validator | **Rentang aman (bawaan)** |
|---|---|---|
| J1 basis | ±125° | **−88° … +88°** |
| J2 lengan belakang | −5° … 90° | **2° … 83°** |
| J3 lengan depan (relatif J2) | −15° … 70° | **−13° … 68°** |
| θ3 = J2 + J3 | −15° … 70° | **−8° … 68°** |
| J4 rotasi tool | ±150° | **−88° … +88°** |

- Perintah tidak pernah melewati rentang aman. URDF yang dipublikasikan launch membawa rentang ini sebagai batas sendi,
  jadi slider rqt, bar monitor, dan reachable region hanya menampilkan yang diizinkan.
- Sendi yang sudah di luar rentang aman boleh kembali masuk, tetapi tidak boleh makin keluar. Pose di luar rentang
  validator (termasuk pose terlipat setelah dinyalakan) ditolak sama sekali: lakukan homing dulu.
- Bridge mencatat `SAFETY MODE: J1 limited to the safe range` saat perintah dipotong.
- Ubah rentang di `config/safety.yaml` (nilai harus float, `-90.0` bukan `-90`) lalu restart launch. Perlebar hanya
  setelah Anda tahu batas mekanik unit Anda.

### Lapisan perlindungan

| Lapisan | Fungsi |
|---|---|
| Mati secara default | Tanpa `motion:=true` atau `/arm_bridge/enable`, tidak ada gerak |
| Prasyarat | Menolak bila ada alarm, `/joint_states` basi, pose di luar rentang validator, atau PTP server tidak ada |
| Slider basi | Slider (termasuk gripper) hanya diikuti bila sama dengan pose robot atau sudah digerakkan |
| Rentang aman | Target dijepit termasuk θ3 = J2 + J3 |
| Meja | Gerak dipendekkan di titik terakhir saat ujung gripper masih `clearance` (15 mm) di atas meja |
| Kecepatan | Rasio ≤ 0,3; slider "speed scaling" rqt menurunkan lagi |
| Satu goal | Goal dikirim satu per satu, jeda 0,4 detik setelah masing-masing |
| Watchdog | Goal yang tidak selesai tepat waktu dibatalkan dan gerak dimatikan; sama bila alarm muncul atau goal ditolak |

### Yang TIDAK terlindungi

- Control Panel bawaan (tombol jog), `ros2 service call` langsung ke stack, dan program lain yang memakai
  `/PTP_action` tanpa lewat bridge. Validator stack hanya memeriksa rentang lebarnya.
- Tinggi meja diambil dari URDF (131,3 mm di bawah poros bahu). Bila robot berdiri di atas dudukan, naikkan `clearance`.

Parameter `arm_bridge`: `gripper_slider`, `motion_enabled`, `velocity_ratio`, `velocity_ratio_min`, `acceleration_ratio`, `clearance_mm`,
`deadband_deg`, `arm_tolerance_deg`, `slider_moved_deg`, `debounce_s`, `max_wait_s`, `settle_s`, `min_goal_time_s`,
`require_in_range`, `tip_below_flange_mm`, `gripper_keep_compressor`, `gripper_tolerance_m`, serta rentang aman di
`safety.yaml` (`safe_limits_deg`, `safe_theta3_deg`, `safety_margin_deg`, `validator_limits_deg`, `validator_theta3_deg`).

---

## 9. Cara lain menggerakkan robot

### 9.1 Slider rqt

Jendela `rqt_joint_trajectory_controller`. Tombol power rqt harus menyala. Geser satu slider saja, sedikit dan pelan.
Gerak dikirim setelah slider diam sekitar 0,25 detik (paling lama 1 detik selama diseret). Slider kelima adalah
gripper: di atas 10 mm = buka, di bawah 3,5 mm = tutup (satu panggilan layanan per lintasan; di antaranya tidak terjadi
apa-apa). Reset: tombol power rqt off lalu on.

### 9.2 Perintah terminal (sendi, radian)

Urutan: `[J1, J2, J3, J4, gripper]`. Isi sendi yang tidak ingin berubah dengan nilai sekarang.

```bash
ros2 topic pub -r 10 /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [magician_joint_1, magician_joint_2, magician_joint_3, magician_joint_4, magician_joint_prismatic_l], points: [{positions: [0.3, 0.2094, 0.8437, 0.0, 0.0], time_from_start: {sec: 1}}]}"
```

Gunakan `-r 10` lalu `Ctrl+C` setelah 1–2 detik. `--once` kadang tidak diterima bridge (nilai harus diam beberapa saat
dan slider harus lebih dulu "cocok" dengan pose robot). Gerak bertahap: ubah satu angka sedikit demi sedikit.
Konversi: `rad = derajat × π / 180`.

### 9.3 Koordinat XYZ (tanpa pengaman bridge)

```bash
ros2 action send_goal /PTP_action dobot_msgs/action/PointToPoint \
"{motion_type: 1, target_pose: [200.0, 0.0, 100.0, 0.0], velocity_ratio: 0.3, acceleration_ratio: 0.3}" --feedback
```

| `motion_type` | Arti |
|---|---|
| 1 | Interpolasi sendi, target koordinat Kartesian (mm) |
| 2 | Gerak linear, target Kartesian |
| 4 | Interpolasi sendi, target sudut sendi (derajat) |
| 5 | Gerak linear, target sudut sendi |

Membatalkan: `ros2 service call /PTP_action/_action/cancel_goal action_msgs/srv/CancelGoal`.

### 9.4 Control Panel bawaan

`rqt -s dobot_control_panel` (jog, parameter, end effector). Tidak boleh berjalan bersamaan dengan program kontrol lain,
dan tidak dilindungi mode aman.

### 9.5 Skrip contoh

`ros2 run dobot_demos test_gripper`, `test_suction_cup`, `test_homing`, `test_point_to_point`, `test_pick_and_place`.

---

## 10. Referensi topik, service, action, parameter

### Topik

| Topik | Tipe | Isi |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | Sudut sendi (J3 relatif); sendi gripper menunjukkan perintah terakhir |
| `/dobot_joint_states` | `sensor_msgs/JointState` | Konvensi API Dobot (J3 absolut) |
| `/dobot_TCP` | `geometry_msgs/PoseStamped` | Posisi ujung forearm, orientasi quaternion |
| `/dobot_pose_raw` | `std_msgs/Float64MultiArray` | Pose mentah dari Dobot (orientasi dalam derajat) |
| `/dobot_alarms` | `dobot_msgs/DobotAlarmCodes` | Kode alarm aktif |
| `/arm_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | Perintah slider (input `arm_bridge`) |
| `/arm_controller/controller_state` | `control_msgs/JointTrajectoryControllerState` | Status palsu untuk rqt |
| `/arm_bridge/status` | `std_msgs/String` | `motion=ON following=... goal=... alarms=[] protection=ready` |
| `/robot_description` | `std_msgs/String` (latched) | URDF dengan batas aman |
| `/dobot_reachable_region_v3` | `visualization_msgs/Marker` | Reachable region untuk RViz |
| `/gripper_status_rviz` | `dobot_msgs/GripperStatus` | Status gripper untuk RViz |

### Service

| Service | Tipe | Fungsi |
|---|---|---|
| `/dobot_homing_service` | `dobot_msgs/srv/ExecuteHomingProcedure` | Homing |
| `/arm_bridge/enable` | `std_srvs/srv/SetBool` | Aktif/nonaktifkan gerak |
| `/arm_bridge/stop` | `std_srvs/srv/Trigger` | Batalkan goal dan matikan gerak |
| `/dobot_gripper_service` | `dobot_msgs/srv/GripperControl` | Gripper buka/tutup penuh |
| `/dobot_gripper_move_service` | `dobot_msgs/srv/GripperMove` | Gripper pulsa berwaktu (baru) |
| `/dobot_suction_cup_service` | `dobot_msgs/srv/SuctionCupControl` | Suction on/off |

### Action

| Action | Tipe | Fungsi |
|---|---|---|
| `/PTP_action` | `dobot_msgs/action/PointToPoint` | Gerak titik ke titik (lihat 9.3) |
| `/move_sliding_rail` | `dobot_msgs/action/SlidingRail` | Rel geser (bila ada, `MAGICIAN_RAIL_IN_USE=true`) |

### Variabel lingkungan

| Variabel | Fungsi |
|---|---|
| `MAGICIAN_TOOL` | Tool yang terpasang |
| `DOBOT_PORT` | Port serial paksa; urutan pemilihan: `DOBOT_PORT`, lalu `/dev/ttyUSB0` bila ada, lalu satu-satunya `/dev/ttyUSB*` |
| `ROS_DOMAIN_ID`, `ROS_LOCALHOST_ONLY` | Isolasi jaringan ROS (wajib `ROS_LOCALHOST_ONLY=1`) |
| `MAGICIAN_RAIL_IN_USE` | Aktifkan umpan balik rel geser |

---

## 11. Daftar perubahan pada fork ini

Hasil `git status` pada repo (di luar perubahan upstream dan fork sebelumnya):

| Berkas | Perubahan |
|---|---|
| `dobot_visualization_tools_v2/dobot_visualization_tools_v2/control.py` *(baru)* | Kartu Control: status, toggle Motion (Off/On), STOP |
| `.../monitor.py` | Parameter `control`; publisher trajektori, klien layanan, langganan status bridge; logika sinkronisasi+burst; slider sendi; gripper dan suction; dialog konfirmasi; ringkasan status; area scroll; tema terang/gelap dengan pembuatan ulang jendela; langganan ulang `/robot_description` |
| `.../formulas.py` | (selain memakai warna tema) bagian ⑥ Pneumatics pada rumus FK |
| `.../widgets.py` | `LimitBar` menjadi slider yang bisa diseret; `SwitchBar` (gripper kontinu); `ToggleSwitch` (suction Off/On dan tema Light/Dark); `ParamsPanel` menjadi form vertikal untuk sidebar; `JointsCard.add_pneumatics()`; `TcpCard.add_pneumatics()` (nilai Gripper dalam % dan Suction ON/OFF di kartu TCP); gaya kartu yang lebih tenang |
| `.../theme.py` | Dua palet (gelap/terang), `set_mode()`, gaya Qt baru, `Flash` memakai warna aksen |
| `.../formulas.py` | Memakai warna dari `theme` saat dipanggil, bukan saat import (agar tema berganti) |
| `.../gl_view.py` | Warna region, label, dan outline mengikuti tema |
| `dobot_visualization_tools_v2/launch/visualization_v3.launch.py` | Argumen `control` (default `false`) |
| `dobot_visualization_tools_v2/package.xml` | `exec_depend`: `std_srvs`, `trajectory_msgs`, `dobot_msgs` |
| `dobot_real_control/launch/real_robot_sliders.launch.py` | Meneruskan `control: 'true'` ke monitor; argumen `rqt` (default `false`); `gripper_slider` bridge mengikuti `rqt` |
| `dobot_real_control/dobot_real_control/arm_bridge.py` | Parameter `gripper_slider` (default `true`); bila `false`, slider gripper diabaikan |
| `dobot_real_control/test/fake_dobot.py` | Layanan gripper sebagian dan suction untuk simulasi |
| `docs/images/dashboard_dark.png`, `dashboard_light.png` *(baru)* | Screenshot dashboard terbaru (robot palsu, gripper 40 %, suction ON) |
| `dobot_msgs/srv/GripperMove.srv` *(baru)* dan `CMakeLists.txt` | Service gripper setengah langkah |
| `dobot_end_effector/dobot_end_effector/gripper_server.py` | Service `dobot_gripper_move_service` |
| `docs/UPSTREAM_README.md` *(baru)* | Salinan utuh README asli |
| `README.md`, `DOKUMENTASI.md`, `PANDUAN_DOBOT.md` | Ringkasan proyek, dokumentasi ini, dan panduan langkah demi langkah |

Di luar repo, di `~/Documents/Dobot/`: `env.sh`, folder `np126/` (NumPy 1.26.4, pybullet, PyOpenGL).

Paket sistem yang dipasang: lihat [4.3](#43-paket-apt).

### Riwayat singkat perubahan UI

1. Monitor asli hanya-baca (FK, TCP, matriks, rumus, tampilan samping/atas).
2. Ditambah kartu Control dengan kotak angka, tombol −/+/Go, dan langkah; kartu Pneumatics terpisah.
3. Atas permintaan, disederhanakan: gerak sendi lewat bar slider di kartu Joints; kartu Control hanya menyisakan
   motion dan STOP; gripper dan suction menjadi slider di kartu Joints.
4. Gripper dibuat kontinu (perkiraan berbasis waktu) agar nilai di antara buka/tutup penuh bisa diatur.

---

## 12. Pengujian dan status verifikasi

Dikerjakan pada sesi ini, dengan robot asli terhubung:

| Hal | Hasil |
|---|---|
| Build semua paket yang dipakai | Berhasil |
| `/joint_states`, `/dobot_pose_raw`, alarm, RViz, monitor, rqt | Berfungsi (mode baca saja) |
| Bridge menerima perintah trajektori dan mengirim goal `MOVJ_ANGLE` | Goal selesai, tanpa alarm |
| Gerak fisik basis (J1) | **Dikonfirmasi pengguna** ("sudah sedikit gerak") |
| Gerak dari bar slider monitor | Nilai sendi berubah sesuai penggunaan pengguna (J1, J2, J4 berubah di layar); tidak ada alarm |
| Render offscreen jendela monitor (gelap dan terang) | Berhasil |
| Logika drag `LimitBar` (offscreen) | Berhasil: tidak aktif saat nonaktif, nilai di ujung kiri/kanan, baris label diabaikan |
| Pemuatan model robot (8 mesh) | Berhasil, termasuk jalur ganti tema dan langganan ulang |

Tes upstream (`dobot_real_control`): 27 tes unit dan 40 dari 40 pemeriksaan integrasi dengan robot palsu
(`test/fake_dobot.py`):

```bash
python3 -m pytest dobot_real_control/test -q
python3 dobot_real_control/test/integration_check.py
```

### Belum terverifikasi

- **Gerak fisik gripper dan suction dari UI.** Perintah terkirim (log `OPEN at ...`, `ON at ...` tercatat), tetapi
  reaksi rahang dan pompa belum dikonfirmasi. Pada pengujian awal dengan `ros2 service call`, balasan layanan
  gripper tidak tercetak, sehingga keberhasilannya juga belum terbukti.
- **Gripper setengah langkah**: apakah rahang berhenti di posisi tengah setelah pompa dimatikan, dan apakah 0,5 detik
  mendekati langkah penuh.
- **Gerak lengan yang diperintah bridge lewat PTP server asli** hanya diuji pada beberapa gerakan kecil.
- **Rentang aman terhadap batas mekanik unit ini**: angka berasal dari spesifikasi publik yang tidak seragam.
- Pengujian jangka panjang: koneksi USB belum stabil (lihat bagian 13).

---

## 13. Troubleshooting

| Gejala | Penyebab / solusi |
|---|---|
| **Menyalakan Motion ditolak: `the robot reports alarms [49] (clear them / home the robot first)`** | Alarm `0x49` = *Parallelogram Negative Limitation*: sudut lengan depan terhadap lengan belakang di luar batas. Terjadi pada pose terlipat setelah robot dinyalakan ulang atau ter-reset (USB putus). Jalankan **homing** (`ros2 service call /dobot_homing_service dobot_msgs/srv/ExecuteHomingProcedure`), tunggu lengan berhenti dan LED hijau; `alarms=[]` lalu nyalakan Motion. Pada sesi ini homing membersihkan alarm itu. Selama homing, J1 sementara berputar jauh (sekitar −131°) mencari titik nol: wajar. |
| **Menyalakan Motion ditolak: `no fresh /joint_states from the robot`** | `state_publisher` mati karena USB putus. Cek `journalctl -k`; restart stack di port baru. |
| `SerialException: device reports readiness to read but returned no data` | USB putus lalu muncul lagi (mis. jadi `/dev/ttyUSB1`). Ganti kabel/port, hentikan proses sisa, launch ulang. Bila ada lebih dari satu port: `export DOBOT_PORT=/dev/ttyUSB1`. |
| `USB disconnect` berulang di log kernel | Pada sesi ini terjadi **belasan kali dalam sekitar satu jam** (17:27 hingga 18:11, beberapa kali sekaligus, port berpindah antara `ttyUSB0` dan `ttyUSB1`, juga antar bus USB). Pola kabel longgar atau catu daya tidak stabil; `cp210x ... status -71` menandakan kabel/kontak buruk. Ganti kabel (pendek, bagus), colok langsung ke laptop, periksa adaptor daya. Port Bus 001 lebih stabil daripada Bus 007 pada mesin ini. |
| `ModuleNotFoundError: tf_transformations` | `sudo apt install ros-humble-tf-transformations` |
| `np.maximum_sctype was removed in the NumPy 2.0 release` | `env.sh` belum di-source (PYTHONPATH ke `np126` belum terpasang). |
| `No module named 'pybullet'` / `'OpenGL'` | Pasang ke `np126` ([4.4](#44-paket-python-terpisah-dari-pip-user)). |
| `KeyError: 'position'` dari rqt di awal | Wajar; hilang sendiri setelah data masuk (sekitar 110 kali lalu berhenti). |
| "Loading robot model …" tidak hilang, batas bar −125…125 | Deskripsi robot tidak diterima. Monitor berlangganan ulang tiap 4 detik; bila tetap gagal, cek `ros2 topic info /robot_description -v` dan log monitor. |
| Perintah topik tidak menggerakkan robot | Pakai `-r 10` (bukan `--once`); pastikan `/arm_bridge/status` menunjukkan `motion=ON` dan `following=` memuat sendi itu. Bridge juga mengabaikan slider "lama" yang tidak cocok dengan pose. |
| Bar slider sendi tidak bisa diseret | Syarat: `motion=ON`, `joint_topic` = `joint_states`, preset batas `URDF`. |
| Node ganda (`rqt` 10 salinan, `robot_state_publisher` 4) | Sisa dari launch lama yang tidak ditutup bersih. Hentikan semuanya sebelum launch ulang: `kill -INT` proses `ros2 launch`, lalu `kill` sisa proses `magician_ros2/install`, `rqt_joint_trajectory_controller`, `robot_state_publisher`, `rviz2`. |
| `alarms_analyzer` mati | Paket `diagnostic_aggregator` belum terpasang (hanya tampilan diagnostik). |
| `AttributeError: module 'numpy' has no attribute 'float'` | `transforms3d` lama; pasang `transforms3d==0.4.1`. |
| Setelah `Ctrl+C` sebagian proses (homing, validator, PTP) tetap hidup dan memegang port | `pgrep -af "homing_server|trajectory_validator|PTP_server"` lalu `kill`. |
| Menghentikan monitor dengan `pkill -f` dari skrip membunuh skrip itu sendiri | Pola `pkill` ikut mencocokkan baris perintah skrip. Pakai trik kurung (`[d]obot_fk_monitor`) di panggilan terpisah. |

Pemulihan setelah USB putus: `Ctrl+C` launch, `./dobot_real_control/tools/check_robot_port.sh` (hanya mencetak
informasi), hentikan proses `(deleted)` yang tersisa, lalu launch ulang. Bridge dan driver **tidak menyambung ulang
sendiri**.

---

## 14. Batasan yang diketahui

- Tidak ada sensor posisi rahang gripper atau status pompa; semua indikator pneumatik adalah perintah terakhir.
- Posisi gripper di antara buka/tutup penuh adalah perkiraan berbasis waktu.
- Suction tidak punya pengaturan kekuatan.
- Gerak `MOVJ_ANGLE` adalah garis lurus di ruang sendi, bukan di ruang Kartesian.
- Hanya satu goal per saat (PTP server menyimpan goal di variabel bersama).
- Kontrol dari bar slider memerlukan preset batas `URDF`. Bar kembali baca-saja bila preset diganti.
- Mengganti tema membuat ulang jendela (berkedip sebentar; pengaturan panel parameter kembali ke nilai model).
- Kontrol di monitor hanya valid untuk topik `joint_states` (J3 relatif).
- Koneksi USB robot di mesin ini belum stabil sehingga stack sering perlu di-restart. Setiap robot ter-reset karena USB putus, homing perlu diulang.
- Control Panel bawaan, `ros2 service call` langsung, dan `/PTP_action` langsung tidak dilindungi mode aman.
- Tinggi meja dari URDF; robot di atas dudukan membutuhkan `clearance` lebih besar.

---

## 15. Struktur direktori

```
~/Documents/Dobot/
├── env.sh                       # environment ROS + PYTHONPATH
├── np126/                       # NumPy 1.26.4, pybullet, PyOpenGL (terpisah dari pip user)
└── magician_ros2/               # repo
    ├── README.md                # ringkasan proyek (satu-satunya markdown di root)
    ├── docs/                    # semua dokumentasi proyek
    │   ├── DOKUMENTASI.md       # dokumen ini
    │   ├── PANDUAN_DOBOT.md     # panduan langkah demi langkah
    │   ├── TUTORIAL_SIMULATION_AND_VISUALIZATION.md
    │   ├── UPSTREAM_README.md   # README asli (utuh)
    │   └── images/              # screenshot (dashboard_dark/light, fk_monitor, rqt_sliders, rviz_reachable_region)
    ├── requirements.txt
    ├── dobot_bringup/  dobot_control_panel/  dobot_demos/  dobot_description/  dobot_diagnostics/
    ├── dobot_driver/  dobot_end_effector/  dobot_homing/  dobot_kinematics/  dobot_motion/
    ├── dobot_msgs/  dobot_state_updater/  dobot_visualization_tools/        # upstream
    ├── dobot_gazebo/  dobot_hand_teleop/                                     # tambahan fork
    ├── dobot_real_control/      # arm_bridge, safety.yaml, launch, test (fake_dobot.py), tools/check_robot_port.sh
    └── dobot_visualization_tools_v2/
        └── dobot_visualization_tools_v2/
            ├── monitor.py  control.py  widgets.py  theme.py  gl_view.py  formulas.py
            ├── model.py  kinematics.py  workspace.py  reachable_region.py  urdf_robot.py  numfmt.py
```

README tiap paket (`dobot_real_control/README.md`, `dobot_visualization_tools_v2/README.md`, `dobot_gazebo/README.md`,
`dobot_hand_teleop/README.md`, `dobot_driver/README.md`, `dobot_kinematics/README.md`, `dobot_motion/PTP_motion_types.md`) tetap di
folder paketnya, mengikuti konvensi paket ROS. Folder `build/`, `install/`, `log/` dihasilkan `colcon build`.

---

## 16. Lisensi dan atribusi

- Lisensi MIT. Hak cipta stack kontrol asli © 2023 Jan Kaniuka
  ([`jkaniuka/magician_ros2`](https://github.com/jkaniuka/magician_ros2)).
- Tambahan fork (`dobot_gazebo`, `dobot_visualization_tools_v2`, `dobot_hand_teleop`, `dobot_real_control`, `port.py`)
  dan perubahan pada sesi ini mengikuti lisensi yang sama.
- Dokumentasi upstream lengkap, termasuk panduan kutipan, tersimpan di [`UPSTREAM_README.md`](UPSTREAM_README.md).
