# Panduan Langkah demi Langkah — Dobot Magician

Panduan praktis dari nol sampai robot bergerak. Penjelasan lengkap dan referensi ada di
[`DOKUMENTASI.md`](DOKUMENTASI.md).

> **Keselamatan:** robot asli bisa bergerak. Kosongkan area kerja lengan. Mulai dari gerakan kecil dan pelan, satu
> sendi saja. Tombol **STOP** di monitor, atau saklar robot, menghentikan semuanya.

---

## Bagian A — Persiapan (satu kali)

### A1. Cek prasyarat

- Ubuntu 22.04 dan ROS 2 Humble (`ls /opt/ros` harus menampilkan `humble`).
- Robot terhubung USB. Cek: `lsusb | grep -i silicon` (harus muncul `10c4:ea60 CP210x UART Bridge`).
- User ada di grup `dialout`: `id -nG`. Bila belum:
  ```bash
  sudo usermod -a -G dialout $USER
  ```
  lalu logout dan login ulang.

### A2. Clone repo

```bash
cd ~/Documents/Dobot
git clone https://github.com/yani-rl-ai/magician_ros2.git
```

### A3. Pasang paket sistem

```bash
sudo apt install -y \
  ros-humble-tf-transformations ros-humble-diagnostic-aggregator ros-humble-rqt-robot-monitor \
  ros-humble-rqt-joint-trajectory-controller ros-humble-joint-state-publisher-gui python3-pykdl
```

### A4. Pasang paket Python (terpisah dari pip user)

NumPy 2 di pip user bentrok dengan `tf_transformations`, jadi NumPy 1.26 dipasang di folder sendiri:

```bash
pip3 install --user --no-deps transforms3d==0.4.1
pip3 install --target ~/Documents/Dobot/np126 numpy==1.26.4
pip3 install --target ~/Documents/Dobot/np126 --no-deps pybullet PyOpenGL
```

### A5. Build

```bash
cd ~/Documents/Dobot/magician_ros2
source /opt/ros/humble/setup.bash
colcon build --packages-select \
  dobot_msgs dobot_driver dobot_bringup dobot_motion dobot_homing dobot_state_updater dobot_kinematics \
  dobot_end_effector dobot_diagnostics dobot_description dobot_real_control dobot_visualization_tools_v2
```

### A6. Buat file environment

Simpan sebagai `~/Documents/Dobot/env.sh`:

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

---

## Bagian B — Menjalankan (setiap kali)

### B1. Siapkan robot

1. Colok kabel USB **langsung ke laptop** (bukan lewat hub).
2. Nyalakan robot.
3. Kosongkan area kerja lengan.

### B2. Pastikan koneksi USB stabil

```bash
ls /dev/ttyUSB*
journalctl -k --since "-2min" | grep -E "cp210x|disconnect"
```

Tidak boleh ada baris `USB disconnect` berulang. Kalau ada, ganti kabel atau port dulu
(lihat [Bagian F](#bagian-f--kalau-ada-masalah)).

### B3. Load environment

Di setiap terminal baru:

```bash
source ~/Documents/Dobot/env.sh
```

### B4. Launch

```bash
ros2 launch dobot_real_control real_robot_sliders.launch.py
```

Terbuka dua jendela: **monitor FK (dashboard)** dan **RViz**. rqt tidak ikut dibuka (tambahkan `rqt:=true` bila mau). Awalnya robot **hanya dibaca**, belum bergerak.
Tunggu sekitar 30 detik sampai lencana monitor menunjukkan **LIVE** dan model robot muncul.

### B5. Cek status

Di terminal lain (jangan lupa `source env.sh`):

```bash
ros2 topic echo --once /arm_bridge/status
```

Harus berisi `alarms=[]` dan `protection=ready`. Bila belum, tunggu sebentar lalu ulangi.

Kalau muncul **`alarms=[49]`** (limit jajargenjang, biasanya setelah robot dinyalakan ulang atau ter-reset), lanjut ke
langkah B6: homing akan membersihkannya. Selama alarm aktif, **menyalakan Motion ditolak**.

### B6. Homing (bila robot baru dinyalakan atau ter-reset)

Setelah dinyalakan, robot tidak tahu posisi aslinya. **Lengan akan bergerak** (basis sempat berputar jauh mencari titik
nol, itu wajar) ke posisi home:

```bash
ros2 service call /dobot_homing_service dobot_msgs/srv/ExecuteHomingProcedure
```

Tunggu sampai lengan berhenti dan LED berhenti berkedip biru lalu hijau (sekitar 20–30 detik). Cek lagi
`ros2 topic echo --once /arm_bridge/status`: harus `alarms=[]`. Ulangi homing setiap robot ter-reset (mis. USB putus).

### B7. Aktifkan gerak

Di jendela monitor, kartu **Control**:

1. Klik toggle **Motion** (Disable → Enable).
2. Baca dialog konfirmasi: area sekitar lengan harus kosong dan homing sudah dilakukan. Klik **Yes**.
3. Status berubah menjadi `Motion ON · following J1,J2,J3,J4,gripper · goal idle` (titik hijau).

Alternatif dari terminal:

```bash
ros2 service call /arm_bridge/enable std_srvs/srv/SetBool "{data: true}"
```

Kalau ditolak dengan `no fresh /joint_states from the robot`, koneksi USB putus: lihat Bagian F.

---

## Bagian C — Menggerakkan robot dari monitor

### C1. Menggerakkan sendi

Di kartu **Joints**, seret bulatan pada bar **Position within limits** milik sendi yang diinginkan:

| Baris | Sendi |
|---|---|
| J1 Base | Putar basis (kiri/kanan) |
| J2 Rear arm | Lengan belakang |
| J3 Forearm | Lengan depan |
| J4 Servo tool | Rotasi tool |

- **Satu sendi saja, sedikit, dan pelan.** Robot bergerak lambat; seretan jauh terasa lama.
- Selama diseret, ada cincin kecil di posisi asli robot dan bulatan di posisi target.
- Bar tidak aktif (abu-abu, kursor biasa) bila **motion belum ON**.
- Batas aman otomatis berlaku; bar tidak bisa melewati rentangnya.

### C2. Gripper

Baris **Gripper** di kartu Joints. Seret bulatan lalu **lepas**:

- Ujung **Closed** atau **Open**: tutup atau buka penuh.
- Di antaranya: **perkiraan** berbasis waktu (pompa menyala sebentar, lalu mati). Contoh hasil:
  `about 40 % open (estimated)`.
- Pada perintah di antara yang pertama, gripper menutup penuh dulu sebagai acuan.
- Bekerja walau motion mati.
- Nilainya juga tampil di kartu **TCP position** (baris Gripper dalam %) dan di bagian **⑥ Pneumatics** pada kartu rumus.

Robot tidak punya sensor rahang. **Periksa hasilnya dengan mata.**

### C3. Suction cup

Baris **Suction**. Klik toggle **Off / On** (tiap klik membalik keadaannya). Hanya dua keadaan (tidak ada pengaturan
kekuatan). Pakai hanya bila tool suction terpasang; dengan gripper terpasang, toggle ini hanya menyalakan pompa. Nilainya tampil di kartu TCP (baris Suction).

### C4. Tema terang atau gelap

Toggle **Light / Dark** di kanan atas (biru = Dark). Pilihan diingat. Jendela berkedip sebentar saat berganti.

### C5. Fitur lain di monitor

- **Freeze**: membekukan tampilan. **Set reference**: titik acuan untuk kolom "Δ from reference".
- Kartu **TCP position**: posisi ujung gripper (X, Y, Z, rotasi) dalam mm.
- **Parameters & connection** ada di sidebar kanan, tersembunyi secara default; buka dan tutup dengan tombol **Parameters** di header.
- Tiga kolom mengisi seluruh jendela; scroll hanya muncul di layar yang sangat kecil.

---

## Bagian D — Cara lain menggerakkan

### D1. Slider rqt

Jendela rqt (buka dengan `rqt:=true`): pastikan tombol power menyala, lalu geser **satu** slider sedikit demi sedikit. Slider kelima adalah
gripper (di atas 10 mm = buka, di bawah 3,5 mm = tutup).

### D2. Perintah terminal (sendi, radian)

Urutan: `[J1, J2, J3, J4, gripper]`. Isi sendi yang tidak berubah dengan nilai sekarang
(`ros2 topic echo --once /joint_states --field position`):

```bash
ros2 topic pub -r 10 /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [magician_joint_1, magician_joint_2, magician_joint_3, magician_joint_4, magician_joint_prismatic_l], points: [{positions: [0.3, 0.2094, 0.8437, 0.0, 0.0], time_from_start: {sec: 1}}]}"
```

Tekan **Ctrl+C setelah 1–2 detik**. Pakai `-r 10`, bukan `--once`. Ubah satu angka sedikit demi sedikit.
`rad = derajat × π / 180`.

### D3. Koordinat XYZ (tanpa pengaman bridge)

```bash
ros2 action send_goal /PTP_action dobot_msgs/action/PointToPoint \
"{motion_type: 1, target_pose: [200.0, 0.0, 100.0, 0.0], velocity_ratio: 0.3, acceleration_ratio: 0.3}" --feedback
```

Cara ini **tidak** melewati batas aman bridge. Pakai kecepatan kecil.

### D4. Gripper dan suction dari terminal

```bash
ros2 service call /dobot_gripper_service dobot_msgs/srv/GripperControl "{gripper_state: 'open', keep_compressor_running: false}"
ros2 service call /dobot_gripper_move_service dobot_msgs/srv/GripperMove "{direction: 'open', duration_s: 0.2}"
ros2 service call /dobot_suction_cup_service dobot_msgs/srv/SuctionCupControl "{enable_suction: true}"
```

---

## Bagian E — Berhenti dan menutup

### E1. Berhenti darurat

- Tombol **STOP** merah di monitor, atau
  ```bash
  ros2 service call /arm_bridge/stop std_srvs/srv/Trigger
  ```
- Atau matikan saklar robot.

### E2. Menonaktifkan gerak

Klik toggle **Motion** (Enable → Disable) di monitor; mematikan tidak memakai dialog.

### E3. Menutup semuanya

1. `Ctrl+C` di terminal tempat `ros2 launch` berjalan.
2. Cek proses sisa (proses sisa memegang port serial dan akan menghalangi launch berikutnya):
   ```bash
   pgrep -af "homing_server|trajectory_validator|PTP_server|state_publisher|gripper_server|suction_cup_server|rqt_joint|rviz2"
   ```
3. Hentikan yang tersisa: `kill <pid>`.

---

## Bagian E2 — Mencoba tanpa robot (simulasi)

Dipakai saat tidak di lab. Robot palsu menggantikan Dobot; tidak perlu USB atau homing.

1. `source ~/Documents/Dobot/env.sh`
2. Jalankan robot palsu:
   ```bash
   cd ~/Documents/Dobot/magician_ros2
   python3 dobot_real_control/test/fake_dobot.py --ros-args -p initial:="[0.0, 20.0, 30.0, 0.0]" &
   ```
3. Jalankan dashboard tanpa bringup:
   ```bash
   ros2 launch dobot_real_control real_robot_sliders.launch.py bringup:=false
   ```
4. Di dashboard nyalakan toggle **Motion**, lalu seret bar J1–J4, Gripper, dan Suction seperti di Bagian C.
5. Menutup: `Ctrl+C` di terminal launch, lalu hentikan robot palsu (`kill %1` atau `pgrep -af fake_dobot`).

Hanya melihat model 3D: `ros2 launch dobot_description display.launch.py DOF:=4 tool:=gripper gui:=true`.

Catatan: robot palsu tidak punya batas mekanik atau suara motor; ia hanya menguji logika kontrol dan batas software.

---

## Bagian F — Kalau ada masalah

| Gejala | Yang dilakukan |
|---|---|
| **Menyalakan Motion ditolak** (`no fresh /joint_states`) atau data berhenti | USB putus. Lihat langkah F1 di bawah. |
| **Menyalakan Motion ditolak** (`the robot reports alarms [49]`) | Lakukan homing (B6). Alarm 49 = limit jajargenjang, muncul di pose terlipat. |
| Bar slider tidak bisa diseret | Pastikan `Motion ON`. Bar juga hanya aktif bila topik `joint_states` dan preset batas `URDF` (bawaan). |
| "Loading robot model …" tidak hilang | Monitor mencoba lagi tiap 4 detik. Bila tetap gagal, restart jendela monitor (F3). |
| `ModuleNotFoundError: tf_transformations` | `sudo apt install ros-humble-tf-transformations` |
| `np.maximum_sctype was removed in NumPy 2.0` | `env.sh` belum di-source. |
| `No module named 'pybullet'` atau `'OpenGL'` | Ulangi langkah A4. |
| Perintah terminal tidak menggerakkan robot | Pakai `-r 10`, dan pastikan status `motion=ON` dan sendi itu ada di `following=`. |
| Gripper tidak bereaksi | Cek log gripper (`ros2 service list \| grep gripper`), dan pastikan tool sesuai `MAGICIAN_TOOL`. Reaksi fisik harus dilihat langsung. |

### F1. Pemulihan setelah USB putus

1. Cabut dan colok ulang kabel USB (coba kabel pendek lain, atau port laptop lain). Periksa adaptor daya robot.
2. Hentikan stack: `Ctrl+C` di terminal launch, lalu bersihkan proses sisa (E3).
3. Cek port baru: `ls /dev/ttyUSB*`. Driver memilih otomatis bila hanya ada satu. Bila ada lebih dari satu:
   `export DOBOT_PORT=/dev/ttyUSB1`.
4. Launch ulang (B4), lalu ulangi B5 sampai B7.

Stack **tidak menyambung ulang sendiri**; setelah USB putus, restart selalu diperlukan.

### F2. Mengganti batas aman

Ubah `dobot_real_control/config/safety.yaml` (nilai harus float, mis. `-90.0`), lalu launch ulang. Perlebar hanya setelah
tahu batas mekanik unit Anda.

### F3. Menjalankan ulang jendela monitor saja

```bash
source ~/Documents/Dobot/env.sh
ros2 run dobot_visualization_tools_v2 dobot_fk_monitor --ros-args \
  -r __node:=dobot_fk_monitor_v3 -p tcp_from_gripper:=true -p show_region:=true -p control:=true
```

Hentikan monitor lama lebih dulu (tutup jendelanya).

---

## Ringkasan satu halaman

```text
1. Colok USB langsung ke laptop, nyalakan robot, kosongkan area.
2. source ~/Documents/Dobot/env.sh
3. ros2 launch dobot_real_control real_robot_sliders.launch.py        (tunggu ±30 detik)
4. ros2 topic echo --once /arm_bridge/status                          (alarms=[] protection=ready)
5. ros2 service call /dobot_homing_service dobot_msgs/srv/ExecuteHomingProcedure   (bila baru dinyalakan)
6. Monitor: toggle Motion -> Enable -> Yes
7. Seret bar J1..J4 pelan-pelan; gripper/suction di bar bawahnya
8. STOP bila perlu; toggle Motion ke Disable bila selesai; Ctrl+C untuk menutup
```
