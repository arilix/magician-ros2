# dobot_real_control

Menggerakkan **Dobot Magician asli (USB)** dengan slider posisi `rqt_joint_trajectory_controller`, ditampilkan dengan
`visualization_v3` (monitor FK, TCP = ujung gripper, wilayah jangkauan hijau) dan RViz.

Ada **mode pengaman (SAFETY MODE)** supaya servo, terutama basis, tidak didorong ke batas mekaniknya (gear bisa rusak), dan
**slider gripper** (buka/tutup) di jendela rqt yang sama.

`rqt_joint_trajectory_controller` hanya mau bicara dengan controller ros2_control. Stack asli tidak punya itu, jadi node
`arm_bridge` berperan sebagai controller palsu untuk rqt dan menerjemahkan slider menjadi goal `/PTP_action` (MOVJ_ANGLE) ke
stack asli, dengan pengaman tambahan.

```
rqt sliders ─ /arm_controller/joint_trajectory ─> arm_bridge ─ /PTP_action (MOVJ_ANGLE, derajat) ─> PTP server ─> robot
rqt         <─ /arm_controller/controller_state ─ arm_bridge <──────── /joint_states (robot asli, 20 Hz)
visualization_v3 + RViz  <──── /joint_states ──────────────────────────────────────────────────────────── robot
```

## Menjalankan

Di **setiap** terminal yang dipakai untuk robot ini (LAN ini punya simulasi Gazebo dan robot lain; tanpa isolasi, komputer lain
bisa menerbitkan `/arm_controller/joint_trajectory` dan menggerakkan robot; launch menolak start tanpa `ROS_LOCALHOST_ONLY=1`):

```bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
cd ~/Projects/magician_ros2 && source /opt/ros/humble/setup.bash && source install/setup.bash
colcon build --packages-select dobot_real_control          # sekali saja
ros2 launch dobot_real_control real_robot_sliders.launch.py            # hanya membaca: robot TIDAK bergerak
ros2 launch dobot_real_control real_robot_sliders.launch.py motion:=true   # gerak diizinkan (lihat "Slider mana yang diikuti")
```

Tiga jendela terbuka: **rqt** (slider), **RViz**, dan **monitor FK**. Selalu kosongkan area kerja lengan dulu.

### Urutan aman (gerak pertama)

1. Jangan menyeret lengan dengan tombol bergembok saat gerak aktif. Lepaskan tombol, lengan terkunci lagi.
2. Pose lengan harus di dalam rentang sendi (bukan pose lipat setelah dinyalakan). Bila tidak, jalankan homing (lengan bergerak
   ke posisi 150, 0, 100 mm):
   `ros2 service call /dobot_homing_service dobot_msgs/srv/ExecuteHomingProcedure`
3. Bila memakai `motion:=false` (bawaan), nyalakan gerak: `ros2 service call /arm_bridge/enable std_srvs/srv/SetBool "{data: true}"`.
   Layanan ini menolak bila ada alarm, bila pose di luar rentang, atau bila `/PTP_action` tidak ada.
4. **Slider mana yang diikuti:** rqt terus mengirim nilai slider apa adanya, juga nilai lama yang tertinggal. Agar lengan tidak
   melompat ke nilai lama, bridge mengikuti sebuah slider hanya bila **(a)** nilainya sama dengan pose robot, atau **(b)** slider itu
   **sudah Anda gerakkan** sejak gerak dinyalakan. Slider lama yang jauh dari robot dan tidak disentuh **diabaikan**, dan log menulis
   `rqt slider(s) J1, J3 are away from the robot pose and have not been moved: ignored`. Jadi cukup **geser slider yang Anda
   mau**; untuk memulai dari pose robot di semua slider, tekan tombol power rqt mati lalu hidup. Aturan ini diulang setelah setiap
   stop. Apa yang sedang diikuti terlihat di `ros2 topic echo /arm_bridge/status`.
5. Gerakkan **satu slider, sedikit dan pelan**. Lengan bergerak setelah slider diam ±0,25 detik (atau paling lama 1 detik saat
   diseret). Jangan menyeret lengan dengan tangan saat gerak aktif: lengan akan kembali ke nilai slider.
6. **Gripper:** slider ke-5 (`magician_joint_prismatic_l`, 0 – 13,5 mm) adalah saklar. Geser **di atas 10 mm = buka**, **di bawah
   3,5 mm = tutup** (satu panggilan `/dobot_gripper_service` tiap kali melewati batas; di antaranya tidak terjadi apa-apa).
   Gripper hanya bergerak bila gerak aktif dan slidernya diikuti (langkah 4), tidak saat lengan sedang bergerak, dan tidak sesaat sesudahnya.
   Robot tidak punya sensor rahang, jadi slider menampilkan **perintah terakhir**, bukan posisi sungguhan. Saat start slider
   menunjukkan "tutup" walau rahang mungkin terbuka: untuk menutup, geser dulu ke atas lalu ke bawah. Tombol Open/Close di
   Control Panel bawaan repo tetap bisa dipakai (rqt Control Panel).
7. Berhenti: `ros2 service call /arm_bridge/stop std_srvs/srv/Trigger` (membatalkan goal yang berjalan dan mematikan gerak),
   atau saklar daya robot.

## Mode pengaman (SAFETY MODE)

Servo yang didorong ke batas mekaniknya bisa merusak gear. Rentang yang diumumkan untuk Magician berbeda antar sumber
(basis 90° sampai 135°, lengan belakang 0–85° atau −5–90°, putar alat 90° sampai 140°), dan batas di stack ini (basis ±125°) lebih
lebar daripada beberapa di antaranya. Karena itu bawaan saya adalah **rentang tersempit** dikurangi margin 2°:

| Sendi | Bawaan stack/validator | **Rentang aman (bawaan)** |
|---|---|---|
| J1 basis | ±125° | **−88° … +88°** |
| J2 lengan belakang | −5° … 90° | **2° … 83°** |
| J3 lengan bawah (relatif J2) | −15° … 70° | **−13° … 68°** |
| θ3 = J2 + J3 | −15° … 70° | **−8° … 68°** |
| J4 putar alat | ±150° | **−88° … +88°** |

* Perintah tidak pernah melewati rentang aman. Launch juga menerbitkan URDF dengan rentang ini sebagai batas sendi, sehingga
  **slider rqt, batang "position within limits" di monitor, dan wilayah hijau di RViz** hanya menampilkan yang diizinkan.
* Sendi yang sudah di luar rentang aman (misalnya basis diseret tangan sampai 100°) **boleh kembali ke dalam, tidak boleh
  makin keluar**. Pose di luar rentang validator (±125° dan seterusnya, termasuk pose lipat setelah dinyalakan) ditolak sama sekali.
* Bridge mencatat `SAFETY MODE: J1 limited to the safe range` bila sebuah perintah dipotong.
* **Ubah rentangnya** di [config/safety.yaml](config/safety.yaml) (nilai harus berupa float, `-90.0` bukan `-90`), lalu jalankan
  ulang launch, atau `safety_config:=/path/file.yaml`. Lebarkan hanya setelah Anda tahu batas unit Anda sendiri (gerakkan pelan dengan
  tombol bergembok sambil melihat monitor).
* Yang **tidak** dilindungi: Control Panel bawaan (tombol jog), `ros2 service call` langsung ke stack, atau program lain yang
  memakai `/PTP_action` tanpa lewat bridge. Validator stack hanya memeriksa rentang lebarnya.

## Pengaman

| Lapis | Apa yang dilakukan |
|---|---|
| Mati bawaan | Tanpa `motion:=true` atau `/arm_bridge/enable` tidak ada gerak. |
| Pra-syarat | Tolak bila ada alarm, `/joint_states` basi, pose di luar rentang validator, atau PTP server tidak ada. |
| Slider basi | Slider (termasuk gripper) diikuti hanya bila sama dengan pose robot atau sudah digerakkan; nilai lama yang jauh diabaikan. |
| Rentang aman | Target dijepit ke rentang aman di atas, termasuk θ3 = J2 + J3 (J2 dan J3 saling mempengaruhi). Sendi yang sudah di luar hanya boleh kembali. |
| Meja | Gerakan dipendekkan di titik terakhir saat ujung gripper masih `clearance` (15 mm) di atas meja. Validator stack asli tidak memeriksa meja (kodenya dikomentari). |
| Kecepatan | Rasio ≤ 0,3 (`velocity_ratio`); slider "speed scaling" rqt menurunkannya lagi. |
| Satu goal | PTP server menyimpan goal di variabel bersama, jadi goal dikirim satu per satu, dengan jeda 0,4 detik setelah selesai. |
| Watchdog | Goal yang tidak selesai tepat waktu dibatalkan dan gerak dimatikan; begitu juga bila alarm muncul saat bergerak atau goal ditolak. |

Parameter `arm_bridge`: `motion_enabled`, `velocity_ratio`, `velocity_ratio_min`, `acceleration_ratio`, `clearance_mm`,
`deadband_deg`, `arm_tolerance_deg`, `slider_moved_deg`, `debounce_s`, `max_wait_s`, `settle_s`, `min_goal_time_s`, `require_in_range`, `tip_below_flange_mm`,
`gripper_keep_compressor` (bawaan `false`, sama dengan tombol Control Panel), `gripper_tolerance_m`, dan rentang aman di
`config/safety.yaml` (`safe_limits_deg`, `safe_theta3_deg`, `safety_margin_deg`, `validator_limits_deg`, `validator_theta3_deg`).
Argumen launch: `motion`, `velocity_ratio`, `clearance`, `tool`, `rviz`, `region`, `bringup`, `allow_network`, `safety_config`.

## Asumsi yang perlu Anda ketahui

* **"Slider rqt" = slider posisi sendi** milik `rqt_joint_trajectory_controller` (seperti di simulasi). Control Panel bawaan repo
  hanya punya slider kecepatan dan tombol jog.
* **Gripper** pneumatik (buka/tutup, bukan posisi), jadi slider gripper berperilaku sebagai saklar dengan zona mati
  3,5 – 10 mm. Kondisi sebenarnya rahang tidak terbaca robot.
* **Tinggi meja** diambil dari URDF (131,3 mm di bawah sumbu bahu). Bila robot Anda berdiri di atas alas/kotak, atau ujung gripper
  berbeda 5–10 mm dari URDF, naikkan `clearance`.
* **TCP stack asli ≠ TCP v3.** Driver melaporkan ujung lengan bawah (flange tanpa offset); v3 memakai ujung gripper (104,8 mm di
  bawah flange). Selisih ±(60, 0, −104,8) mm di panel "cross-check" monitor itu wajar. Jangan menekan "Align TCP offset to driver"
  bila Anda ingin TCP ujung gripper.
* **J3** di URDF/rqt relatif terhadap lengan belakang; API Dobot memakai θ3 = J2 + J3 (absolut). Bridge mengubahnya.
* Gerakan MOVJ_ANGLE berupa garis lurus di ruang sendi, bukan garis lurus di ruang Cartesian.

## Pengujian

```bash
python3 -m pytest dobot_real_control/test -q                     # logika pengaman dan URDF aman (tanpa robot)
python3 dobot_real_control/test/integration_check.py              # bridge + robot PALSU di domain 77 (rqt, slider basi, mode pengaman, gripper, meja, stop, penolakan)
```

Diuji:

* 22 tes unit (logika pengaman, rentang aman, URDF aman) dan **39 dari 39** pemeriksaan integrasi dengan robot palsu
  (`test/fake_dobot.py`): rqt menemukan controller dengan 5 sendi, slider dibatasi rentang aman, slider basi diabaikan dan slider yang digerakkan diikuti, mode pengaman (basis 200° →
  88°, basis yang sudah 100° hanya boleh kembali), slider gripper (zona mati, satu panggilan per persilangan, tidak aktif saat gerak mati),
  batas meja, stop, penolakan karena alarm, pose lipat, dan goal yang ditolak.
* Stack asli dijalankan **read-only** (`motion:=false`): `/joint_states`, alarm, RViz, monitor v3 dan rqt berfungsi. Itu dilakukan
  sebelum mode pengaman dan slider gripper ditambahkan; versi baru hanya dijalankan dengan robot palsu.
* **Belum pernah diuji pada robot asli:** gerakan lewat PTP server, panggilan `/dobot_gripper_service` dari slider, dan rentang aman
  terhadap batas mekanik unit Anda (angkanya dari spesifikasi publik yang tidak seragam, bukan dari pengukuran). Mulailah dengan
  gerakan kecil dan pelan.

## Masalah yang ditemui di mesin ini

* **Bringup tidak berfungsi / `state_publisher` mati setelah beberapa saat** (terjadi 23 Nov 12:29): USB robot terputus sesaat dan
  kembali sebagai `/dev/ttyUSB1`, karena `/dev/ttyUSB0` masih dipegang proses stack yang berjalan. Driver lama hanya membuka
  `/dev/ttyUSB0`. Sekarang `dobot_driver` memakai `DOBOT_PORT` bila di-set, lalu `/dev/ttyUSB0` bila ada, lalu satu-satunya
  `/dev/ttyUSB*` bila hanya ada satu (`dobot_driver/port.py`). Bila robot dan perangkat USB serial lain (mis. lidar) tercolok bersamaan,
  tunjuk port-nya: `export DOBOT_PORT=/dev/ttyUSB1`. Langkah pemulihan setelah USB terputus:
  1. Ctrl+C pada launch yang berjalan, lalu `./dobot_real_control/tools/check_robot_port.sh` (hanya mencetak). Proses yang masih
     tercantum dengan `(deleted)` (homing, PTP, gripper, suction) adalah sisa stack lama: hentikan dengan `kill <pid>`.
  2. Jalankan launch lagi. Ada USB terputus berarti stack harus di-restart; bridge dan driver tidak menyambung ulang sendiri.
  3. Bila terjadi berulang: periksa kabel USB dan catu daya robot (log kernel: `USB disconnect`).

* `AttributeError: module 'numpy' has no attribute 'float'` saat `state_publisher`, `PTP_server` atau validator start: paket apt
  `transforms3d` 0.3.1 tidak cocok dengan numpy 1.26 di `~/.local`. Diperbaiki dengan `pip install --user --no-deps transforms3d==0.4.1`
  (versi yang sudah tertulis di `requirements.txt` repo).
* `alarms_analyzer` mati karena paket `diagnostic_aggregator` tidak terpasang (hanya tampilan diagnostik, tidak dibutuhkan):
  `sudo apt install ros-humble-diagnostic-aggregator ros-humble-rqt-robot-monitor` bila ingin.
* Setelah Ctrl+C, beberapa launch anak (homing, validator, PTP) kadang tetap hidup dan memegang `/dev/ttyUSB0`. Periksa
  `pgrep -af "homing_server|trajectory_validator|PTP_server"` dan hentikan sisanya sebelum menjalankan ulang.
* Launch bawaan `dobot_bringup` memasang file launch-nya langsung di `share/dobot_bringup/` (tanpa folder `launch/`).
* Saat start, `dobot_bringup` menghapus alarm dan menulis konfigurasi awal ke robot (end effector 0,0,0; parameter kecepatan PTP).
  Tidak ada gerakan.
