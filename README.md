# Dobot Magician + ROS 2

Stack kontrol **ROS 2 Humble** untuk lengan robot **Dobot Magician**, lengkap dengan simulasi, visualisasi, dan
**jendela monitor yang bisa menggerakkan robot asli** lewat slider.

Fork dari [`jkaniuka/magician_ros2`](https://github.com/jkaniuka/magician_ros2) (MIT).

| Tema gelap | Tema terang |
|---|---|
| ![Dashboard gelap](docs/images/dashboard_dark.png) | ![Dashboard terang](docs/images/dashboard_light.png) |

*Dashboard dengan robot palsu: bar J1–J4 dan Gripper bisa diseret, Suction dan tema Light/Dark berupa toggle; nilai pneumatik
tampil juga di kartu TCP dan di rumus ⑥.*

![Dashboard dengan sidebar Parameters](docs/images/dashboard_sidebar.png)

*Tombol **Parameters** di header membuka sidebar pengaturan di kanan; saat tertutup ia tidak memakai ruang sama sekali.*

## Apa yang ada di sini

| Bagian | Fungsi |
|---|---|
| Stack kontrol (upstream) | Driver, gerak point-to-point, homing, kinematika, gripper, suction, diagnostik, RViz |
| `dobot_real_control` | Menggerakkan robot asli lewat slider dengan **mode aman** (batas sendi, batas meja, batas kecepatan) |
| `dobot_visualization_tools_v2` | Monitor forward kinematics, model 3D, reachable region, dan **kontrol langsung**: bar sendi, slider gripper, toggle suction, motion, STOP, sidebar parameter, toggle tema terang/gelap |
| `dobot_gazebo` | Simulasi Gazebo dengan slider rqt (belum disiapkan di mesin ini) |
| `dobot_hand_teleop` | Teleoperasi dengan pose tangan (webcam) untuk robot simulasi |

## Mulai cepat

Prasyarat: Ubuntu 22.04, ROS 2 Humble, Dobot Magician terhubung lewat USB. Instalasi lengkap ada di
[`PANDUAN_DOBOT.md`](docs/PANDUAN_DOBOT.md).

```bash
source ~/Documents/Dobot/env.sh                                   # environment (lihat panduan)
ros2 launch dobot_real_control real_robot_sliders.launch.py       # robot asli, awalnya hanya membaca
ros2 service call /dobot_homing_service dobot_msgs/srv/ExecuteHomingProcedure   # homing (robot baru dinyalakan)
```

Lalu di jendela monitor (dashboard): nyalakan toggle **Motion**, lalu seret bar slider sendi. **STOP** untuk berhenti.
Jendela rqt tidak lagi dibuka secara default; tambahkan `rqt:=true` bila mau.

### Tanpa robot (simulasi)

Robot palsu menggantikan Dobot, jadi seluruh dashboard dan kontrolnya bisa dicoba tanpa USB:

```bash
source ~/Documents/Dobot/env.sh
python3 dobot_real_control/test/fake_dobot.py --ros-args -p initial:="[0.0, 20.0, 30.0, 0.0]" &
ros2 launch dobot_real_control real_robot_sliders.launch.py bringup:=false
```

Lalu nyalakan toggle **Motion** di dashboard. Robot palsu hanya menguji logika kontrol dan batas software; ia tidak meniru batas mekanik
atau suara motor menggeret. Untuk sekadar melihat model 3D: `ros2 launch dobot_description display.launch.py gui:=true`.

## Dokumentasi

| Dokumen | Isi |
|---|---|
| [`PANDUAN_DOBOT.md`](docs/PANDUAN_DOBOT.md) | Langkah demi langkah: instalasi, menjalankan, menggerakkan, menghentikan |
| [`DOKUMENTASI.md`](docs/DOKUMENTASI.md) | Dokumentasi lengkap: arsitektur, UI, mode aman, referensi, perubahan, pengujian, troubleshooting |
| [`docs/UPSTREAM_README.md`](docs/UPSTREAM_README.md) | README asli repo (dokumentasi upstream, utuh) |
| [`TUTORIAL_SIMULATION_AND_VISUALIZATION.md`](docs/TUTORIAL_SIMULATION_AND_VISUALIZATION.md) | Simulasi dan visualisasi |

## Perlu diketahui

- Robot asli bisa bergerak. Kosongkan area kerja, mulai dari gerakan kecil dan pelan.
- Gripper dan suction tidak punya sensor: tampilan hanya menunjukkan perintah terakhir. Posisi gripper di antara
  buka dan tutup penuh adalah perkiraan berbasis waktu.
- Koneksi USB bisa putus; stack lalu harus di-restart (lihat bagian troubleshooting di dokumentasi).
- Batas aman ±88° (J1) hanya berlaku untuk gerak lewat dashboard dan `arm_bridge`. Tombol jog Control Panel dan
  `/PTP_action` langsung **belum** dibatasi, dan batas itu belum diuji di robot asli.

## Lisensi

MIT. Hak cipta stack kontrol asli © 2023 Jan Kaniuka.
