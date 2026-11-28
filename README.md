# Dobot Magician + ROS 2

Stack kontrol **ROS 2 Humble** untuk lengan robot **Dobot Magician**, lengkap dengan simulasi, visualisasi, dan
**jendela monitor yang bisa menggerakkan robot asli** lewat slider.

Fork dari [`jkaniuka/magician_ros2`](https://github.com/jkaniuka/magician_ros2) (MIT).

![Monitor FK](docs/images/fk_monitor.png)

## Apa yang ada di sini

| Bagian | Fungsi |
|---|---|
| Stack kontrol (upstream) | Driver, gerak point-to-point, homing, kinematika, gripper, suction, diagnostik, RViz |
| `dobot_real_control` | Menggerakkan robot asli lewat slider dengan **mode aman** (batas sendi, batas meja, batas kecepatan) |
| `dobot_visualization_tools_v2` | Monitor forward kinematics, model 3D, reachable region, dan **kontrol langsung**: slider sendi, gripper, suction, motion, STOP, tema terang/gelap |
| `dobot_gazebo` | Simulasi Gazebo dengan slider rqt |
| `dobot_hand_teleop` | Teleoperasi dengan pose tangan (webcam) untuk robot simulasi |

## Mulai cepat

Prasyarat: Ubuntu 22.04, ROS 2 Humble, Dobot Magician terhubung lewat USB. Instalasi lengkap ada di
[`PANDUAN_DOBOT.md`](PANDUAN_DOBOT.md).

```bash
source ~/Documents/Dobot/env.sh                                   # environment (lihat panduan)
ros2 launch dobot_real_control real_robot_sliders.launch.py       # robot asli, awalnya hanya membaca
ros2 service call /dobot_homing_service dobot_msgs/srv/ExecuteHomingProcedure   # homing (robot baru dinyalakan)
```

Lalu di jendela monitor: **Enable motion**, seret bar slider sendi. **STOP** untuk berhenti.

## Dokumentasi

| Dokumen | Isi |
|---|---|
| [`PANDUAN_DOBOT.md`](PANDUAN_DOBOT.md) | Langkah demi langkah: instalasi, menjalankan, menggerakkan, menghentikan |
| [`DOKUMENTASI.md`](DOKUMENTASI.md) | Dokumentasi lengkap: arsitektur, UI, mode aman, referensi, perubahan, pengujian, troubleshooting |
| [`docs/UPSTREAM_README.md`](docs/UPSTREAM_README.md) | README asli repo (dokumentasi upstream, utuh) |
| [`TUTORIAL_SIMULATION_AND_VISUALIZATION.md`](TUTORIAL_SIMULATION_AND_VISUALIZATION.md) | Simulasi dan visualisasi |

## Perlu diketahui

- Robot asli bisa bergerak. Kosongkan area kerja, mulai dari gerakan kecil dan pelan.
- Gripper dan suction tidak punya sensor: tampilan hanya menunjukkan perintah terakhir. Posisi gripper di antara
  buka dan tutup penuh adalah perkiraan berbasis waktu.
- Koneksi USB bisa putus; stack lalu harus di-restart (lihat bagian troubleshooting di dokumentasi).

## Lisensi

MIT. Hak cipta stack kontrol asli © 2023 Jan Kaniuka.
