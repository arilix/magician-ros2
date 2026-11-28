# dobot_hand_teleop

Mengendalikan Dobot Magician dengan pose tangan (MediaPipe + webcam) di Gazebo **world 2**, yang berisi sebuah **kubus 20 mm**
yang bisa dijepit gripper. Ibu jari dan telunjuk dipakai sebagai gripper. Tampilannya sama dengan `visualization_v3`
(monitor FK dengan TCP = ujung jari, wilayah jangkauan hijau di RViz dan di monitor).

```bash
cd ~/Projects/magician_ros2
colcon build --packages-select dobot_gazebo dobot_visualization_tools_v2 dobot_hand_teleop
source install/setup.bash
ros2 launch dobot_hand_teleop hand_teleop.launch.py
```

Empat jendela terbuka: **Gazebo** (world 2), **monitor** FK, **RViz**, dan **pratinjau kamera** ("Dobot hand teleop").

## Cara memakainya

1. Duduk sekitar 50–60 cm dari webcam dengan pencahayaan cukup. Telapak menghadap kamera, jari ke atas.
2. Tahan tangan di posisi nyaman, lalu tekan **`c`** di jendela pratinjau: kotak putih ("kotak kontrol") berpindah ke tangan Anda.
   Ukuran tangan saat itu menjadi "jarak netral".
3. Gerakkan telapak di dalam kotak:

   | Gerakan tangan | Gerakan robot (frame `magician_base_link`) |
   |---|---|
   | ke kanan / kiri | ujung gripper ke kanan / kiri di layar Gazebo (−y / +y) |
   | naik / turun | ujung gripper naik / turun (4 mm … 100 mm di atas meja) |
   | mendekat / menjauh dari kamera | gripper maju / mundur (x = 0,14 … 0,26 m) |
   | memutar tangan (roll) | gripper berputar (J4, yaw alat ±90°) |
   | **ibu jari dan telunjuk dirapatkan** | gripper menutup; direnggangkan: gripper terbuka |

   Kamera Gazebo di world 2 ada di belakang-samping robot dan menghadap ke depan (+x), sehingga kanan layar kira-kira −y:
   tangan ke kanan = gripper ke kanan di layar.
4. Tombol di pratinjau: **`c`** pusatkan kotak pada tangan, **spasi** jeda/lanjut, **`q`** keluar.
5. Tangan tidak terdeteksi lebih dari 0,4 detik: robot **menahan pose**. Tangan kembali: robot melanjutkan dari pose sekarang
   (tidak melompat).

### Menjepit kubus

Kubus ada di (x = 0,20 m, y = 0) pada tanah, tepat di tengah kotak kerja (tangan di tengah kotak, `nx = nz = 0`).

1. Renggangkan ibu jari dan telunjuk (gripper terbuka penuh), geser tangan sampai ujung gripper tepat di atas kubus.
2. Turunkan tangan sampai ujung gripper hampir menyentuh tanah (batas bawah otomatis: 4 mm di atas meja).
3. Rapatkan ibu jari dan telunjuk: gripper menjepit (sendi jari berhenti di ≈9,4 mm; lebar kubus 20 mm).
4. Angkat dan geser tangan; renggangkan jari untuk melepas.

Seberapa teliti? Diukur di simulasi: celah antar bantalan jari saat terbuka 27 mm, jadi kubus 20 mm masih terjepit bila ujung
gripper meleset **±3 mm** ke samping (arah buka-tutup jari); **4 mm** sudah meleset. Kubus yang miring sampai **20°** terhadap
gripper tetap terjepit (jari memutarnya lurus). Memutar tangan membantu bila kubus tidak sejajar.
Satu piksel di pratinjau ≈ 0,7 mm di robot (ke samping), jadi gerakkan tangan pelan di dekat kubus.

## Bagian-bagiannya

```
webcam ─> hand_tracker (MediaPipe)  ─ hand/pose, hand/pinch ─>  teleop_controller ─ /arm_controller/joint_trajectory ─> Gazebo
           preview window, kotak kontrol                          IK, batas wilayah, perataan                          world 2
                                                                  teleop/tip_target (debug)        visualization_v3 membaca /joint_states
```

* `worlds/dobot_world2.sdf`: world 2 = world 1 + `grasp_cube` (20 mm, 20 g, gesekan 1,5) + kamera GUI dari belakang robot.
* `launch/sim_world2.launch.py`: Gazebo world 2, robot dengan **bantalan jari** (`finger_collision:=true` di xacro `dobot_gazebo`),
  controller. Opsi `headless:=true` untuk tanpa jendela Gazebo.
* `launch/hand_teleop.launch.py`: semuanya (di atas + `visualization_v3` + pengendali + pelacak).
* `hand_tracker.py` (jalan di venv MediaPipe), `teleop_controller.py` (jalan di Python ROS biasa).
* Logika murni yang diuji: `hand_features.py` (landmark → posisi/ukuran/roll/pinch), `ik.py` (IK tertutup + wilayah jangkauan),
  `teleop_logic.py` (pemetaan, batas, penghalusan, gripper).

Pengendali menghitung IK untuk **ujung gripper** (104,8 mm di bawah flange, diukur dari mesh URDF) dan membatasi targetnya ke wilayah
jangkauan yang sama dengan yang ditampilkan `visualization_v3` (batas sendi URDF, dipotong di meja + 4 mm). Target di luar wilayah
diganti titik terdekat di tepinya. Ujung gripper bergerak menuju target dengan kecepatan maksimum 0,3 m/s.

## Persiapan MediaPipe (sudah dibuat di mesin ini)

MediaPipe dan OpenCV ada di venv terpisah supaya `numpy`/`opencv` workspace lain tidak terganggu:

```bash
virtualenv --python /usr/bin/python3 ~/python_env/dobot_handpose        # python3-venv tidak terpasang, virtualenv ada
~/python_env/dobot_handpose/bin/pip install numpy==1.26.4 opencv-python==4.9.0.80 "protobuf>=4.25.3,<5" \
    absl-py attrs flatbuffers matplotlib
~/python_env/dobot_handpose/bin/pip install --no-deps mediapipe==0.10.21
```

Versi 0.10.21 dipilih karena masih punya API `mp.solutions.hands` dengan model tangan di dalam wheel (tidak mengunduh model).
Peringatan "mediapipe requires sounddevice" tidak berpengaruh. Venv memakan sekitar 410 MB. Launch memakai Python venv itu
untuk pelacak (`python:=...` untuk menggantinya); `rclpy` tetap terlihat lewat `PYTHONPATH` dari `source install/setup.bash`.

## Argumen launch

| Argumen | Bawaan | Arti |
|---|---|---|
| `camera:=1` | `0` | `/dev/video<N>` |
| `python:=...` | `~/python_env/dobot_handpose/bin/python` | Python dengan mediapipe dan opencv |
| `preview:=false` | `true` | tanpa jendela pratinjau |
| `headless:=true` | `false` | Gazebo tanpa jendela |
| `rviz:=false` / `region:=false` | `true` | tanpa RViz / tanpa wilayah jangkauan di RViz |
| `use_sim_time:=true` | `false` | RViz mengikuti `/clock` |
| `ground_margin:=...` | `4.0` | mm ujung gripper di atas meja (juga memotong wilayah jangkauan) |

Parameter lain (ukuran kotak kerja, kecepatan, ambang pinch, penghalusan) ada di `config/teleop.yaml` dengan komentar.
Ambang pinch muncul dua kali (pelacak hanya untuk menggambar status gripper, pengendali untuk memerintah); samakan nilainya.

Bila gripper tidak menutup penuh saat Anda merapatkan jari, naikkan `pinch_closed`; bila tidak terbuka penuh, turunkan `pinch_open`.
Bila gerak tangan terasa terlalu kasar, naikkan `smoothing_time`; terlalu lamban, turunkan.

## Yang diukur dan diperbaiki di sepanjang pembuatan

* **Jari gripper.** Kolisi asli simulasi adalah kotak sebesar seluruh jaw (sampai 56 mm ke samping) dan kedua kotak saling
  menumpuk. Untuk menjepit dibuat kolisi **bantalan jari** (8 × 9 × 25 mm, permukaan dalam di ±0,6 mm) dengan gesekan 1,5, hanya aktif
  dengan `finger_collision:=true` (world 1 tidak berubah).
* **Jari "menempel" di batas.** Jari yang berada tepat di batas sendinya (berapa pun nilainya) kadang tidak merespons perintah
  berikutnya sampai sendi lain bergerak (bergantung pada arah gerak J4/J1 terakhir; terjadi juga tanpa kolisi jari dan di world 1).
  Robot yang di-spawn ke Gazebo memakai batas jari 1 mm lebih longgar (`jaw_physics_margin` di xacro `dobot_gazebo`, dipakai oleh
  `sim.launch.py` dan `sim_world2.launch.py`): 16 dari 16 siklus tutup/buka dengan perintah tepat 0 dan 13,5 mm berhasil.
  Perintah gripper teleop tetap dijaga 0,5 mm dari batas (0,5 … 13,0 mm) sebagai lapis kedua.
* **Lamban.** Plugin Gazebo menggerakkan sendi dengan `kecepatan = 0,1 × galat × update_rate`; dengan controller manager 100 Hz
  lengan tertinggal dari target dengan konstanta waktu ±0,85 detik. `dobot_gazebo/config/controllers.yaml` sekarang memakai
  `update_rate: 1000` (±0,12 detik, tanpa overshoot), untuk world 1 dan world 2. Akibatnya `/joint_states` terbit 1 kHz.
* **Beban CPU monitor.** Dengan 1 kHz, monitor memakai 400% CPU (loop pompa ROS yang memanggil `spin_once` kosong 151 µs sebanyak
  20 kali per 2 ms, ditambah thread OpenBLAS yang berputar). Sekarang executor ROS berjalan di thread sendiri, pesan diterima mentah
  dan hanya ±100 Hz yang didekode, `OPENBLAS_NUM_THREADS=1`, dan tampak GL digambar ulang hanya bila datanya berubah: sekitar 45% saat diam.

## Pengujian

```bash
cd ~/Projects/magician_ros2 && source /opt/ros/humble/setup.bash && source install/setup.bash
python3 -m pytest dobot_hand_teleop/test dobot_visualization_tools_v2/test -q
```

Tes mencakup fitur tangan dari landmark sintetis, IK (termasuk ujung gripper di rantai URDF resmi), pemetaan teleop (arah, batas
sendi, meja, kecepatan, gripper, yaw), dan logika monitor.

Diuji di simulasi (headless dan dengan jendela) memakai tangan sintetis yang menerbitkan `hand/pose` dan `hand/pinch`: turun ke
kubus, jepit, angkat 72 mm, geser 60 mm, turun, lepas; kubus mendarat di (200 ; −60 ; 10) mm dan ujung gripper mengikuti target
sampai 0,1 mm saat diam.

**Belum diuji dengan tangan sungguhan**: kualitas pelacakan MediaPipe pada tangan Anda, kenyamanan pemetaan, dan ambang pinch yang
cocok untuk Anda tidak bisa saya ukur. Kamera hanya saya buka untuk memastikan bisa dibaca dan prosesnya berjalan; tidak ada gambar kamera yang
disimpan atau dilihat. Ambang dan ukuran kotak di `config/teleop.yaml` adalah titik awal yang perlu disetel.
