
# Tutorial: simulasi Dobot Magician + visualisasi v2 dan v3

Tiga hal yang dijalankan, masing-masing di terminal sendiri:

| Terminal | Perintah | Fungsi |
|---|---|---|
| 1 | `ros2 launch dobot_gazebo sim.launch.py` | Simulasi: Gazebo + rqt (slider untuk menggerakkan robot). Tanpa RViz |
| 2 | `ros2 launch dobot_visualization_tools_v2 visualization_v2.launch.py` | Monitor FK + wilayah jangkauan **flange** |
| 3 (atau ganti 2) | `ros2 launch dobot_visualization_tools_v2 visualization_v3.launch.py` | Monitor FK + wilayah jangkauan **ujung jari gripper**, dipotong di meja |

RViz dibuka oleh launch visualisasi (v2 dan v3), bukan oleh simulasi. Urutannya: simulasi dulu, baru visualisasi. Visualisasi hanya membaca topik (`/joint_states`, `/robot_description`),
tidak pernah mengirim perintah ke robot, jadi aman dijalankan kapan saja setelah simulasi hidup.

---

## 1. Persiapan (sekali saja)

```bash
sudo apt update
sudo apt install ros-humble-rqt-joint-trajectory-controller python3-opengl python3-pyqt5

cd ~/Projects/magician_ros2
source /opt/ros/humble/setup.bash
colcon build --packages-select dobot_gazebo dobot_visualization_tools_v2
```

* Peringatan `Unknown distribution option: 'tests_require'` saat build tidak berbahaya.
* Kalau `dobot_description` belum pernah dibangun, tambahkan namanya ke `--packages-select`.
* Build ulang `dobot_visualization_tools_v2` setiap kali kodenya diubah.

## 2. Di setiap terminal baru

```bash
source /opt/ros/humble/setup.bash
source ~/Projects/magician_ros2/install/setup.bash
```

Kalau ada mesin ROS 2 lain di jaringan yang sama (mis. simulasi Gazebo orang lain), isolasi dulu. Nilainya **harus sama
di semua terminal** yang Anda pakai untuk simulasi dan visualisasi:

```bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
```

---

## 3. Terminal 1: simulasi

```bash
ros2 launch dobot_gazebo sim.launch.py
```

Dua jendela terbuka dalam sekitar 10–20 detik: **Gazebo** dan **rqt** (slider). RViz tidak dibuka di sini.

1. Di rqt pilih `/controller_manager` dan `arm_controller` (biasanya terpilih otomatis).
2. **Tekan tombol power merah** di rqt. Slider baru aktif setelah itu.
3. Geser slider. `speed scaling` mengatur kecepatan gerak.

| Slider | Gerakan | Batas |
|---|---|---|
| `magician_joint_1` | putar basis | ±125° |
| `magician_joint_2` | lengan belakang | −5° … 90° |
| `magician_joint_3` | lengan depan | −15° … 70° |
| `magician_joint_4` | putar end-effector | ±150° |
| `magician_joint_prismatic_l` | bukaan gripper | 0 … 0,0135 m |

Cek bahwa simulasi sehat (terminal lain):

```bash
ros2 control list_controllers      # joint_state_broadcaster dan arm_controller harus "active"
ros2 topic hz /joint_states        # sekitar 1000 Hz (controller manager 1 kHz)
```

> Beberapa kombinasi J2/J3 membuat gripper menabrak meja. Itu fisika yang benar: sendi berhenti dan tertahan kontak.

**Berhenti:** tutup jendela Gazebo, atau `Ctrl+C` di terminal 1.

---

## 4. Terminal 2: visualisasi v2 (TCP = flange)

```bash
ros2 launch dobot_visualization_tools_v2 visualization_v2.launch.py
```

Terbuka **dua jendela**: monitor "Dobot Magician · Forward Kinematics" dan RViz yang menampilkan robot
serta **wilayah hijau transparan**. Tanpa `use_sim_time:=true` RViz juga bekerja dengan baik di simulasi; tambahkan
opsi itu kalau Anda melihat peringatan TF.

Opsi:

| Opsi | Bawaan | Arti |
|---|---|---|
| `rviz:=false` | `true` | tidak membuka RViz baru |
| `region:=false` | `true` | tidak menerbitkan wilayah jangkauan |
| `use_sim_time:=true` | `false` | RViz mengikuti `/clock` Gazebo |
| `joint_topic:=dobot_joint_states` | `joint_states` | topik sendi lain (konvensi J3 absolut, lihat panel parameter) |
| `tcp_topic:=...` | `dobot_TCP` | TCP dari driver robot asli (untuk cross-check) |

### Cara membaca monitor

* **Joints**: sudut tiap sendi, selisih dari referensi, kecepatan, bar posisi dalam batas.
* **TCP position**: X, Y, Z, r dalam mm dan derajat.
* **Homogeneous transformation matrix**: `T = Rz(J1)·Tx(ρ)·Tz(z)·Rz(J4)`, kolom keempat adalah posisi (mm).
* **Forward-kinematics formulas**: rumus dengan angka live. Angka **oranye** baru saja berubah (memudar sekitar 1 detik).
* **Cross-check**: selisih model terhadap rantai URDF (selalu ada) dan terhadap `/dobot_TCP` (hanya robot asli;
  di simulasi tertulis "no data").
* **Side view / Top view**: robot digambar dari mesh URDF asli, lengkap dengan busur sudut, TCP, dan jejak TCP.
* **Freeze** menahan semua angka. **Set reference** membuat kolom "Δ from reference" menghitung dari sekarang.
* **Parameters & connection**: panjang lengan, offset TCP, mode J3, satuan sendi, topik. Klik *Apply topics* setelah
  mengubah topik.

Di v2, TCP adalah **flange gripper** (tanpa offset ujung jari), dan wilayah hijau adalah jangkauan flange. Wilayah ini
hanya muncul di RViz, tidak di monitor.

**Berhenti:** `Ctrl+C` di terminal 2. Menutup jendela monitor saja tidak menghentikan node lain di launch itu.

---

## 5. Terminal 3: visualisasi v3 (TCP = ujung jari, wilayah dipotong di meja)

```bash
ros2 launch dobot_visualization_tools_v2 visualization_v3.launch.py
```

Opsinya sama dengan v2, ditambah `ground_margin:=<mm>` (jarak aman di atas meja, bawaan 0).

Bedanya dengan v2:

| | v2 | v3 |
|---|---|---|
| TCP di monitor | flange gripper | **ujung jari**, 104,8 mm di bawah flange (diukur dari mesh URDF) |
| `dz` di panel parameter | 0,00 mm | −104,80 mm |
| Wilayah hijau | jangkauan flange | jangkauan **ujung jari**, **dipotong di bidang meja** (z ≥ −131,3 mm) |
| Wilayah di monitor | tidak ada | ada: irisan ρ–z (tampak samping) dan jejak dari atas (tampak atas) |
| Topik wilayah | `/dobot_reachable_region` | `/dobot_reachable_region_v3` |

Kotak centang **Show reachable region** (panel parameter) menyembunyikan wilayah di monitor. Wilayah v3 tidak memperhitungkan
kolom base: yang dihitung hanya bidang meja.

**v2 dan v3 boleh berjalan bersamaan**: nama node, topik wilayah, dan konfigurasi RViz-nya berbeda. Mulai v3 di terminal 3
saat v2 sudah berjalan di terminal 2 (diuji berdampingan terhadap simulasi yang sama). Masing-masing membuka RViz-nya
sendiri, jadi akan ada dua RViz; pakai `rviz:=false` pada salah satunya kalau satu sudah cukup.

**Berhenti:** `Ctrl+C` di terminalnya.

---

## 6. Latihan: gerakkan robot dan bandingkan

Selain slider, robot bisa digerakkan dari terminal (di terminal mana pun yang sudah di-*source*):

```bash
ros2 topic pub -w 1 --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [magician_joint_1, magician_joint_2, magician_joint_3, magician_joint_4, magician_joint_prismatic_l],
    points: [{positions: [0.8, 0.5, 0.3, 1.0, 0.01], time_from_start: {sec: 3}}]}"
```

Ganti `positions: [J1, J2, J3, J4, gripper]` (radian, gripper dalam meter) dengan pose berikut. Angka acuan di monitor setelah
robot berhenti:

| Pose `[J1, J2, J3, J4, gripper]` | v2 (flange) | v3 (ujung jari) |
|---|---|---|
| `[0.8, 0.5, 0.3, 1.0, 0.01]` aman, jauh di atas meja | X 158,25 · Y 162,94 · **Z +13,02** · r 103,13 | X dan Y sama · **Z −91,78** |
| `[0.5, 0.8, 0.09, 0.3, 0.0]` ujung jari tepat di atas meja | **Z −20,17** | **Z ≈ −125** (meja di −131,3) |
| `[0.0, 0.9, 0.46, 0.0, 0.0]` diminta jauh di bawah meja | robot berhenti kena meja | ujung jari berhenti di **Z ≈ −131** |

Pose ketiga memperlihatkan alasan pemotongan di v3: robot tidak bisa menembus meja, dan di simulasi ujung jari berhenti
tepat di bidang tempat wilayah hijau dipotong (terukur −131,1 mm terhadap bidang −131,3 mm).

Hal lain yang bisa dicoba:

* Geser J1 pelan-pelan dan lihat jejak oranye TCP di tampak atas. *Clear trail* menghapusnya.
* Klik **Freeze**, gerakkan robot (angka diam), lalu klik lagi (Resume).
* Klik **Set reference** lalu gerakkan robot: kolom Δ dan kecepatan menghitung dari titik itu.
* Buka/tutup gripper lewat slider `magician_joint_prismatic_l`: tinggi ujung jari tidak berubah, jadi wilayah tidak berubah.

---

## 7. Memakai RViz sendiri

Simulasi tidak membuka RViz. Kalau Anda lebih suka RViz yang Anda buka sendiri (atau yang sudah terbuka), jalankan
visualisasi dengan `rviz:=false`, lalu di RViz Anda: **Add → By topic → pilih `/dobot_reachable_region` (v2) atau
`/dobot_reachable_region_v3` (v3) → Marker**, dan setel *Durability Policy* ke *Transient Local*. Tambahkan juga display
*RobotModel* (Description Topic `/robot_description`) dan setel *Fixed Frame* ke `magician_root_link`.

---

## 8. Masalah umum

| Gejala | Penyebab dan solusi |
|---|---|
| Badge monitor "NO DATA" | Simulasi belum jalan, atau `ROS_DOMAIN_ID` / `ROS_LOCALHOST_ONLY` berbeda antar terminal. Cek `ros2 topic hz /joint_states` di terminal yang sama. |
| Tampak samping/atas menulis "Loading robot model" atau robot tidak tergambar | `/robot_description` belum diterima. Pastikan simulasi (robot_state_publisher) sudah jalan, lalu tunggu beberapa detik. |
| Wilayah hijau tidak muncul di RViz | Pakai topik yang benar (v2: `/dobot_reachable_region`, v3: `/dobot_reachable_region_v3`) dengan Durability *Transient Local*. Cek `ros2 topic info <topik>`. |
| Slider rqt abu-abu | Tombol power merah belum ditekan, atau `arm_controller` belum aktif (`ros2 control list_controllers`). |
| rqt tidak muncul, ada pesan apt di terminal | `sudo apt update && sudo apt install ros-humble-rqt-joint-trajectory-controller` |
| Error OpenGL / `ModuleNotFoundError: OpenGL` atau PyQt5 | `sudo apt install python3-opengl python3-pyqt5` |
| Robot tidak mencapai pose yang diminta | Kemungkinan gripper menabrak meja. Coba pose lain (lihat latihan). |
| Tombol *Align TCP offset to driver* abu-abu | Normal di simulasi: tidak ada `/dobot_TCP`, hanya robot asli yang menerbitkannya. |
| Baris "FK − URDF" di cross-check oranye setelah *Align* | Wajar: Anda menyamakan TCP model dengan definisi driver, bukan titik di URDF. |
| Dua simulasi di satu mesin saling mengganggu | `ROS_DOMAIN_ID` tidak memisahkan Gazebo. Pakai `IGN_PARTITION` berbeda di tiap terminal. |
| Perubahan kode tidak terlihat | `colcon build --packages-select dobot_visualization_tools_v2`, lalu `source install/setup.bash` lagi. |

---

## 9. Ringkasan perintah

```bash
# setiap terminal
source /opt/ros/humble/setup.bash && source ~/Projects/magician_ros2/install/setup.bash

# terminal 1
ros2 launch dobot_gazebo sim.launch.py

# terminal 2
ros2 launch dobot_visualization_tools_v2 visualization_v2.launch.py

# terminal 3
ros2 launch dobot_visualization_tools_v2 visualization_v3.launch.py

# pengecekan
ros2 control list_controllers
ros2 topic hz /joint_states
ros2 topic info /dobot_reachable_region_v3
```

Untuk robot asli, urutannya sama: jalankan bringup robot sebagai ganti terminal 1 (belum diuji pada perangkat keras),
lalu perintah visualisasi yang sama. Dokumentasi teknis paket ada di `dobot_visualization_tools_v2/README.md` dan
`dobot_gazebo/README.md`.


cd ~/Projects/magician_ros2
source /opt/ros/humble/setup.bash
colcon build --packages-select dobot_gazebo dobot_visualization_tools_v2 dobot_hand_teleop   # sekali, atau setelah ada perubahan
source install/setup.bash
ros2 launch dobot_hand_teleop hand_teleop.launch.py
