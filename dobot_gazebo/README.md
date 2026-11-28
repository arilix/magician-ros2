# dobot_gazebo

Simulasi Dobot Magician (4 DOF + gripper) di **Gazebo Fortress**, digerakkan dengan
**slider rqt** (`rqt_joint_trajectory_controller`) lewat `ros2_control`. RViz tidak dibuka di sini:
launch `visualization_v2` / `visualization_v3` (paket `dobot_visualization_tools_v2`) membuka RViz sendiri.

## Persiapan (sekali saja)

```bash
sudo apt update && sudo apt install ros-humble-rqt-joint-trajectory-controller
cd ~/Projects/magician_ros2
colcon build --packages-select dobot_gazebo
source install/setup.bash
```

Tanpa paket rqt itu, launch tetap menjalankan Gazebo dan mencetak perintah instalasi di atas.

## Menjalankan

```bash
ros2 launch dobot_gazebo sim.launch.py
```

Dua jendela terbuka: Gazebo dan rqt. Di rqt: pilih `/controller_manager` dan
`arm_controller` (biasanya terpilih otomatis), **tekan tombol power merah** untuk mengaktifkan,
lalu geser slider. `speed scaling` mengatur kecepatan gerak. Menutup jendela Gazebo menghentikan semuanya.

Kalau ada mesin ROS 2 lain di jaringan yang sama (mis. simulasi Gazebo orang lain yang menerbitkan
`/clock`), jalankan dulu `export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1` di setiap terminal.
`ROS_DOMAIN_ID` tidak mengisolasi Gazebo itu sendiri: dua simulasi `dobot_world` di mesin yang sama saling
terhubung lewat transport Gazebo (permintaan spawn bisa nyasar ke sim yang lain). Untuk menjalankan dua
sim sekaligus, beri `IGN_PARTITION` berbeda di tiap terminal.

Tanpa rqt, perintah manual yang sama dengan yang dikirim slider:

```bash
ros2 topic pub -w 1 --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [magician_joint_1, magician_joint_2, magician_joint_3, magician_joint_4, magician_joint_prismatic_l],
    points: [{positions: [0.8, 0.5, 0.3, 1.0, 0.01], time_from_start: {sec: 3}}]}"
```

## Matriks forward kinematics

Launch terpisah dari `sim.launch.py`. Jalankan simulasi dulu, lalu di terminal lain:

```bash
ros2 launch dobot_gazebo fk_matrix.launch.py
```

Jendela kecil menampilkan matriks homogen 4×4 `T` dari `magician_base_link` ke
`magician_link_gripper_core`, dan angkanya berubah real-time saat slider digeser. Kiri-atas 3×3 =
orientasi, kolom kanan (tebal) = posisi dalam meter, baris bawah selalu `0 0 0 1`.

Matriks **dihitung dari sudut joint** (`/joint_states`) memakai rantai kinematika dari URDF
(`/robot_description`, termasuk aturan mimic), bukan dibaca dari TF. Hasilnya cocok dengan TF
`robot_state_publisher`. Karena hanya butuh dua topik itu, GUI ini juga jalan untuk robot asli.

Frame bisa diganti lewat argumen, mis. untuk melihat matriks lengan bawah:

```bash
ros2 launch dobot_gazebo fk_matrix.launch.py end_effector_frame:=magician_link_3
```

Titik asal `magician_base_link` sama dengan yang dipakai `dobot_kinematics` (sumbu joint 1, setinggi
bahu, 0,131 m di atas alas). Frame ujung adalah flange gripper (`magician_link_gripper_core`, ikut
berputar dengan joint 4); belum ada offset ke ujung jari gripper.

## Slider

| Joint | Gerakan | Batas |
|---|---|---|
| `magician_joint_1` | putar basis | ±125° |
| `magician_joint_2` | lengan belakang | -5° … 90° |
| `magician_joint_3` | lengan depan | -15° … 70° |
| `magician_joint_4` | putar end-effector | ±150° |
| `magician_joint_prismatic_l` | bukaan gripper (m) | 0 … 0.0135 |

Batas diambil dari `dobot_description`. Sambungan parallelogram (`*_mimic_1`, `*_mimic_2`) dan rahang
kanan gripper tidak punya slider: mengikuti joint masternya (posisi = −master).

## Catatan desain

- **Geometri sama dengan robot asli**: `urdf/magician_gazebo.urdf.xacro` meng-include
  `dobot_description/model/magician.urdf.xacro` untuk panjang link, offset mesh, dan batas joint.
  Yang ditambahkan: inersia, collision, `<ros2_control>`, dan jangkar ke `world`.
- **Massa dan inersia adalah perkiraan kasar** (total ≈ 3,4 kg, inersia = kotak pembatas tiap link).
  Cukup untuk robot yang dikontrol posisi, bukan untuk identifikasi dinamika.
- **Kombinasi joint_2/joint_3 tertentu menabrak lantai** (gripper menjuntai ±10 cm di bawah
  pergelangan). Itu fisika yang benar, bukan bug: joint akan berhenti dan tertahan kontak. Contoh pose
  aman: `[0.8, 0.5, 0.3, 1.0, 0.01]`.
- **RViz** (dari launch visualisasi) memakai `/joint_states` dari Gazebo, jadi selalu sama dengan Gazebo. Plugin
  Gazebo melaporkan joint mimic sebagai `<nama>_mimic`; RViz tetap benar karena tag `<mimic>` di URDF
  dipakai `robot_state_publisher`.
- Collision gripper memakai kotak, bukan mesh: mesh visual gripper berisi submesh rusak (tanpa normal)
  yang membuat Gazebo crash saat dipakai sebagai collision.
- **Opsi xacro `finger_collision:=true`** memberi jaw kolisi berupa bantalan jari (8 × 9 × 25 mm, gesekan 1,5) sebagai ganti kotak
  sebesar seluruh jaw; dipakai oleh `dobot_hand_teleop` untuk menjepit kubus. Bawaannya `false`: model world 1 tidak berubah.
- **Jari gripper yang "menempel" di batas sendi (diperbaiki).** Jari yang berada tepat di batas sendinya (0 atau 0,0135 m, mis.
  slider rqt di ujung) kadang tidak merespons perintah berikutnya sampai sendi lain bergerak; berlaku untuk batas mana pun. Di
  model awal 6 dari 14 siklus tutup/buka acak macet, sekarang 16 dari 16 berhasil. Perbaikannya: robot yang di-spawn ke Gazebo
  memakai batas jari 1 mm lebih longgar (xacro `jaw_physics_margin:=0.001`), sedangkan `/robot_description` (robot_state_publisher,
  slider rqt) tetap 0 … 0,0135 m. Karena itu `sim.launch.py` me-spawn robot dari `-string` hasil xacro kedua, bukan dari
  `-topic robot_description`.
- **Lengan terlalu lamban (diperbaiki).** Plugin Gazebo menggerakkan sendi dengan `kecepatan = 0,1 × galat × update_rate`; pada
  100 Hz tiap sendi seperti sistem orde-satu dengan konstanta waktu ±0,85 detik. `config/controllers.yaml` sekarang memakai
  `update_rate: 1000` (konstanta waktu ±0,12 detik, terukur pada lompatan J2 0,5 rad). Akibatnya `/joint_states` terbit 1 kHz
  (`ros2 topic hz /joint_states` menunjukkan ±1000).
- Kontrol posisi di plugin Gazebo adalah P-controller kecepatan (`position_proportional_gain`
  default 0,1); pelacakan trajectory 3 detik konvergen tepat ke target.
