# Simulasi Autonomous Mobile Robot di Gazebo + ROS 2 + RViz

Project ini adalah simulasi robot mobile berbasis ROS 2 dengan Gazebo Harmonic dan RViz2. Fokus utamanya adalah robot kotak kecil dengan kamera yang bergerak di lapangan simulasi, mendeteksi bola berwarna hijau dan merah, lalu memilih jalur/gerbang yang benar untuk melewatinya sambil menghindari rintangan.

Folder kerja yang dipakai di sini adalah:

- `src/obstacle_auto_capture/src/obstacle_sim/` : package ROS utama
- `src/obstacle_auto_capture/src/obstacle_sim/worlds/` : file world Gazebo
- `src/obstacle_auto_capture/src/obstacle_sim/urdf/` : deskripsi robot (URDF)
- `src/obstacle_auto_capture/src/obstacle_sim/launch/` : launcher ROS
- `src/obstacle_auto_capture/src/obstacle_sim/config/` : bridge topic ROS-Gazebo
- `src/obstacle_auto_capture/src/obstacle_sim/obstacle_sim/` : node ROS dan logika utama
- `src/obstacle_auto_capture/src/obstacle_sim/rviz/` : konfigurasi RViz

## Ringkasan kesesuaian dengan deskripsi awal

- Menggunakan ROS 2
- Simulasi robot di Gazebo
- Visualisasi di RViz2
- Robot bergerak secara autonomous dengan kamera
- Menggunakan topic ROS seperti `cmd_vel`, `odom`, `camera/image_raw`
- Ada world SDF dan model robot URDF
- Ada logic penghindaran rintangan / gate passing

Struktur project lebih spesifik ke simulasi tugas robot penghindar rintangan berbasis kamera pada lapangan/gerbang tertentu.

## Struktur utama file

### 1. Package ROS
Lokasi package:

`src/obstacle_auto_capture/src/obstacle_sim`

File utama:

- `package.xml` : metadata package ROS
- `setup.py` : registrasi package dan entry points
- `setup.cfg` : konfigurasi packaging

### 2. World Gazebo
Lokasi:

- `worlds/lapangan.sdf` (kiri) dan `worlds/lapangan_right.sdf` (kanan)

Fungsi:
- Mendefinisikan satu arena simulasi berukuran 3 x 3 m
- Mengandung bidang lantai, garis, penanda capture, dan bola hijau-merah sebagai rintangan/gerbang
- Launcher memilih SDF kiri secara default atau SDF kanan yang dicerminkan dengan `side:=right`
- Dibangkitkan dari `field_layout.py`; ubah layout di sana, bukan dengan mengedit SDF hasil generate

### 3. Robot URDF
Lokasi:

- `urdf/robot_kotak.urdf`

Fungsi:
- Mendefinisikan robot kotak dengan:
  - body box
  - roda kiri/kanan
  - caster
  - kamera di depan
  - plugin diff-drive Gazebo
- Robot ini mensimulasikan robot mobile dengan command `cmd_vel` dan output `odom`

### 4. Launch file
Lokasi:

- `launch/sim.launch.py`

Fungsi:
- Menjalankan semua komponen simulasi:
  - Gazebo
  - robot spawn
  - bridge topic ROS-Gazebo
  - robot_state_publisher
  - tf world/odom
  - RViz2
  - node avoider
- Mendukung parameter seperti:
  - `side` : left atau right
  - `gui` : tampilkan GUI Gazebo atau mode headless
  - `rviz` : hidupkan RViz2
  - `autostart` : robot langsung jalan atau menunggu perintah
  - `map_hints` : memakai peta/hints dari layout lapangan

### 5. ROS bridge
Lokasi:

- `config/bridge.yaml`

Fungsi:
- Menghubungkan topik Gazebo dan ROS 2
- Contoh bridge:
  - `/clock`
  - `/cmd_vel`
  - `/odom`
  - `/camera/image_raw`
  - `/camera/camera_info`
  - `/joint_states`
  - `/world/lapangan/dynamic_pose/info` → `/gazebo/dynamic_pose`

Gazebo juga menyediakan `/world/lapangan/dynamic_pose/info`. Bridge meneruskannya sebagai
`/gazebo/dynamic_pose`; node `gazebo_truth_tf` menerbitkan pose model sebagai TF
`world -> base_footprint` khusus untuk posisi aktual robot di RViz. Output pose plugin
diff-drive dialihkan ke `/tf_wheel`; karena konversi Gazebo tidak membawa nama frame,
topik ini hanya untuk inspeksi mentah dan bukan TF ROS yang dapat dipakai langsung.
RViz memakai fixed frame `world` dan display trajectory membaca `/gazebo/odom_truth`,
sehingga jejak robot mengikuti pose aktual Gazebo. `/odom` tetap estimasi roda yang dipakai
kontrol, dan dapat drift ketika roda slip atau robot menyentuh rintangan.

### 6. Logika robot (core logic)
Lokasi:

- `obstacle_sim/field_layout.py`
- `obstacle_sim/avoider_core.py`

Fungsi:
- `field_layout.py` = menggambarkan koordinat lapangan, posisi bola, gerbang, jalur, dan marker, lalu men-generate `worlds/lapangan.sdf`
- `avoider_core.py` = algoritma utama deteksi bola dan perencanaan jalur, tanpa bergantung ROS

Logikanya umumnya:
- ambil frame kamera
- konversi ke HSV
- deteksi objek hijau dan merah
- cari pasangan bola hijau-merah sebagai gerbang
- pilih gerbang sesuai aturan sisi kiri/kanan
- kendalikan robot menuju tengah gerbang
- jalankan fase pulang dan capture jika diperlukan

### 7. Node ROS
Lokasi:

- `obstacle_sim/avoider_node.py`

Fungsi:
- Node ROS utama
- Subscribes:
  - `/camera/image_raw`
  - `/camera/camera_info`
  - `/gazebo/odom_truth` (diubah ke odom lokal dari titik start untuk kontrol)
  - `/avoider/enable`
  - `/avoider/reset`
- Publishes:
  - `/cmd_vel`
  - `/avoider/debug_image`
  - `/avoider/state`
  - `/avoider/capture`
  - `/avoider/capture/blue`
  - `/avoider/capture/green`

Node ini membaca image dan pose ground-truth Gazebo, memanggil `Avoider` dari `avoider_core.py`,
lalu mengirim kecepatan linear dan angular ke robot melalui `/cmd_vel`. `/odom` berbasis roda
tetap tersedia untuk perbandingan/diagnostik. Parameter `use_gazebo_truth:=false` pada node
mengembalikan input pose ke `/odom`.

### 8. Reset robot
Lokasi:

- `obstacle_sim/reset_robot.py`

Fungsi:
- Restart robot tanpa harus menutup Gazebo/launch
- Menghapus model robot lama dan spawn ulang di titik start
- Digunakan ketika robot perlu direset ke awal

### 9. Marker RViz
Lokasi:

- `obstacle_sim/field_markers.py`
- `rviz/sim.rviz`

Fungsi:
- `field_markers.py` menyediakan marker lapangan, tetapi display map tersebut tidak diaktifkan
  pada konfigurasi RViz saat ini.
- `sim.rviz` menampilkan model robot, trajectory ground-truth, kamera langsung, dan dua display
  gambar capture yang terpisah (kotak biru dan hijau). Capture terakhir dikirim saat subscriber
  RViz tersambung agar tetap tampil jika RViz dibuka setelah gambar diambil.

### 10. Test / validation
Lokasi:

- `test/sim_offline.py`
- `test/test_box_phantom.py`

Fungsi:
- Uji logika tanpa menjalankan Gazebo penuh
- Memvalidasi behavior robot dan deteksi penghalang secara simulasi/terpisah

## Prasyarat

Pastikan ROS 2 dan dependency berikut sudah terpasang:

- ROS 2 Jazzy
- Gazebo Harmonic
- `ros_gz_sim`
- `ros_gz_bridge`
- `rviz2`
- `robot_state_publisher`
- `python3-opencv`
- `python3-numpy`

Anda bisa mencoba instalasi sesuai kebutuhan distro ROS 2 Anda, misalnya:

```bash
sudo apt install ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-rviz2 ros-jazzy-robot-state-publisher python3-opencv python3-numpy
```

## Cara build project

Dari root workspace:

```bash
cd /home/setya1/Downloads/asv_ws/asv_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select obstacle_sim
source install/setup.bash
```

Catatan:
- Package ini berada dalam jalur nested: `src/obstacle_auto_capture/src/obstacle_sim`
- Jika `colcon` tidak mendeteksi package, pastikan workspace root benar, atau simbolik/struktur folder sesuai dengan ROS package discovery.

## Cara menjalankan simulasi

### Jalankan default (area kiri / CCW)

```bash
ros2 launch obstacle_sim sim.launch.py
```

### Jalankan area kanan / CW

```bash
ros2 launch obstacle_sim sim.launch.py side:=right
```

### Jalankan tanpa GUI Gazebo (headless)

```bash
ros2 launch obstacle_sim sim.launch.py gui:=false
```

### Jalankan tanpa RViz

```bash
ros2 launch obstacle_sim sim.launch.py rviz:=false
```

### Jalankan robot diam dulu, lalu aktifkan manual

```bash
ros2 launch obstacle_sim sim.launch.py autostart:=false
ros2 topic pub --once /avoider/enable std_msgs/msg/Bool "{data: true}"
```

### Matikan penggunaan map hints

```bash
ros2 launch obstacle_sim sim.launch.py map_hints:=false
```

## Reset robot tanpa restart launch

```bash
ros2 run obstacle_sim reset_robot
```

Reset ke area kanan:

```bash
ros2 run obstacle_sim reset_robot --side right
```

Reset tapi tetap diam sampai diaktifkan manual:

```bash
ros2 run obstacle_sim reset_robot --hold
```

## Topik ROS yang penting

- `/cmd_vel` : perintah kecepatan robot
- `/odom` : odometri robot
- `/gazebo/odom_truth` : odometri ground-truth Gazebo untuk trajectory RViz
- `/tf` : transform robot berdasarkan pose Gazebo untuk RobotModel RViz
- `/tf_wheel` : output pose mentah plugin diff-drive untuk inspeksi (tanpa nama frame)
- `/gazebo/dynamic_pose` : pose entitas dinamis Gazebo sebelum dikonversi menjadi TF bernama
- `/camera/image_raw` : stream kamera
- `/camera/camera_info` : parameter kamera
- `/avoider/state` : status internal robot
- `/avoider/debug_image` : frame debug deteksi
- `/avoider/capture/blue` : gambar capture kotak biru untuk display RViz
- `/avoider/capture/green` : gambar capture kotak hijau untuk display RViz
- `/avoider/enable` : enable/disable node
- `/avoider/reset` : trigger reset state

## Penjelasan singkat cara kerja simulasi

Robot memiliki kamera yang melihat lapangan. Dari data gambar, sistem:

1. Mengubah warna image ke ruang HSV
2. Mendeteksi objek hijau dan merah berbentuk bola
3. Mengelompokkan pasangan bola hijau + merah sebagai gerbang
4. Menentukan apa yang harus dilalui sesuai arah lintasan
5. Menggerakkan robot dengan kontrol pure-pursuit / heading target
6. Menggunakan odometry dan map hints untuk menjaga jalur
7. Setelah melewati fase tertentu, robot kembali ke titik start

### Apakah ini robot line follower?

Bukan robot line follower konvensional yang hanya mengikuti garis hitam di lantai. Robot ini lebih tepat disebut robot vision-based gate navigator + obstacle avoider. Artinya, robot tidak mengikuti satu garis tunggal; ia mencari target visual (pasangan bola hijau-merah yang membentuk gerbang), lalu mengarahkan tubuhnya menuju titik tengah gerbang tersebut.

Secara lebih rinci, algoritma pergerakannya bekerja seperti berikut:

1. Kamera mengambil citra lapangan.
2. Citra dibagi menjadi kanal HSV untuk memisahkan warna hijau dan merah.
3. Blob yang terdeteksi adalah bola berwarna hijau dan merah. Bola-bola ini dianggap sebagai komponen target gerbang.
4. Robot mencari pasangan bola yang cocok: satu hijau dan satu merah dengan jarak tertentu serta arah yang benar.
5. Setiap pasangan dugaan tersebut disebut gerbang. Robot memilih gerbang sesuai urutan lintasan dan arah sisi (`left` atau `right`).
6. Robot menghitung posisi tengah gerbang dan arah normalnya. Kemudian ia menargetkan titik di depan gerbang, bukan hanya menghadap satu titik random.
7. Kontrol `linear velocity` dan `angular velocity` dihitung berdasarkan error sudut dan jarak ke target. Ini mirip pendekatan pure pursuit / heading control.
8. Saat gerbang sudah dilewati, robot memindah ke state berikutnya. Proses berulang sampai target utama selesai.
9. Setelah sejumlah gerbang terlewati, robot memasuki fase pulang ke titik start. Pada fase ini, ia menggunakan odometri, peta dari `field_layout.py`, dan kadang deteksi garis hitam sebagai koreksi agar tetap mengikuti jalur kembali. Untuk menyelesaikan fase, robot harus melihat tag biru start dari dekat; odometri yang mencapai koordinat nol saja tidak cukup karena odometri roda dapat drift saat robot tertahan atau slip.

Jadi, garis hitam yang terlihat di lapangan bukan utama sebagai “track line” yang harus diikuti terus-menerus. Garis hitam lebih berfungsi sebagai bantuan visual untuk menjaga jalur saat pulang atau menyesuaikan drift odometri. Semakin cocok istilahnya adalah:

- vision-guided obstacle avoidance
- target gate following
- path returning with odometry + visual correction

State utama di node robot biasanya seperti:

- `SINGLE`: mencari gerbang yang cocok
- `GATE`: bergerak menuju gerbang aktif
- `COAST`: menunggu/terus maju setelah lewat gerbang
- `SEARCH`: mencari target lagi bila gerbang tidak terlihat
- `HOME_*`: fase pulang ke start
- `HOME_SEARCH`: mencari tag start secara visual bila odometri mengindikasikan dekat tetapi kamera belum melihat tag
- `HOME_FINAL`: pendekatan akhir memakai posisi tag start relatif terhadap kamera
- `RECOVER`: bila robot terjebak, mundur lalu mencari ulang

Dengan demikian, robot ini lebih menyerupai autonomous mobile robot yang menghindari rintangan berbasis kamera dan sensor visual, bukan robot follower garis biasa.

## File penting yang wajib diketahui

### `field_layout.py`
Berisi koordinat semua bola, gerbang, jalur, tag, dan parameter arena. File ini sangat penting karena menentukan layout simulasi. Jika ingin mengubah denah/gerbang, edit di sini lalu generate ulang SDF.

### `lapangan.sdf` / `lapangan_right.sdf`
World Gazebo satu arena yang sebenarnya. Launcher memuat SDF kiri atau kanan sesuai `side`;
keduanya berisi objek fisik, garis, checkpoint, serta lantai.

### `robot_kotak.urdf`
Model robot di Gazebo. Merupakan definisi fisik robot beserta sensor kamera dan plugin diff-drive.

### `sim.launch.py`
Launcher utama untuk semua komponen. Ini file yang biasanya dipakai untuk menjalankan simulasi.

### `avoider_core.py`
Logika algoritma utama. Ini yang menangani deteksi dan pemutusan keputusan robot.

### `avoider_node.py`
Wrap dari algoritma ke ROS. Ini node yang bertindak sebagai adapter antara ROS dan logika robot.

### `bridge.yaml`
Menghubungkan sensor dan kontrol antara Gazebo dan ROS.

### `field_markers.py`
Membuat marker visual lapangan di RViz.

## Catatan penting

- Project ini belum sepenuhnya bersifat general-purpose navigation; lebih fokus ke simulasi tugas tertentu: obstacle avoidance with camera.
- `field_layout.py` memiliki konfigurasi yang cukup sensitif terhadap ukuran/koordinat. Jika arena atau posisi objek berubah, world SDF dan behavior robot bisa ikut berubah.
- Jika robot berhenti atau berputar di tempat, kemungkinan masalah ada pada:
  - deteksi HSV
  - parameter `v_max`, `w_max`, `kp`
  - OCR / map hints
  - jarak kamera terhadap lantai
  - kondisi pencahayaan untuk kamera Gazebo
