# robot_sim_v6 — kamera deteksi objek + IMU + encoder (robot & lapangan sama seperti v5)

Robot `ferrari_bot` (URDF) dan arena (`worlds/arena.sdf`) **tidak diubah** dari v5. Yang diubah hanya logika/perangkat lunak.

## Yang berubah dari v5
1. **Perbaikan node `detector`** (penyebab panel kamera "No Image" dan marker objek tidak muncul). Parameter `hsv_green`/`hsv_gbox`
   dari `config/detect.yaml` sekarang dibaca dengan `dynamic_typing`, dan kalau ada nilai yang salah node tidak mati (pakai HSV bawaan).
   Detektor juga mencetak log `[hidup] ...` tiap 5 detik (jumlah frame, deteksi, objek terkonfirmasi, status TF).
2. **Node `encoder` baru**: `/encoder/ticks` (`[kiri, kanan]`) dan `/encoder/rpm` dari `/joint_states`.
3. Lantai marker RViz jadi abu-abu supaya mirip Gazebo (hanya tampilan RViz).
4. Tes offline tambahan (`parse_hsv`, `encoder`) dan skrip bantu di `tools/`.

## Sensor di robot (ada di URDF)
| Sensor | Topik | Keterangan |
|---|---|---|
| Kamera 640x480, 15 Hz | `/camera/image_raw`, `/camera/camera_info` | deteksi bola hijau/merah/biru, kotak biru/hijau |
| IMU 100 Hz | `/imu` | bukan `/imu/data` |
| Encoder (dari sudut roda) | `/joint_states` -> `/encoder/ticks`, `/encoder/rpm` | 1320 tick/putaran (ubah: `-p ticks_per_rev:=...`) |
| Odometri | `/odom` | dari plugin diff-drive |
| LiDAR | `/scan` | dipakai RViz, planner default tidak memakainya |

## 1. Pasang
```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install -y python3-opencv python3-numpy ros-jazzy-tf2-ros ros-jazzy-rviz2 \
  ros-jazzy-ros-gz ros-jazzy-robot-state-publisher
mkdir -p ~/ws_v6/src && cd ~/ws_v6/src
unzip ~/Downloads/robot_sim_v6.zip
ls ~/ws_v6/src/robot_sim_v6
```

## 2. Tes offline (tanpa Gazebo)
```bash
cd ~/ws_v6/src/robot_sim_v6 && python3 test/test_all.py
```
Tiap tes harus berakhir `OK ...`.

## 3. Build
```bash
cd ~/ws_v6
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot_sim_v6 --symlink-install
source install/setup.bash
ros2 pkg executables robot_sim_v6
```

## 4. Jalankan (SATU terminal saja untuk launch)
```bash
bash ~/ws_v6/src/robot_sim_v6/tools/stop_all.sh      # pastikan bersih dulu
source /opt/ros/jazzy/setup.bash
source ~/ws_v6/install/setup.bash
ros2 launch robot_sim_v6 sim.launch.py drive:=planner side:=left rviz:=true
```
Tunggu Gazebo dan RViz selesai load. Jangan tekan tombol reset (panah melingkar) di Gazebo: itu menghapus robot yang di-spawn.
Untuk mengulang: Ctrl+C di terminal launch, jalankan `stop_all.sh`, lalu launch lagi.

Mode lain: `side:=right`, `drive:=route detect:=false` (rute tetap), `drive:=none` (diam), `encoder:=false`.

## 5. Cek bahwa deteksi benar-benar jalan
Di terminal baru:
```bash
bash ~/ws_v6/src/robot_sim_v6/tools/cek_sistem.sh
```
Yang diharapkan:
- `/detector`, `/planner`, `/encoder` masing-masing muncul **1 kali**.
- `/camera/image_raw` ~15 Hz, `/detect/image_annotated` ada data (sekitar 7 Hz karena `every_n_frames: 2`).
- Di terminal launch muncul `detector siap: ...` lalu tiap 5 detik `[hidup] frame masuk=... TF=ya`.

Di RViz, panel "Kamera + deteksi" harus memakai topik `/detect/image_annotated` (bukan `/camera/image_raw`). Kotak berlabel
`ball (red) 2.3m` dll. muncul di sekitar objek; marker `bola green #1` muncul di peta setelah objek terlihat 3x dalam jarak 0,7–4,5 m.

Lihat data sensor:
```bash
ros2 topic echo /detect/objects --once
ros2 topic echo /encoder/ticks
ros2 topic echo /imu --once
ros2 run robot_sim_v6 monitor --ros-args -p use_sim_time:=true -p side:=left
```

## Kalau masih bermasalah
- `[hidup] frame masuk=0`: kamera tidak mengirim gambar (cek `ros2 topic hz /camera/image_raw`, dan apakah Gazebo sempat di-reset).
- `TF=BELUM`: marker objek tidak akan muncul (posisi dunia tidak bisa dihitung); cek `ros2 run tf2_ros tf2_echo map camera_link`.
- Kotak muncul tapi warnanya meleset: `ros2 run robot_sim_v6 hsv_probe` lalu sesuaikan `hsv_*` di `config/detect.yaml`.
- Node muncul dobel di `ros2 node list`: ada launch lama yang belum mati, jalankan `tools/stop_all.sh`.

## Batasan
Diuji offline (deteksi pada gambar sintetis, proyeksi, A*, simulasi tertutup, logika encoder) dan dengan ROS tiruan untuk alur node.
Belum diuji langsung di Gazebo Harmonic. Deteksi berbasis warna/ukuran bisa meleset pada cahaya/render yang berbeda. Ini simulasi, bukan jaminan untuk robot fisik.
