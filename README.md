# Simulasi Robot Navigasi Rute dengan ArUco dan Kamera Eksternal

Simulasi robot beroda diferensial yang mengikuti rute melewati rintangan bola dan balok di **Gazebo Harmonic**.
Robot **tidak mendeteksi garis** dan **tidak membawa kamera**: posisinya dibaca oleh kamera di atas arena lewat
penanda **ArUco** di atas bodi robot, lalu digabung dengan **IMU** untuk arah. Dibangun dengan **ROS 2 Jazzy**
di **Ubuntu 24.04**, lengkap dengan LED penanda balok, tangkapan layar otomatis, dan tampilan **RViz2**.

> **English summary:** ROS 2 Jazzy + Gazebo Harmonic simulation of a differential-drive robot that follows a route
> through ball/box obstacles using only an overhead camera (ArUco marker detection) and an IMU. Includes colour LEDs
> that light up beside coloured boxes, automatic arena screenshots, and an RViz2 dashboard. Simulation only.

## Fitur

- Dunia simulasi dibuat dari gambar rute (skala 1:10, arena 3 x 3 m): 23 bola, 3 balok, rute, dan zona LED.
- Deteksi ArUco ID 0 (`DICT_4X4_50`) dari kamera atas dengan pencarian ROI dan perbesaran multi-skala.
- Estimasi arah dengan kalibrasi otomatis dan penggabungan kamera + IMU, lalu pengendali *pure pursuit*.
- LED hijau dan biru menyala di samping balok yang sesuai dan tetap menyala sampai akhir
  (opsi `-p led_latch:=false` untuk mode bergantian).
- Tangkapan layar arena otomatis saat robot tepat di samping balok, langsung terbuka di layar.
- Tampilan RViz: arena, model robot, jejak, dan status LED.
- Pengaman: robot berhenti jika marker hilang lebih dari 1 detik, dan menyimpan gambar bukti.

## Video simulasi

![Animasi simulasi](docs/video/animasi_simulasi.gif)

[Unduh videonya (.mp4)](docs/video/animasi_simulasi.mp4). **Catatan: ini animasi dari simulasi numerik, bukan rekaman Gazebo.**
Animasi memakai fungsi kontroler yang sama dengan program asli (pure pursuit, LED permanen, pemicu screenshot) pada robot ideal
dengan tundaan perintah 0,2 detik, dipercepat 8x. Cara merekam video Gazebo yang asli ada di
[`docs/PENJELASAN_DETAIL.md`](docs/PENJELASAN_DETAIL.md#11-merekam-video-gazebo-yang-asli).

## Gambar

![Lapangan](docs/images/fig_lapangan_detail.png)

| Celah antar bola | Arsitektur sistem |
|---|---|
| ![Celah](docs/images/fig_celah.png) | ![Arsitektur](docs/images/fig_arsitektur.png) |

| Alur kontroler | RViz saat finis |
|---|---|
| ![Alur](docs/images/fig_alur.png) | ![RViz](docs/images/fig_rviz.png) |

## Hasil pengujian di Gazebo

Video Simulasi Gazebo 

https://github.com/user-attachments/assets/d8b0ffcf-3e02-4f29-8630-5d2b6261897a



Tangkapan layar otomatis dari kontroler saat robot tepat di samping balok:

![Di samping balok biru (LED biru menyala)](docs/images/hasil_balok_biru.png)
![Di samping balok hijau (LED hijau menyala)](docs/images/hasil_balok_hijau.png)

Penjelasan lengkap (lapangan, robot, cara kerja, hasil, pemecahan masalah): [`docs/PENJELASAN_DETAIL.md`](docs/PENJELASAN_DETAIL.md).
Laporan: [`docs/4222411057_Selvia Ramanda_Laporan Simulasi Gazebo.pdf`](docs/4222411057_Selvia Ramanda_Laporan Simulasi Gazebo.pdf).

## Persyaratan

- Ubuntu 24.04 LTS, ROS 2 Jazzy, Gazebo Harmonic, `ros_gz_sim`, `ros_gz_bridge`
- `rviz2`, `robot_state_publisher`, `joint_state_publisher`
- Python 3.12, OpenCV (dengan modul `aruco`) dan NumPy:
  `sudo apt install python3-opencv python3-numpy`

## Instalasi

Skrip memakai folder `~/sim_track`, jadi kloning ke sana:

```bash
git clone https://github.com/<ramandaslvia>/simulasi-robot-aruco.git ~/sim_track
```

Letakkan URDF dan mesh robot sendiri (tidak disertakan) di `urdf/robot_original.urdf` dan `meshes/`.
Lihat `urdf/README.md` dan `meshes/README.md`.

## Persiapan (sekali)

```bash
cd ~/sim_track/worlds && python3 make_track_world.py        # track.sdf, route.csv, zones.json, layout.json
cd ~/sim_track && python3 scripts/scale_urdf.py urdf/robot_original.urdf urdf/robot_scaled_led2.urdf \
    0.1 --marker 0.08 --bg 0.095 --leds-rear --led2 blue
```

## Menjalankan

Satu terminal untuk tiap langkah.

```bash
# A. Arena (kamera tampilan dari atas)
TINGGI=1.8 bash ~/sim_track/scripts/run_track.sh

# B. Masukkan robot (setelah arena tampil)
ros2 run ros_gz_sim create -world track_world -file ~/sim_track/urdf/robot_scaled_led2.urdf \
    -name robot -x 1.068 -y -1.052 -z 0.05 -Y 1.5708

# C. Jembatan ROS-Gazebo
ros2 run ros_gz_bridge parameter_bridge \
    /imu@sensor_msgs/msg/Imu[gz.msgs.IMU \
    /overhead/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
    /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
    /cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist

# E. RViz (jalankan sebelum kontroler)
source /opt/ros/jazzy/setup.bash
ros2 launch ~/sim_track/scripts/viz.launch.py

# D. Kontroler
source /opt/ros/jazzy/setup.bash
python3 ~/sim_track/scripts/aruco_route_follower_v7.py --ros-args \
    -p route_csv:=$HOME/sim_track/worlds/route.csv \
    -p zones_json:=$HOME/sim_track/worlds/zones.json -p use_sim_time:=true
```

### Opsi kontroler

| Opsi | Bawaan | Fungsi |
|---|---|---|
| `-p vmax:=` | 0.05 | Kecepatan maksimum (m/s) |
| `-p led_latch:=` | true | LED permanen; `false` = bergantian |
| `-p led_radius:=` | 0.20 | Jarak dari pusat balok agar LED menyala (m) |
| `-p lost_timeout:=` | 1.0 | Detik tanpa marker sebelum robot berhenti |
| `-p shot_open:=` | true | Buka gambar screenshot otomatis |

Opsi RViz: `ros2 launch ~/sim_track/scripts/viz.launch.py camera:=true` menampilkan panel kamera atas
(lebih berat, bisa memperlambat simulasi).

## Struktur repositori

| Berkas | Fungsi |
|---|---|
| `worlds/make_track_world.py` | Membuat world Gazebo, rute, `zones.json`, dan `layout.json` |
| `scripts/scale_urdf.py` | Menskalakan URDF, koreksi jari-jari roda, ukuran marker, memasang LED |
| `scripts/aruco_route_follower_v7.py` | Kontroler utama |
| `scripts/run_track.sh` | Membuka Gazebo dengan tampilan dari atas |
| `scripts/rviz_scene.py`, `scripts/viz.launch.py` | Tampilan RViz |
| `scripts/led_color.py`, `scripts/test_led.py` | Alat uji LED |
| `scripts/debug_overhead.py` | Menyimpan gambar kamera atas dan memeriksa deteksi marker |
| `rviz/*.rviz` | Konfigurasi RViz |
| `tools/animasi_simulasi.py` | Membuat ulang gambar rinci dan animasi dari simulasi numerik |
| `docs/` | Laporan (.docx), penjelasan rinci (`PENJELASAN_DETAIL.md`), gambar, dan video |

## Membuat ulang gambar dan animasi

```bash
pip install numpy matplotlib imageio imageio-ffmpeg pillow
python3 ~/sim_track/tools/animasi_simulasi.py      # menulis docs/images/*.png dan docs/video/animasi_simulasi.*
```

## Status dan batasan

- Berfungsi di simulasi (Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic). Belum diuji pada robot sungguhan.
- Posisi bola dan balok dibaca dari gambar rute; radius bola (3 cm) dan tinggi balok (10 cm) adalah asumsi.
- Celah antar bola sempit (sekitar 14 cm). Pada beberapa percobaan dengan RViz aktif marker sempat tidak terbaca
  dan robot berhenti; penyebab pastinya belum terbukti (lihat laporan, bab 9 dan 11).
- Ukuran lapangan 150 x 300 cm belum diterapkan; tata letak saat ini 3 x 3 m.

## Lisensi

MIT. Ubah sesuai kebutuhan dan isi nama pemilik di berkas `LICENSE`.
