# Penjelasan Detail

Dokumen ini menjelaskan proyek langkah demi langkah: bentuk lapangan, robot, cara kerja program, hasil, cara membuat video sendiri, dan pemecahan masalah. Untuk cara menjalankan singkat, lihat [README](../README.md).

Seluruh koordinat memakai **meter** (atau **cm** jika disebut) pada kerangka dunia Gazebo: pusat arena = (0, 0), sumbu **x ke kanan**, sumbu **y ke depan** (arah robot berjalan saat start).

## Daftar isi

1. [Gambaran umum](#1-gambaran-umum)
2. [Video simulasi](#2-video-simulasi)
3. [Lapangan dan rintangan](#3-lapangan-dan-rintangan)
4. [Ruang gerak robot di antara bola](#4-ruang-gerak-robot-di-antara-bola)
5. [Robot](#5-robot)
6. [Kamera atas dan konversi koordinat](#6-kamera-atas-dan-konversi-koordinat)
7. [Cara kerja program, langkah demi langkah](#7-cara-kerja-program-langkah-demi-langkah)
8. [LED dan tangkapan layar](#8-led-dan-tangkapan-layar)
9. [Tampilan RViz](#9-tampilan-rviz)
10. [Hasil](#10-hasil)
11. [Merekam video Gazebo yang asli](#11-merekam-video-gazebo-yang-asli)
12. [Pemecahan masalah](#12-pemecahan-masalah)
13. [Istilah](#13-istilah)

## 1. Gambaran umum

![Arsitektur](images/fig_arsitektur.png)

Robot beroda diferensial harus berjalan dari titik start, melewati sepuluh pasangan bola dan dua balok, lalu berhenti di depan tiga bola biru. Ada tiga ketentuan yang membuat soal ini menarik:

- **Tidak ada pendeteksi garis.** Rute hanya berupa data titik-titik (`route.csv`).
- **Robot tidak membawa kamera.** Satu kamera tetap dipasang di atas arena (tinggi 3,5 m) dan melihat penanda ArUco di atas bodi robot.
- **Arah dibantu IMU.** Kamera memberi posisi dan arah, IMU menghaluskan arah di antara dua gambar.

Alurnya: Gazebo menghasilkan gambar kamera atas, data IMU, dan menjalankan fisika. `ros_gz_bridge` meneruskan datanya ke ROS 2. Node kontroler membaca marker, menghitung posisi dan arah, lalu mengirim perintah kecepatan `/cmd_vel` kembali ke Gazebo. Node yang sama menyalakan LED lewat layanan Gazebo, mengambil tangkapan layar, dan mengirim data ke RViz.

## 2. Video simulasi

![Animasi simulasi](video/animasi_simulasi.gif)

File video: [`video/animasi_simulasi.mp4`](video/animasi_simulasi.mp4) (sekitar 20 detik, 8x lebih cepat dari waktu simulasi).

**Penting: ini bukan rekaman Gazebo.** Animasi dibuat dari simulasi numerik yang memakai **fungsi kontroler yang sama** dengan program asli (`Route`, `control`, `LedController`, `ShotTrigger`), dengan robot ideal dan tundaan perintah 0,2 detik. Gunanya menjelaskan perilaku program: urutan kalibrasi, mengikuti rute, LED biru menyala, kilatan screenshot di samping balok, LED hijau menyala, lalu berhenti di finis. Tulisan di video memuat label "BUKAN rekaman Gazebo". Cara merekam Gazebo yang asli ada di [bagian 11](#11-merekam-video-gazebo-yang-asli).

Animasi dibuat ulang dengan `python3 tools/animasi_simulasi.py`.

## 3. Lapangan dan rintangan

![Lapangan rinci](images/fig_lapangan_detail.png)

- **Ukuran:** 3 x 3 m. Sumbernya gambar rute berskala 1:10 (angka 30 pada gambar menjadi 3 m). Yang dipakai sisi kiri gambar.
- **Isi:** 23 bola (20 bola dalam 10 pasangan di sepanjang rute, ditambah 3 bola biru di finis) dan 3 balok.
- **Arah rute:** berlawanan arah jarum jam, dimulai dari kanan bawah, naik di sisi kanan, ke barat di sisi atas, turun di sisi kiri, lalu ke timur di bagian bawah menuju finis.
- **Rute bukan garis di lantai.** Titik-titiknya dibuat dari titik tengah antara tiap pasangan bola, dihaluskan dengan spline Catmull-Rom, dan disimpan di `worlds/route.csv` (471 titik, panjang sekitar 7.3 m).
- **Warna bola:** hijau di sisi kanan arah jalan, merah di sisi kiri.
- **Asumsi yang belum dikonfirmasi:** radius bola 3 cm dan tinggi balok 10 cm. Posisi benda dibaca dari gambar, jadi bersifat perkiraan.

### Balok

Koordinat pusat dan ukuran (lebar x dalam x tinggi) dalam cm:

| Balok | Warna | Pusat (x; y) cm | Ukuran cm | Peran |
|---|---|---|---|---|
| `balok_start` | biru | (106.0; -126.4) | 17.9 x 19.6 x 10.0 | Titik start dan finis (robot berdiri di depannya saat start) |
| `balok_biru` | biru | (-97.0; -87.2) | 16.3 x 7.3 x 10.0 | Penanda LED biru (di samping rute) |
| `balok_hijau` | hijau | (-70.1; -116.6) | 13.0 x 6.5 x 10.0 | Penanda LED hijau (di samping rute) |

### Pasangan bola

Pasangan diberi nomor sesuai urutan di rute. Tabel memuat titik tengah pasangan (titik yang dilalui rute) dan jarak antar bola di seberang rute.

| Pasangan | Sisi | Titik tengah (x; y) cm | Jarak antar bola cm |
|---|---|---|---|
| P1 | kanan, rute naik | (104.3; -52.6) | 20.0 |
| P2 | kanan, rute naik | (93.7; -19.6) | 20.0 |
| P3 | kanan, rute naik | (107.2; 9.8) | 20.0 |
| P4 | atas, rute ke barat | (32.6; 81.5) | 20.0 |
| P5 | atas, rute ke barat | (12.6; 81.5) | 20.0 |
| P6 | atas, rute ke barat | (-7.4; 81.5) | 20.0 |
| P7 | atas, rute ke barat | (-27.4; 81.5) | 20.0 |
| P8 | kiri, rute turun | (-103.1; 33.0) | 20.0 |
| P9 | kiri, rute turun | (-118.6; 0.8) | 20.0 |
| P10 | kiri, rute turun | (-120.7; -29.3) | 20.0 |

Tiga bola finis (biru) berada di sisi kiri balok start, pada (x; y) cm: (93.2; -118.2), (93.2; -126.4), (93.2; -135.3).

## 4. Ruang gerak robot di antara bola

![Celah](images/fig_celah.png)

Bola berdiameter 6 cm dengan jarak pusat 20 cm di seberang rute, sehingga celah bersihnya sekitar **14 cm**. Roda luar robot lebar sekitar 9 cm (perkiraan), jadi sisa ruang hanya **sekitar 2,5 cm per sisi**. Pelat marker (9,5 cm) berada di atas tinggi bola sehingga tidak menyentuh bola.

Karena itu rute dibuat tepat di titik tengah tiap pasangan. Generator `make_track_world.py` menghitung jarak terdekat rute ke setiap bola dan balok serta menandai yang kurang dari setengah lebar robot. Hasil akhir: jarak terdekat rute ke permukaan bola sekitar **6,5 cm** (maksimum teoretis 7 cm). Selisihnya kecil, jadi simpangan robot dari rute harus tetap beberapa milimeter sampai 2 cm.

## 5. Robot

| Bagian | Nilai |
|---|---|
| Skala | 0,1 dari URDF asli (mesh 10x menjadi 1x) |
| Badan | x dari -5,6 sampai 6,7 cm; y +/- 4,0 cm; tinggi maksimum 8,0 cm |
| Jarak antar roda | 8,4 cm (roda di y = +/- 4,2 cm) |
| Jari-jari roda | 2,0 cm (plugin `wheel_radius` disamakan dengan collision roda) |
| Penanda ArUco | ID 0, kamus `DICT_4X4_50`, 8 cm, latar putih 9,5 cm, pusat 2,3 cm di depan pusat bodi (sejajar poros roda) |
| LED hijau | bola jari-jari 1 cm di (x, y, z) = (-4,5; +2,0; 7,3) cm, frame `base_link` |
| LED biru | bola jari-jari 1 cm di (-4,5; -2,0; 7,3) cm |
| Sensor | IMU (`/imu`); tidak ada kamera di robot |
| Penggerak | plugin diff drive Gazebo, perintah `/cmd_vel` |

![LED dan marker](images/fig_led.png)

Mengapa pusat marker sejajar poros roda: titik itu adalah titik putar robot. Saat robot berputar di tempat, marker tidak "mengitari" titik lain sehingga posisi yang dibaca kamera tetap stabil.

Posisi LED dihitung `scale_urdf.py` dari mesh bodi: skrip mencari bagian datar di belakang marker dengan menembakkan sinar vertikal ke segitiga-segitiga mesh (tinggi permukaan di situ 6,4 cm, sehingga pusat LED di 7,3 cm dan bola menempel di bodi).

## 6. Kamera atas dan konversi koordinat

![Geometri kamera](images/fig_kamera.png)

- Kamera: tinggi 3,5 m, sudut pandang horizontal 0,92 rad, 1000 x 1000 piksel, dilihat tegak lurus ke bawah. Atas gambar = +y, kanan gambar = +x, sama seperti kerangka dunia.
- Jangkauan di lantai sekitar 3,47 m, cukup untuk arena 3 m.
- Marker berada sekitar 13,1 cm di atas lantai, jadi skalanya dihitung pada bidang itu: **3,34 mm per piksel**.

Rumus konversi dari piksel ke dunia:

```
mpp = 2 * (tinggi_kamera - tinggi_marker) * tan(fov/2) / lebar_gambar
x   = (cx - lebar/2)  * mpp
y   = (tinggi/2 - cy) * mpp
```

Resolusi 1000 x 1000 dipilih sebagai kompromi: pada 1600 x 1600 marker lebih jelas tetapi kamera hanya menghasilkan 3 sampai 4 gambar per detik (terlalu lambat untuk mengendalikan robot), sedangkan pada 1000 x 1000 laju kamera sekitar 5 sampai 12 gambar per detik. Pada resolusi ini marker 8 cm lebarnya sekitar 24 piksel.

## 7. Cara kerja program, langkah demi langkah

![Alur](images/fig_alur.png)

### 7.1 Pembacaan marker

1. Gambar RGB dari `/overhead/image_raw` diubah ke skala abu-abu.
2. OpenCV mencari marker ArUco ID 0. Pencarian dilakukan pada potongan sekitar +/- 90 piksel dari posisi terakhir (cepat, sekitar 2 sampai 10 ms) dengan perbesaran 2x, lalu 1x, lalu 3x. Perbesaran ini diperlukan karena pada gambar asli marker yang kecil dan sedikit buram sering tidak terbaca, sedangkan setelah diperbesar terbaca.
3. Jika hilang dari potongan, pencarian dilakukan di seluruh gambar (lebih lambat, sekitar 40 sampai 60 ms).
4. Dari empat sudut marker diambil pusatnya (posisi) dan arah sisi atas (arah marker).

### 7.2 Kalibrasi arah

Arah marker pada tekstur tidak sama dengan arah maju robot. Selisihnya diukur otomatis: robot maju pelan (0,04 m/s) sekitar 2 detik, lalu arah geraknya dibandingkan dengan arah marker. Hasil pada pengujian berkisar **89,5 sampai 90,3 derajat**. Setelahnya, `arah robot = arah marker + selisih`.

### 7.3 Menggabungkan kamera dan IMU

- Setiap data IMU: `arah = arah + laju_putar_z * dt` (integrasi giroskop).
- Setiap gambar dengan marker: `arah = arah + 0,3 * (arah_kamera - arah)` (koreksi 30 persen, sehingga arah tidak melayang).
- Posisi berasal dari kamera saja.

### 7.4 Pengendali jalur

![Pure pursuit](images/fig_pure_pursuit.png)

Rute dipecah menjadi titik tiap 2 cm. Pada tiap putaran (sekitar 20 kali per detik):

1. Cari titik rute terdekat (hanya maju, dalam jendela 40 titik).
2. Ambil titik tujuan 0,06 m di depannya sepanjang rute.
3. Hitung selisih arah `alpha`, lalu `v = vmax * cos(alpha)^2 * pelambatan` (nol jika `|alpha|` > 0,8 rad) dan `omega = 2,0 * alpha` (dibatasi +/- 1,5 rad/s).
4. Pelambatan: dalam 10 cm terakhir sebelum ujung rute kecepatan turun sampai 35 persen.
5. Robot dinyatakan sampai jika sudah dalam 2 cm dari titik akhir.

Kecepatan maksimum 0,05 m/s, dan kontroler tidak mengirim perintah jika marker hilang.

### 7.5 Pengaman

- Marker tidak terbaca lebih dari **1,0 detik**: robot berhenti (jeda antar gambar kamera kadang sampai sekitar 0,85 detik, sehingga batas 0,5 detik terlalu sering memicu berhenti).
- Marker hilang lebih dari **2,0 detik**: kontroler menyimpan gambar bukti `hilang_..._penuh.png` dan `hilang_..._dekat.png` di folder `screenshots/` beserta posisi terakhir di log. Maksimal 3 kali.

## 8. LED dan tangkapan layar

![Garis waktu](images/fig_timeline.png)

### 8.1 LED

Warna LED diubah saat simulasi berjalan lewat layanan Gazebo `/world/track_world/visual_config`, dengan menyebut visual lewat `name: "led_blue_link_visual"` dan `parent_name: "led_blue_link"`. Permintaan mengatur `ambient`, `diffuse`, dan `emissive`. **Saat mati, `emissive` harus dikosongkan (hitam)**, kalau tidak LED tetap bercahaya dari nyala sebelumnya (ini bug yang sempat terjadi).

Aturan (versi akhir):

- Robot dalam jarak **20 cm** dari pusat balok biru kecil: LED **biru** menyala.
- Robot dalam jarak 20 cm dari pusat balok hijau: LED **hijau** menyala.
- LED yang sudah menyala **tetap menyala sampai akhir** (mode permanen). Jadi di akhir rute kedua LED menyala bersamaan.
- Dengan `-p led_latch:=false` LED bergantian: hanya LED dari zona terdekat yang menyala, dan mati lagi setelah robot menjauh.
- Di awal, kedua LED dimatikan dulu supaya run berikutnya tidak membawa sisa nyala sebelumnya.
- Perintah LED dikirim hanya saat status berubah, lewat proses `gz service` yang terpisah.

### 8.2 Tangkapan layar otomatis

Saat robot berada di zona sebuah balok **dan** LED balok itu menyala, kontroler menyimpan gambar kamera atas dengan jarak terkecil ke balok. Begitu jarak mulai membesar lebih dari 2 cm (atau robot keluar zona), gambar terbaik itu disimpan, sehingga hasilnya adalah foto saat robot **tepat di samping** balok. Satu kali per balok.

Gambar dipotong ke area arena (ditambah margin 10 cm), diberi lingkaran kuning di pusat balok, lingkaran ungu di posisi robot, dan keterangan (nama balok dan LED, waktu, posisi, jarak). File disimpan di `~/sim_track/screenshots/<tanggal_jam>_blue.png` atau `_green.png`, lalu **dibuka otomatis** di penampil gambar bawaan dan muncul notifikasi desktop (`-p shot_open:=false` untuk mematikan).

## 9. Tampilan RViz

![RViz](images/fig_rviz.png)

`viz.launch.py` menjalankan `robot_state_publisher` (model robot dari URDF), `joint_state_publisher`, `rviz_scene.py` (isi arena), dan RViz. Kontroler menerbitkan transformasi `map` ke `base_link` (posisi bodi dihitung dari posisi marker dikurangi 2,3 cm searah arah robot), jejak robot, dan penanda status LED. Frame `map` sama dengan kerangka dunia Gazebo.

- Konfigurasi bawaan (`arena_light.rviz`) tanpa panel gambar kamera, karena gambar 3 MB per frame membebani sistem. `camera:=true` menampilkannya.
- RViz perlu `use_sim_time:=true`; sudah diatur di launch file.

## 10. Hasil

- Pengujian pada Gazebo (dijalankan pengguna): robot menyelesaikan rute sampai berhenti di depan tiga bola biru, LED dan tangkapan layar bekerja, dan RViz menampilkan robot serta jejaknya.
- Dari log pengujian: kamera atas sekitar 4 sampai 12 gambar per detik, marker terlihat di sekitar 65 sampai 100 persen gambar, waktu deteksi sekitar 2 sampai 23 ms saat marker terlihat.
- Simulasi numerik (dasar animasi di atas), robot ideal dengan tundaan 0,2 detik: total sekitar 151 detik; LED biru menyala pada t = 105 detik dan LED hijau pada t = 113 detik; screenshot diambil saat jarak ke balok 14.5 cm (biru) dan 12.8 cm (hijau), sesuai jarak terdekat rute ke kedua balok; robot berhenti sekitar 1,6 cm sebelum titik akhir rute. Angka ini bukan hasil Gazebo.
- Perkiraan celah bagian depan robot ke bola biru di finis sekitar 6 cm (dihitung, belum diukur di Gazebo).

Catatan kejujuran: pada beberapa percobaan dengan RViz aktif, robot sempat berhenti karena marker tidak terbaca. Penyebab pastinya belum terbukti (dugaan: beban CPU yang memperlambat kamera, atau robot menyenggol rintangan di celah yang sempit). Setelah RViz dibuat ringan dan batas berhenti dinaikkan, pengujian akhir berhasil.

## 11. Merekam video Gazebo yang asli

Animasi di atas bukan rekaman. Untuk video asli:

1. **Perekam layar bawaan Ubuntu (GNOME):** tekan **Ctrl+Shift+Alt+R** untuk mulai merekam, tekan lagi untuk berhenti. File tersimpan di `~/Videos/Screencasts/`. Mulai merekam sebelum menjalankan kontroler (terminal D), supaya awal gerakan ikut terekam.
2. Alternatif: OBS Studio (`sudo apt install obs-studio`), sumber "Capture Layar" atau "Window Capture".
3. Tata letak yang disarankan: jendela Gazebo (tampilan dari atas) di kiri dan RViz di kanan, tampak bersama saat LED menyala.
4. Perkecil ukuran file (opsional):
   ```bash
   ffmpeg -i rekaman.webm -vf scale=1280:-2 -c:v libx264 -crf 28 -preset slow -an gazebo_asli.mp4
   ```
5. Simpan di `docs/video/gazebo_asli.mp4`. **Catatan GitHub:** berkas `.mp4` di dalam repositori hanya ditampilkan sebagai tautan unduhan. Supaya terputar langsung di README, seret berkasnya ke kotak penyunting README di github.com (tersimpan sebagai lampiran), atau pakai GIF seperti animasi di atas (`ffmpeg -i gazebo_asli.mp4 -vf "fps=10,scale=640:-1" gazebo_asli.gif`).

## 12. Pemecahan masalah

| Gejala | Kemungkinan penyebab | Tindakan |
|---|---|---|
| `Waiting for service [/world/track_world/create]` saat spawn | Gazebo (terminal A) belum jalan atau nama world berbeda | Pastikan terminal A masih terbuka dan arena sudah tampil; cek `gz service -l \| grep create` |
| `Unable to find or download file` saat `gz sim -r track.sdf` | Dijalankan dari folder yang salah | Jalankan lewat `run_track.sh` atau masuk dulu ke `~/sim_track/worlds` |
| Robot tidak muncul setelah spawn | Path mesh di URDF salah, atau URDF tidak valid | Cek `gz model --list`; periksa path `file:///.../meshes/...` di URDF |
| Kontroler tertahan di `Menunggu marker` (0 persen) | Marker tidak terbaca atau kamera tidak mengirim | `ros2 topic hz /overhead/image_raw`; jalankan `scripts/debug_overhead.py` dan lihat `/tmp/overhead_crop.png` |
| Kamera di bawah 5 gambar per detik | Komputer kewalahan (Gazebo + RViz + gambar kamera) | Tutup aplikasi lain, pakai RViz ringan, turunkan `CAM_RES` di `make_track_world.py` (hanya jika marker minimal 8 cm) |
| `Marker hilang > 1.0 s, robot berhenti` berulang di tengah jalan | Robot tersangkut atau terbalik, atau kamera terlalu lambat | Lihat Gazebo dekat robot; periksa `screenshots/hilang_*`; turunkan `-p vmax:=0.03` |
| LED tidak menyala | Robot yang ter-spawn bukan `robot_scaled_led2.urdf`, atau layanan tidak ada | Cek Entity Tree: `robot` harus punya `led_green_link` dan `led_blue_link`; `gz service -l \| grep visual_config`; coba `scripts/led_color.py blue 0 0 1` |
| `Failed to find visual entity` di terminal A | Nama model atau LED salah | Model harus bernama `robot` (opsi `-name robot`) dan world `track_world` |
| LED tetap terang setelah dimatikan | Memakai versi lama yang tidak mengosongkan emissive | Pakai `aruco_route_follower_v7.py` |
| RViz kosong atau robot tidak tampil | Kontroler belum jalan (TF belum ada), atau paket belum terpasang | Jalankan terminal D; `ros2 pkg list \| grep -E "rviz2\|joint_state_publisher\|robot_state_publisher"` |
| Peringatan `Creating ROS->GZ Bridge` untuk `/imu` atau kamera | Memakai `@` (dua arah) untuk sensor | Pakai `[` untuk sensor (Gazebo ke ROS) dan `]` untuk `/cmd_vel` (ROS ke Gazebo), seperti di README |
| Pesan Ruby panjang saat Ctrl+C di terminal Gazebo | Gazebo mengeluh saat ditutup | Abaikan, tidak berbahaya |
| Berkas unduhan bernama `nama(1).py` | Nama bentrok dengan berkas lama | Cari yang baru dengan `grep -l "kata_khas" ~/Downloads/nama*.py`, lalu `cp ~/Downloads/"nama(1).py" tujuan/nama.py` |

## 13. Istilah

- **ArUco:** penanda hitam-putih bergaya kode QR sederhana yang mudah dikenali kamera. Di sini ID 0 dari kamus 4x4.
- **IMU:** sensor gerak (giroskop dan akselerometer); dipakai untuk laju putar.
- **Pure pursuit:** metode mengikuti jalur dengan mengejar titik di depan pada jalur.
- **TF:** sistem transformasi koordinat ROS; menghubungkan `map` dan `base_link`.
- **URDF:** berkas deskripsi robot (bentuk, sendi, sensor).
- **Emissive:** komponen warna material yang membuat benda tampak bercahaya sendiri.
- **ROI:** *region of interest*, potongan gambar tempat pencarian marker dibatasi.
