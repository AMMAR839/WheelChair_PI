# WheelChair_PI

Kode ROS 2 untuk navigasi kursi roda di Lingkar Teknik UGM. Target perangkat adalah Jetson dengan ROS 2 Humble, LiDAR Livox MID360, dan kendali motor melalui CAN.

| Komponen | Fungsi |
| --- | --- |
| src/ev_autonomy | Planner dan controller Nav2, lokalisasi, RViz, rute SGLC, serta pemilihan tujuan |
| src/ev_costmap_layers | Lapisan costmap yang mempertahankan kelas statis Manual V2 |
| src/canbus_cmd_vel | Joystick, peralihan mode manual dan AUTO, serta bridge perintah CAN |
| src/gps_m100_reader | Pembaca GPS melalui serial untuk konfigurasi yang memakai GPS |
| config/drive_calibration.yaml | Kurva gerak yang cocok dengan profil joystick CAN dalam repositori ini |

## Siapkan workspace di Jetson

Gunakan instalasi ROS 2 Humble dengan Nav2, RViz, joy, python-can, GLIM, dan Livox SDK2. Impor dependensi sumber dengan vcstool. Patch NDT membawa penyesuaian lokalisasi yang dipakai launcher proyek.

~~~bash
source /opt/ros/humble/setup.bash
vcs import src < autonomy.repos
git -C src/lidar_localization_ros2 apply ../../patches/ndt-localization.patch
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
colcon build --symlink-install
~~~

Sediakan livox_ros_driver2 sebagai paket terpasang atau sebagai overlay di src/ws_livox/install. Profil sensor MID360 berada di src/canbus_cmd_vel/config/MID360_navigation.json. Sesuaikan alamat IP LAN dengan instalasi perangkat sebelum build.

Letakkan paket aset peta Manual V2 dari Jetson di maps/lingkar_teknik_20261201_220141/nav2_preview_koreksi_manual_v2/. Paket itu memuat occupancy grid, point cloud, lintasan referensi, metadata, dan checksum. Peta, rosbag, rekaman diagnostik, dan paket replay sintetis berasal dari workspace lapangan. Mode fisik memverifikasi peta serta kecocokan profil CAN dengan kalibrasinya.

## Jalankan AUTO

Periksa dependensi, peta, dan kalibrasi pada Jetson.

~~~bash
bash jalankan_uji_lokalisasi.sh --gerak --cek
~~~

Dari desktop Jetson, jalankan launcher berikut untuk memilih tujuan lewat RViz.

~~~bash
bash jalankan_uji_lokalisasi.sh --gerak
~~~

Profil RPP celah tersedia melalui argumen --celah. Profil ini memakai batas 0,389 m/s dan costmap lokal 5 cm. Pemeriksaan benturan dan verifikasi peta tetap aktif. Profil ini masih memerlukan uji gerak fisik.

~~~bash
bash jalankan_uji_lokalisasi.sh --celah --gerak --cek
~~~

Pilihan rute SGLC adalah --uji-sglc dalam, --uji-sglc putar, dan --uji-sglc tangga. Rute tangga berakhir di pendekatan sebelum tanjakan.
