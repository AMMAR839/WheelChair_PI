#!/usr/bin/env bash
set -eo pipefail
map_dir=
check_only=false
drive_requested=false
loop_requested=false
recorded_route=
recorded_id=
floor_reference=
localization=
controller=rpp
reverse_preview=false
approach_preview=false
glim_preview=false
sglc_preview=false
sglc_test_route=
narrow_passages=false
while (( $# )); do
    case "$1" in
        --cek)
            check_only=true
            shift
            ;;
        --gerak)
            drive_requested=true
            shift
            ;;
        --pratinjau-mundur)
            reverse_preview=true
            shift
            ;;
        --pratinjau-penghindaran)
            approach_preview=true
            shift
            ;;
        --pratinjau-odom-glim)
            glim_preview=true
            shift
            ;;
        --pratinjau-sglc)
            sglc_preview=true
            shift
            ;;
        --celah)
            narrow_passages=true
            shift
            ;;
        --uji-sglc)
            case "${2-}" in
                putar|tangga|dalam|naik-simulasi) sglc_test_route=$2 ;;
                *) echo 'Gunakan --uji-sglc putar|tangga|dalam|naik-simulasi.' >&2; exit 2 ;;
            esac
            shift 2
            ;;
        --controller)
            case "${2-}" in
                rpp|mppi) controller=$2 ;;
                *) echo 'Gunakan --controller rpp atau mppi.' >&2; exit 2 ;;
            esac
            shift 2
            ;;
        --lokalisasi)
            case "${2-}" in
                gps|lidar) localization=$2 ;;
                *) printf '%s\n' 'Gunakan --lokalisasi gps atau --lokalisasi lidar.' >&2; exit 2 ;;
            esac
            shift 2
            ;;
        --keliling)
            loop_requested=true
            shift
            ;;
        --peta)
            if (( $# < 2 )) || [[ ! -d "$2" ]]; then
                printf 'Gunakan --peta dengan folder peta yang sudah dibuat.\n' >&2
                exit 2
            fi
            map_dir=$(realpath -e -- "$2")
            shift 2
            ;;
        --ulang-jejak)
            if (( $# < 3 )) || [[ ! -f "$2" || ! "$3" =~ ^[1-9][0-9]{0,2}$ ]]; then
                printf 'Gunakan --ulang-jejak FILE_JSON ID_RUAS.\n' >&2
                exit 2
            fi
            recorded_route=$(realpath -e -- "$2")
            recorded_id=$3
            shift 3
            ;;
        --peta-verifikasi)
            if (( $# < 2 )) || [[ -z "$2" ]]; then
                printf 'Gunakan --peta-verifikasi dengan folder hasil scan lantai.\n' >&2
                exit 2
            fi
            floor_reference=$(realpath -m -- "$2")
            shift 2
            ;;
        *)
            printf 'Penggunaan: bash jalankan_uji_lokalisasi.sh [--peta FOLDER] [--keliling | --ulang-jejak FILE_JSON ID] [--peta-verifikasi FOLDER] [--lokalisasi gps|lidar] [--controller rpp|mppi] [--pratinjau-mundur] [--pratinjau-penghindaran] [--pratinjau-odom-glim] [--celah | --pratinjau-sglc | --uji-sglc putar|tangga|dalam|naik-simulasi] [--gerak] [--cek]\n' >&2
            exit 2
            ;;
    esac
done
if [[ "$narrow_passages" == true ]] &&
    [[ "$controller" != rpp || -n "$sglc_test_route" || "$sglc_preview" == true ||
       "$reverse_preview" == true || "$approach_preview" == true ]]; then
    echo 'Gunakan --celah dengan controller RPP dan rute tujuan atau waypoint biasa.' >&2
    exit 2
fi
if [[ "$sglc_test_route" == naik-simulasi ]]; then
    if [[ "$drive_requested" == true || "$loop_requested" == true || -n "$recorded_route" ||
          -n "$map_dir" || -n "$floor_reference" || -n "$localization" || "$controller" != rpp ||
          "$sglc_preview" == true || "$reverse_preview" == true ||
          "$approach_preview" == true || "$glim_preview" == true ]]; then
        echo 'Gunakan --uji-sglc naik-simulasi sendiri atau dengan --cek.' >&2
        exit 2
    fi
    cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
    replay_dir="$PWD/maps/lingkar_teknik_20261201_220141/review_sglc/replay_naik_sglc"
    if [[ ! -r "$replay_dir/checksums.sha256" ]] ||
        ! (cd -- "$replay_dir" && sha256sum --check --strict --status checksums.sha256); then
        echo 'Paket replay tanjakan SGLC belum tersedia atau isinya berubah.' >&2
        exit 1
    fi
    if [[ "$check_only" == true ]]; then
        echo 'Paket simulasi tanjakan SGLC terverifikasi. Replay memakai odometri virtual tanpa CAN.'
        exit 0
    fi
    exec bash "$replay_dir/cek_naik_sglc_simulasi.sh"
fi
if [[ -n "$sglc_test_route" && "$drive_requested" == false ]]; then
    sglc_preview=true
fi
if [[ "$reverse_preview" == true && "$drive_requested" == true ]]; then
    echo 'Pratinjau mundur hanya untuk perencanaan tanpa CAN.' >&2
    exit 2
fi
if [[ "$approach_preview" == true && "$drive_requested" == true ]]; then
    echo 'Pratinjau penghindaran hanya untuk pengujian tanpa CAN.' >&2
    exit 2
fi
if [[ "$glim_preview" == true && ( "$drive_requested" == true || "$localization" == gps ) ]]; then
    echo 'Pratinjau odometri GLIM memerlukan lokalisasi LiDAR dan CAN nonaktif.' >&2
    exit 2
fi
if [[ "$sglc_preview" == true && ( "$drive_requested" == true ||
      "$loop_requested" == true || -n "$recorded_route" ) ]]; then
    echo 'Pratinjau SGLC memakai tujuan RViz dan motor nonaktif.' >&2
    exit 2
fi
if [[ "$drive_requested" == true && -n "$sglc_test_route" ]]; then
    if [[ "$controller" != rpp || "$localization" == gps ||
          "$loop_requested" == true || -n "$recorded_route" ]]; then
        echo 'AUTO SGLC memakai --uji-sglc putar|tangga|dalam dengan LiDAR–GLIM dan RPP dalam satu sesi.' >&2
        exit 2
    fi
fi
if [[ "$loop_requested" == true && -n "$recorded_route" ]]; then
    printf '%s\n' '--keliling dan --ulang-jejak memilih sesi yang berbeda.' >&2
    exit 2
fi
if [[ -n "$floor_reference" && -z "$recorded_route" ]]; then
    printf '%s\n' '--peta-verifikasi memerlukan satu ruas dari --ulang-jejak.' >&2
    exit 2
fi
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
manual_v2_dir=$(realpath -m -- "$PWD/maps/lingkar_teknik_20261201_220141/nav2_preview_koreksi_manual_v2")
map_dir=${map_dir:-$manual_v2_dir}
if [[ "$drive_requested" == true && "$map_dir" != "$manual_v2_dir" ]]; then
    printf 'Mode --gerak hanya memakai peta statis Manual V2 di %s.\n' "$manual_v2_dir" >&2
    exit 2
fi
if [[ "$map_dir" == "$manual_v2_dir" && ! -s "$map_dir/checksums.json" ]]; then
    printf 'Paket peta statis Manual V2 belum tersedia di %s.\n' "$map_dir" >&2
    exit 2
fi
drive_config=
if [[ "$drive_requested" == true ]]; then
    drive_config="$PWD/config/drive_calibration.yaml"
    if [[ ! -s "$drive_config" || ! -r "$drive_config" ]]; then
        printf 'Kalibrasi gerak otonom belum tersedia di %s.\n' "$drive_config" >&2
        exit 2
    fi
fi
localization=${localization:-lidar}
glim_enabled=$glim_preview
if [[ "$drive_requested" == true && "$localization" == lidar ]]; then
    glim_enabled=true
fi
source /opt/ros/humble/setup.bash
source install/setup.bash
if [[ -r src/ws_livox/install/setup.bash ]]; then
    source src/ws_livox/install/setup.bash
fi
unset ROS_DISCOVERY_SERVER
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 PYTHONUNBUFFERED=1
if ! ros2 pkg prefix nav2_smac_planner >/dev/null; then
    printf 'Paket ROS belum tersedia: nav2_smac_planner (ros-humble-nav2-smac-planner).\n' >&2
    exit 2
fi

if [[ "$controller" == mppi ]]; then
    ros2 pkg prefix nav2_mppi_controller >/dev/null
    test -r "$(ros2 pkg prefix --share ev_autonomy)/config/mppi.yaml" || { echo 'Profil MPPI belum terpasang.' >&2; exit 1; }
fi
echo "Controller Nav2: $controller"

alignment=
if [[ -f "$map_dir/../gps/gps_to_map_alignment.json" ]]; then
    alignment="$map_dir/../gps/gps_to_map_alignment.json"
fi
if [[ "$localization" == gps && -z "$alignment" ]]; then
    printf '%s\n' 'Lokalisasi GPS memerlukan penyelarasan GPS untuk peta yang dipilih.' >&2
    exit 2
fi
gps_port=${GPS_PORT-/dev/serial/by-id/usb-Prolific_Technology_Inc._USB-Serial_Controller_D-if00-port0}
if [[ -n "$gps_port" && ! -r "$gps_port" ]]; then
    printf 'Port GPS belum terbaca: %s.\n' "$gps_port" >&2
    if [[ "$localization" == lidar ]]; then
        gps_port=
    fi
fi
if [[ "$check_only" == false ]]; then
    if [[ -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
        desktop_pid=$(pgrep -n -u "$UID" -x gnome-shell || true)
        if [[ -n "$desktop_pid" && -r "/proc/$desktop_pid/environ" ]]; then
            while IFS= read -r -d '' desktop_var; do
                case "$desktop_var" in
                    DISPLAY=*|XAUTHORITY=*) export "$desktop_var" ;;
                esac
            done < "/proc/$desktop_pid/environ"
        fi
        if [[ -z "${DISPLAY:-}" ]] || ! xdpyinfo >/dev/null 2>&1; then
            printf 'RViz tidak dapat mengakses layar. Masuk ke desktop Jetson, lalu jalankan perintah ini lagi.\n' >&2
            exit 1
        fi
    fi
    lock="${XDG_RUNTIME_DIR:-/tmp}/ev-lokalisasi-$UID.lock"
    exec 9>"$lock"
    if ! flock -n 9; then
        printf 'Uji lokalisasi sudah berjalan. Gunakan terminal sesi yang aktif.\n' >&2
        exit 1
    fi
fi

nodes=$(timeout 8s ros2 node list --no-daemon --spin-time 1.5)
conflicts=$(grep -xE '/(livox_lidar_publisher|dteti_map_view|dteti_localization/lidar_localization|navigation_cloud|navigation_goal|navigation_pose|navigation_glim|planner_server|controller_server|bt_navigator|collision_monitor)' <<<"$nodes" || true)
if [[ "$drive_requested" == true ]]; then
    drive_conflicts=$(grep -xE '/(canbus_cmd_vel|joy_node|joystick_manual|joystick_modes)' <<<"$nodes" || true)
    if [[ -n "$drive_conflicts" ]]; then
        conflicts+=$'\n'"$drive_conflicts"
    fi
fi
if [[ -n "$gps_port" ]] && grep -qx '/esp32_gps_node' <<<"$nodes"; then
    conflicts+=$'\n/esp32_gps_node'
fi
if [[ -n "$conflicts" ]]; then
    printf 'Tutup sesi sensor atau navigasi yang aktif sebelum memulai:\n%s\n' "$conflicts" >&2
    exit 1
fi
if map_info=$(LC_ALL=C timeout 8s ros2 topic info /map --no-daemon --spin-time 1.5 2>&1); then
    if ! grep -qx 'Publisher count: 0' <<<"$map_info"; then
        printf 'Tutup penerbit /map yang masih aktif sebelum membuka peta statis.\n%s\n' "$map_info" >&2
        exit 1
    fi
elif [[ "$map_info" != "Unknown topic '/map'" ]]; then
    printf 'Gagal memeriksa penerbit /map.\n%s\n' "$map_info" >&2
    exit 1
fi

python3 - "$map_dir" "$alignment" "$recorded_route" "$recorded_id" "$floor_reference" "$manual_v2_dir" "$loop_requested" "$localization" "$sglc_preview" "$sglc_test_route" "$drive_requested" <<'PY'
import hashlib
import json
from pathlib import Path
import sys

from ev_autonomy.gps_alignment import GpsAlignment
from ev_autonomy.gps_navigation import MAX_XY_ERROR_M
from ev_autonomy.map_assets import is_lingkar_teknik_manual_v2
from ev_autonomy.recorded_route import load_route_parameters, loop_parameters, sglc_drive_parameters
from ament_index_python.packages import get_package_share_directory
import yaml

folder = Path(sys.argv[1])
if not (folder / 'checksums.json').is_file():
    raise SystemExit(f'Paket peta belum lengkap di {folder} (checksums.json belum ada).')
checksums = json.loads((folder / 'checksums.json').read_text())
required = {'map.yaml', 'map.pgm', 'map.pcd', 'location.yaml', 'reference_trajectory.txt'}
if not required <= checksums.keys():
    raise SystemExit(f'Aset peta belum lengkap: {folder}')
location = yaml.safe_load((folder / 'location.yaml').read_text())
manual_v2 = is_lingkar_teknik_manual_v2(folder, location)
if (folder == Path(sys.argv[6]) or sys.argv[9] == 'true') and not manual_v2:
    raise SystemExit(f'Peta statis berbeda dari Manual V2 yang terverifikasi: {folder}')
for name, expected in checksums.items():
    if hashlib.sha256((folder / name).read_bytes()).hexdigest() != expected:
        raise SystemExit(f'Aset peta berubah: {name}')
if manual_v2:
    print(f'Peta statis Nav2: Lingkar Teknik koreksi manual V2 ({folder / "map.yaml"})')
else:
    print(f'Peta statis Nav2: {folder / "map.yaml"}')
if sys.argv[2]:
    alignment = GpsAlignment.load(sys.argv[2], folder / 'reference_trajectory.txt')
    print(f'Peta memiliki penyelarasan GPS di {folder} (P95 {alignment.p95_residual_m:.2f} m).')
    if sys.argv[8] == 'gps' and not 0. < alignment.p95_residual_m < MAX_XY_ERROR_M:
        print(f'GPS_MAP_ACCURACY: AUTO menunggu penyelarasan yang memenuhi batas posisi {MAX_XY_ERROR_M:.2f} m.')
else:
    print(f'Peta untuk lokalisasi LiDAR siap di {folder}')
if sys.argv[3]:
    config = Path(get_package_share_directory('ev_autonomy')) / 'config/navigation.yaml'
    try:
        load_route_parameters(sys.argv[3], int(sys.argv[4]), folder, config, sys.argv[5])
    except (OSError, KeyError, ValueError) as exc:
        raise SystemExit(f'Pemeriksaan jejak gagal: {exc}') from exc
    print(f'Ruas rekaman {sys.argv[4]} cocok dengan peta dan tapak kursi.')
if sys.argv[7] == 'true':
    try:
        loop_parameters(folder)
    except (OSError, KeyError, ValueError) as exc:
        raise SystemExit(f'Pemeriksaan rute keliling gagal: {exc}') from exc
    print('Rute satu putaran Teknik siap direncanakan dari posisi kursi. Tunggu LOOP_READY.')
if sys.argv[10] and sys.argv[11] == 'true':
    config = Path(get_package_share_directory('ev_autonomy')) / 'config'
    try:
        parameters = sglc_drive_parameters(config / 'rute_uji_sglc.json', sys.argv[10],
                                           folder, config / 'navigation.yaml')
    except (OSError, KeyError, ValueError) as exc:
        raise SystemExit(f'Pemeriksaan rute AUTO SGLC gagal: {exc}') from exc
    x, y, _ = parameters['recorded_poses'][:3]
    end_x, end_y, _ = parameters['recorded_poses'][-3:]
    print(f'AUTO SGLC {sys.argv[10]}: mulai ({x:.2f}, {y:.2f}), akhir ({end_x:.2f}, {end_y:.2f}). '
          'Sejajarkan kursi di awal dan tunggu REPLAY_START_READY.')
PY
if [[ "$check_only" == true ]]; then
    packages=(ev_autonomy ev_costmap_layers livox_ros_driver2 lidar_localization_ros2 nav2_map_server
              nav2_lifecycle_manager nav2_planner nav2_controller
              nav2_regulated_pure_pursuit_controller nav2_bt_navigator nav2_collision_monitor
              canbus_cmd_vel rviz2)
    if [[ -n "$gps_port" ]]; then
        packages+=(gps_m100_reader)
        if [[ -r "$gps_port" ]]; then
            printf 'Port GPS tersedia di %s\n' "$gps_port"
        fi
    fi
    if [[ "$drive_requested" == true ]]; then
        packages+=(joy)
    fi
    if [[ "$glim_enabled" == true ]]; then
        packages+=(glim glim_ros)
    fi
    for package in "${packages[@]}"; do
        if ! ros2 pkg prefix "$package" >/dev/null; then
            printf 'Paket ROS belum tersedia: %s\n' "$package" >&2
            exit 2
        fi
    done
    ev_prefix=$(ros2 pkg prefix ev_autonomy)
    if [[ "$approach_preview" == true ]]; then
        if [[ ! -r "$ev_prefix/share/ev_autonomy/config/collision_approach_preview.yaml" ]]; then
            echo 'Profil pratinjau APPROACH belum terpasang.' >&2
            exit 2
        fi
        printf 'Profil pratinjau APPROACH tersedia. CAN nonaktif.\n'
    fi
    if [[ "$narrow_passages" == true ]]; then
        for config in sglc_preview.yaml sglc_dalam.yaml collision_approach.yaml; do
            if [[ ! -r "$ev_prefix/share/ev_autonomy/config/$config" ]]; then
                printf 'Komponen profil celah belum terpasang (%s).\n' "$config" >&2
                exit 2
            fi
        done
        printf 'Profil celah RPP tersedia untuk rute pada peta.\n'
    elif [[ "$sglc_preview" == true || -n "$sglc_test_route" ]]; then
        if [[ ! -r "$ev_prefix/share/ev_autonomy/config/sglc_preview.yaml" ]]; then
            echo 'Profil SGLC belum tersedia pada paket ev_autonomy di Jetson.' >&2
            exit 2
        fi
        printf 'Profil RPP SGLC tersedia.\n'
    fi
    if [[ -n "$sglc_test_route" ]]; then
        if [[ ! -r "$ev_prefix/share/ev_autonomy/config/rute_uji_sglc.json" ||
              ! -x "$ev_prefix/lib/ev_autonomy/sglc_test_path" ]]; then
            echo 'Rute uji SGLC belum tersedia pada paket ev_autonomy di Jetson.' >&2
            exit 2
        fi
        printf 'Rute SGLC siap (%s).\n' "$sglc_test_route"
    fi
    for executable in dteti_map_view navigation_cloud navigation_pose gps_navigation navigation_goal; do
        if [[ ! -x "$ev_prefix/lib/ev_autonomy/$executable" ]]; then
            printf 'Build ev_autonomy pada Jetson belum memuat %s.\n' "$executable" >&2
            exit 2
        fi
    done
    printf 'Berkas peta dan dependensi ROS tersedia.\n'
    if [[ "$drive_requested" == true ]]; then
        if [[ ! -r "$ev_prefix/share/ev_autonomy/config/collision_approach.yaml" ]]; then
            echo 'Profil penghindaran AUTO belum terpasang.' >&2
            exit 2
        fi
        if [[ "$glim_enabled" == true ]]; then
            printf 'AUTO fisik memakai odometri GLIM, koreksi NDT dan Collision Monitor APPROACH.\n'
        fi
        speed_profile=$sglc_test_route
        if [[ "$narrow_passages" == true ]]; then speed_profile=dalam; fi
        python3 - "$drive_config" "$controller" "$speed_profile" <<'PY'
from hashlib import sha256
from pathlib import Path
from subprocess import CalledProcessError
import math
import sys

from ament_index_python.packages import get_package_share_directory
from canbus_cmd_vel.can_setup import active_controllers, check_up, read_interface
from ev_autonomy.navigation_goal import checked_curve
from ev_autonomy.recorded_route import sglc_controller_overlays
import yaml

try:
    calibration = yaml.safe_load(Path(sys.argv[1]).read_text())
    share = Path(get_package_share_directory('canbus_cmd_vel'))
    bridge = share / 'config/joystick_shanwan.yaml'
    if sha256(bridge.read_bytes()).hexdigest() != calibration['bridge_config_sha256']:
        raise ValueError('Hash kalibrasi berbeda dari profil joystick yang terpasang')
    mount = [calibration['mount_translation_m'][axis] for axis in ('x', 'y', 'z')]
    rpy = calibration['mount_rpy_deg']
    if len(rpy) != 3 or not all(type(x) in (float, int) and math.isfinite(x)
                               for x in [*mount, *rpy]):
        raise ValueError('Posisi atau sudut pemasangan LiDAR tidak valid')
    curves = {name: checked_curve(calibration[name]) for name in ('forward', 'left', 'right')}
    print('Format kalibrasi dan hash profil bridge cocok.')
    nav_share = Path(get_package_share_directory('ev_autonomy'))
    nav = yaml.safe_load((nav_share / 'config/navigation.yaml').read_text())
    controller = nav['controller_server']['ros__parameters']
    follow = dict(controller['FollowPath'])
    overlays = sglc_controller_overlays(nav_share / 'config', sys.argv[3]) if sys.argv[3] else ()
    for overlay in overlays:
        params = yaml.safe_load(overlay.read_text())
        follow.update(params['controller_server']['ros__parameters']['FollowPath'])
    speed_floor = float(curves['forward'][0, 0])
    forward = follow['desired_linear_vel']
    turn_limit = follow['rotate_to_heading_angular_vel']
    if forward > curves['forward'][-1, 0]:
        raise ValueError(f'Permintaan maju {forward:g} m/s melebihi titik pengukuran terakhir')
    turning = turn_limit
    if sys.argv[2] == 'mppi':
        print(f'MPPI maju 0–{forward:g} m/s, batas belok {turn_limit:g} rad/s. '
              f'Perintah maju di bawah {speed_floor:g} m/s berada di bawah tabel DAC.')
    else:
        approach = follow.get('min_approach_linear_velocity', .05)
        rotate_in_place = follow.get('use_rotate_to_heading', True)
        if rotate_in_place:
            turning = min(turn_limit, follow['max_angular_accel'] / controller['controller_frequency'])
        if min(forward, approach, follow.get('regulated_linear_scaling_min_speed', .25)) < speed_floor:
            raise ValueError(f'Nav2 dapat meminta kecepatan maju di bawah tabel ({speed_floor:g} m/s)')
        turn_mode = 'putar di tempat diizinkan' if rotate_in_place else 'ikuti belokan sambil maju'
        print(f'Nav2 disetel maju {approach:g}–{forward:g} m/s, {turn_mode}. '
              f'Batas bridge untuk belok {turn_limit:g} rad/s.')
    if turning < max(curves[name][0, 0] for name in ('left', 'right')):
        raise ValueError(f'Batas perintah belok {turning:g} rad/s berada di bawah tabel')

    if active_controllers():
        raise ValueError('Sesi pengirim CAN lain masih berjalan')
    state = read_interface('can0')
    if 'UP' in state['flags']:
        check_up(state)
        counters = state['linkinfo']['info_data'].get('berr_counter')
        print(f'CAN UP 250000. Counter kernel: {counters}. Readback netral belum diuji.')
    else:
        info = state['linkinfo']['info_data']
        counters = info.get('berr_counter', {})
        if info.get('state') != 'STOPPED' or any(counters.get(key, 0) != 0 for key in ('tx', 'rx')):
            raise ValueError('CAN DOWN dengan error tersisa')
        print('CAN DOWN. Launcher dapat menyiapkannya saat uji gerak.')
except (CalledProcessError, OSError, KeyError, TypeError, ValueError, RuntimeError, yaml.YAMLError) as exc:
    raise SystemExit(f'Pemeriksaan gerak gagal: {exc}') from exc
PY
    fi
    printf 'Pemeriksaan awal selesai. Lokalisasi, Nav2 dan respons perangkat perlu diuji saat sesi aktif.\n'
    exit 0
fi

log_dir="$PWD/firmware/diagnosis_logs"
mkdir -p -- "$log_dir"
log_file=$(mktemp "$log_dir/uji_lokalisasi_$(date +%Y%m%d_%H%M%S)_XXXXXX.log")
exec > >(tee -i -- "$log_file") 2>&1
printf 'Log uji: %s\n' "$log_file"
launch_args=("map_directory:=$map_dir" with_lidar:=true "localization:=$localization" "controller:=$controller"
             "reverse_preview:=$reverse_preview" "sglc_preview:=$sglc_preview"
             "approach_preview:=$approach_preview")
if [[ "$approach_preview" == true ]]; then
    echo 'Pratinjau APPROACH aktif. Perintah Nav2 hanya dapat keluar ke topik pratinjau.'
fi
if [[ "$glim_enabled" == true ]]; then
    glim_work=$(mktemp -d "${XDG_RUNTIME_DIR:-/tmp}/ev-navigation-glim.XXXXXX")
    trap 'rm -r -- "$glim_work"' EXIT
    python3 scripts/replay_mid360_glim.py --odometry-profile "$glim_work/profile"
    launch_args+=("glim_odom_profile:=$glim_work/profile/config")
    if [[ "$drive_requested" == true ]]; then
        echo 'AUTO fisik: odometri lokal GLIM, koreksi peta NDT dan penghindaran APPROACH.'
    else
        echo 'Pratinjau GLIM: odometri lokal GLIM dan koreksi peta NDT. CAN nonaktif.'
    fi
fi
if [[ -n "$sglc_test_route" ]]; then
    launch_args+=("sglc_test_route:=$sglc_test_route")
fi
if [[ "$narrow_passages" == true ]]; then
    launch_args+=(narrow_passages:=true)
    echo 'Profil celah aktif. Nav2 memakai laju rendah untuk rute pada peta.'
fi
if [[ "$sglc_preview" == true ]]; then
    printf 'Pratinjau SGLC: arah maju dan mundur dipilih dari posisi dan orientasi tujuan RViz.\n'
fi
if [[ "$localization" == gps ]]; then
    printf '%s\n' 'Pose utama GPS. Nav2 menunggu fix GPS, odometri ENU dan LiDAR untuk halangan.'
    launch_args+=("gps_antenna_offset_xy:=${GPS_ANTENNA_OFFSET_XY:-[]}")
else
    printf '%s\n' 'Atur 2D Pose Estimate di RViz. Nav2 menunggu pose LiDAR tervalidasi.'
fi
if [[ "$loop_requested" == true ]]; then
    launch_args+=(lingkar_teknik_loop:=true)
fi
if [[ -n "$recorded_route" ]]; then
    launch_args+=("recorded_route_file:=$recorded_route" "recorded_route_id:=$recorded_id")
fi
if [[ -n "$floor_reference" ]]; then
    launch_args+=("recorded_floor_map:=$floor_reference")
fi
if [[ -n "$alignment" ]]; then
    launch_args+=("gps_alignment:=$alignment")
fi
if [[ -n "$gps_port" ]]; then
    launch_args+=("gps_port:=$gps_port")
fi
if [[ -n "$drive_config" ]]; then
    launch_args+=("drive_calibration:=$drive_config")
    launch_args+=("autonomy_recorder:=$PWD/scripts/record_sensor_trial.py")
fi

# Keep the desktop GL driver. Forced Mesa software rendering can crash RViz
# when it creates a drawable on the Jetson's NVIDIA X11 display.
if [[ "$glim_enabled" == true ]]; then
    ros2 launch ev_autonomy dteti_navigation.launch.py "${launch_args[@]}"
    exit $?
fi
exec ros2 launch ev_autonomy dteti_navigation.launch.py "${launch_args[@]}"
