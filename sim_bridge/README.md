# AutoDRIVE Socket.IO 수신부와 시뮬레이션 센서 노드

이 폴더는 Windows Unity AutoDRIVE의 `Assets/Scripts/Socket.cs`와 통신하는
WSL Ubuntu 수신 서버와, 그 데이터를 실차에서 기록한 rosbag과 같은 ROS 2
메시지로 바꿔 주는 독립 노드들의 실행 스크립트입니다. 수신부 자체는 ROS를
사용하지 않습니다. 검증 환경은 Ubuntu 22.04 / ROS 2 Humble / Python 3.10입니다.

```text
Unity(Socket.IO 4567) → receiver.py ─┬─ joystick.sock → sim_joystick → /joy
                                     ├─ lidar.sock    → sim_lidar    → /scan
                                     ├─ oak.sock      → sim_oak      → /oak/imu/data, /oak/rgb/*, /tf_static
                                     └─ vesc.sock     ⇄ sim_vesc     → /sensors/core
                                                        ↑ /commands/motor/duty_cycle, /commands/servo/position (제어기)
      sim_vesc가 계산한 Unity Throttle/Steering → receiver.py → Bridge 응답 → Unity 차량
```

소켓은 모두 `~/.cache/f1tenth-sim/` 아래의 로컬 Unix 소켓이며 TCP/UDP 포트는
추가하지 않았습니다. 제어기는 실차와 같은 토픽 이름과 메시지 형식만 보게 되므로
코드를 바꾸지 않고 시뮬레이터에서 돌릴 수 있습니다.

**기준 (2026-11-13~): `F1tenth/1112.zip`.** 주행 = `hybrid_drive_confirmed_20261112`(hybrid_drive 17.8.26
confirmed40, config `4bc206a296f9f0b8`, LiDAR 40 Hz), BEV = `bev_3m_20261112`(실측 바닥 보정 H), 카메라 = 같은 H 로
그린 가상 OAK. 두 폴더는 zip 에서 그대로 풀어 둔 것이며(SHA256SUMS 일치) 시뮬레이터는 그 파일을 고치지 않고 씁니다.

## 빌드

최초 1회, 또는 소스를 바꿨을 때:

```bash
cd /home/hub2vu/project/F1tenth
bash sim_bridge/build_sim.sh
```

1. `vesc_msgs`(실차 소스 그대로), `f1tenth_sim_joystick`, `f1tenth_sim_sensors`를
   `f1tenth_ws/build_sim`, `install_sim`, `log_sim`에 빌드합니다.
2. 1112 주행 배포본(`hybrid_drive_confirmed_20261112/variants/confirmed40`)을 이 PC(x86)용으로 준비합니다:
   배포본의 `build_native.sh`(네이티브 21개), 배포본 안 `ws/`에서 colcon build, 배포본의 `verify.py`로
   소스 해시·네이티브 ELF·설치 경로 확인. 이미 빌드돼 있으면 확인만 합니다. (젯슨용 `install.sh`/`prepare_native.py`는
   ARM 전용이라 쓰지 않습니다. 네이티브 결과가 Python 기준과 같은지는 `checks/native_smoke.py` 로 확인 - 아래 "검증".)

수신부 가상환경이 없는 환경에서는:

```bash
python3 -m venv .venv-autodrive-socketio
.venv-autodrive-socketio/bin/python -m pip install -r sim_bridge/requirements.txt
```

## 실행 순서

터미널 1 — 시뮬레이션 노드 4개(joystick, lidar, oak, vesc)를 한 번에:

```bash
cd /home/hub2vu/project/F1tenth
bash sim_bridge/run_sim_nodes.sh
```

개별 실행은 `run_joystick.sh`, `run_lidar.sh`, `run_oak.sh`, `run_vesc.sh`를
사용합니다. 파라미터는 `--ros-args -p 이름:=값` 또는
`run_sim_nodes.sh config:=/경로/파일.yaml`로 바꿉니다.

터미널 2 — 수신부:

```bash
cd /home/hub2vu/project/F1tenth
bash sim_bridge/run.sh
```

터미널 3 — 제어기 **1112 주행 배포본**(hybrid_drive 17.8.26 confirmed40: safety_supervisor / controller / planner):

```bash
cd /home/hub2vu/project/F1tenth
bash sim_bridge/run_controller.sh
```

`run_controller.sh` 는 배포본의 `verify.py installed` 를 통과한 뒤 `hybrid_confirmed_sim.launch.py` 로 배포본의
`run_node.py supervisor|controller|planner` 를 띄웁니다(실차 `profile.launch.py` 와 같은 노드, 단 sllidar /
vesc_driver / joy_node 대신 sim_lidar / sim_vesc / sim_joystick). `run_node.py` 는 시작할 때마다 소스 해시를 확인하고
`confirmed_policy`, 네이티브 AEB, `confirmed.yaml` 을 적용합니다. 로그의
`VARIANT=confirmed40 scan_hz=40 expected_config=4bc206a296f9f0b8` 로 확인합니다.

제어기는 `/joy`, `/scan`(40 Hz), `/oak/imu/data`, `/sensors/core`를 구독하고 `/commands/motor/duty_cycle`,
`/commands/servo/position`, `/commands/motor/brake` 를 발행합니다(카메라는 쓰지 않음). 이 명령은 `sim_vesc`가 받아
Unity 차량을 구동합니다. **제어기가 떠 있지 않으면 명령이 없으므로 차량은 움직이지 않습니다.**

Unity는 **기존 Socket.IO 연결 UI**에서 IP `127.0.0.1`, Port `4567`로 Connect 하고,
차량을 Autonomous 모드로 두면 Bridge 응답의 Throttle/Steering이 적용됩니다.
키보드 수동 입력(W/A/S/D, Q+E)은 이전과 같이 `/joy`로 발행됩니다.

- **수동 주행**: Game 뷰를 클릭한 뒤 W/S(전후), A/D(조향).
- **AUTO**: Q와 E를 **계속 누르고 있는 동안만** 동작합니다(dead-man, `auto_button_1/2` = buttons[8]+[9]).
  놓으면 즉시 duty 0. 또한 `/joy` 0.18 s, `/scan` 0.20 s, `/oak/imu/data` 0.20 s, `/sensors/core` 0.25 s 안에
  새 메시지가 없으면 정지합니다(`confirmed.yaml`). 출발은 duty 0.06 으로 0.55 s 안에 0.08 m/s 에 닿아야 하며,
  못 닿으면 `BREAKAWAY_TIMEOUT` 으로 FAULT 입니다. 상태: `ros2 topic echo /hybrid_drive/state --once`
  (`auto`, `phase` = MANUAL / STOP_HOLD / BREAKAWAY / TRACK / FAULT, `fault`), 적용 명령 `/hybrid_drive/applied`.

### 차량이 움직이지 않을 때

```bash
bash sim_bridge/compare_with_bag.sh      # 네 센서 토픽이 실제로 흐르는지 + 기록 형식 일치 여부
curl -s http://127.0.0.1:4567/health      # Unity 연결, 채널 연결 상태, 마지막 VESC 명령
ros2 topic info -v /commands/motor/duty_cycle   # Publisher count 0이면 제어기가 없음
ros2 topic echo /hybrid_drive/state --once      # auto / phase / fault
```

| 증상 | 원인 | 조치 |
|---|---|---|
| `/commands/*` Publisher 0 | 제어기 미실행 | `run_controller.sh` |
| `run_controller.sh` 가 바로 끝남 | 배포본 미빌드 또는 파일 변경(해시 불일치) | `build_sim.sh`, 배포본 폴더는 수정하지 않기 |
| `compare_with_bag.sh`에 `NO MESSAGES` | 노드 미실행/구버전 | `run_sim_nodes.sh` 재시작 |
| `/health`의 `commands.1.throttle`이 0 | 제어기가 duty 0을 냄(dead-man 미유지, 센서 stale, 경로 없음) | Q+E 유지, `/hybrid_drive/state` 의 phase/fault 확인 |
| `/health`에 `connected_clients: 0` | Unity 미연결 | Unity Connect |
| Unity가 Manual 모드 | Bridge 응답 무시 | Autonomous 모드로 전환 |

기본 ROS_DOMAIN_ID는 프로젝트와 같은 2입니다. 각 프로그램은 Ctrl+C로 종료합니다.
노드가 없으면 수신부는 해당 채널만 건너뛰고 수신을 계속하며, 노드를 나중에 켜면
1초 안에 자동으로 연결됩니다.

확인:

```bash
source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=2
ros2 topic hz /scan
ros2 topic echo /sensors/core --once
ros2 topic echo /oak/imu/data --once
curl http://127.0.0.1:4567/health
```

`/health`의 `sensor_relay`에 채널별 연결 상태, 전달/폐기 프레임 수, 마지막
VESC 명령(throttle/steering, 나이, 유효 여부)이 표시됩니다.

## BEV 보기 (1112 `bev_3m_20261112`)

1112 의 BEV 코드를 그대로 씁니다. sim_oak 가 내는 `/oak/rgb/image_raw/compressed`(1112 H 로 그린 실차 OAK 시점)를
같은 H 로 바닥에 폅니다. 앞바퀴축 기준 앞 0~3 m, 좌우 ±1 m.

```bash
# 터미널 4 (sim 노드와 수신부가 돌고 있을 때)
cd /home/hub2vu/project/F1tenth
bash bev_3m_20261112/run_live.sh --pixels-per-meter 100            # 창 'OAK BEV 3m'
bash bev_3m_20261112/run_live.sh --pixels-per-meter 100 --headless --publish   # /oak/bev/image_raw, /oak/bev/valid_mask
```

`check_controller.sh` 가 이 경로를 함께 검증합니다: 가짜 Unity 의 테이프(차 중심에서 ±0.31 m)가 BEV 에서 0.8~2.0 m 전 구간
−0.315 / +0.305 m 에 나옵니다(허용 ±3 cm). 1112 README 대로 보기용 임시 보정이며 주행 제어기에는 연결돼 있지 않습니다.

## 시뮬레이터 카메라

### Unity 설정 (스크립트로는 씬을 고치지 않음)

- Socket 컴포넌트 **Front Cameras[0] = `Driver's Eye -for save`** (FOV 60, FrontCameraRT 1280×720 에 그림).
  프리팹의 `Driver's Eye` 는 ver2 에서 같은 자리로 바뀌어 있지만 RenderTexture 가 없어 브리지가 읽을 수 없습니다.
- Autonomous 모드, Socket.IO 127.0.0.1:4567 Connect. **LIDAR ScanRate 40**(1112 주행이 40 Hz LiDAR 기준, 이전 30 에서 바꿔야 함),
  각도 −180..180 권장(현재 −90..90 이라 앞쪽만).
- **Unity 가 40 fps 이상**이어야 /scan 이 실차처럼 40 Hz, 카메라가 30 Hz 가 됩니다. sim 노드는 각자 시계로 가장 새 Unity 프레임을
  가져가므로 Unity 가 느리면 같은 스캔이 반복됩니다. sim_oak 로그의 `clock ticks without a new Unity frame` 이 0 이 아니면 Unity 가 느린 것입니다.

### 가상 OAK (sim_oak `camera_mode: virtual_oak`)

Unity 카메라는 OAK 와 화각, 높이, 각도가 다릅니다. sim_oak 는 Unity 영상을 **실차 OAK 시점으로 다시 그립니다**: OAK 각 픽셀의
광선을 바닥과 교차시켜 그 바닥 점을 Unity 영상에서 가져옵니다(`camera_model.py`, 바닥 위 테이프는 정확, 콘/벽은 수 cm 시차).
그 영상에 실차 OAK 안의 차선 UNet 을 돌려 camera_node 와 같은 `/oak/nn/lane_mask`(mono8 224×128, 255 = 차선, prob < 0.9)를 냅니다.

**어떤 OAK 로 그리나 (`oak_model`)** - 2026-11-12 부터 기본은 `homography`: 실차에서 바닥을 재서 얻은 보정
(1112.zip `bev_3m_20261112/bev_config.json`, 발행 영상 1280×720(이미 180° 회전) → 앞바퀴축 기준 바닥)을 그대로 씁니다.
바닥 픽셀은 이 행렬과 정확히 같고, 지평선 위는 행렬과 렌즈 위치(`oak_homography_lens_m`, 행렬을 분해해 얻은 근사)로 광선을
만들어 지평선에서 끊기지 않습니다. 이 OAK 는 약 3° 아래, 지평선 약 298 행(좌우로 약 1.2° 기울어짐)입니다.
`pinhole` 은 이전 기본값인 2026-11-10 핀홀(fx 986.9, 0.21 m, 1.74°, 왼쪽 0.079 m, 요 −1.40°)입니다.

1112 주행은 카메라를 쓰지 않습니다. 이 영상과 `/oak/nn/lane_mask` 는 1112 BEV(위 "BEV 보기")와, 실차 카메라 노드와 같은
토픽 구성(녹화용)을 위한 것입니다. `/oak/nn/lane_prob` 은 실차 카메라 노드에 없는 토픽이라 기본으로 끕니다(`nn_prob_topic: ''`).

- UNet = 사용자의 `Line extraction_UNet.pt`(변환 전 PyTorch). torch 없이 가중치만 읽어(코드 실행 없는 제한 언피클러) ONNX 로 바꾸고
  OpenCV DNN 으로 돌립니다. 실차 영상에서 numpy 기준 구현과 1.2e-6 이내로 같고, 이 PC 4 스레드 17~25 ms.
  모델을 바꾸면: `ros2 run f1tenth_sim_sensors sim_lane_unet_build "<새 .pt>" f1tenth_ws/src/f1tenth_sim_sensors/models/lane_unet.onnx`
  후 sim 패키지 다시 빌드.
- 입력 규칙은 실차 OAK 와 같습니다: 전체 프레임을 224×128 로 늘려(비율 무시) RGB, 0~1. 업샘플 ++ skip 순서와 "차선 = 낮은 값"은
  실차 녹화(`sensors_20261002_121151_rgb.mp4`)로 확인(입력 통계가 첫 BN 의 running mean/var 와 일치).
- Unity 카메라 자세 기본값(`sim_sensors.yaml`): 루트 기준 위 0.2043 / 앞 0.1185 m, 아래 5.21°, 그리고 차체가 앞으로 1.74° 숙여
  앉는 것(앞바퀴 콜라이더가 1 cm 높음, 스프링 0.02 m·800 N/m 가 3.47 kg 에 거의 끝까지 눌림)을 넣어 바닥 기준 0.18 m, 6.95°.
  **확인 방법**: 직선 차선에서 `/oak/rgb/image_raw` 의 두 선이 만나는 점이 실차 OAK 지평선에 있어야 합니다 (`homography`: 가운데
  약 298 행, `pinhole`: 약 320 행). 1° 틀리면 약 17 픽셀 어긋나니 `unity_camera_pitch_deg` 로 맞춥니다.
- UI 화면의 전방 카메라(`Driver's Eye`)는 브리지 카메라와 다릅니다. 녹화 영상에서 잰 값: 지평선 338 행 → 약 2.0° 아래, 화각 60° 이면
  높이 약 0.204 m (차로 폭 0.62 m 와 IPS 이동거리가 같이 맞음). 보기용이라 제어기 입력과는 상관없습니다.

## 실차 입출력 주기 재현

실차 기록에서 잰 **주기와 지연(도착 시각 − header.stamp)**을 sim 노드가 그대로 냅니다. 메시지 시각은 Unity 프레임의 촬영 시각
(수신부 도착 − `unity_capture_delay_sec` 0.015 s)이고, 실차 지연만큼 뒤에 발행합니다. 카메라, NN, LiDAR 는 각자의 시계로 돌며
가장 새 Unity 프레임을 가져갑니다(Unity 가 60 fps 여도 카메라 30 Hz, LiDAR 40 Hz).

| 토픽 | 실차 주기 / 지연 | 근거 | 시뮬레이션 (가짜 Unity 60 fps, 2026-11-13) |
|---|---|---|---|
| /scan | 40 Hz / 25.3 ms | 40 Hz 는 1112 설정. 지연은 30 Hz 기록(33.6 ms = 한 바퀴 + 0.3 ms)과 같은 규칙의 **추정** | 40.0 Hz / 26.0 ms, 1620 점 |
| /oak/nn/lane_mask | 20.7 Hz / 160 ms | oak_nn_eval: 224×128 UNet + depth + RGB, 5 shave | 20.7 Hz / 160.7 ms |
| /oak/rgb/image_raw(/compressed) | 30 Hz / 64.5 ms | bag drive30s_* | 30.0 Hz / 65.1 ms |
| /oak/imu/data | 250 Hz / 10.6 ms | bag drive30s_* | Unity 프레임마다(60 Hz) / 11.3 ms |
| /sensors/core | 5.2 Hz, 공백 최대 1.07 s | bag drive30s_* (8 월, 카메라·IMU 동시) | 50 Hz 고정 (`state_interval_file: ''`) |
| /joy | 46.5 Hz | bag, 기록 간격 재생 | 48 Hz |

IMU 만 250 Hz 를 못 냅니다(Unity 프레임마다 1 개, 1112 주행의 IMU 기한 0.2 s 에는 충분).

**/sensors/core 주의**: 8 월 기록에서는 카메라·IMU 가 함께 도는 동안 실차 `/sensors/core` 가 5~7 Hz 에 0.25 s 보다 긴 공백이
28.7 s 중 20.4 s 였습니다. 1112 주행은 `vesc_timeout_sec` 0.25 s 라 그 상태면 자주 멈춥니다. 지금 실차(1112) 의 VESC 주기 기록은
이 PC 에 없어서 시뮬레이터는 50 Hz 고정으로 둡니다. 기록 공백을 재현하려면 `sim_sensors.yaml` 의 sim_vesc
`state_interval_file: bag_intervals_drive30s_193809.json`.

### 전체 체인 검증 (Unity 없이)

```bash
bash sim_bridge/check_controller.sh [초=20] [Unity fps=60]
```

가짜 Unity(브리지 카메라 시점의 직선 차선, 좌우 0.6 m LiDAR 복도, `vesc_model.py` 의 실차 속도 응답) → 수신부 → sim 노드 4 개 →
1112 주행 배포본(3 노드) → 명령 → Unity 응답, 그리고 1112 BEV 보기(헤드리스). 도메인 92. 2 s 뒤부터 버튼 8+9 를 누른 상태입니다.
FAIL 조건: 센서 주기·지연이 실차 값에서 벗어남(주기 ±1.5~3.5 Hz, 지연 ±5 ms), 3 노드가 config `4bc206a296f9f0b8` 로 뜨지 않음,
명령 50 Hz 미만, AUTO 미진입, 0.3 m/s 미만, AUTO 뒤 FAULT, BEV 의 테이프가 ±0.31 m 에서 3 cm 넘게 벗어남.
2026-11-13 결과: MANUAL → STOP_HOLD → BREAKAWAY(0.06 s) → TRACK, 1.33 m/s, FAULT 없음, BEV 테이프 −0.315 / +0.305 m.
`python3 sim_bridge/compare_with_bag.py` 는 실제 Unity 세션에서 메시지 형식을 비교합니다.

## 기록 bag과 맞춘 항목

`sensor_bags/drive30s_20260826_19*` 등의 실차 기록을 디코딩해 확인한 값입니다.
모든 발행 QoS는 기록과 같은 Reliable / Volatile / Keep Last 10입니다.

### `/scan` — `sensor_msgs/msg/LaserScan` (sim_lidar)

| 항목 | 기록(SLLIDAR T1, sllidar_ros2, 30 Hz) | 시뮬레이션 (`sim_sensors.yaml`, 1112 의 40 Hz) |
|---|---|---|
| frame_id | `laser` | 동일 |
| 샘플 수 | 2160 | 1620 (`samples`: 같은 샘플 속도에서 40 Hz 로 **추정**, 40 Hz bag 으로 확인 필요). 노드 기본값은 2160 |
| angle_min / max / increment | −π / +π / 2π/2159 | −π / +π / 2π/(samples−1) |
| range_min / range_max | 0.05 / 40.0 m | 동일. 범위 밖과 미검출은 `inf` |
| intensities | 2160개 (quality>>2) | 유효 샘플 47.0, `inf` 샘플 0.0 (`default_intensity`) |
| scan_time / time_increment | ≈0.029 s / scan_time÷2159 | 1 / `publish_rate_hz` (40 Hz → 0.025 s) |
| 발행 주기 | ≈30 Hz (1112 실차는 40 Hz overlay) | `publish_rate_hz` 40 의 자체 시계로 가장 새 Unity 스캔. 정지 장면처럼 배열이 같아도 계속 발행 |
| 방향 | raw 각도 0 = 차량 **후방**(제어기 `scan_yaw_deg: 180`), raw ±π = 전방, raw −90° = 좌측 | 동일 변환 |
| 가림 구역 | raw −45.9°..+45.1°가 항상 `inf`(마운트 가림) | `blind_sector_half_deg: 45.5` |

Unity `LIDAR.cs`의 샘플 j는 차량 기준 각도 `Min + j·Res`(Min ≤ 0일 때,
반시계 양수)를 가리킵니다. 노드는 기록 격자의 각 각도에 가장 가까운 Unity
샘플을 고르고(최근접, 보간 없음), Unity가 덮지 않는 각도는 `inf`로 둡니다.

현재 F1TENTH 씬의 LIDAR는 −90°..90°, 0.25° 간격(721샘플), 30 Hz(→ 40 으로 변경 필요), 최대 50 m로
설정되어 있어 **전방 180°만** 채워지고 후방은 모두 `inf`입니다. 실차처럼 측후방
데이터까지 쓰려면 Unity Inspector에서 LIDAR의 Minimum/Maximum Angular Range를
−180 / 180(0.25°면 1441샘플)으로 바꾸세요. 노드 기본값
`unity_min_angle_deg`, `unity_max_angle_deg`, `unity_resolution_deg`를 씬과 같게
유지해야 하며, Socket.cs가 `"V1 LIDAR Angular Range": "min max res"` 필드를
보내면 파라미터 대신 그 값을 사용합니다(아래 "Unity 선택 사항").

### `/oak/imu/data` — `sensor_msgs/msg/Imu` (sim_oak)

| 항목 | 기록(depthai_ros_driver) | 시뮬레이션 |
|---|---|---|
| frame_id | `oak_imu_frame` | 동일 |
| orientation | 항상 (0, 0, 0, 1) | 동일 |
| 공분산 3종 | 모두 0 | 동일 |
| 정지 시 가속도 | ≈(0.0, −9.9, +0.7) m/s² | (0, −9.81, 0). 기울기 모사는 `accel_bias_mps2` |
| 축 방향 | x = 차량 좌측, y = 차량 하방, z = 차량 후방 | 동일 |
| yaw 각속도 | 제어기: `yaw_rate = −(angular_velocity.y − bias)` | 좌회전(반시계) → `angular_velocity.y` 음수 |
| 주기 | ≈250 Hz(배치 전송) | Unity Bridge 프레임마다 1개 |

축 방향은 기록의 VESC 속도·조향 명령과 IMU 값의 상관으로 확인했습니다
(조향 좌 ↔ gyro.y 음수, 상관 0.87). Unity `IMU.cs`는 ROS 차체 좌표(x 전방, y
좌측, z 상방)로 각속도·가속도를 보내며 중력은 포함하지 않으므로(프리팹 기본
GravityCompensation = true) 노드가 +9.81 m/s²(상방)를 더한 뒤 위 축으로 바꿉니다.
기록된 gyro-Y 바이어스 +0.0096 rad/s를 재현하려면 `gyro_bias_radps: [0.0, 0.0096, 0.0]`.

### `/oak/rgb/*` (sim_oak)

| 토픽 | 형식 | 기록값 |
|---|---|---|
| `/oak/rgb/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | frame `oak_rgb_camera_optical_frame`, format `bgr8; jpeg compressed bgr8`, JPEG |
| `/oak/rgb/image_raw` | `sensor_msgs/msg/Image` | `bgr8`, 1280×720, step 3840. 구독자가 있을 때만 디코딩해 발행 |
| `/oak/rgb/camera_info` | `sensor_msgs/msg/CameraInfo` | 1280×720, `rational_polynomial`, 기록된 D(8)/K/R/P 값 |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | 기록과 같은 oak 프레임 트리 9개 |

세 토픽의 header.stamp는 기록처럼 같은 값입니다. 정지 장면에서 Unity JPEG가
바이트 단위로 같아도 실제 카메라처럼 계속 발행합니다(`image_max_rate_hz: 30`).
Unity F1TENTH 전방 카메라의 RenderTexture는 1280×720이라 그대로 전달되고,
크기가 다르면 1280×720으로 리사이즈 후 재인코딩합니다(`resize_to_recorded`). 영상은 가상 OAK(1112 H) 시점으로 다시 그린
것이고, camera_info 의 K/D 는 기록된 실차 OAK 값 그대로입니다(파라미터 `camera_k` 등으로 변경 가능).

### `/sensors/core` — `vesc_msgs/msg/VescStateStamped` (sim_vesc)

| 항목 | 기록(vesc_driver) | 시뮬레이션 |
|---|---|---|
| frame_id | 빈 문자열, stamp = now | 동일 |
| speed (ERPM) | v[m/s] × 4614 (제어기·vesc.yaml `speed_to_erpm_gain`) | Unity 차체 전방 속도 × 4614, 후진은 음수 |
| duty_cycle | 마지막 duty 명령과 동일(±0.09) | 동일. 명령 1 s 무응답 시 0 |
| displacement / distance_traveled | 전기 1회전당 6카운트(기록에서 6.05 확인) | ERPM/60×6 적분 |
| voltage_input | 12.2 V | `battery_voltage` |
| controller_id / fault_code / 온도 | 19 / 0 / 0 | 동일 |
| current_motor 등 | 가속 시 최대 ≈39 A | 속도 오차 비례 모델(`current_per_mps_error`) |
| 발행 주기 | 5~7 Hz, 매우 불규칙 (0.02~1.1 s; 위 "실차 입출력 주기 재현") | 기록 간격 재생 (`state_interval_file`), 또는 `state_rate_hz` 고정. Unity 데이터가 끊기면 발행 중단 |

명령 토픽은 실차 드라이버와 같이 `commands/motor/duty_cycle`, `commands/motor/speed`,
`commands/motor/brake`, `commands/servo/position`을 받고, Jetson
`vesc_config.yaml`과 같은 한계(duty ±0.09, servo 0.0..0.95)로 자릅니다.
`sensors/servo_position_command`도 드라이버처럼 발행합니다.

Unity 구동 변환: duty d → 목표 속도 d × 60000 / 4614 m/s(기록에서 duty 0.09 ≈
5400 ERPM ≈ 1.17 m/s). 속도는 실차 기록처럼 목표 속도를 1차 지연으로 따라갑니다
(dv/dt = (목표 − v) / `motor_tau_sec`, drive30s 두 기록에서 0.21 / 0.49 s → 0.35 s).
Unity Throttle은 Unity 차의 값으로 환산합니다
(`vehicle_mass_kg` 3.47, `unity_wheel_radius_m` 0.059, `unity_motor_torque_nm` = 장면의
MotorTorque 20, `unity_linear_drag` 0.273). Unity WheelCollider의 Wheel Damping Rate(0.25, 바퀴마다
토크 = 0.25 × 바퀴 각속도)는 실물 크기 차 값이라 5.9 cm 바퀴에서는 큰 제동이 됩니다(0.5 m/s 유지에만
Throttle 0.42, Throttle에 맞는 속도로 약 12 ms 만에 붙음). 그래서 매 Unity 프레임마다 실차가 한 프레임 뒤에
가 있을 속도를 계산하고, Unity 차를 그 속도에 붙잡아 두는 토크(바퀴 감쇠 + drag, `unity_wheel_damping_rate`)에
속도 변화에 드는 토크(질량 × 가속도)를 더해 보냅니다. duty가 지금 속도보다 낮으면 같은 1차 지연으로 내려가며,
필요하면 음수 Throttle(Unity 역방향 토크)까지 보냅니다. duty 0(버튼을 뗌)이면 실차처럼 바로 서도록 Throttle 0을
보냅니다 (Unity VehicleController는 Throttle이 정확히 0이면 MotorTorque로 네 바퀴를 제동). 조향은 V14.7의 서보 보정(`servo_min/center/max` = 0.000/0.455/0.940,
양 끝 약 30°)을 역으로 적용합니다: servo s → 정규화 (0.455 − s)/0.455 (좌, s < 0.455)
또는 (0.455 − s)/0.485 (우), ±1 = ±30°(`max_steer_deg`), Unity SteeringLimit 30°
기준으로 전달. 양수 = 좌회전으로 Unity와 `/joy` axes[2] 방향이 같습니다.
다른 버전의 제어기를 쓰면 `servo_center`, `servo_full_left`, `servo_full_right`를
그 버전의 값으로 맞추세요.

### `/joy` — `sensor_msgs/msg/Joy` (sim_joystick, 기존)

- header.frame_id `joy`, axes float32 8개, buttons int32 24개, 미사용 축 4·5의
  중립값 +1 보존, 기록 간격 재생(46 Hz 평균, `publish_interval_file`) 또는 `publish_rate_hz` 고정,
  0.15 s 이상 갱신이 없으면 중립.
- W/S → axes[1] ±1, A/D → axes[2] ±1(좌 +), Q/E → buttons[8]/[9].

## Unity 선택 사항

- **LiDAR 360°**: LIDAR의 Minimum/Maximum Angular Range를 −180 / 180으로.
- **각도 설정 자동 전달**: `Socket.cs`의 `EmitTelemetry()`에서
  `" LIDAR Scan Rate"` 줄 바로 아래에 다음 두 줄을 추가하면 노드가 씬 설정을
  자동으로 따릅니다(추가하지 않으면 `unity_*_deg` 파라미터를 씬과 맞춰야 함).

```csharp
data["V"+(i+1).ToString()+" LIDAR Angular Range"] = string.Format(CultureInfo.InvariantCulture, "{0} {1} {2}", LIDARUnits[i].MinimumAngularRange, LIDARUnits[i].MaximumAngularRange, LIDARUnits[i].Resolution);
data["V"+(i+1).ToString()+" LIDAR Linear Range"] = string.Format(CultureInfo.InvariantCulture, "{0} {1}", LIDARUnits[i].MinimumLinearRange, LIDARUnits[i].MaximumLinearRange);
```

- Unity의 `IntensityArray`를 켜면 Unity 강도 배열을 사용하고, 꺼져 있으면 47.0을 씁니다.

## 로컬 IPC 형식

노드가 Unix **스트림** 소켓을 소유하고(bind) 수신부가 접속합니다(조이스틱만
기존 데이터그램 유지). 프레임은 4바이트 big-endian 길이 + UTF-8 JSON이며,
카메라 JPEG가 Unix 데이터그램 한계(212992바이트)를 넘기 때문에 스트림을
씁니다. 노드가 느리면 수신부는 오래된 프레임을 버리고 최신만 보냅니다.
`sim_vesc`는 같은 연결로 `{"type":"command","throttle":..,"steering":..}`를
돌려보내고, 수신부는 0.5 s(`--command-timeout`) 안의 명령만 Bridge 응답에 넣습니다.

## 파라미터

`f1tenth_ws/src/f1tenth_sim_sensors/config/sim_sensors.yaml`에 노드별 기본값과
설명이 있습니다. 자주 바꾸는 값:

- `sim_lidar`: `unity_min_angle_deg`, `unity_max_angle_deg`, `unity_resolution_deg`,
  `blind_sector_half_deg`, `scan_yaw_deg`
- `sim_oak`: `publish_raw_image`, `gyro_bias_radps`, `accel_bias_mps2`, `camera_k`
- `sim_vesc`: `state_interval_file`/`state_rate_hz`, `erpm_per_duty`, `motor_tau_sec`, `unity_motor_torque_nm`, `unity_wheel_damping_rate`, `battery_voltage`,
  `servo_center`, `servo_full_left`, `servo_full_right`, `max_steer_deg`, `command_timeout_sec`
- `sim_joystick`: `publish_interval_file`/`publish_rate_hz`, `input_timeout_sec`

## 검증

실행 중인 시스템과 기록 bag의 형식 비교(토픽별 frame_id, 배열 길이, 각도·범위
설정, 공분산, 카메라 파라미터, 발행 주기):

```bash
bash sim_bridge/compare_with_bag.sh            # 기본 bag: ../record/sensor_bags/drive30s_20260826_193809
bash sim_bridge/compare_with_bag.sh ../record/sensor_bags/drive30s_20260826_194553 10
```

실차 기록(rosbag)은 2026-11-12 부터 F1tenth 밖의 `~/project/record/` 에 둡니다: `sensor_bags/`(drive30s·drive4s·ghost_live),
`localization_bags/`, `oak_5sec.avi`. 이 문서와 코드 주석의 `sensor_bags/...` 는 그 폴더를 가리킵니다.

테스트:

```bash
cd /home/hub2vu/project/F1tenth
# 수신부 프로토콜 + 센서 릴레이(가상환경, ROS 불필요)
.venv-autodrive-socketio/bin/python sim_bridge/test_receiver.py
.venv-autodrive-socketio/bin/python sim_bridge/test_sensor_relay.py
# 변환 모델 단위 테스트(각도 재표본화, IMU 축, ERPM/타코미터, 조향, IPC 프레이밍, 가상 OAK 의 H 카메라)
source /opt/ros/humble/setup.bash && source f1tenth_ws/install_sim/local_setup.bash
( cd f1tenth_ws/src/f1tenth_sim_sensors && python3 -m unittest discover -s test -v )
# 1112 주행 배포본의 x86 네이티브가 Python 기준 구현과 같은지 (배포본 checks/, ROS 불필요)
( cd hybrid_drive_confirmed_20261112/variants/confirmed40 && \
  PYTHONPATH=$PWD/ws/src/hybrid_drive_control python3 -s -B checks/native_smoke.py )
# 통합: 수신부 + sim_lidar/sim_oak/sim_vesc 실제 실행, Unity 형식 Bridge 송신, ROS 구독 검증
bash sim_bridge/check_sensors.sh
# 통합: 조이스틱
bash sim_bridge/check_joystick.sh
# 통합: 1112 주행 + BEV 전체 체인 (Unity 없이)
bash sim_bridge/check_controller.sh
```

통합 테스트는 ROS_DOMAIN_ID=92, 임시 소켓·포트, `/test_sim` 네임스페이스를
사용하므로 실행 중인 실제 노드와 섞이지 않습니다. 실제 Unity 장면과의 최종
확인은 Connect 후 수신부 로그와 `ros2 topic hz`로 합니다. 배포본의 격리 점검
(`tools/offline.py doctor|smoke`)은 `bwrap` 이 있어야 하며 이 PC 에는 없습니다.

## 이 프로젝트의 프로토콜 호환 처리

현재 Unity `SocketIOComponent.cs`는 주소에 `EIO=4`를 넣지만 실제로는
구형 방식(클라이언트 PING, namespace CONNECT 생략)으로 통신합니다.
그래서 `python-socketio 4.6.1`, `python-engineio 3.14.2`를 전용 가상환경에
고정했고, 수신 서버에서 해당 WebSocket 요청의 EIO 표기를 3으로 보정합니다.
Unity 소스는 변경하지 않았습니다. 최신 Socket.IO 클라이언트용 범용 서버가 아닙니다.
WSL localhost 전달이 비활성화된 환경에서는 `--host 0.0.0.0`으로 서버를
실행하고 WSL IP로 접속하는 설정이 필요할 수 있습니다.

## 코드 위치

- 수신부: `sim_bridge/receiver.py`, `sensor_relay.py`, `joystick_relay.py`
- 노드: `f1tenth_ws/src/f1tenth_sim_sensors/f1tenth_sim_sensors/{lidar,oak,vesc}_node.py`,
  변환 로직 `{lidar,oak,vesc}_model.py`, IPC `ipc.py`
- 조이스틱: `f1tenth_ws/src/f1tenth_sim_joystick/f1tenth_sim_joystick/node.py`
- 런치/설정: `f1tenth_ws/src/f1tenth_sim_sensors/{launch/sim_sensors.launch.py,config/sim_sensors.yaml}`,
  기록 간격 `config/bag_intervals_drive30s_193809.json` (`sim_bridge/bag_timing.py` 로 생성)
- 1112 주행: 배포본 `hybrid_drive_confirmed_20261112/variants/confirmed40`(수정하지 않음), 시뮬 실행
  `sim_bridge/run_controller.sh` + `hybrid_confirmed_sim.launch.py`, 빌드 `build_sim.sh`, 점검 `check_controller.sh` + `check_controller_ros.py`
- 1112 BEV: `bev_3m_20261112/`(수정하지 않음, `run_live.sh`)
- 가상 OAK: `f1tenth_sim_sensors/{camera_model.py,lane_unet.py}`(`HomographyCamera` = 1112 H), 모델
  `f1tenth_sim_sensors/models/lane_unet.onnx`, 지연 발행 `common.DelayLine`
- 실차 원본 소스(시뮬은 `vesc_msgs` 만 빌드): `f1tenth_ws/src/f1tenth_system`, `sllidar_ros2`. UNet 원본: `oak_nn_eval/unet`
