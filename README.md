# NeuroDrive-Sogang

1/10 RC카 자율주행 개발환경이다. 실차와 시뮬레이션에서 같이 쓰는 ROS 2 노드와, 그 노드를 시험하는 Unity 시뮬레이터가 들어 있다.

| 폴더 | 내용 |
|---|---|
| [`clean_ws/`](clean_ws/) | ROS 2 Humble 워크스페이스. 센서 드라이버, VESC 브리지, 주행 노드, 시뮬레이션용 노드와 도구. 설명은 [`clean_ws/README.md`](clean_ws/README.md)와 [`clean_ws/docs/`](clean_ws/docs/) |
| [`unity/AutoDRIVE/`](unity/AutoDRIVE/) | Unity 프로젝트 (Unity **6000.6.11f1**, HDRP). AutoDRIVE Simulator에 실차 보정(`Assets/Scripts/RealCar`)과 트랙 씬을 더한 것 |
| [`sim_bridge/`](sim_bridge/) | Unity와 ROS 2 사이를 잇는 수신부(Socket.IO, `receiver.py`)와 실행 스크립트. 설명은 [`sim_bridge/README.md`](sim_bridge/README.md) |
| [`f1tenth_ws/src/`](f1tenth_ws/src/) | 수신부가 받은 데이터를 실차와 같은 토픽으로 내보내는 시뮬레이션 노드 패키지 둘 (`f1tenth_sim_sensors`, `f1tenth_sim_joystick`) |
| [`docs/SIMULATION_SSD.md`](docs/SIMULATION_SSD.md) | 이 환경을 외장 SSD 한 개에 담아 쓰는 방법 (원래 개발하던 구성) |

## 받기

큰 파일(텍스처, 모델, 라이브러리 등 약 9 GB)은 Git LFS에 있다. LFS 없이 받으면 그 파일들이 몇 줄짜리 포인터로만 온다.

```bash
git lfs install
git clone https://github.com/NeuroDrive-Sogang/NeuroDrive-Sogang.git
```

## Unity 시뮬레이터

1. Unity Hub에 Unity 6000.6.11f1(Windows Build Support)을 설치한다.
2. Hub의 Add로 `unity/AutoDRIVE` 폴더를 연다. 처음 열 때 `Library`를 만드느라 오래 걸린다.
3. 씬은 `Assets/Scenes/Auto_Project_F1TENTH/F1TENTH_Simulation ver2.unity`이다.
4. 실차에 맞춘 값(조향 속도, 카메라, LiDAR, 노출 등)은 `Assets/StreamingAssets/real_car.json`에서 읽는다.

## ROS 2 노드

Ubuntu 22.04 + ROS 2 Humble에서 쓴다. 워크스페이스를 `~/clean_ws`에 두는 것을 전제로 한 스크립트가 많다.

```bash
cp -r NeuroDrive-Sogang/clean_ws ~/clean_ws
cd ~/clean_ws
tools/install_pydeps.sh                # ONNX Runtime 등을 clean_ws/pydeps 에 설치
./build_clean.sh sim                   # PC(WSL). 실차 보드에서는 ./build_clean.sh car
./run_clean.sh sim test                # 단위시험
```

- 시뮬레이션 도구는 Unity 프로젝트를 `/sim/AutoDRIVE`에서 찾는다. 다른 곳에 두었으면 `CLEAN_UNITY_PROJECT`로 알려 준다.
- `models/`에는 주행 노드가 읽는 모델 두 개(ONNX)가 들어 있다. `wheels/`는 Jetson(aarch64, Python 3.10)에서 인터넷 없이 설치할 때 쓰는 파일이다.

## 시뮬레이션 브리지

`clean_ws/tools/sim_start.sh`는 `~/project/F1tenth/sim_bridge`의 수신부와 `~/project/F1tenth/f1tenth_ws/install_sim`의 시뮬레이션 노드를 실행한다. 두 폴더를 그 자리에 두고, `clean_ws`를 빌드한 뒤에 한 번 준비한다.

```bash
mkdir -p ~/project/F1tenth
cp -r NeuroDrive-Sogang/sim_bridge NeuroDrive-Sogang/f1tenth_ws ~/project/F1tenth/
cd ~/project/F1tenth

# 수신부의 파이썬 환경
python3 -m venv .venv-autodrive-socketio
.venv-autodrive-socketio/bin/python -m pip install -r sim_bridge/requirements.txt

# 시뮬레이션 노드 (vesc_msgs 는 clean_ws 가 설치한 것을 쓴다)
source /opt/ros/humble/setup.bash
source ~/clean_ws/install/local_setup.bash
cd f1tenth_ws
colcon --log-base log_sim build --base-paths src/f1tenth_sim_joystick src/f1tenth_sim_sensors \
    --build-base build_sim --install-base install_sim --symlink-install
```

그 뒤 `~/clean_ws/tools/sim_start.sh`를 실행하고 Unity에서 Play와 Connect(127.0.0.1:4567)를 누른다.

- `sim_bridge/build_sim.sh`는 위 대신 쓰지 않는다. 이 저장소에 없는 것 두 가지(`f1tenth_ws/src/f1tenth_system`의 `vesc_msgs`, 2026-11-12의 기존 주행 배포본)를 같이 빌드하려 해서 멈춘다.
- 같은 이유로 `sim_start.sh legacy`(기존 방식, `sim_vesc` 노드 사용)는 이 저장소만으로는 돌지 않는다. 기본 방식은 `sim_vesc`를 쓰지 않는다.

## 여기에 없는 것

- **기존 주행 스택.** `sim_bridge/README.md`가 설명하는 2026-11-12 주행 배포본과 `f1tenth_system`은 들어 있지 않다.
- **주행 기록과 학습 데이터, 모델 학습 코드.**
- **기계마다 다시 만드는 것.** `clean_ws`의 `build/`, `install/`, `log/`, `pydeps/`, `f1tenth_ws`의 `build_sim/`, `install_sim/`, `log_sim/`, 수신부의 `.venv-autodrive-socketio/`, Unity의 `Library/`.

## 출처와 라이선스

- `unity/AutoDRIVE`는 [AutoDRIVE Simulator](https://github.com/Tinker-Twins/AutoDRIVE/tree/AutoDRIVE-Simulator)(BSD 2-Clause, `unity/AutoDRIVE/LICENSE`)의 2026-08-10 상태에서 시작해 Unity 6.6으로 올리고 고친 것이다.
- `clean_ws/src/third_party`는 `vesc`와 `sllidar_ros2` 패키지의 사본이며 각 폴더의 라이선스를 따른다.
