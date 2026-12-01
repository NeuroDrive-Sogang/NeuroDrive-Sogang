# NeuroDrive-Sogang

1/10 RC카 자율주행 개발환경: ROS 2 노드와 Unity 시뮬레이터.

| 폴더 | 내용 |
|---|---|
| [`clean_ws/`](clean_ws/) | ROS 2 Humble 워크스페이스 (센서 드라이버, VESC 브리지, 주행 노드, 도구) |
| [`unity/AutoDRIVE/`](unity/AutoDRIVE/) | Unity 프로젝트 (Unity 6000.6.11f1, HDRP) |
| [`sim_bridge/`](sim_bridge/) | Unity와 ROS 2를 잇는 수신부 |
| [`f1tenth_ws/src/`](f1tenth_ws/src/) | 시뮬레이션 센서·조이스틱 노드 |
| [`docs/SIMULATION_SSD.md`](docs/SIMULATION_SSD.md) | 외장 SSD 한 개에 담아 쓰는 구성 |

## 1. 받기

```bash
git lfs install
git clone https://github.com/NeuroDrive-Sogang/NeuroDrive-Sogang.git
```

## 2. Unity 시뮬레이터

1. Unity Hub에 Unity 6000.6.11f1(Windows Build Support)을 설치한다.
2. Hub의 Add로 `unity/AutoDRIVE` 폴더를 연다.
3. 씬 `Assets/Scenes/Auto_Project_F1TENTH/F1TENTH_Simulation ver2.unity`를 연다.

## 3. ROS 2 노드

Ubuntu 22.04, ROS 2 Humble.

1. 워크스페이스를 `~/clean_ws`에 둔다.

   ```bash
   cp -r NeuroDrive-Sogang/clean_ws ~/clean_ws
   cd ~/clean_ws
   ```

2. 파이썬 의존성을 설치한다.

   ```bash
   tools/install_pydeps.sh
   ```

3. 빌드한다. PC는 `sim`, 실차 보드는 `car`.

   ```bash
   ./build_clean.sh sim
   ```

4. 단위시험을 돌린다.

   ```bash
   ./run_clean.sh sim test
   ```

## 4. 시뮬레이션 브리지

1. 두 폴더를 `~/project/F1tenth`에 둔다.

   ```bash
   mkdir -p ~/project/F1tenth
   cp -r NeuroDrive-Sogang/sim_bridge NeuroDrive-Sogang/f1tenth_ws ~/project/F1tenth/
   cd ~/project/F1tenth
   ```

2. 수신부의 파이썬 환경을 만든다.

   ```bash
   python3 -m venv .venv-autodrive-socketio
   .venv-autodrive-socketio/bin/python -m pip install -r sim_bridge/requirements.txt
   ```

3. 시뮬레이션 노드를 빌드한다.

   ```bash
   source /opt/ros/humble/setup.bash
   source ~/clean_ws/install/local_setup.bash
   cd f1tenth_ws
   colcon --log-base log_sim build --base-paths src/f1tenth_sim_joystick src/f1tenth_sim_sensors \
       --build-base build_sim --install-base install_sim --symlink-install
   ```

## 5. 실행

1. `~/clean_ws/tools/sim_start.sh`를 실행한다.
2. Unity에서 Play, Connect(127.0.0.1:4567)를 누른다.

## 라이선스

- `unity/AutoDRIVE`: [AutoDRIVE Simulator](https://github.com/Tinker-Twins/AutoDRIVE/tree/AutoDRIVE-Simulator) 기반, BSD 2-Clause (`unity/AutoDRIVE/LICENSE`).
- `clean_ws/src/third_party`: `vesc`, `sllidar_ros2` 사본, 각 폴더의 라이선스.
