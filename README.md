# NeuroDrive-Sogang

1/10 RC카 자율주행 개발환경이다. 실차와 시뮬레이션에서 같이 쓰는 ROS 2 노드와, 그 노드를 시험하는 Unity 시뮬레이터가 들어 있다.

| 폴더 | 내용 |
|---|---|
| [`clean_ws/`](clean_ws/) | ROS 2 Humble 워크스페이스. 센서 드라이버, VESC 브리지, 주행 노드, 시뮬레이션용 노드와 도구. 설명은 [`clean_ws/README.md`](clean_ws/README.md)와 [`clean_ws/docs/`](clean_ws/docs/) |
| [`unity/AutoDRIVE/`](unity/AutoDRIVE/) | Unity 프로젝트 (Unity **6000.6.11f1**, HDRP). AutoDRIVE Simulator에 실차 보정(`Assets/Scripts/RealCar`)과 트랙 씬을 더한 것 |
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

## 여기에 없는 것

- **시뮬레이션 브리지.** `clean_ws/tools/sim_start.sh`는 Unity와 ROS 사이를 잇는 기존 브리지(`~/project/F1tenth/sim_bridge`와 그 시뮬레이션 센서 노드)를 실행한다. 이 브리지는 이 저장소에 없다. 그래서 지금 이 저장소만으로는 노드의 빌드와 단위시험, Unity 프로젝트 열기까지 되고, 둘을 이어서 달리려면 브리지를 따로 받아야 한다.
- **주행 기록과 학습 데이터, 모델 학습 코드.**
- **기계마다 다시 만드는 것.** `clean_ws`의 `build/`, `install/`, `log/`, `pydeps/`와 Unity의 `Library/`.

## 출처와 라이선스

- `unity/AutoDRIVE`는 [AutoDRIVE Simulator](https://github.com/Tinker-Twins/AutoDRIVE/tree/AutoDRIVE-Simulator)(BSD 2-Clause, `unity/AutoDRIVE/LICENSE`)의 2026-08-10 상태에서 시작해 Unity 6.6으로 올리고 고친 것이다.
- `clean_ws/src/third_party`는 `vesc`와 `sllidar_ros2` 패키지의 사본이며 각 폴더의 라이선스를 따른다.
