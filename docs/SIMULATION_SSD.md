# SIMULATION — 1/10 RC 카 시뮬레이션 개발환경 (외장 SSD)

이 폴더만 있으면 WSL 2 와 Unity 가 깔린 Windows PC 어디서나 이어서 개발한다. (2026-11-27 이식)

| 폴더 / 파일 | 내용 |
|---|---|
| `AutoDRIVE\` | Unity 프로젝트 (Unity 6000.6.11f1, 장면 `F1TENTH_Simulation ver2`). Unity Hub 에서 이 폴더를 연다. 2026-12-01 에 2022.3.62f3 에서 올렸다 (`~/clean_ws/docs/UNITY6_UPGRADE.md`) |
| `WSL\ext4.vhdx` | Ubuntu 22.04 + ROS 2 Humble 전체가 든 디스크 이미지. WSL 배포판 이름 `SIMULATION` |
| `DATA\` | 실측 기록 원본 (zip, db3, tar), `DATA\record\` (8–9 월 rosbag, 영상), `DATA\data_processed\` (정리한 세션) |
| `register_on_this_pc.bat` | 이 SSD 를 처음 꽂은 PC 에서 한 번 실행 |

## 배포판 `SIMULATION` 안의 폴더 (clean 과 legacy 는 폴더로 분리)

| 경로 | 내용 |
|---|---|
| `~/clean_ws` | 새 ROS 2 스택. 여기만 개발한다 (`README.md`, `docs/`) |
| `~/project/F1tenth` | legacy: 기존 시뮬레이션 브리지 (`sim_bridge`, `f1tenth_ws`), 1112 배포본. 읽기 전용 참조 |
| `~/legacy_test` | legacy 주행 모델을 시뮬레이션에서 돌리는 시험과 실차 비교 (`port_1125`, `compare`) |
| `/sim` | 이 `SIMULATION` 폴더로 가는 링크. 드라이브 문자가 PC 마다 달라도 배포판이 시작할 때 다시 찾는다 (`/usr/local/sbin/sim-ssd-link`) |
| `~/project/data`, `record`, `data_processed` | `/sim/DATA`, `/sim/DATA/record`, `/sim/DATA/data_processed` 로 가는 링크 |

Windows 탐색기에서는 `\\wsl.localhost\SIMULATION\home\hub2vu\` 로 보인다 (VS Code 도 이 경로를 연다).

## 새 PC 에서 처음 쓸 때

1. WSL 2 가 없으면 관리자 PowerShell 에서 `wsl --install` 후 재부팅 (배포판을 따로 설치할 필요는 없다).
2. SSD 를 꽂고 `register_on_this_pc.bat` 실행. 그 뒤 `wsl -d SIMULATION`.
3. Unity Hub 와 Unity 6000.6.11f1 을 설치하고 (Windows Build Support), Hub 의 Add → `AutoDRIVE` 폴더.

## 평소 쓰는 순서

1. SSD 를 꽂는다.
2. Unity Hub 에서 `AutoDRIVE` 를 열고 Play, Connect, autonomous.
3. `\\wsl.localhost\SIMULATION\home\hub2vu\clean_ws\sim_start.bat` 더블클릭 (또는 `wsl -d SIMULATION` 안에서 `~/clean_ws/tools/sim_start.sh`).
4. 끝나면 `sim_stop.bat`, Unity 종료, 그리고 작업 표시줄의 **"꺼내기"** 로 SSD 를 뽑는다.
   "장치가 사용 중" 이라며 거부되면 배포판이 아직 켜져 있는 것이다: `wsl --terminate SIMULATION` 후 다시 꺼내기.

## 주의

- **"꺼내기" 없이 그냥 뽑지 않는다.** `ext4.vhdx` 가 열린 채로 뽑히면 리눅스 쪽 파일이 깨질 수 있다.
- **`wsl --unregister SIMULATION` 을 하지 않는다.** 등록만 지우는 명령이 아니라 `WSL\ext4.vhdx` 파일을 지운다 (다른 PC 에서 등록한 것이어도 같다).
- SSD 는 exFAT 이라 리눅스 작업 폴더를 일반 폴더로 둘 수 없다 (심볼릭 링크가 없어 빌드가 실패한다). 그래서 디스크 이미지에 넣었다.
- exFAT 의 할당 단위가 1 MB 라 파일 하나가 최소 1 MB 를 차지한다. 작은 파일이 많은 폴더는 표시 크기보다 훨씬 크다:
  `AutoDRIVE` 는 `Assets` 9.8 → 21.6 GB, `Library` 7.6 → 69.8 GB. 프로젝트를 통째로 복사하면 약 90 GB 가 든다.
- 배포판 안에는 계정 `hub2vu` 와 `~/.ssh` 같은 개인 설정도 그대로 들어 있다. SSD 를 남에게 빌려줄 때 생각할 것.
- `AutoDRIVE` 는 git 저장소다. 다른 PC 에서 git 이 "dubious ownership" 이라고 하면 그 PC 에서
  `git config --global --add safe.directory <드라이브>:/SIMULATION/AutoDRIVE` 를 한 번 한다.
