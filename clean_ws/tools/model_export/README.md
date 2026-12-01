# tools/model_export — 학습 결과를 `models/<이름>/` 으로

PC 에서만 쓴다 (PyTorch 와, 결과와 함께 저장된 학습 코드가 필요하다. 차에는 둘 다 필요 없다).

```bash
cd ~/clean_ws
./run_clean.sh sim exec ~/model_test/venv/bin/python tools/model_export/export_model.py <후보 이름>
#   후보 이름: ~/model_test/run.sh list   예) p_core_no_distill, resnet18__flip_color
```

만드는 것: `models/<이름>/spec.yaml`, `policy.onnx`, `guard.onnx`, `check.npz`. 과정은 `export_model.py` 맨 위 설명대로이고,
기록 주행 4개(한 바퀴 1개 + 빨간불 정지가 가장 긴 3개)에서 원본 코드와 drive_core 의 코드가 스텝마다 같은 답을 내야만 폴더를 쓴다
(허용 차이: 조향 0.01°, 속도 0.0002 m/s, 빨간불 확률 0.0002, 빨간불 판정 불일치 0).

## 처음 한 번: `onnx` 패키지

PyTorch 의 ONNX 내보내기가 `onnx` 패키지를 요구한다. 지금의 `onnx` 는 numpy 2 를 끌어오는데, `~/model_test/venv` 는 시스템 OpenCV·ROS 때문에
numpy 1.x 여야 한다 (2026-11-30 에 venv 에 그냥 설치했다가 numpy 가 2.2 로 바뀌어 OpenCV 가 깨졌고, 되돌렸다).
그래서 이 도구만 쓰는 폴더에 따로 둔다:

```bash
~/model_test/venv/bin/pip install --no-deps --target ~/clean_ws/tools/model_export/pydeps "onnx==1.18.0" "protobuf==5.29.5"
```

`pydeps/` 는 77 MB 이고 Jetson 으로 보내지 않는다 (README 의 rsync 에 `--exclude pydeps`).
