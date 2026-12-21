# E0509 Control Center (Solbin Doosan)

독립적인 ROS 2 Jazzy 기반 두산 E0509 로봇팔, ROBOTIS RH-P12-RN(A) 그리퍼 및 RealSense RGB 카메라 개발용 웹 컨트롤러. cafeOS 공정 오케스트레이션과의 공통 계약은 후속 작업이다.

## 구현 범위

- 로컬 웹 Robot Connection으로 Bringup, ROS 2 상태, MoveIt 및 Servo 준비, 플랜지 RS485 그리퍼와 RGB 카메라 연결 확인.
- 실측 관절/TCP 상태, 단일 관절 및 6축 목표 입력, 표준 자세 [0, 0, 90, 0, 90, 0]°, MoveIt 계획·충돌 검사.
- 하향 파지 자세에서 키 유지 기반 다중 TCP 조그, 방향 키 XY, Ctrl/Space Z, Q/E 탑뷰 회전 및 선택 가능한 J1~J6 동시 관절 조그(1~6 양의 방향, A/S/D/F/G/H 음의 방향). 1–100 mm/s 플랜지 상한, 일부 키 해제 및 모든 키 정지, 여러 관절 목표 병합·검증 및 취소.
- 플랜지 X1 Modbus RTU 읽기/승인된 개폐 및 핑거 간격 직접 설정(0~106 mm, 0.1mm). 팔 정지 상태에서 그리퍼 개폐는 팔의 하향 자세 잠금 예외. 0은 최대 닫힘, 양수는 명목 목표 간격, 열기는 최대 열림. 간격 입력과 Open/Close는 Keyboard Control 내에 배치한다. 현재 간격은 기본 핑거 링크 모델 추정값이며 장착 접촉 패드 안쪽 실측 면은 별도 보정 대상이다. 동일 연결에서 검증된 구성 캐시 및 불필요 프로파일 쓰기 제거. Present Current(574, 2 bytes signed, 1mA)를 ROS 2 Float64 토픽으로 공개.
- RealSense RGB 848×480 / 60 FPS 우선 프로파일, MJPEG 미리보기.
- 행동 녹화 및 Excel·CSV·MP4·HTML 보고서. 1초 단위 J1~J6 각도와 그리퍼 전류, 각 관절 세로 막대와 전류 선 그래프, 영상 동기 재생.
- Linux 바탕화면 보고서 폴더의 날짜/순번(시작 시각) 자동 정리.

## 개발 준비

Ubuntu 24.04와 ROS 2 Jazzy 사용. 저장소 루트에서:

```bash
bash scripts/setup.sh robot-arm
```

역할별 제조사 소스는 외부 경로에 유지한다. 두산 Jazzy 의존성 및 SDK 빌드는 cafeOS의 [개발 문서](../../../docs/development.md)를 참고한다. ROBOTIS ROS 1 패키지를 Jazzy colcon에 함께 넣지 않는다.

이 모듈에서 로컬 설정 및 보고서 Python 의존성을 준비한다.

```bash
cd modules/manipulation/solbin_doosan
cp -n config/settings.example.json config/settings.json
python3 -m pip install --target dependencies/report -r requirements-report.txt
```

`E0509_WS`는 설치된 두산 Jazzy 워크스페이스 경로를, `E0509_VENDOR_SRC`는 제조사 소스 경로를 재설정할 수 있다. 기본은 cafeOS 루트의 `ros2_ws`, `external/doosan-robot2`이다.

플랜지 서비스는 제조사 드라이버의 로컬 복사본에 확장한다.

```bash
./scripts/build_flange_extension.sh
```

필요한 ROS 패키지 및 컨트롤러 버전은 개발 환경과 실제 장비에 맞춰 확인한다. 이 모듈의 초기 예시 설정은 문서용 IP와 미검증 공구 모델을 사용하며 실물 조종 승인이 잠겨 있다. 실제 주소, TCP/어댑터 및 충돌 모델, 하중, 안전 작업 영역, 표준 자세, 그리퍼 속도·힘 등을 현지에서 검증한 후 로컬 설정을 사용한다. 실제 설정 파일은 Git에서 제외한다.

## 사용

[최신 UI 버튼별 화살표 가이드](Doc/E0509_UI_Guide.png)는 실제 화면 배치를 기준으로 한다. 현장 정보는 가리고 재생 예시는 합성 데이터로 표시한다. 웹의 사용 가이드 버튼에서도 8개 항목을 확인할 수 있다.

모의 환경부터 확인한다. 웹은 로컬 호스트에서 실행된다.

```bash
# 별도 터미널에서 모의 MoveIt
./scripts/simulation.sh

# 모의 웹
E0509_SIMULATION=1 E0509_WEB_PORT=8766 ./scripts/start.sh
```

실물은 작업자가 장비와 주변 안전을 확인하고 명시적으로 연결/실행을 승인한다.

```bash
./scripts/start.sh
# http://127.0.0.1:8765
```

`./scripts/stop.sh`는 웹 프로세스를 종료한다. 실제 장비의 연결 및 안전 장치는 작업자가 관리한다.

녹화 완료 후 바탕화면 `보고서/12월 21일/1번(10시 0분)/`과 같은 구조에 `report.xlsx`, `report.html`, `samples.csv`, `top.mp4`, `metadata.json`을 저장한다. HTML 영상 탐색과 차트 클릭은 같은 실제 영상 시간 기준으로 동작한다. Excel의 노란 시간 셀은 선택 표본을 강조한다. 모의 기록은 모듈의 `recordings/`에 생성된다.

전류 토픽: `/<namespace>/solbin/gripper/current_ma` (signed mA). 실시간 그리퍼 피드백 및 정지 상태에서 녹화하는 동안 발행한다. 팔 이동 중 플랜지 서비스 읽기 제한으로 새 전류값이 없으면 기록 공란으로 표시한다.

## 검증 및 한계

```bash
python3 tests/bringup_mock.py
# ROS 2 환경 source 후
python3 tests/jog_mock.py
# ROS 2 및 확장 인터페이스를 source한 후
ROS_DOMAIN_ID=49 ROS_LOCALHOST_ONLY=1 python3 tests/gripper_mock.py
```

프로토타입에서 실제 로봇 상태와 전류 읽기, 60 FPS 카메라, Excel 및 HTML 보고서 생성을 검증했다. 해당 현장 설정과 녹화 데이터는 공개 이관에서 제외했다. 공개용 통합 브랜치의 모의 검증 결과와 후속 작업은 [검증 기록](Doc/Validation.md)을 참고한다.

제조사 소스, 라이선스 및 참조는 [ThirdParty README](Doc/ThirdParty/README.md)를 참고한다.

그리퍼 통신 지연 개선 현황 및 공식 문헌은 [응답 속도 분석](Doc/Gripper_Response_Analysis.md)을 참고한다.
