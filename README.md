# cafeOS

ROS 2 Jazzy 기반 로봇 카페 공정 오케스트레이션 및 모듈형 개발 워크스페이스.

## 초기 개발 환경

Ubuntu 24.04, ROS 2 Jazzy, Docker Engine + Compose v2, Git, vcstool을 기준으로 한다. 외장 HDD에서는 ext4를 권장한다. GPU/시뮬레이터와 장비 SDK는 필요한 역할에서만 추가한다.

```bash
git clone https://github.com/cafeOS-robotics/cafeOS.git
cd cafeOS
bash scripts/setup.sh
bash scripts/doctor.sh
```

setup.sh는 역할 선택 후 해당 .repos 파일에 정의된 소스만 external/에 가져온다. 사용자 승인 없이 apt 설치, Docker 빌드 또는 로봇 연결을 실행하지 않는다.

```bash
bash scripts/setup.sh robot-arm
docker compose --profile robot-arm build
docker compose --profile robot-arm run --rm robot-arm
```

다른 역할은 omx, serving-robot, kiosk, integration으로 바꾼다. 현재 Compose는 공통 개발 셸이며 완성된 장비 제어 이미지가 아니다. 로봇팔 패키지 의존성은 별도 검증 후 추가할 예정이다.

## 역할과 소유권

| 팀 | 책임 |
| --- | --- |
| robot-arm | Doosan, 그리퍼, 컵/용기 파지, 정량 투입, 세척 |
| omx | OpenManipulator-X (OMX), 두산 로봇팔 보조 작업 및 협업 제어 |
| serving-robot | Pinky, Nav2, 도킹, 인계 후 서빙 |
| kiosk | 메뉴, 주문, 진행 상태 UI |
| integration | 공통 인터페이스, 시스템 통합 및 시험 |

## 구조

- cafeos/: 상위 공정 관리 코어 (구현 및 기술 선정 예정)
- interfaces/: 공통 계약 및 상태 모델
- modules/: 역할별 제어/서비스 어댑터
- ros2_ws/src/: 향후 ROS 2 패키지
- external/: 역할별 제조사 저장소 (별도 Git 이력, 미추적)
- config/: 공개 가능한 레시피 및 장비 설정 예시
- simulation/: 시뮬레이터별 어댑터
- tests/: 하드웨어 독립 테스트
- docker/, repos/, scripts/: 재현 가능한 개발 도구

## 현재 범위

초기 스캐폴드와 [E0509 로봇팔 제어 프로토타입](modules/manipulation/solbin_doosan/README.md)을 포함한다. 공통 cafeOS 인터페이스 및 공정 통합은 개발 예정이다. 기본 개발 환경은 실제 장비를 구동하지 않는다. 공개 저장소에 실제 IP, 토큰, 고객 데이터, 현장 위치, 캘리브레이션 결과를 커밋하지 않는다.

자세한 내용: [아키텍처](docs/architecture.md) · [개발 규칙](AGENTS.md) · [역할별 설치](docs/development.md).
