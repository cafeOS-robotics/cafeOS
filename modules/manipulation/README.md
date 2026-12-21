# Manipulation

Workspace for arm and gripper adapters, manipulation tasks and associated tests. Shared cafeOS process integration is pending.

## E0509 Control Center

[Solbin Doosan](solbin_doosan/README.md)은 E0509 및 RH-P12-RN(A) 제어, 카메라 미리보기와 행동 보고서 프로토타입이다. 독립 웹/ROS 어댑터로 이관했으며 cafeOS 상위 공정 인터페이스 통합은 후속 개발이다. 공개 설정은 미검증 예시이며 실제 연결·동작 시 로컬 검증과 사용자 승인이 필요하다.

## OMX (OpenManipulator-X)

두산 로봇팔 보조 작업을 위한 독립 역할이다. `bash scripts/setup.sh omx` 및 Compose `omx` 프로필을 사용한다. 구체적인 작업 분담, 제조사 소스 및 공통 제어 인터페이스는 추후 확정한다.
