# UI guide generation

실제 웹 화면을 Chrome DevTools의 캡처와 DOM 요소 좌표로 읽고, 각 버튼 위치에 외부 설명 박스와 화살표를 연결한다. 로봇 동작, 연결, 실행 승인 또는 녹화 명령을 내리지 않는다. 연결 설정은 캡처용 브라우저에서 펼치고 완료 보고서만 조회한다.

프로젝트 폴더에서 웹이 실행 중이며 완료된 녹화가 있는 상태로 실행한다.

```bash
node Doc/GuideSource/capture_e0509.cjs /tmp/e0509-guide
python3 Doc/GuideSource/annotate_ui.py /tmp/e0509-guide Doc
```

`E0509_GUIDE_REPORT`로 기존 완료 보고서를 선택하고 `E0509_GUIDE_SEEK`로 영상 탐색 시점(초)을 지정할 수 있다. 기본은 현재 웹의 최근 완료 보고서다.

전체 `Doc/E0509_UI_Guide.png` 및 01~07 항목별 PNG를 생성한다. 웹 사용 가이드 버튼은 전체 이미지를 표시한다.

공개용은 현장의 카메라, 실제 위치/각도, 장비 주소, 응답 데이터 등을 가리는 `--public` 옵션을 사용하고 재생 화면에는 별도 합성 데이터 보고서를 지정한다. 원본 캡처와 실제 녹화는 로컬에만 보관하며 공개하지 않는다.
