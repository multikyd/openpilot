# KYD 주요 변경 내역

[README로 돌아가기](../README.md) · [파라미터 안내](../openpilot/selfdrive/kisapilot/PARAMETERS.md) · [기사에이전트](../openpilot/selfdrive/kisapilot/README.md)

기능별로 사용자가 체감하는 변화와 관련 코드를 정리했습니다. 아래 커밋 번호는 `git show 번호`로 확인할 수 있습니다. 기존 기능은 개별 도입 커밋을 확인할 수 있는 항목과 구분했습니다.

## 최근 변경

KYDA의 `3348fdd`까지 반영했습니다.

- **차로 내 위치** — `3348fdd`, `faddbf5`, `2acbfcf` 직선에서 차로 중앙 오프셋을 점진적으로 반영하고, 지속적인 우측 쏠림을 보정할 때도 양쪽 여유 공간을 고려합니다.
- **저속 추종** — `86a928e`, `74e9d33` 앞차가 서행하거나 정차할 때 가까운 거리에서 감속량이 급변하지 않도록 조정했습니다.
- **방지턱** — `c553f48` 예상 통과 속도와 목표 속도의 차이에 따라 추가 감속하고 통과 직전에 보정량을 줄입니다. 학습 목표의 상한은 40km/h입니다.
- **C4 차량 표시** — `44bd061` 차량 아이콘에 조향, 타이어 공기압, 방향지시등과 제동등을 함께 표시합니다.
- **외부 CAN 기록** — `07fe818`, `e2fc4b3` 호환 XCAN 드라이버를 부팅 시 불러오고 수신 전용 채널의 프레임을 [rlog의 Bus 4와 5](../scripts/xcan/README.md)에 기록합니다.

- **북마크 서버 저장** — [SFTP 업로드](../openpilot/selfdrive/kisapilot/BOOKMARK_SFTP.md) 중 전송이 끊기면 이어 보내고, 파일 내용이 다르면 재전송합니다. 서버 ZIP의 SHA-256이 C4와 일치할 때까지 원본과 전송용 ZIP을 보존합니다.

- **고속도로 추월 추천** — 좌측 차량의 3초간 예상 상대 위치를 확인하고, 접근 위험이 있으면 추천과 선택형 방향지시등 시험 요청을 중단합니다. 파란 차선 또는 내비 전용차로 경고가 사라진 뒤에도 6초간 보류하고 추천 조건을 다시 확인합니다. 티맵 SDI 9와 버스전용 안내 문구는 현재 차로가 1·2차로이거나 미확인일 때 보류 근거로만 사용합니다. 운영시간이나 통행 허가 여부는 판정하지 않습니다.
- **복귀 계획** — 기존 앞차의 레이더 ID를 오른쪽 후방에서 다시 확인하고 오른쪽 다른 차량의 접근도 검사합니다. 좌측 이동 완료 후 최소 4초가 지나고 복귀 조건이 2초 연속 충족돼야 준비 단계로 전환합니다. 자동조향과 자동복귀는 연결하지 않았습니다.
- `CurveSpeedSourceMode` 기본값을 2(비전 + 경로)로 변경했습니다. 기존 기기에 저장한 모드는 유지됩니다.
- `PutPrebuiltOn`을 켜면 빌드와 기동이 성공한 뒤 같은 소스에서만 다음 빌드를 생략합니다. 소스 변경, 업데이트, 시작 실패 또는 설정 해제 시에는 다시 빌드합니다.
- `MapCurveTargetPct` 기본값을 90%에서 100%로 변경했습니다. 기존 기기에 저장된 설정은 유지합니다.
- **경로 기반 속도 제어** — 네이버지도와 티맵의 전방 경로를 기존 감속 판단에 추가했습니다. 비전만 쓰는 설정은 유지됩니다. [설정과 수정 전후 비교](KYD_ROUTE_CURVE.md)를 참고하세요.

## 2026-12-17 · C4 화면과 내비 연동

| 고속도로 안내 예시 | 과속방지턱 안내 예시 |
| :---: | :---: |
| ![고속도로 HUD 예시](assets/kyd/highway.png) | ![과속방지턱 HUD 예시](assets/kyd/bump.png) |

- `cb65ce0` 한국 오프라인 도로 지도와 네이버지도·티맵 회전 안내를 통합했습니다. 티맵 요약 정보가 들어와도 기존 경로 좌표를 유지합니다. 지도를 숨기거나 다시 열 수 있습니다.
- `1e82bb4`, `34f5898` nightly UI와 운전자 모니터링, 위치 추정 변경을 반영하고 C4 실내 카메라 미리보기와 경고 아이콘을 맞췄습니다.
- `27f17c7`, `8c33488` E2E와 NAV 글자를 같은 높이에 배치하고 자동 차간거리 설정에 따라 E2E 배지 문구가 달라지지 않도록 했습니다.

## 2026-12-17 · E2E와 앞차 추종

- `2f35a28` openpilot 1.0의 Smart Lead Planner와 레이더 오류 처리를 반영했습니다.
- `fc012c3`, `773884b` 앞차와의 거리가 벌어지는 정도와 앞차 가속도에 맞춰 출발 보조를 조정하고 일반 추종으로 부드럽게 전환합니다.
- `7abf61f` 앞차 뒤에 정지할 때의 감속과 레이더로 확인한 앞차가 출발할 때의 초기 반응을 조정했습니다.

## 주행 모드와 차간거리

- `84e8ca1` E2E 조향과 가감속을 각각 활성화할 수 있게 하고 GAP 4에 자동 추종을 추가했습니다. 차간거리 선택과 E2E 적용 여부를 따로 확인할 수 있습니다.
- `a07cad6` E2E 제어 모드 선택, 신호 정차 시 감속 완화와 음성 알림을 추가했습니다.

## KYD에 포함된 기존 기능

| 분야 | 동작과 확인할 곳 |
| --- | --- |
| 차로 유지 | 모델 모드에서 도로 경계, 차선 신뢰도와 운전자 개입을 확인해 위치 보정을 제한합니다. [좁은 도로의 적용 조건](../openpilot/selfdrive/kisapilot/MODEL_NARROW_ROAD.md) |
| 신호 안내 | [신호 시간 계산](../openpilot/selfdrive/kisapilot/signal_timing.py)과 [앞차 추종 판단](../openpilot/selfdrive/kisapilot/signal_follow.py)을 구분해 안내와 정차에 활용합니다. |
| 과속방지턱 | [접근 감속](../openpilot/selfdrive/kisapilot/bump_approach.py)과 [통과 기록 학습](../openpilot/selfdrive/kisapilot/bump_learning.py)을 나눠 관리합니다. |
| 회전과 구간단속 | [회전 속도](../openpilot/selfdrive/kisapilot/turn_speed.py)와 [구간 정보](../openpilot/selfdrive/kisapilot/section_preview.py)를 각각 처리합니다. |
| 차량 설정 | [차량 목록](../openpilot/selfdrive/kisapilot/car_catalog.py)과 [설정 화면 정의](../openpilot/selfdrive/kisapilot/param_schema.json)에서 선택 가능한 항목을 확인할 수 있습니다. |
| 진단과 기록 | [차량 진단](../openpilot/selfdrive/kisapilot/vehicle_diagnostics.py)과 [북마크 저장](../openpilot/selfdrive/kisapilot/BOOKMARK_SFTP.md)을 지원합니다. 서버 저장 실패 시 휴대폰 저장으로 자동 전환되지 않습니다. |
