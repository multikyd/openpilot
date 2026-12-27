# KYD openpilot

한국 도로에서 사용하는 네이버지도·티맵 안내를 C4 주행 화면에 연결하고, E2E 주행과 앞차 추종을 조정한 openpilot 포크입니다.

[변경 내역과 테스트 결과](docs/KYD_CHANGELOG.md) · [한국 배경지도 데이터 출처](openpilot/selfdrive/navigation/korea-roads.md) · [기본 openpilot 안내](#openpilot)

## 이번 업데이트

- **차로 유지** — 직선 구간에서 차로 내 위치 설정을 단계적으로 반영합니다. 오른쪽으로 계속 치우치면 양쪽 여유 공간을 확인하며 경로 추종을 보정합니다.
- **앞차 추종과 정차** — 서행하는 앞차와의 거리와 상대속도를 반영해 감속량을 조절하고, 정차 직전에는 남은 간격에 맞춰 제동을 완화합니다.
- **과속방지턱** — 예상 통과 속도가 목표보다 높을 때만 감속을 보완합니다. 지점별 학습 목표는 설정한 증가량 안에서 최대 40km/h까지 조정됩니다.
- **주행 기록** — 북마크 전송이 끊기면 이어 보내고 서버 파일과 원본을 대조합니다. [외부 XCAN 기록](#외부-xcan-기록)도 지원합니다.

## C4 주행 화면

| 경로와 회전 안내 | 지도 숨김 |
| :---: | :---: |
| ![경로와 다음 회전을 표시한 C4 화면](docs/assets/kyd/map.png) | ![지도를 숨기고 전방 화면을 확대한 모습](docs/assets/kyd/hidden.png) |
| 지도를 누르면 전방 화면이 넓어집니다. | 회전 안내 화살표나 MAP을 누르면 지도가 돌아옵니다. |

화면 예시는 실제 HUD에 모의 경로를 입력한 결과입니다. 전방 영상은 제외했습니다.

- **지도와 길 안내** — 네이버지도·티맵에서 받은 경로와 현재 위치가 맞으면 한국 오프라인 도로 지도 위에 경로를 그립니다. 지도 배경만으로는 길 안내가 시작되지 않습니다. 연동 앱이 경로 좌표와 회전 안내를 보내야 합니다.
- **주행 상태** — E2E와 내비 연결 상태, 앞차와의 간격 설정, 타이어 공기압을 확인할 수 있습니다. 내비 연결이 끊기면 NAV 배지는 표시하지 않습니다.
- **도로 안내** — 수신 정보에 따라 진행 방향의 신호 잔여 시간, 구간 평균속도, 과속방지턱 접근 안내를 표시합니다.

## 주행 보조와 차량 설정

| 기능 | KYD 동작과 설정 |
| --- | --- |
| E2E 모드 | 조향과 가감속에 모델 판단을 적용할지 각각 선택할 수 있습니다. C4의 E2E 배지와 차간거리 표시는 별개입니다. |
| 차로 내 위치 | 레인 모드는 차선을 기준으로 위치를 조정합니다. 모델 모드는 도로 가장자리와 양쪽 여유를 확인해 좁은 길에서 경로를 보정합니다. 도로 경계만으로 보행자나 연석을 구분할 수는 없습니다. |
| 앞차 추종 | 레이더와 모델 정보를 활용합니다. E2E 종방향 제어 중 GAP 4를 선택하면 계기판에는 4단계를 유지하고 내부적으로 1~3단계 중 하나를 선택합니다. 정체 구간에서는 가속 상한의 급격한 변화를 줄입니다. |
| 정차와 재출발 | 신호와 앞차를 고려해 정지 직전 감속을 완화합니다. 앞차가 움직이면 거리와 가속도에 따라 재출발을 보조합니다. |
| 내비 연동 | 회전 안내, 단속 구간, 과속방지턱에 맞춰 속도를 조정합니다. 비전과 경로를 함께 사용하면 전방 커브도 미리 확인합니다. |
| 음성 안내 | 신호 변경, 사각지대, 차선 변경, 정차 등 상황에 맞춰 알림을 제공합니다. 차량과 앱에서 전달하는 정보에 따라 지원 범위가 달라집니다. |

## 기사에이전트와 주행 기록

- **차량과 설정** — 차량 목록에서 브랜드와 차종을 선택하고 주행 모드, 차간거리, 내비 안내, 경고 음량을 조정할 수 있습니다. [설정별 단위와 적용 조건](openpilot/selfdrive/kisapilot/PARAMETERS.md)을 먼저 확인하세요.
- **북마크** — 주행 중 확인할 장면을 표시하면 해당 구간의 영상과 로그를 묶어 휴대폰 또는 설정한 SFTP 서버에 저장할 수 있습니다. [저장 범위와 전송 방법](openpilot/selfdrive/kisapilot/BOOKMARK_SFTP.md)을 참고하세요.
- **진단과 관리** — [기사에이전트](openpilot/selfdrive/kisapilot/README.md)에서 기기 상태와 설정을 관리합니다. 문제를 제보할 때는 주행 시각, 모드, 차량 정보와 증상을 함께 남기고 영상과 로그의 개인정보를 확인하세요.

### 외부 XCAN 기록

C4에서 주행 기록을 켜고 호환 XCAN을 부팅 전에 연결하세요. AGNOS 20.8과 커널 설정이 일치하면 드라이버를 자동으로 불러옵니다. 두 채널은 기본적으로 꺼져 있습니다. 차량별 통신 속도를 확인한 후 수신 전용으로 설정해야 합니다.

- `UP`과 `LISTEN-ONLY`가 모두 확인된 채널만 기록합니다. USB가 없거나 연결이 끊겨도 기존 Panda 로그는 계속 기록됩니다.
- Cabana에서 전체 **rlog**를 열고 `can0`은 **Bus 4**, `can1`은 **Bus 5**를 선택하세요. 외부 프레임은 qlog와 실시간 차량 제어에 전달되지 않습니다.

[드라이버와 수신 조건 확인](scripts/xcan/README.md)

KYD는 운전자 보조 소프트웨어입니다. 운전자는 항상 도로를 살피고 즉시 조향과 제동을 직접 할 수 있어야 합니다.

---

<div align="center" style="text-align: center;">

<h1>openpilot</h1>

<p>
  <b>openpilot is an operating system for robotics.</b>
  <br>
  Currently, it upgrades the driver assistance system in 325+ supported cars.
</p>

<h3>
  <a href="https://docs.comma.ai">Docs</a>
  <span> · </span>
  <a href="https://docs.comma.ai/contributing/roadmap/">Roadmap</a>
  <span> · </span>
  <a href="https://github.com/commaai/openpilot/blob/master/docs/CONTRIBUTING.md">Contribute</a>
  <span> · </span>
  <a href="https://discord.comma.ai">Community</a>
  <span> · </span>
  <a href="https://comma.ai/shop">Try it on a comma four</a>
</h3>

Quick start: `bash <(curl -fsSL openpilot.comma.ai)`

[![openpilot tests](https://github.com/commaai/openpilot/actions/workflows/tests.yaml/badge.svg)](https://github.com/commaai/openpilot/actions/workflows/tests.yaml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![X Follow](https://img.shields.io/twitter/follow/comma_ai)](https://x.com/comma_ai)
[![Discord](https://img.shields.io/discord/469524606043160576)](https://discord.comma.ai)

</div>

<table>
  <tr>
    <td><a href="https://youtu.be/NmBfgOanCyk" title="Video By Greer Viau"><img src="https://github.com/commaai/openpilot/assets/8762862/2f7112ae-f748-4f39-b617-fabd689c3772"></a></td>
    <td><a href="https://youtu.be/VHKyqZ7t8Gw" title="Video By Logan LeGrand"><img src="https://github.com/commaai/openpilot/assets/8762862/92351544-2833-40d7-9e0b-7ef7ae37ec4c"></a></td>
    <td><a href="https://youtu.be/SUIZYzxtMQs" title="A drive to Taco Bell"><img src="https://github.com/commaai/openpilot/assets/8762862/05ceefc5-2628-439c-a9b2-89ce77dc6f63"></a></td>
  </tr>
</table>


## Using openpilot in a car

To use openpilot in a car, you need four things:
1. **Supported Device:** a comma four, available at [comma.ai/shop/comma-four](https://comma.ai/shop/comma-four).
2. **Software:** The setup procedure for the comma four allows users to enter a URL for custom software. Use the URL `openpilot.comma.ai` to install the release version.
3. **Supported Car:** Ensure that you have one of [the 325+ supported cars](docs/CARS.md).
4. **Car Harness:** You will also need a [car harness](https://comma.ai/shop/car-harness) to connect your comma four to your car.

We have detailed instructions for [how to install the harness and device in a car](https://comma.ai/setup). Note that it's possible to run openpilot on [other hardware](https://blog.comma.ai/self-driving-car-for-free/), although it's not plug-and-play.


### Branches

Running `master` and other branches directly is supported, but it's recommended to run one of the following prebuilt branches:

| comma four branch      | comma 3X branch        | URL                                    | description                                                                         |
|------------------------|------------------------|----------------------------------------|-------------------------------------------------------------------------------------|
| `release-mici`         | `release-tizi`         | openpilot.comma.ai                     | This is openpilot's release branch.                                                 |
| `release-mici-staging` | `release-tizi-staging` | openpilot-test.comma.ai                | This is the staging branch for releases. Use it to get new releases slightly early. |
| `nightly`              | `nightly`              | openpilot-nightly.comma.ai             | This is the bleeding edge development branch. Do not expect this to be stable.      |
| `nightly-dev`          | `nightly-dev`          | installer.comma.ai/commaai/nightly-dev | Same as nightly, but includes experimental development features for some cars.      |

For [chestnut](https://comma.ai/shop/chestnut), use the following installer URLs:

| branch                       | URL                                                        | description                                                                         |
|------------------------------|------------------------------------------------------------|-------------------------------------------------------------------------------------|
| `nightly-chestnut`           | installer.comma.ai/commaai/nightly-chestnut                | This is the bleeding edge development branch. Do not expect this to be stable.      |
| `nightly-chestnut-dev`       | installer.comma.ai/commaai/nightly-chestnut-dev            | Same as nightly, but includes experimental development features for some cars.      |

## To start developing openpilot

openpilot is developed by [comma](https://comma.ai/) and by users like you. We welcome both pull requests and issues on [GitHub](https://github.com/commaai/openpilot).

* Join the [community Discord](https://discord.comma.ai)
* Check out [the contributing docs](docs/CONTRIBUTING.md)
* Check out the [openpilot tools](tools/)
* Code documentation lives at [docs.comma.ai](https://docs.comma.ai)
* Information about running openpilot lives on the [community wiki](https://github.com/commaai/openpilot/wiki)

Want to get paid to work on openpilot? [comma is hiring](https://comma.ai/jobs#open-positions) and offers lots of [bounties](https://comma.ai/bounties) for external contributors.

## Safety and Testing

* openpilot observes [ISO26262](https://en.wikipedia.org/wiki/ISO_26262) guidelines, see [SAFETY.md](docs/SAFETY.md) for more details.
* openpilot has software-in-the-loop [tests](.github/workflows/tests.yaml) that run on every commit.
* The code enforcing the safety model is written in C, see [opendbc](https://github.com/commaai/opendbc#code-rigor) and [panda](https://github.com/commaai/panda#code-rigor) code rigor for more details.
* opendbc has software-in-the-loop [safety tests](https://github.com/commaai/opendbc/tree/master/opendbc/safety/tests) for every supported car.
* Internally, we have a hardware-in-the-loop [test suite](alfred.toml) that builds and tests openpilot on device.
* panda has additional hardware-in-the-loop [tests](https://github.com/commaai/panda/tree/master/tests/hitl).
* We run the latest openpilot in a testing closet containing 10 comma devices continuously replaying routes.

<details>
<summary>MIT Licensed</summary>

openpilot is released under the MIT license. Some parts of the software are released under other licenses as specified.

Any user of this software shall indemnify and hold harmless Comma.ai, Inc. and its directors, officers, employees, agents, stockholders, affiliates, subcontractors and customers from and against all allegations, claims, actions, suits, demands, damages, liabilities, obligations, losses, settlements, judgments, costs and expenses (including without limitation attorneys’ fees and costs) which arise out of, relate to or result from any use of this software by user.

**THIS IS ALPHA QUALITY SOFTWARE FOR RESEARCH PURPOSES ONLY. THIS IS NOT A PRODUCT.
YOU ARE RESPONSIBLE FOR COMPLYING WITH LOCAL LAWS AND REGULATIONS.
NO WARRANTY EXPRESSED OR IMPLIED.**
</details>

<details>
<summary>User Data and comma Account</summary>

By default, openpilot uploads driving data to our servers. You can also access your data through [comma connect](https://connect.comma.ai/). We use your data to train better models and improve openpilot for everyone.

openpilot is open source software, and users can disable data collection if they wish.

openpilot logs the road-facing cameras, CAN, GPS, IMU, magnetometer, thermal sensors, crashes, and operating system logs.
The driver-facing camera and microphone are only logged if you explicitly opt-in in settings.

By using openpilot, you agree to [our Privacy Policy](https://comma.ai/privacy). You understand that use of this software or its related services will generate certain types of user data, which may be logged and stored at the sole discretion of comma. By accepting this agreement, you grant an irrevocable, perpetual, worldwide right to comma for the use of this data.
</details>
