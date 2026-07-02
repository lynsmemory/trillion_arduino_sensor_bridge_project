# Trillion Sensor Bridge Project

## 1. 프로젝트 개요

 - 팀명 : Trillion
 - 팀원 : 김찬중, 이영노
 - Arduino Board : Arduino Uno
 - ROS2 환경 : ROS 2 Humble / Turtlebot3 Raspberry Pi
 - 통신 방식 : USB Serial
 - Baudrate : 115200

### 프로젝트 목표
 - Arduino에서 센서값을 읽는다.
 - Arduino가 센서 데이터를 바이너리 패킷으로 ROS 2 브릿지 노드에 전송한다.
 - ROS 2 브릿지 노드는 센서 데이터를 ROS 2 토픽으로 발행한다.
 - ROS 2 토픽 명령을 Arduino로 전송하여 출력 모듈을 제어한다.

## 2. 팀원

| 이름 | 역할 | 담당 작업 |
|---|---|---|
| 김찬중 | ROS 2 / 문서 | 센서 배선, Arduino 펌웨어, 패킷 송수신 |
| 이영노 | Arduino / 하드웨어 | ROS 2 브릿지 노드, 토픽 설계, README 정리 |

## 3. 선택한 센서 및 출력 모듈

| 번호 | 모듈 이름 | 구분 | 용도 |
|---:|---|---|---|
| 1 | IR 트래킹 모듈 | 입력 센서 | 거리, 흑백 감지 |
| 2 | 리니어 홀 센서 모듈 | 입력 센서 | 자기장 감지 |
| 3 | 노크 모듈 | 입력 센서 | 노트(충격) 감지 |
| 4 | 3색 LED 모듈 | 출력 모듈 | 센서 입력 값에 따른 Analog 제어 |

## 4. 하드웨어 구조

### 4.1 IR 트래킹 모듈
| 항목 | 내용 |
|---|---|
| 구분 | 입력 센서 |
| 동작 전압 | 5V |
| 출력 방식 |  Digital |
| 핀 구조 | VCC, GND,  DO |
| 주요 부품 | 적외선 LED, 적외선 수신부 |
| Arduino 연결 | DO → D8 |
| 주의사항 | DO는 거리 또는 색상에 따라 Value값이 1로 표시 확인 필요 |

### 4.2 리니어 홀 센서 모듈
| 항목 | 내용 |
|---|---|
| 구분 | 입력 센서 |
| 동작 전압 | 5V |
| 출력 방식 | Digital, Analog |
| 핀 구조 | VCC, GND, DO, AO |
| Arduino 연결 | AO → A0 |
| 주의사항 | 값이 0에 가까울수록 N극 / 값이 1023에 가까울수록 S극 |

### 4.3 노크 센서 모듈
| 항목 | 내용 |
|---|---|
| 구분 | 입력 센서 |
| 동작 전압 | 5V |
| 출력 방식 | Digital |
| 핀 구조 | VCC, GND, DO |
| Arduino 연결 | DO → D7 |
| 주의사항 | 건드렸을 때 HIGH인지 LOW인지 실제 테스트 필요 |

### 4.4 3색 LED 모듈
| 항목 | 내용 |
|---|---|
| 구분 | 출력 모듈 |
| 동작 전압 | 5V |
| 입력 방식 | Analog |
| 핀 구조 | R, G, B, GND |
| Arduino 연결 | D5 → R / D6 → G / D9 → B / GND → GND |
| 제어 방식 | analogWrite() 0~255 |
| 주의사항 | 색상 결선 확인 필요 |

## 5. 배선 연결표
| 모듈 | VCC | GND | Signal | Arduino Pin |
|---|---|---|---|---|
| IR 트래킹 모듈 | 5V | GND | DO | D8 |
| 리니어 홀 센서 모듈 | 5V | GND | AO| A0 |
| 노크 센서 모듈 | 5V | GND | DO | D7 |
| 3색 LED 모듈 | 5V | GND | AI(R,G,B) | D5, D6, D9 |

## 6. 통신 프로토콜
본 프로젝트는 문자열 기반 Serial.println() 방식이 아니라, Serial.write() 기반 바이너리 패킷 통신을 사용한다.

### 6.1 기본 패킷 구조

| 필드 | 크기 | 설명 |
|---|---:|---|
| Start | 3 bytes | 0xAA 0xAA 0xAA |
| Packet ID | 1 byte | 센서 데이터 또는 명령 종류 |
| Length | 1 byte | Payload 길이 |
| Sequence | 1 byte | 패킷 순서 번호 |
| Payload | N bytes | 실제 센서값 또는 제어 명령 |
| Checksum | 1 byte | 오류 검출 |
| End | 2 bytes | 0xAA 0xEE |

### 6.2 전체 패킷 길이

Total Length = 9 + Payload Length

### 6.3 Checksum 계산 방식

Checksum은 Packet ID, Length, Sequence, Payload 전체 바이트를 더한 뒤 하위 1바이트만 사용한다.

```cpp
checksum = (packet_id + length + sequence + payload_sum) & 0xFF;
```
## 7. ROS 2 토픽 / Packet ID

ROS 2에서 publish 또는 subscribe할 토픽을 정의한다. Arduino의 센서 상태를 ROS 2 토픽으로 변환하여 발행하고, ROS 2의 제어 명령을 구독하여 Arduino로 전달한다.

| 구분 | 토픽 이름 | 메시지 타입 | 방향 | 설명 |
|---|---|---|---|---|
| Publish | /sensor_bridge/ir_state | std_msgs/msg/Bool | Arduino → ROS 2 | IR 트래킹 센서 감지 여부 발행 |
| Publish | /sensor_bridge/knock_state | std_msgs/msg/Bool | Arduino → ROS 2 | 노크(진동) 센서 상태 발행 |
| Publish | /sensor_bridge/hall_state | std_msgs/msg/UInt16 | Arduino → ROS 2 | 리니어 홀 센서 측정값 (0~1023) 발행 |
| Publish | /sensor_bridge/rgb_state | std_msgs/msg/ColorRGBA | Arduino → ROS 2 | 아두이노의 현재 RGB LED 상태 발행 |
| Publish | /sensor_bridge/rx_sequence | std_msgs/msg/UInt8 | Arduino → ROS 2 | 통신 무결성 확인용 시퀀스 번호 발행 |
| Subscribe | /sensor_bridge/rgb_cmd | std_msgs/msg/ColorRGBA | ROS 2 → Arduino | 3색 LED 색상 제어 명령 수신 |

### Packet ID 정의 (ROS 2 토픽과의 관계)

Arduino 펌웨어와 ROS 2 브릿지 노드 간의 시리얼 통신 프로토콜 정의이며, 브릿지 노드는 이 Packet ID를 파싱하여 해당하는 ROS 2 토픽으로 매핑한다.

| Packet ID | 방향 | 이름 | Payload 구조 | Length | ROS 2 토픽 |
|---|---|---|---|---:|---|
| 0x31 | Arduino → ROS 2 | PKT_SENSOR_STATE | uint8_t ir, uint8_t knock, uint16_t hall, uint8_t r, g, b | 7 | /sensor_bridge/ir_state <br> /sensor_bridge/knock_state <br> /sensor_bridge/hall_state <br> /sensor_bridge/rgb_state |
| 0x42 | ROS 2 → Arduino | PKT_SET_RGB | uint8_t r, uint8_t g, uint8_t b | 3 | /sensor_bridge/rgb_cmd |
| 0x7F | ROS 2 → Arduino | PKT_PING | None | 0 | (통신 연결 확인용) |

**중요 원칙:**
Arduino firmware의 Packet ID와 ROS 2 bridge node의 Packet ID는 반드시 같아야 하며, 데이터 페이로드(Payload)의 길이와 자료형 순서 역시 정확히 일치해야 한다.

## 8. 빌드 방법

```bash
# 1. ROS 2 워크스페이스로 이동
cd ~/turtlebot3_ws
# 2. 패키지 빌드
colcon build --packages-select <패키지명>
# 3. 환경 변수 적용
source install/setup.bash
```
## 9. 실행 방법

프로젝트를 실행하기 전, 아두이노가 연결된 시리얼 포트(예: /dev/ttyArduino 또는 /dev/ttyUSB0)에 대한 읽기/쓰기 권한이 있는지 확인해야 합니다.
(권한 에러 발생 시: sudo chmod a+rw /dev/ttyArduino 실행)

터미널 1: 브릿지 노드 실행 (아두이노 통신 연결)
아두이노와 통신하며 데이터를 주고받는 브릿지 노드를 실행합니다. 포트 이름이 다를 경우 -p port:= 파라미터를 통해 변경할 수 있습니다.

```bash
source ~/turtlebot3_ws/install/setup.bash

# 기본 포트(/dev/ttyArduino)로 실행
ros2 run trillion_arduino_sensor_bridge trillion_arduino_sensor_bridge.py

# 포트 변경 시 실행 예제
# ros2 run trillion_arduino_sensor_bridge trillion_arduino_sensor_bridge.py --ros-args -p port:=/dev/ttyUSB0
```
## 10. 테스트 방법

본 프로젝트는 별도의 제어 노드 없이 ROS 2 기본 CLI 명령어(`ros2 topic`)를 사용하여 브릿지 노드와 아두이노 간의 양방향 통신을 테스트합니다.

### 10.1 센서 데이터 수신 테스트 (Arduino → ROS 2)
터미널을 열고 브릿지 노드를 실행한 후, 새로운 터미널에서 아래 명령어들을 입력하여 센서 상태를 모니터링합니다.
```bash
# IR 트래킹 센서 값 확인
ros2 topic echo /sensor_bridge/ir_state

# 노크 센서 값 확인
ros2 topic echo /sensor_bridge/knock_state

# 리니어 홀 센서 값 확인
ros2 topic echo /sensor_bridge/hall_state

결과 확인: 각 센서에 물리적인 자극(라이트 비추기, 진동 주기, 자석 가까이 대기)을 가했을 때 터미널에 출력되는 값이 실시간으로 변하는지 확인합니다.
```
### 10.2 RGB LED 제어 테스트 (ROS 2 → Arduino)
아래 명령어를 통해 ROS 2에서 아두이노로 직접 색상 제어 패킷을 전송합니다.
```bash
# 적색 점등 테스트
ros2 topic pub --once /sensor_bridge/rgb_cmd std_msgs/msg/ColorRGBA "{r: 1.0, g: 0.0, b: 0.0, a: 1.0}"

# 녹색 점등 테스트
ros2 topic pub --once /sensor_bridge/rgb_cmd std_msgs/msg/ColorRGBA "{r: 0.0, g: 1.0, b: 0.0, a: 1.0}"

# 청색 점등 테스트
ros2 topic pub --once /sensor_bridge/rgb_cmd std_msgs/msg/ColorRGBA "{r: 0.0, g: 0.0, b: 1.0, a: 1.0}"

# 소등 테스트
ros2 topic pub --once /sensor_bridge/rgb_cmd std_msgs/msg/ColorRGBA "{r: 0.0, g: 0.0, b: 0.0, a: 1.0}"
```
### 10.3 테스트 계획표

본 프로젝트의 전체적인 검증 단계와 통과 기준은 다음과 같습니다. 단계별로 테스트를 진행하여 하드웨어부터 ROS 2 노드까지의 연결성을 확인합니다.

| 테스트 항목 | 확인 내용 | 통과 기준 |
|---|---|---|
| **1. 하드웨어 배선 테스트** | 센서 3종 및 RGB LED의 VCC/GND/Signal 핀 맵핑 확인 | 쇼트(단락) 및 보드/센서 오동작 없음 |
| **2. 센서 단독 테스트** | Arduino 내부에서 IR, 노크, 홀 센서의 Raw 데이터 확인 | 물리적 자극(빛, 진동, 자석)에 따라 값이 정상적으로 변화 |
| **3. 패킷 송신 테스트 (TX)** | PC(컴포트 마스터)에서 Arduino `Serial.write` 출력 모니터링 | Start(0xAA)/End(0xEE) 바이트 및 7바이트 Payload 구조 일치 |
| **4. Checksum 검증 테스트** | 패킷 수신 시 Arduino/ROS 2 양측의 Checksum 계산 비교 | 데이터 훼손 시 오류 패킷 정상 폐기 및 파서 초기화 |
| **5. ROS 2 수신 테스트 (RX)** | 브릿지 노드(`trillion_arduino_sensor_bridge`) 구동 확인 | 패킷 파싱 및 16비트(홀 센서) Little Endian 데이터 복원 성공 |
| **6. Topic Publish 테스트** | `ros2 topic echo /sensor_bridge/...` 명령어 실행 | 터미널에 3종 센서 상태 데이터가 실시간으로 출력됨 |
| **7. Topic Subscribe 테스트** | `ros2 topic pub ... /sensor_bridge/rgb_cmd` 명령어 실행 | 입력한 ColorRGBA 소수점 값에 맞춰 아두이노 3색 LED 색상 변경 |

## 11. 문제 해결

| 증상 | 원인 및 해결 방법 |
|---|---|
| **Permission denied 오류**<br>(시리얼 포트 열기 실패) | 라즈베리파이에서 포트 접근 권한이 없는 경우입니다.<br>`sudo chmod a+rw /dev/ttyArduino` (또는 해당 포트명) 명령어를 실행하여 권한을 부여합니다. |
| **Checksum mismatch 경고** | 통신 노이즈 또는 Baudrate 설정 문제로 데이터가 깨진 경우입니다.<br>케이블 연결 상태를 점검하고, Arduino와 ROS 2 브릿지의 Baudrate가 `115200`으로 일치하는지 확인합니다. |
| **No such file or directory**<br>(포트를 찾을 수 없음) | Arduino가 PC/라즈베리파이에 정상적으로 인식되지 않았습니다.<br>`ls /dev/tty*` 명령어로 장치명(`ttyUSB0`, `ttyACM0` 등)을 확인하고, 실행 시 `-p port:=/dev/tty장치명` 파라미터를 추가하여 실행합니다. |

## 12. 실행 결과

### 12.1 ros2 topic list 결과
```bash
/sensor_bridge/hall_state
/sensor_bridge/ir_state
/sensor_bridge/knock_state
/sensor_bridge/rgb_cmd
/sensor_bridge/rgb_state
/sensor_bridge/rx_sequence
```
### 12.2 IR 트래킹 센서 출력 결과
```bash
data: false
---
data: true
---
data: true
---
data: false
```
### 12.3 노크 센서 출력 결과
```bash
data: true
---
data: false
---
data: false
---
data: true
```
### 12.4 리니어 홀 센서 출력 결과
```bash
data: 2
---
data: 2
---
data: 813
---
data: 1020
---
data: 1020
```

## 13. Arduino Firmware 구조

Arduino firmware는 다음 기능을 수행한다.

1. 센서 핀(IR, 노크, 홀 센서) 및 출력 핀(3색 LED) 초기화
2. 디바운싱을 적용한 센서값 읽기
3. 통합 센서 데이터 Payload 생성
4. 데이터 무결성 검증을 위한 Checksum 계산
5. `Serial.write()` 기반 바이너리 패킷 송신
6. State Machine 기반 ROS 2 제어 패킷 수신 및 파싱
7. 명령 패킷(Packet ID) 분류 및 처리
8. 출력 모듈(RGB LED) 제어

### 주요 함수

```cpp
// 데이터 훼손 여부를 판별하기 위한 체크섬 계산
uint8_t calcChecksum(uint8_t packet_id,
                     uint8_t length,
                     uint8_t sequence,
                     const uint8_t *payload);

// 바이너리 프로토콜 구조에 맞춰 실제 시리얼 포트로 데이터 전송
void sendPacket(uint8_t packet_id,
                const uint8_t *payload,
                uint8_t length);

// 현재 센서 상태를 배열(Payload)로 묶어 송신 준비
void sendSensorState();

// 1바이트씩 들어오는 수신 데이터를 State Machine 방식으로 파싱
void parseByte(uint8_t byte_in);

// 파싱이 완료된 명령 패킷을 분석하여 RGB LED 제어 등 실제 동작 수행
void handlePacket(uint8_t packet_id,
                  uint8_t length,
                  uint8_t sequence,
                  const uint8_t *payload);
```

## 14. ROS 2 Sensor Bridge Node 구조

ROS 2 브릿지 노드는 다음 기능을 수행한다.

1. 시리얼 포트 열기
2. 수신 버퍼 관리
3. Start bytes 탐색
4. Length 기반 전체 패킷 길이 계산
5. End bytes 확인
6. Checksum 검증
7. Packet ID 분기 처리
8. Payload를 센서값으로 변환 (Little Endian 복원 등)
9. ROS 2 토픽 publish
10. ROS 2 토픽 subscribe
11. Arduino 명령 패킷 송신

## 15. 패키지 구조 (Python 기반)
```text
trillion_arduino_bridge/
├── package.xml
├── setup.py
├── setup.cfg
├── README.md
├── trillion_arduino_bridge/
│   ├── __init__.py
│   └── trillion_arduino_sensor_bridge.py
```
## 16. 전체 폴더 구조
```text
trillion_arduino_sensor_bridge_project/
├── README.md
├── firmware/
│   └── arduino_sensor_bridge_firmware/
│       └── arduino_sensor_bridge_firmware.ino
├── ros2_package/
│   └── trillion_arduino_sensor_bridge/
│       ├── package.xml
│       ├── setup.py
│       ├── setup.cfg
│       ├── README.md
│       ├── trillion_arduino_bridge/
│       └── resource/
├── hardware/
│   ├── wiring_diagram.png
│   ├── ir_tracking_sensor_structure.png
│   ├── knock_sensor_structure.jpg
│   ├── linear_hall_sensor_structure.png
│   ├── rgb_led.png
│   └── real_wiring_photo.jpg
└── video/
    └── demo_video_link.txt
    ```