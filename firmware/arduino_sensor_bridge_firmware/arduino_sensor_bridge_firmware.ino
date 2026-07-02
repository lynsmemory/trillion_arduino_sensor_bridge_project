#include <Arduino.h>

const uint32_t SERIAL_BAUD = 115200;

// ---------------------------------------------
// [1] 핀 맵핑 (수정됨: 릴레이 제거, 센서 3종 핀 맞춤)
// ---------------------------------------------
const uint8_t PIN_IR_TRACKING = 8;
const uint8_t PIN_KNOCK       = 7;
const uint8_t PIN_LINEAR_HALL = A0;
const uint8_t PIN_RGB_R       = 5;
const uint8_t PIN_RGB_G       = 6;
const uint8_t PIN_RGB_B       = 9;

const bool COMMON_ANODE_RGB = false;

// ---------------------------------------------
// [2] 프로토콜 상수 (수정됨: 불필요한 패킷 ID 제거)
// ---------------------------------------------
const uint8_t START_BYTE = 0xAA;
const uint8_t END_BYTE_1 = 0xAA;
const uint8_t END_BYTE_2 = 0xEE;

const uint8_t PKT_SENSOR_STATE = 0x31; // [TX] 센서 3종 + RGB 상태 전송
const uint8_t PKT_SET_RGB      = 0x42; // [RX] RGB 제어
const uint8_t PKT_PING         = 0x7F; // [RX] PING (상태 강제 응답)

const uint8_t MAX_PAYLOAD_LEN = 32;

// ---------------------------------------------
// [3] 디바이스 상태 변수 (센서 3종 추가)
// ---------------------------------------------
uint8_t ir_state = 0;       // 0 or 1
uint8_t knock_state = 0;    // 0 or 1
uint16_t hall_value = 0;    // 0 ~ 1023
uint8_t rgb_r = 0;
uint8_t rgb_g = 0;
uint8_t rgb_b = 0;

uint8_t tx_sequence = 0;

// 노크 센서 디바운싱용 (떨림 오작동 방지)
uint8_t last_knock_raw = HIGH;
uint8_t stable_knock_raw = HIGH;
unsigned long last_knock_change_ms = 0;
const unsigned long KNOCK_DEBOUNCE_MS = 30;

unsigned long last_publish_ms = 0;
const unsigned long PUBLISH_PERIOD_MS = 100;

// ---------------------------------------------
// [4] RX 파서 상태 머신 (이전과 동일)
// ---------------------------------------------
enum ParserState {
  WAIT_START_1, WAIT_START_2, WAIT_START_3,
  READ_PACKET_ID, READ_LENGTH, READ_SEQUENCE,
  READ_PAYLOAD, READ_CHECKSUM, READ_END_1, READ_END_2
};

ParserState parser_state = WAIT_START_1;

uint8_t rx_packet_id = 0;
uint8_t rx_length = 0;
uint8_t rx_sequence = 0;
uint8_t rx_payload[MAX_PAYLOAD_LEN];
uint8_t rx_payload_index = 0;
uint8_t rx_checksum = 0;

uint8_t calcChecksum(uint8_t packet_id, uint8_t length, uint8_t sequence, const uint8_t *payload) {
  uint16_t sum = 0;
  sum += packet_id; sum += length; sum += sequence;
  for (uint8_t i = 0; i < length; i++) sum += payload[i];
  return (uint8_t)(sum & 0xFF);
}

void sendPacket(uint8_t packet_id, const uint8_t *payload, uint8_t length) {
  uint8_t checksum = calcChecksum(packet_id, length, tx_sequence, payload);

  Serial.write(START_BYTE); Serial.write(START_BYTE); Serial.write(START_BYTE);
  Serial.write(packet_id); Serial.write(length); Serial.write(tx_sequence);
  
  for (uint8_t i = 0; i < length; i++) Serial.write(payload[i]);
  
  Serial.write(checksum); Serial.write(END_BYTE_1); Serial.write(END_BYTE_2);
  tx_sequence++;
}

// ---------------------------------------------
// [5] 디바이스 제어 및 센서 읽기 함수
// ---------------------------------------------
void writeRgbPin(uint8_t pin, uint8_t value) {
  if (COMMON_ANODE_RGB) analogWrite(pin, 255 - value);
  else analogWrite(pin, value);
}

void applyRgb(uint8_t r, uint8_t g, uint8_t b) {
  rgb_r = r; rgb_g = g; rgb_b = b;
  writeRgbPin(PIN_RGB_R, rgb_r);
  writeRgbPin(PIN_RGB_G, rgb_g);
  writeRgbPin(PIN_RGB_B, rgb_b);
}

// 노크 센서 디바운싱 처리 (물리적 진동 센서이므로 디바운싱 필요)
void readKnockDebounced() {
  uint8_t raw = digitalRead(PIN_KNOCK);
  unsigned long now = millis();

  if (raw != last_knock_raw) {
    last_knock_change_ms = now;
    last_knock_raw = raw;
  }

  if ((now - last_knock_change_ms) > KNOCK_DEBOUNCE_MS) {
    stable_knock_raw = raw;
  }

  // 노크 센서 모듈 특성에 따라 평상시 HIGH, 진동시 LOW인 경우가 많음 (테스트 필요)
  knock_state = (stable_knock_raw == LOW) ? 1 : 0;
}

// 나머지 센서 읽기
void readOtherSensors() {
  ir_state = digitalRead(PIN_IR_TRACKING);
  hall_value = analogRead(PIN_LINEAR_HALL);
}

// ---------------------------------------------
// [6] 센서 통합 상태 전송 (수정됨: 총 7 Bytes)
// ---------------------------------------------
void sendSensorState() {
  uint8_t payload[7]; // 배열 길이 7로 변경

  payload[0] = ir_state;
  payload[1] = knock_state;
  
  // 홀 센서 (2바이트 분할 전송, Little Endian)
  payload[2] = (uint8_t)(hall_value & 0xFF);        // 하위 8비트
  payload[3] = (uint8_t)((hall_value >> 8) & 0xFF); // 상위 8비트

  payload[4] = rgb_r;
  payload[5] = rgb_g;
  payload[6] = rgb_b;

  sendPacket(PKT_SENSOR_STATE, payload, 7);
}

// ---------------------------------------------
// [7] 수신 패킷 처리 (수정됨: 릴레이 처리 제거)
// ---------------------------------------------
void handlePacket(uint8_t packet_id, uint8_t length, uint8_t sequence, const uint8_t *payload) {
  (void)sequence;

  if (packet_id == PKT_SET_RGB) {
    if (length != 3) return;
    applyRgb(payload[0], payload[1], payload[2]);
    sendSensorState(); // 변경 즉시 상태 응답
  } 
  else if (packet_id == PKT_PING) {
    sendSensorState(); // 연결 확인용
  }
}

// (파서 초기화 및 바이트 파싱 함수는 변경 없음)
void resetParser() {
  parser_state = WAIT_START_1;
  rx_packet_id = 0; rx_length = 0; rx_sequence = 0;
  rx_payload_index = 0; rx_checksum = 0;
}

void parseByte(uint8_t byte_in) {
  switch (parser_state) {
    case WAIT_START_1: if (byte_in == START_BYTE) parser_state = WAIT_START_2; break;
    case WAIT_START_2: if (byte_in == START_BYTE) parser_state = WAIT_START_3; else parser_state = WAIT_START_1; break;
    case WAIT_START_3: if (byte_in == START_BYTE) parser_state = READ_PACKET_ID; else parser_state = WAIT_START_1; break;
    case READ_PACKET_ID: rx_packet_id = byte_in; parser_state = READ_LENGTH; break;
    case READ_LENGTH:
      rx_length = byte_in;
      if (rx_length > MAX_PAYLOAD_LEN) { resetParser(); return; }
      rx_payload_index = 0; parser_state = READ_SEQUENCE; break;
    case READ_SEQUENCE:
      rx_sequence = byte_in;
      if (rx_length == 0) parser_state = READ_CHECKSUM; else parser_state = READ_PAYLOAD; break;
    case READ_PAYLOAD:
      rx_payload[rx_payload_index++] = byte_in;
      if (rx_payload_index >= rx_length) parser_state = READ_CHECKSUM; break;
    case READ_CHECKSUM: rx_checksum = byte_in; parser_state = READ_END_1; break;
    case READ_END_1: if (byte_in == END_BYTE_1) parser_state = READ_END_2; else resetParser(); break;
    case READ_END_2:
      if (byte_in == END_BYTE_2) {
        if (calcChecksum(rx_packet_id, rx_length, rx_sequence, rx_payload) == rx_checksum) {
          handlePacket(rx_packet_id, rx_length, rx_sequence, rx_payload);
        }
      }
      resetParser(); break;
    default: resetParser(); break;
  }
}

void readSerial() {
  while (Serial.available() > 0) {
    parseByte((uint8_t)Serial.read());
  }
}

// ---------------------------------------------
// [8] Main Setup & Loop
// ---------------------------------------------
void setup() {
  // 출력 핀 설정
  pinMode(PIN_RGB_R, OUTPUT);
  pinMode(PIN_RGB_G, OUTPUT);
  pinMode(PIN_RGB_B, OUTPUT);
  applyRgb(0, 0, 0);

  // 입력 센서 핀 설정
  pinMode(PIN_IR_TRACKING, INPUT);
  pinMode(PIN_LINEAR_HALL, INPUT);
  // 노크 센서는 모듈에 따라 풀업이 필요할 수 있습니다. 
  // 일반적인 모듈은 보드에 저항이 실장되어 있어 INPUT으로 충분합니다.
  pinMode(PIN_KNOCK, INPUT); 

  Serial.begin(SERIAL_BAUD);
  delay(500);
  
  // 센서 초기값 읽기 및 전송
  readOtherSensors();
  readKnockDebounced();
  sendSensorState();
}

void loop() {
  readSerial();            // 1. RPi 명령 파싱
  readKnockDebounced();    // 2. 진동(노크) 센서 디바운스 처리 
  readOtherSensors();      // 3. 나머지 센서 읽기

  unsigned long now = millis();

  // 4. 100ms 마다 7바이트 패킷 전송
  if ((now - last_publish_ms) >= PUBLISH_PERIOD_MS) {
    last_publish_ms = now;
    sendSensorState();
  }
}