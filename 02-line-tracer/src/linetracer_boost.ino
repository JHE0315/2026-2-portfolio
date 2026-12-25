// ============================================================
//  6조 라인트레이서 주행 코드 v2 (Arduino Pro Mini 5V 16MHz + 6조 N-N 모터 드라이버)
// ============================================================
//  [linetracer_max (12-21) = 주인님 225/KD0.4 boost 판에서 속도·안정성 끝까지 (실차 안 함)]
//   값: 각 줄 끝 "225판:" 이 원래 값.
//   로직 추가 2개 (고속 안정용):
//    (1) 꺾기 우선: 바깥바퀴가 255 넘으면 넘친 만큼 안쪽바퀴를 더 줄여 꺾는 힘을 지킴
//        (예전엔 255 에서 잘려서 고속 코너일수록 덜 꺾였음). TURN_PRIORITY=false 면 끔.
//    (2) 가속 끊길 때 짧은 감속: 직선 가속이 코너 시작으로 끊기면 BRAKE_MS 동안 BRAKE_K 배로 달림
//        (바퀴는 수십 ms 관성으로 계속 빠름 → 코너 진입 튕김 방지). BRAKE_MS=0 이면 끔.
//   불안하면 이 순서로 하나씩 되돌림:
//    ① 코너 진입에서 튕김     → BRAKE_K 0.7→0.6 (더 세게) 또는 BOOST_MAX 30→20
//    ② 코너 안에서 밀림       → SLOW_K 0.7→0.75
//    ③ 직선이 떨림           → KD 0.55→0.4
//    ④ 급코너 제자리 회전 과함 → TURN_PRIORITY false
//    ⑤ 전부 불안             → BASE_SPEED 225→215
//
// [핀 연결]
//   D5 = 왼쪽 PWM   -> 드라이버 J3 PWM1 -> J1 MOTOR1 (왼쪽 모터)
//   D6 = 오른쪽 PWM -> 드라이버 J3 PWM2 -> J2 MOTOR2 (오른쪽 모터)
//   D8 = 왼쪽 DIR   -> 드라이버 J4 DIR1
//   D9 = 오른쪽 DIR -> 드라이버 J4 DIR2
//   A0~A6 = IR 센서 7개 (A0 = 맨 오른쪽, A3 = 가운데, A6 = 맨 왼쪽)
//
// [v1(현우 원본 기반)에서 바꾼 점: 기말 맵 2개 대비]
//   1. 선 놓침: v1 은 오차 누적값(I)으로만 돌아서, 직선 끝 급코너에서 I≈0 이면
//      그 자리에 멈췄다. → 마지막으로 선이 보였던 쪽을 기억해 그쪽으로 확실히 회전.
//   2. 코너 표시선(짧은 가로 표시): 바깥 센서가 밟으면 v1 은 크게 꺾었다.
//      → 검은 센서를 '덩어리'로 나누고, 직전 선 위치에 가장 가까운 덩어리만 따라간다.
//   3. 교차로·출발선(6개 이상 검정): 짧게 직진을 유지해서 비스듬히 지나도 안 꺾임.
//   4. 제어 주기를 5 ms 로 고정 → D(변화량) 값이 안정적.
//   5. I(누적) 제거: 코너 뒤 반대로 넘어가는 원인이라 뺌.
//   6. 켜고 1초 뒤 출발 (손 뗄 시간).
//
// [튜닝 순서] 트랙에서 아래 순서로 하나씩만 바꿔 본다.
//   직선에서 좌우로 흔들림  → KP 줄이기(60→45) 또는 KD 늘리기(0.15→0.25)
//   코너에서 바깥으로 튕김  → BASE_SPEED 줄이기(150→120) 또는 KP 늘리기
//   전체가 느림            → BASE_SPEED 늘리기(150→180)
//   교차로에서 꺾임         → CROSS_HOLD_MS 늘리기(80→150)
//   선 놓치고 찾는 회전이 느림 → SEARCH_PWM 늘리기(140→170)
//
// [시리얼 명령] 115200, 시리얼 모니터에서 한 글자 보내면 응답 (바퀴 띄우고 확인)
//   d : 센서 판정(#=검정 .=흰) + 선 위치 + 모드 + 좌우 PWM
//   S : 센서 7개 원래 값 raw (A0 … A6)
// ============================================================

// ---------------- 핀 번호 ----------------
const int PIN_PWM_L = 5;   // 왼쪽 모터 속도(PWM)
const int PIN_PWM_R = 6;   // 오른쪽 모터 속도(PWM)
const int PIN_DIR_L = 8;   // 왼쪽 모터 방향
const int PIN_DIR_R = 9;   // 오른쪽 모터 방향

// ---------------- 모터 방향 뒤집기 ----------------
// 전진 명령에 바퀴가 뒤로 돌면 그쪽을 true 로 (모터 커넥터를 뒤집어 꽂아도 같음)
const bool INVERT_L = false;    // 12-20 실차: 전진·후진이 반대로 돌아서 뒤집음
const bool INVERT_R = true;   // 12-20 주인님 실차 확인: L true / R false 일 때 정상 주행

// 꺾는 방향 뒤집기: 선이 있는 쪽이 아니라 반대쪽으로 꺾으면(→ 선 놓치고 제자리 뺑뺑이) -1 로.
//   원인: 좌우 모터 커넥터가 바뀌었거나, 센서 보드 A0 쪽이 실제로는 왼쪽인 경우.
const int STEER_DIR = 1;

// ---------------- IR 센서 기준값 (센서마다 따로) ----------------
// ir_sensor_check 로 잰 원래 값(raw, 0~1023)을 그대로 적는다.
//   raw 가 클수록 밝음(흰색), 작을수록 어두움(검은색).
//   장소(조명)가 바뀌면 그 자리에서 다시 재서 이 두 줄만 고친다.
// 칸 순서:            A0   A1   A2   A3   A4   A5   A6
//                  (오른쪽)           (가운데)          (왼쪽)
// 12-20 17:24 측정(카톡 캡처): 흰 바닥 / 전부 검은 면 위
const int WHITE_RAW[7] = {245, 252, 250, 245, 251, 251, 252};
const int BLACK_RAW[7] = {133, 178, 158, 125, 171, 169, 194};

// 흰·검 차이 중 어디부터 흰색/검정으로 볼지 (0 = 검정 값, 1 = 흰색 값)
//   흰 바닥을 선으로 읽으면 WHITE_SIDE 줄이기(0.6), 선을 놓치면 BLACK_SIDE 늘리기(0.4)
const float WHITE_SIDE = 0.7;   // 검정 + 차이×70% 보다 밝으면 흰색(0)
const float BLACK_SIDE = 0.3;   // 검정 + 차이×30% 보다 어두우면 검정(1)

// ---------------- 주행 설정값 (튜닝용) ----------------
const float BASE_SPEED    = 225;   // 선이 가운데일 때 직진 PWM (0~255). 225판: 225
const float SLOW_K        = 0.7;   // 선이 끝으로 갈수록 감속 비율 (끝=3칸이면 70% 감속). 225판: 0.7
const float KP            = 80;    // 선 위치 1칸당 좌우 PWM 차이. 225판: 78
const float KD            = 0.55;  // 선 위치가 빨리 변할 때 미리 잡아주는 세기 (출렁임 방지). 225판: 0.4
const int   CROSS_PWM     = 175;   // 교차로·출발선 지날 때 직진 PWM. 225판: 155
const int   CROSS_HOLD_MS = 80;    // 교차로를 벗어난 뒤에도 직진 유지 시간 [ms]
const int   SEARCH_PWM    = 170;   // 선 놓쳤을 때 제자리 회전 PWM (빨리 다시 찾기). 225판: 160
const bool  TURN_PRIORITY = true;  // 꺾기 우선 (위 설명 (1))
const int   BRAKE_MS      = 40;    // 가속 끊길 때 감속 시간 [ms] (위 설명 (2)). 0 이면 끔
const float BRAKE_K       = 0.7;   // 그동안 속도 배율 (0.7 = 30% 감속)
const float BRAKE_MIN_BOOST = 10;  // 가속이 이 값 이상 붙어 있었을 때만 감속 (살짝 붙은 건 무시)
const int   LOST_SLOW_PWM = 100;   // 선 놓쳤는데 어느 쪽인지 모를 때 천천히 직진
// ---- 직선 가속 (12-20 추가) : 선이 가운데에 계속 있을 때만 조금씩 더 빨라짐 ----
// 선이 조금이라도 벗어나거나(코너 시작) 교차로·선 놓침이 오면 즉시 0 으로 → 코너는 205판과 똑같이 달림
const float BOOST_MAX     = 30;    // 직선에서 최대 추가 PWM (225+30 = 255, 끝까지). 0 이면 기능 끔. 225판: 20
const float BOOST_RISE    = 250;   // 1초에 올라가는 양 [PWM/s] → 대기 0.12초 + 0.12초 뒤 최대. 225판: 100
const float BOOST_POS     = 0.5;   // 선 위치가 이 칸 이내일 때만 가속 (가운데 센서 + 바로 옆 걸침)
const float BOOST_DPOS    = 2.5;   // 선이 1초에 이 칸 넘게 움직이면(코너 들어가는 중) 가속 취소. 225판: 3.0
const int   BOOST_HOLD_MS = 120;   // 선이 가운데에 이만큼 [ms] 머문 뒤에야 가속 시작. 225판: 150
const float BOOST_KD_GAIN = 1.0;   // 빨라진 비율만큼 KD 도 키움 (1.0 = 속도 10% 빠르면 KD 10% 큼). 0 이면 KD 고정
const int   START_DELAY_MS = 0;    // 12-20: 출발 대기 없앰 (켜자마자 출발). 다시 넣으려면 1000
const unsigned long LOOP_US = 5000; // 제어 주기 5 ms
// ---------------- 계산용 변수 ----------------
int thrWhite[7];        // setup() 에서 계산: 이 raw 보다 밝으면 흰색
int thrBlack[7];        // setup() 에서 계산: 이 raw 보다 어두우면 검정
float IR[7];            // 센서별 0(흰) ~ 1(검)
bool BLK[7];            // 센서별 검정 판정 (IR ≥ 0.5)

// 선 위치: 오른쪽 +3 (A0) … 가운데 0 (A3) … 왼쪽 -3 (A6)
float lastPos = 0;      // 직전에 따라간 선 위치
float prevPos = 0;      // D 계산용 직전 위치
float dFilt = 0;        // D 값 (잡음 줄이려고 부드럽게 거른 값)
float boost = 0;        // 지금 직선 가속량 [PWM]
float centerMs = 0;     // 선이 가운데에 연속으로 머문 시간 [ms]
int lastSide = 0;       // 마지막으로 선이 치우쳤던 쪽: +1 오른쪽, -1 왼쪽, 0 모름
unsigned long crossUntil = 0;   // 이 시각(ms)까지 교차로 직진 유지
unsigned long brakeUntil = 0;   // 이 시각(ms)까지 가속 끊김 감속
unsigned long lastLoop = 0;     // 직전 제어 시각 [µs]

int PWM_L = 0, PWM_R = 0;       // 마지막 출력 (디버그용)
char mode = 'S';                // 지금 모드: L 선 따라감, X 교차로, F 놓침-회전, G 놓침-직진, S 정지

// ---------------- 모터 출력 함수 ----------------
// speed: -255 ~ +255 (양수 = 전진, 음수 = 후진, 0 = 브레이크)
void setMotor(int pwmPin, int dirPin, int speed, bool invert) {
  if (invert) speed = -speed;                     // 방향 뒤집기 스위치
  speed = constrain(speed, -255, 255);            // 범위 넘지 않게 자름
  digitalWrite(dirPin, speed < 0 ? HIGH : LOW);   // 음수면 후진 방향
  analogWrite(pwmPin, abs(speed));                // 우리 드라이버: 후진도 듀티 = 속도
}

void drive(int l, int r) {          // 좌우 모터 한 번에 출력 + 기록
  PWM_L = constrain(l, -255, 255);
  PWM_R = constrain(r, -255, 255);
  setMotor(PIN_PWM_L, PIN_DIR_L, PWM_L, INVERT_L);
  setMotor(PIN_PWM_R, PIN_DIR_R, PWM_R, INVERT_R);
}

// ---------------- 센서 읽기 ----------------
// 7개를 읽어 IR[](0~1)·BLK[](검정 여부)를 채우고, 검정 개수를 돌려준다.
int readSensors() {
  int count = 0;
  for (int i = 0; i < 7; i++) {
    int raw = analogRead(A0 + i);                   // i=0 → A0(오른쪽) … i=6 → A6(왼쪽)
    IR[i] = (float)(thrWhite[i] - raw) / (thrWhite[i] - thrBlack[i]);
    IR[i] = constrain(IR[i], 0.0, 1.0);             // 흰 기준 이상 0, 검 기준 이하 1
    BLK[i] = IR[i] >= 0.5;
    if (BLK[i]) count++;
  }
  return count;
}

// ---------------- 선 위치 찾기 ----------------
// 붙어 있는 검정 센서끼리 '덩어리'로 묶고, 직전 위치(lastPos)에 가장 가까운
// 덩어리 하나만 골라 그 중심을 pos 로 돌려준다. (떨어진 표시선은 무시됨)
// 덩어리 양옆의 반쯤 걸친 센서도 비율만큼 넣어서 칸 사이 위치까지 잡는다.
// 선이 하나도 없으면 false.
bool findLine(float &pos) {
  bool found = false;
  float bestDist = 100;
  int i = 0;
  while (i < 7) {
    if (!BLK[i]) { i++; continue; }
    int start = i;
    float ws = 0, s = 0;
    while (i < 7 && BLK[i]) {                       // 덩어리 끝까지
      ws += (3 - i) * IR[i];
      s  += IR[i];
      i++;
    }
    int endIdx = i - 1;
    if (start > 0)  { ws += (3 - (start - 1)) * IR[start - 1]; s += IR[start - 1]; }  // 왼쪽 이웃 반쯤
    if (endIdx < 6) { ws += (3 - (endIdx + 1)) * IR[endIdx + 1]; s += IR[endIdx + 1]; } // 오른쪽 이웃 반쯤
    float p = ws / s;
    float d = fabs(p - lastPos);
    if (d < bestDist) { bestDist = d; pos = p; found = true; }
  }
  // 검정 판정(0.5 이상)은 없지만 두 센서 사이에 선이 걸쳐 둘 다 반쯤일 때:
  // 반쯤 값들의 가중 평균으로 위치를 잡는다 (선 놓침으로 착각하지 않게)
  if (!found) {
    float ws = 0, s = 0;
    for (int k = 0; k < 7; k++) { ws += (3 - k) * IR[k]; s += IR[k]; }
    if (s >= 0.3) { pos = ws / s; found = true; }
  }
  return found;
}

void setup() {
  // 모터 핀을 출력으로, 시작은 브레이크
  pinMode(PIN_PWM_L, OUTPUT);
  pinMode(PIN_PWM_R, OUTPUT);
  pinMode(PIN_DIR_L, OUTPUT);
  pinMode(PIN_DIR_R, OUTPUT);
  drive(0, 0);

  // 센서마다 흰색·검정 판정 기준(raw)을 계산
  for (int i = 0; i < 7; i++) {
    int diff = WHITE_RAW[i] - BLACK_RAW[i];
    thrWhite[i] = BLACK_RAW[i] + (int)(diff * WHITE_SIDE);
    thrBlack[i] = BLACK_RAW[i] + (int)(diff * BLACK_SIDE);
  }

  Serial.begin(115200);
  for (int i = 0; i < 5; i++) analogRead(A0);   // 첫 ADC 값은 부정확해서 버림
  delay(START_DELAY_MS);                        // 손 뗄 시간
  lastLoop = micros();
}

void loop() {
  // ---- 0. 5 ms 마다 한 번만 제어 ----
  unsigned long nowUs = micros();
  if (nowUs - lastLoop < LOOP_US) return;
  lastLoop = nowUs;
  unsigned long nowMs = millis();
  const float DT = LOOP_US / 1000000.0;
  // ---- 1. 센서 읽기 ----
  int blackCount = readSensors();
  float pos = 0;
  bool seen = findLine(pos);

  // ---- 2. 상황별 주행 ----
  if (blackCount >= 6) {
    // (가) 교차로·출발선: 거의 전부 검정 → 똑바로 직진, 잠깐 유지
    mode = 'X';
    drive(CROSS_PWM, CROSS_PWM);
    crossUntil = nowMs + CROSS_HOLD_MS;
    lastPos = 0; prevPos = 0; dFilt = 0; boost = 0; centerMs = 0;
  } else if (nowMs < crossUntil && seen && fabs(pos) <= 1.5) {
    // (나) 교차로 막 지난 직후: 선이 가운데 근처면 계속 직진 (비스듬한 가로선에 안 꺾이게)
    mode = 'X';
    drive(CROSS_PWM, CROSS_PWM);
    lastPos = pos; prevPos = pos; boost = 0; centerMs = 0;
  } else if (seen) {
    // (다) 선 따라가기 (PD 제어)
    mode = 'L';
    float deriv = (pos - prevPos) / DT;            // 위치 변화 속도 [칸/s]
    dFilt = 0.7 * dFilt + 0.3 * deriv;             // 잡음 거르기
    prevPos = pos;
    lastPos = pos;
    if (pos >= 0.3) lastSide = 1;                  // 선이 오른쪽에 있었음
    else if (pos <= -0.3) lastSide = -1;           // 선이 왼쪽에 있었음

    // 직선 가속: 가운데 + 흔들림 없음이면 천천히 올리고, 아니면 바로 0
    if (fabs(pos) <= BOOST_POS && fabs(dFilt) <= BOOST_DPOS) {
      centerMs += DT * 1000.0;                                        // 가운데 머문 시간 누적
      if (centerMs >= BOOST_HOLD_MS) boost = min(BOOST_MAX, boost + BOOST_RISE * DT);
    } else {
      if (boost >= BRAKE_MIN_BOOST) brakeUntil = nowMs + BRAKE_MS;   // 빠르게 달리다 끊김 → 잠깐 감속
      centerMs = 0; boost = 0;                                       // 벗어나면 즉시 원래 속도
    }
    float kdNow = KD * (1.0 + BOOST_KD_GAIN * boost / BASE_SPEED);   // 빨라진 만큼 흔들림 브레이크도 세게
    float base = (BASE_SPEED + boost) * (1.0 - SLOW_K * fabs(pos) / 3.0);   // 끝으로 갈수록 감속
    if (nowMs < brakeUntil) base *= BRAKE_K;                         // 코너 진입 직후 관성 잡기
    float turn = STEER_DIR * (KP * pos + kdNow * dFilt);         // + 면 오른쪽으로 꺾음
    float l = base + turn, r = base - turn;                      // 왼쪽 빠르게 = 오른쪽으로 회전
    if (TURN_PRIORITY) {                                         // 255 넘친 만큼 반대쪽을 더 줄여 좌우 차이 유지
      if (l > 255) { r -= (l - 255); l = 255; }
      if (r > 255) { l -= (r - 255); r = 255; }
    }
    drive((int)l, (int)r);
  } else {
    // (라) 선 놓침: 마지막으로 선이 있던 쪽으로 제자리 회전
    if (lastSide != 0) {
      mode = 'F';
      drive(STEER_DIR * lastSide * SEARCH_PWM, -STEER_DIR * lastSide * SEARCH_PWM);
      lastPos = lastSide * 3.0;                    // 다시 찾을 때 그쪽 끝 덩어리를 우선
    } else {
      mode = 'G';                                  // 어느 쪽인지 모름(출발 직후 등): 천천히 직진
      drive(LOST_SLOW_PWM, LOST_SLOW_PWM);
    }
    prevPos = lastPos;
    dFilt = 0; boost = 0; centerMs = 0;
  }

  // ---- 3. 시리얼 명령 ----
  handleSerial(seen, pos);
}

// 시리얼 모니터에서 받은 한 글자 처리 (노트북 연결했을 때 확인용)
//   d : 센서 판정 + 선 위치 + 모드 + 좌우 PWM
//   S : 센서 7개 원래 값 raw
void handleSerial(bool seen, float pos) {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'd') {
      for (int i = 6; i >= 0; i--) Serial.print(BLK[i] ? '#' : '.');   // 왼쪽 A6 → 오른쪽 A0
      Serial.print(" pos=");  Serial.print(seen ? pos : 99.0);
      Serial.print(" mode="); Serial.print(mode);
      Serial.print(" L=");    Serial.print(PWM_L);
      Serial.print(" R=");    Serial.println(PWM_R);
    } else if (c == 'S') {
      for (int i = 0; i < 7; i++) {
        Serial.print(analogRead(A0 + i));
        Serial.print(i < 6 ? ", " : "\n");
      }
    }
  }
}
