// ============================================================
//  6조 라인트레이서 주행 코드 v3 (Arduino Pro Mini 5V 16MHz + 6조 N-N 모터 드라이버)
// ============================================================
//
// v2 와 주행 규칙은 같고, '특정 트랙·특정 숫자에 묶인 부분'을 줄인 판.
// v2 는 그대로 남아 있음 (linetracer_6jo 폴더).
//
// [v2 → v3 바꾼 점]
//   1. 센서 기준값 자동 적응: 처음엔 직접 잰 값으로 시작하고, 달리면서
//      확실한 흰색/검정을 볼 때마다 기준을 조금씩 그 자리 조명에 맞춘다.
//      (조명·반사가 바뀌어도 기준이 따라감. 대비가 너무 줄면 멈추고 처음 값 유지)
//   2. 센서 개수(N_SENS)에서 위치·범위를 계산: '3', '7' 같은 숫자를 코드에 박지 않음.
//      교차로 판단도 '6개'가 아니라 '센서의 80 % 이상'(7개면 6개, v2 와 같음).
//   3. 끊어진 선(점선·틈) 대응: 선이 가운데 근처에서 사라지면 바로 돌지 않고
//      잠깐 직진해서 먼저 찾아본다. 끝 쪽에서 사라지면(코너) v2 처럼 바로 회전.
//   4. 제어 주기 실제 시간으로 D 계산, D 거르기도 시간 상수(ms)로 지정.
//   → 선 하나·교차로·표시선·코너에서는 v2 와 같은 출력 (파이썬 대조 확인).
//
// [핀 연결]
//   D5 = 왼쪽 PWM, D6 = 오른쪽 PWM, D8 = 왼쪽 DIR, D9 = 오른쪽 DIR
//   A0~A6 = IR 센서 7개 (A0 = 맨 오른쪽, A3 = 가운데, A6 = 맨 왼쪽)
//
// [튜닝] 아래 '주행 설정값'만 바꾼다. 순서: BASE_SPEED → KP → KD
//
// [시리얼 명령] 115200
//   d : 센서 판정(#=검정 .=흰, 왼→오) + 선 위치 + 모드 + 좌우 PWM
//   S : 센서 원래 값 raw (A0 … A6)
//   c : 지금 쓰는 흰/검 기준(적응된 값)
// ============================================================

// ---------------- 핀 번호 ----------------
const int PIN_PWM_L = 5;
const int PIN_PWM_R = 6;
const int PIN_DIR_L = 8;
const int PIN_DIR_R = 9;

// ---------------- 모터 방향 (v2 현재 값 그대로) ----------------
const bool INVERT_L = false;
const bool INVERT_R = true;
const int  STEER_DIR = 1;     // 선 반대쪽으로 꺾으면 -1

// ---------------- 센서 ----------------
const int N_SENS = 7;                         // 센서 개수 (A0 부터 차례로)
const float CENTER = (N_SENS - 1) / 2.0;      // 가운데 칸 번호 = 3 → 선 위치 범위 ±3

// 시작 기준값: 센서 높이 맞추며 직접 잰 값 (12-20 17:24). 달리면서 자동으로 보정됨.
//                         A0   A1   A2   A3   A4   A5   A6
const int WHITE_RAW[N_SENS] = {245, 252, 250, 245, 251, 251, 252};
const int BLACK_RAW[N_SENS] = {133, 178, 158, 125, 171, 169, 194};

const float WHITE_SIDE = 0.7;   // 검정 + 차이×70 % 보다 밝으면 흰색
const float BLACK_SIDE = 0.3;   // 검정 + 차이×30 % 보다 어두우면 검정
const float ADAPT_TAU_MS = 500; // 기준 적응 속도: 0.5초 정도에 걸쳐 새 값 쪽으로 이동
const int   MIN_CONTRAST = 30;  // 흰-검 차이가 이보다 작아지면 적응 멈춤 (기준 망가짐 방지)

// ---------------- 주행 설정값 (튜닝용) ----------------
const float BASE_SPEED    = 180;   // 선이 가운데일 때 직진 PWM
const float SLOW_K        = 0.7;   // 선이 끝일 때 감속 비율 (끝 = 70 % 감속)
const float KP            = 70;    // 선 위치 1칸당 좌우 PWM 차이
const float KD            = 0.18;  // 선 위치 변화 속도에 대한 세기
const float D_TAU_MS      = 12;    // D 값 잡음 거르기 시간 상수 (v2 의 0.7/0.3 과 같음)
const int   CROSS_PWM     = 140;   // 교차로 직진 PWM
const float CROSS_FRAC    = 0.8;   // 센서의 이 비율 이상이 검정이면 교차로 (7개 → 6개)
const int   CROSS_HOLD_MS = 80;    // 교차로 벗어난 뒤 직진 유지
const float CROSS_WIN     = 0.5;   // 교차로 직후, 선이 가운데 ±(이 비율 × CENTER) 안이면 직진 유지
const int   SEARCH_PWM    = 150;   // 선 놓침 제자리 회전 PWM
const int   LOST_SLOW_PWM = 100;   // 방향 모를 때 천천히 직진
const float GAP_WIN       = 1.0 / 3; // 선이 가운데 ±(이 비율 × CENTER) 에서 사라지면 '틈'으로 봄
const int   GAP_MS        = 120;   // 틈일 때 먼저 직진해 볼 시간
const int   START_DELAY_MS = 0;    // 12-20: 출발 대기 없앰 (켜자마자 출발). 다시 넣으려면 1000
const unsigned long LOOP_US = 5000; // 제어 주기 5 ms

// ---------------- 계산용 변수 ----------------
float whiteEst[N_SENS], blackEst[N_SENS];   // 지금 쓰는 흰/검 기준 (적응됨)
int rawv[N_SENS];
float IR[N_SENS];        // 0(흰) ~ 1(검)
bool BLK[N_SENS];
int crossCount;          // 교차로로 볼 검정 개수 (setup 에서 계산)

float lastPos = 0, prevPos = 0, dFilt = 0;
int lastSide = 0;                 // +1 오른쪽, -1 왼쪽, 0 모름
unsigned long crossUntil = 0;
unsigned long lostSince = 0;      // 선을 놓친 시각
bool wasSeen = false;
float posAtLoss = 0;              // 놓치기 직전 선 위치
unsigned long lastLoop = 0;

int PWM_L = 0, PWM_R = 0;
char mode = 'S';   // L 따라감, X 교차로, F 놓침-회전, B 틈-직진, G 방향 모름, S 정지

// ---------------- 모터 ----------------
void setMotor(int pwmPin, int dirPin, int speed, bool invert) {
  if (invert) speed = -speed;
  speed = constrain(speed, -255, 255);
  digitalWrite(dirPin, speed < 0 ? HIGH : LOW);
  analogWrite(pwmPin, abs(speed));            // XOR 드라이버: 어느 방향이든 듀티 = 속도
}
void drive(int l, int r) {
  PWM_L = constrain(l, -255, 255);
  PWM_R = constrain(r, -255, 255);
  setMotor(PIN_PWM_L, PIN_DIR_L, PWM_L, INVERT_L);
  setMotor(PIN_PWM_R, PIN_DIR_R, PWM_R, INVERT_R);
}

// 칸 번호 i(0 = A0 오른쪽) → 선 위치 (+CENTER 오른쪽 … -CENTER 왼쪽)
inline float posOf(int i) { return CENTER - i; }

// ---------------- 센서 읽기 ----------------
int readSensors() {
  int count = 0;
  for (int i = 0; i < N_SENS; i++) {
    rawv[i] = analogRead(A0 + i);
    float diff = whiteEst[i] - blackEst[i];
    float tW = blackEst[i] + diff * WHITE_SIDE;
    float tB = blackEst[i] + diff * BLACK_SIDE;
    IR[i] = constrain((tW - rawv[i]) / (tW - tB), 0.0, 1.0);
    BLK[i] = IR[i] >= 0.5;
    if (BLK[i]) count++;
  }
  return count;
}

// 확실한 흰색/검정을 본 센서만 기준을 조금씩 옮긴다 (선 따라가는 중에만 호출)
void adaptThresholds(float dtMs) {
  float a = dtMs / (ADAPT_TAU_MS + dtMs);
  for (int i = 0; i < N_SENS; i++) {
    if (IR[i] <= 0.0) {                       // 확실한 흰색
      float w = whiteEst[i] + a * (rawv[i] - whiteEst[i]);
      if (w - blackEst[i] >= MIN_CONTRAST) whiteEst[i] = w;
    } else if (IR[i] >= 1.0) {                // 확실한 검정
      float b = blackEst[i] + a * (rawv[i] - blackEst[i]);
      if (whiteEst[i] - b >= MIN_CONTRAST) blackEst[i] = b;
    }
  }
}

// ---------------- 선 위치 찾기 (v2 와 같음) ----------------
// 붙은 검정끼리 덩어리 → 직전 위치에 가장 가까운 덩어리의 중심 (양옆 반쯤 걸친 센서 포함)
bool findLine(float &pos) {
  bool found = false;
  float bestDist = 1e6;
  int i = 0;
  while (i < N_SENS) {
    if (!BLK[i]) { i++; continue; }
    int start = i;
    float ws = 0, s = 0;
    while (i < N_SENS && BLK[i]) { ws += posOf(i) * IR[i]; s += IR[i]; i++; }
    int endIdx = i - 1;
    if (start > 0)           { ws += posOf(start - 1) * IR[start - 1]; s += IR[start - 1]; }
    if (endIdx < N_SENS - 1) { ws += posOf(endIdx + 1) * IR[endIdx + 1]; s += IR[endIdx + 1]; }
    float p = ws / s;
    float d = fabs(p - lastPos);
    if (d < bestDist) { bestDist = d; pos = p; found = true; }
  }
  if (!found) {   // 두 센서 사이에 걸쳐 둘 다 반쯤일 때
    float ws = 0, s = 0;
    for (int k = 0; k < N_SENS; k++) { ws += posOf(k) * IR[k]; s += IR[k]; }
    if (s >= 0.3) { pos = ws / s; found = true; }
  }
  return found;
}

void setup() {
  pinMode(PIN_PWM_L, OUTPUT); pinMode(PIN_PWM_R, OUTPUT);
  pinMode(PIN_DIR_L, OUTPUT); pinMode(PIN_DIR_R, OUTPUT);
  drive(0, 0);
  for (int i = 0; i < N_SENS; i++) { whiteEst[i] = WHITE_RAW[i]; blackEst[i] = BLACK_RAW[i]; }
  crossCount = (int)ceil(CROSS_FRAC * N_SENS - 0.001);   // 7개 × 0.8 = 5.6 → 6개
  Serial.begin(115200);
  for (int i = 0; i < 5; i++) analogRead(A0);
  delay(START_DELAY_MS);
  lastLoop = micros();
}

void loop() {
  // ---- 0. 5 ms 마다, 실제 지난 시간으로 계산 ----
  unsigned long nowUs = micros();
  if (nowUs - lastLoop < LOOP_US) return;
  float dtMs = (nowUs - lastLoop) / 1000.0;
  lastLoop = nowUs;
  unsigned long nowMs = millis();

  // ---- 1. 센서 ----
  int blackCount = readSensors();
  float pos = 0;
  bool seen = findLine(pos);

  // ---- 2. 상황별 주행 ----
  if (blackCount >= crossCount) {
    // (가) 교차로·출발선 → 직진, 잠깐 유지
    mode = 'X';
    drive(CROSS_PWM, CROSS_PWM);
    crossUntil = nowMs + CROSS_HOLD_MS;
    lastPos = 0; prevPos = 0; dFilt = 0;
  } else if (nowMs < crossUntil && seen && fabs(pos) <= CROSS_WIN * CENTER) {
    // (나) 교차로 직후, 선이 가운데 근처면 직진 유지
    mode = 'X';
    drive(CROSS_PWM, CROSS_PWM);
    lastPos = pos; prevPos = pos;
  } else if (seen) {
    // (다) 선 따라가기: PD
    mode = 'L';
    float deriv = (pos - prevPos) / (dtMs / 1000.0);
    float a = dtMs / (D_TAU_MS + dtMs);
    dFilt += a * (deriv - dFilt);
    prevPos = pos; lastPos = pos;
    if (pos >= 0.1 * CENTER) lastSide = 1;
    else if (pos <= -0.1 * CENTER) lastSide = -1;
    adaptThresholds(dtMs);

    float base = BASE_SPEED * (1.0 - SLOW_K * fabs(pos) / CENTER);
    float turn = STEER_DIR * (KP * pos + KD * dFilt);
    drive((int)(base + turn), (int)(base - turn));
  } else {
    // (라) 선 놓침
    if (wasSeen) { lostSince = nowMs; posAtLoss = lastPos; }   // 방금 놓침
    bool gap = fabs(posAtLoss) <= GAP_WIN * CENTER && nowMs - lostSince < (unsigned long)GAP_MS;
    if (gap) {
      mode = 'B';                       // 가운데서 사라짐 = 끊어진 선일 수 있음 → 잠깐 직진
      drive(CROSS_PWM, CROSS_PWM);
    } else if (lastSide != 0) {
      mode = 'F';                       // 끝에서 사라짐(코너) 또는 틈 시간이 지남 → 그쪽으로 회전
      drive(STEER_DIR * lastSide * SEARCH_PWM, -STEER_DIR * lastSide * SEARCH_PWM);
      lastPos = lastSide * CENTER;
    } else {
      mode = 'G';
      drive(LOST_SLOW_PWM, LOST_SLOW_PWM);
    }
    prevPos = lastPos;
    dFilt = 0;
  }
  wasSeen = seen;

  handleSerial(seen, pos);
}

void handleSerial(bool seen, float pos) {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 'd') {
    for (int i = N_SENS - 1; i >= 0; i--) Serial.print(BLK[i] ? '#' : '.');
    Serial.print(" pos=");  Serial.print(seen ? pos : 99.0);
    Serial.print(" mode="); Serial.print(mode);
    Serial.print(" L=");    Serial.print(PWM_L);
    Serial.print(" R=");    Serial.println(PWM_R);
  } else if (c == 'S') {
    for (int i = 0; i < N_SENS; i++) { Serial.print(analogRead(A0 + i)); Serial.print(i < N_SENS - 1 ? ", " : "\n"); }
  } else if (c == 'c') {
    for (int i = 0; i < N_SENS; i++) {
      Serial.print((int)whiteEst[i]); Serial.print('/'); Serial.print((int)blackEst[i]);
      Serial.print(i < N_SENS - 1 ? "  " : "\n");
    }
  }
}
