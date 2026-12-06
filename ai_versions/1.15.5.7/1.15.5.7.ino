/*
============================================================
       UNIVERSAL HYBRID QTR LINE FOLLOWER (V1.16.4 - MEGA 2560)
       Base Line-Following Logic: V1.14.5.2 (Preserved Intact)
       Embedded Non-Interfering Features from V1.15.4:
- 24-Parameter Wireless $CFG Protocol (obsDist & autoSwp)
- Hardware-Interrupt Ultrasonic Obstacle Avoidance (D19 / INT2)
- 2x2 Binary Code Block Decoder (ABCD) + $CODE Telemetry
       V1.16.3 Reliability Fixes:
- Core half-sensor (S1..S3 / S4..S6) & previous-tick alignment gate for DECODE
- Single-IR abort in codeCandActive & DECODE Phase 0 (prevents 90-deg turn false DECODE)
- Centered exit-line guard stops Row-2 bleed (fixes 1000->1100 & 0011 exit corruption)
- Supports 0000 (4 white spaces) in LP_GAP_PROBE when exit line follows the gap
- Encoder-backed JPROBE advance + IR latching (fixes left 90-deg turns under POLICY_RIGHT)
       V1.16.4 Fixes / Features (Tests 1,4,5 combined report):
- MIN_CAL_SPAN 200 (narrow QTR span now forces recalibration)
- bothSidesWide gated by entryAligned (50 ms straight/centered); IR abort in DECODE phases 0 AND 1
- JUNC_COOLDOWN_MS 280; QTR-only branchCandidate requires |pos-3500| < 1400
- TICKS_UTURN_MAX 360, pivot capture speed 140, UTURN never resumes FOLLOW blind (-> LOST search)
- Obstacle check also active in LOST / LP_GAP_PROBE
- LOST_CAPTURE_PWM 132, relaxed PIVOT phase-3 exit, longer LP_BRAKE, tighter LP_CAPTURE exit
- startLost() now evaluates the pre-transition PID correction (was always 0)
- Mission state machine: first-code X*2 s pacing loop (0000) + Node C angle scan (Y*15 deg)
       Supports: Black-on-White & White-on-Black
============================================================
BOARD:   Arduino Mega 2560 (ATmega2560)
SENSOR:  Pololu QTR-8A (Analog array on A0-A7, Emitter D11)
DRIVER:  TB6612FNG (Dual H-Bridge)

CONFIG INPUT PROTOCOL (Serial3):
- Waits before calibration for a single-line $CFG packet (24 params; 23 & 24 optional):
  $CFG,Kp,Ki,Kd,speedScale,spdStr,spdGnt,spdMed,spdShp,spdMin,spdPrb,spdAln,spdPiv,spdSch,trkMod,jncPol,stpFin,autSt,utrnDir,motLInv,motRInv,encLInv,encRInv,obsDist,autoSwp\n

TELEMETRY SPECIFICATION (Serial3):
- $POS at 10 Hz (every 100 ms): $POS,<pos>,<visible>
- $DAT at 5 Hz  (every 200 ms): $DAT,<encL>,<encR>,<irL>,<irR>,<usDist>,<dirL>,<pwmL>,<dirR>,<pwmR>,<err>,<pTerm_x10k>,<iTerm_x10k>,<dTerm_x10k>,<corr>,<state>
    (NOTE: pTerm, iTerm, and dTerm are multiplied by 10,000 and rounded to integers; usDist is 2..400 cm, 400 when clear)
- $CODE Event Packet: $CODE,<ABCD> (e.g. $CODE,1011)
- Action block state transitions:
    [ACTION] State: <oldState> -> <newState>
- Video Sync optical marker:
    [SYNC] LED_ON,<ms>

PIN ASSIGNMENT:
- QTR Array: A0 (Far Left) -> A7 (Far Right), Emitter D11
- Left Mot:  PWM=D4 (Timer0), IN1=D33, IN2=D31 (IN1 LOW + IN2 HIGH = FWD)
- Right Mot: PWM=D5 (Timer3), IN1=D35, IN2=D37 (IN1 LOW + IN2 HIGH = FWD)
- TB6612:    STBY=D7 (HIGH = Enabled)
- Encoders:  L: A=D3 (INT5), B=D22 | R: A=D2 (INT4), B=D24
- Outboard Digital IR: Left=D30, Right=D32 (Mounted outside 6cm QTR array)
- Ultrasonic: TRIG=D40, ECHO=D19 (INT2 Hardware Interrupt, 100% Non-Blocking, 0us wait)
- Onboard LED: LED_BUILTIN (Pin 13)
- Wi-Fi UART: Serial3 TX=D14, RX=D15
============================================================
*/

#include <Arduino.h>
#include <QTRSensors.h>

/* ============================================================
GLOBAL CONFIGURABLE VARIABLES (LOADABLE VIA SERIAL3)
============================================================ */

#define TRACK_BLACK_ON_WHITE  0
#define TRACK_WHITE_ON_BLACK  1
#define TRACK_AUTO_DETECT     2

#define POLICY_LEFT      0
#define POLICY_RIGHT     1
#define POLICY_STRAIGHT  2

// 1. General Operational Config
uint8_t trackMode       = TRACK_BLACK_ON_WHITE;
uint8_t autoStart       = 1;
uint8_t autoCalSweep    = 0; // Loadable via $CFG (parameter 24)
uint8_t sensorReversed  = 1;
uint8_t leftInvert      = 0;
uint8_t rightInvert     = 0;
uint8_t stopAtFinish    = 0;
uint8_t junctionPolicy  = POLICY_RIGHT;
int8_t  uturnDir        = -1;
uint8_t encLeftInvert   = 0;
uint8_t encRightInvert  = 0;

// Obstacle Avoidance Config (0 disables obstacle U-turn)
int16_t usObstacleDistCm = 15; // Loadable via $CFG (parameter 23)

#define DEBUG_SERIAL 1

// Background IR polarity (1 = HIGH on black)
#define IR_LEFT_BLACK_IS_HIGH   1
#define IR_RIGHT_BLACK_IS_HIGH  1
#define IR_PIN_MODE INPUT
const uint8_t BG_CONFIRM_COUNT = 8;

// 2. PID Tuning Variables (Exact 1.14.5.2 Defaults)
float Kp = 0.068f;
float Ki = 0.0008f;
float Kd = 0.0018f;

float progressiveGain     = 0.000030f;
float errorDeadband       = 25.0f;
float maxIntegral         = 2500.0f;
float integralActiveZone  = 1200.0f;
float dFilterAlpha        = 0.25f;
float maxCorrection       = 240.0f;

// 3. Global Speed Multiplier & Base Speeds (Exact 1.14.5.2 Defaults)
float speedScale = 1.0f;

int baseSpeedStraight      = 190;
int baseSpeedGentleCurve   = 140;
int baseSpeedMediumCurve   = 110;
int baseSpeedSharpCurve    = 85;
int baseSpeedMinBase       = 75;
int baseProbeSpeed         = 130;
int baseAlignSpeed         = 120;
int basePivotSpeed         = 160;
int basePivotCaptureSpeed  = 140;   // V1.16.4: 120 -> 140 (was near stall at 108 PWM after scaling)
int baseSearchSpeed        = 155;
int baseUturnSpeed         = 160;

// Scaled speeds used during runtime
int speedStraight      = 190;
int speedGentleCurve   = 140;
int speedMediumCurve   = 110;
int speedSharpCurve    = 85;
int speedMinBase       = 75;
int probeSpeed         = 130;
int alignSpeed         = 120;
int pivotSpeed         = 160;
int pivotCaptureSpeed  = 140;
int searchSpeed        = 155;
int uturnSpeed         = 160;

const int MOTOR_MAX_FORWARD = 255;
const int MOTOR_MAX_REVERSE = -100;
const int MIN_EFFECTIVE_PWM = 85;   // Floor above straight-drive motor stall zone
const int LOST_CAPTURE_PWM  = 132;  // V1.16.4: 115 -> 132 (above static-friction breakaway for micro-turns)
const int LOST_COAST_PWM    = 90;   // Non-stalling LOST coast PWM

float currentBaseSpeed = 140.0f;
float accelRate        = 800.0f;
float decelRate        = 6000.0f;

/* ============================================================
PINS
============================================================ */

const uint8_t QTR_PINS[8] = { A0, A1, A2, A3, A4, A5, A6, A7 };
const uint8_t EMITTER_PIN = 11;

const uint8_t LEFT_PWM = 4;
const uint8_t LEFT_IN1 = 33;
const uint8_t LEFT_IN2 = 31;

const uint8_t RIGHT_PWM = 5;
const uint8_t RIGHT_IN1 = 35;
const uint8_t RIGHT_IN2 = 37;

const uint8_t STBY = 7;

const uint8_t ENC_L_A = 3; // INT5
const uint8_t ENC_L_B = 22;
const uint8_t ENC_R_A = 2; // INT4
const uint8_t ENC_R_B = 24;

const uint8_t IR_LEFT_PIN  = 30;
const uint8_t IR_RIGHT_PIN = 32;

const uint8_t US_TRIG = 40;
const uint8_t US_ECHO = 19; // Hardware Interrupt INT2 (0us CPU Blocking)

// Ultrasonic Hardware Interrupt State
volatile uint32_t usEchoStartMicros = 0;
volatile uint32_t usEchoDuration    = 0;
volatile bool     usEchoUpdated     = false;

/* ============================================================
OBJECTS & TELEMETRY VARIABLES
============================================================ */

QTRSensors qtr;
uint16_t sensorValues[8];

bool isWhiteLine = false;

const uint32_t LOOP_INTERVAL_US = 2000; // 500 Hz control loop
uint32_t lastLoopMicros = 0;
float dt = 0.0020f;

int16_t position = 3500;
int16_t lastPosition = 3500;
float filteredPosition = 3500.0f;
const float POSITION_ALPHA = 0.55f;
bool prevLineVisible = false;

// Encoder Kinematics for 2x2 Code Block (6x6 cm), Junction Probe & Obstacle U-Turn (~10 ticks/cm)
const long TICKS_UTURN_BLIND     = 165; // ~120 degrees coarse spin before line search
const long TICKS_UTURN_MAX       = 360; // V1.16.4: 260 -> 360 (hard cutoff for a full 180 deg U-turn)
const long TICKS_CODE_CONFIRM    = 18;  // ~1.8 cm sustained wide black before entering DECODE
const long TICKS_ROW1_START      = 8;   // ~0.8 cm (DECODE Row 1 C,D window start)
const long TICKS_ROW1_END        = 21;  // ~2.1 cm (DECODE Row 1 C,D window end)
const long TICKS_ROW_3CM         = 27;  // ~2.7 cm DECODE Row 1 / Row 2 boundary
const long TICKS_ROW2_START      = 33;  // ~3.3 cm (DECODE Row 2 A,B window start)
const long TICKS_ROW2_END        = 49;  // ~4.9 cm (DECODE Row 2 A,B window end)
const long TICKS_BLOCK_6CM       = 57;  // ~5.7 cm travel for full 2x2 grid from DECODE entry
// LP_GAP_PROBE starts after !lineVisible (~0.8-1.0 cm past incoming line end)
const long TICKS_GAP_ROW1_START  = 4;   // ~0.4 cm past !lineVisible
const long TICKS_GAP_ROW1_END    = 16;  // ~1.6 cm past !lineVisible
const long TICKS_GAP_ROW_3CM     = 21;  // ~2.1 cm gap-probe Row 1 / Row 2 boundary
const long TICKS_GAP_ROW2_START  = 26;  // ~2.6 cm past !lineVisible (Row 2 A,B start)
const long TICKS_GAP_ROW2_END    = 44;  // ~4.4 cm past !lineVisible (Row 2 A,B end)
const long TICKS_GAP_BLOCK_END   = 52;  // ~5.2 cm past !lineVisible (~6.0 cm total block)
const long TICKS_JUNC_PROBE_DIST = 28;  // ~2.8 cm advance to clear 2 cm perpendicular bar

// Encoder angular scale for in-place spins (per-wheel ticks per degree of body rotation).
// TUNE ME: spin the robot exactly 180 deg and divide the per-wheel tick count by 180
// (alternative calibrated value, e.g. 1.8f).
const float TICKS_PER_DEGREE = (float)TICKS_UTURN_MAX / 180.0f;

bool dataStreamActive = false;

uint32_t lastPosSendMs      = 0; // 10 Hz
uint32_t lastAllDataSendMs  = 0; // 5 Hz
uint32_t lastSerial3BurstMs = 0; // Prevents Serial3 TX overrun with [ACTION]/$CODE

int16_t ultrasonicDistanceCm = 400;
uint8_t obstacleConfirmCount = 0;

// Exact Hardware-Applied Motor States
const char* actualDirLeft  = "STP";
const char* actualDirRight = "STP";
int16_t actualPwmLeft  = 0;
int16_t actualPwmRight = 0;

// PID Telemetry Variables
float integral = 0.0f;
float lastError = 0.0f;
float lastRawError = 0.0f;
float derivativeFiltered = 0.0f;
float pidPTerm = 0.0f;
float pidITerm = 0.0f;
float pidDTerm = 0.0f;
int16_t pidErrorOut = 0;
int16_t pidOutputOut = 0;

// Binary Code Decoding Variables (2x2 Block -> ABCD)
char lastDecodedCode[5] = "0000";
uint8_t decodePhase = 0;
long decodeTickOffset = 0;
long decodeStartTicks = 0;
long decodeSyncDiff   = 0;
long decodeStartL     = 0;
long decodeStartR     = 0;
uint16_t cVote = 0, dVote = 0, aVote = 0, bVote = 0;
uint16_t sampleCountRow1 = 0, sampleCountRow2 = 0;
uint16_t candCVote = 0, candDVote = 0, candSampleRow1 = 0;
int16_t prevFollowPos  = 3500;
int16_t prevFollowCorr = 0;
uint8_t centeredFollowCount = 0;
bool codeCandActive = false;
long codeCandStartTicks = 0;
long codeCandStartL     = 0;
long codeCandStartR     = 0;
long codeCandSyncDiff   = 0;
long lostStartL         = 0;
long lostStartR         = 0;
bool lostStartValid     = false;
bool probedCodeEmitted  = false;

/* ============================================================
THRESHOLDS & TIMINGS (Exact 1.14.5.2 Line-Following Constants)
============================================================ */

uint16_t ACTIVE_THR       = 420;
uint16_t STRONG_THR       = 680;
uint16_t MIN_LINE_SIGNAL  = 340;
const uint16_t MIN_LINE_CONTRAST = 250; // Rejects uniform floor noise
const uint16_t MIN_CAL_SPAN      = 200; // V1.16.4: 100 -> 200 (do NOT exceed 220 or setup may loop forever in dim/glary light)
const uint16_t WARN_CAL_SPAN     = 300; // Telemetry warning threshold for narrow span/glare

const uint16_t AUTO_DETECT_MIN_GAP         = 250;
const uint16_t AUTO_DETECT_MAX_PAIR_SPREAD = 350;

const uint8_t  JUNCTION_CONFIRM  = 5;
const uint8_t  FINISH_CONFIRM    = 25;
const uint8_t  CHECKER_CONFIRM   = 6;
const uint8_t  REACQUIRE_CONFIRM = 16;

// Straight/centered ticks (500 Hz) required before a wide block is treated as a code candidate (50 ms)
const uint8_t  CODE_ENTRY_CENTERED_TICKS = 25;

// Outboard IR Guard Constants (used ONLY to separate 6cm Code Block from wide Junction)
const uint8_t  IR_JUNC_CONFIRM   = 3;
const uint16_t IR_JUNC_LATCH_MS  = 150;

const uint16_t PROBE_MS              = 85;
const uint16_t ALIGN_MS              = 15;
const uint16_t PIVOT_TIMEOUT_MS      = 1400;
const uint16_t UTURN_TIMEOUT_MS      = 3500;
const uint16_t LOST_UTURN_TIMEOUT_MS = 1400;
const uint16_t LOST_TOTAL_TIMEOUT_MS = 4500;
const uint16_t JUNC_COOLDOWN_MS      = 280; // V1.16.4: 160 -> 280 (robot must finish straightening after a pivot)

const int16_t  REACQUIRE_WINDOW = 800;
const int16_t  CAPTURE_WINDOW   = 1000; // |pos-3500| window to accept a line as captured after LOST / PIVOT

// Node C angle scan constants
const float    ANGLE_MATCH_TOL_DEG        = 15.0f;
const float    ANGLE_SWEEP_EXTRA_DEG      = 20.0f;
const float    ANGLE_FALLBACK_TOL_DEG     = 4.0f;
const uint16_t ANGLE_SCAN_TIMEOUT_MS      = 2500; // sweep time budget
const uint16_t ANGLE_FALLBACK_TIMEOUT_MS  = 1200;
const uint16_t ANGLE_CAPTURE_TIMEOUT_MS   = 1000;
const uint16_t ANGLE_SCAN_HARD_TIMEOUT_MS = 5000;

/* ============================================================
SENSOR MASKS
============================================================ */

const uint8_t LEFT_MASK     = (1 << 0) | (1 << 1);
const uint8_t RIGHT_MASK    = (1 << 6) | (1 << 7);
const uint8_t CENTER_MASK   = (1 << 3) | (1 << 4);
const uint8_t STRAIGHT_MASK = (1 << 2) | (1 << 3) | (1 << 4) | (1 << 5);

/* ============================================================
STATE MACHINE
============================================================ */

enum State : uint8_t {
  ST_FOLLOW,
  ST_JUNC_PROBE,
  ST_JUNC_ALIGN,
  ST_PIVOT,
  ST_CHECKER,
  ST_FINISH_BOX,
  ST_LOST,
  ST_STOP,
  ST_IDLE,
  ST_UTURN,
  ST_DECODE_CODE,
  ST_ANGLE_SCAN
};

enum Turn : uint8_t {
  T_LEFT = 0,
  T_STRAIGHT = 1,
  T_RIGHT = 2,
  T_BACK = 3
};

enum LostPhase : uint8_t {
  LP_GAP_PROBE,
  LP_COAST,
  LP_SEARCH1,
  LP_SEARCH2,
  LP_UTURN,
  LP_BRAKE,
  LP_CAPTURE
};

enum CalStatus : uint8_t {
  CAL_NONE,
  CAL_RUNNING,
  CAL_OK,
  CAL_LOW
};

enum BgColor : uint8_t {
  BG_UNKNOWN,
  BG_WHITE,
  BG_BLACK
};

// Mission state machine
enum MissionStage : uint8_t {
  MS_WAIT_FIRST_CODE,   // waiting for 1st non-0000 code
  MS_PACE_TO_ZERO,      // timing / pacing until 0000 reached at >= X*2 s
  MS_WAIT_NODE_C,       // waiting for 1st non-0000 code after 0000
  MS_NODE_C_JUNCTION,   // next junction selects lane closest to Y*15 deg
  MS_NORMAL             // normal line following / junction policy
};

enum PacePhase : uint8_t {
  PACE_IDLE,
  PACE_UTURN_OUT,
  PACE_DRIVE_BACK,
  PACE_UTURN_RETURN
};

enum UturnKind : uint8_t {
  UK_OBSTACLE,
  UK_PACE_OUT,
  UK_PACE_RETURN
};

struct IrFilter {
  bool stableBlack;
  bool valid;
  bool candidate;
  uint8_t count;
};

State state = ST_IDLE;
LostPhase lostPhase = LP_COAST;
CalStatus calStatus = CAL_NONE;

uint8_t mask = 0;
uint8_t activeCount = 0;
uint8_t strongCount = 0;
uint8_t runs = 0;
bool lineVisible = false;

bool jSeenL = false;
bool jSeenR = false;
bool jChecker = false;
Turn pendingTurn = T_STRAIGHT;
uint8_t junctionCounter = 0;
uint8_t checkerCounter = 0;
uint8_t finishCounter = 0;
uint8_t codeBlockCounter = 0;
uint32_t junctionCooldownStart = 0;
long jprobeStartL = 0;
long jprobeStartR = 0;
long jprobeSyncDiff = 0;
uint8_t jprobeBlankCount = 0;

uint8_t  irLeftConfirmCount = 0;
uint8_t  irRightConfirmCount = 0;
bool     irLeftLatched = false;
bool     irRightLatched = false;
uint32_t irLeftLatchTime = 0;
uint32_t irRightLatchTime = 0;

uint32_t stateTimer = 0;
uint32_t lostEntryMs = 0;
uint32_t pivotBrakeStartMs = 0;
int8_t pivotDir = 0;
uint8_t pivotPhase = 0;
uint8_t uturnPhase = 0;
uint8_t pivotClearCount = 0;
uint8_t pivotCaptureCount = 0;

int8_t lostDirection = 0;
int8_t captureDirection = -1;
int8_t brakeReturnDir = 1;
uint8_t lostCaptureCount = 0;
long gapProbeStartTicks = 0;
long gapProbeSyncDiff   = 0;
long gapProbeStartL     = 0;
long gapProbeStartR     = 0;
long uturnStartL = 0;
long uturnStartR = 0;

// Mission variables
MissionStage missionStage = MS_WAIT_FIRST_CODE;
uint8_t   speedGateX         = 0;
uint32_t  speedGateTargetMs  = 0;
uint32_t  speedGateStartMs   = 0;
bool      paceLoopActive     = false;
PacePhase pacePhase          = PACE_IDLE;
uint32_t  paceDriveBackMs    = 0;
uint32_t  paceDriveStartMs   = 0;
UturnKind uturnKind          = UK_OBSTACLE;
int16_t   nodeCTargetAngleDeg = 0;

// Angle scan variables (ST_ANGLE_SCAN)
uint8_t  scanPhase        = 0; // 0 = CW sweep, 1 = CCW sweep, 2 = return to best lane, 3 = brake + capture
long     scanStartL       = 0;
long     scanStartR       = 0;
uint32_t scanPhaseStartMs = 0;
uint32_t scanBrakeStartMs = 0;
float    scanEffTarget    = 0.0f;
float    scanSweepLimit   = 0.0f;
float    scanBestDiff     = 999.0f;
float    scanBestAngle    = 0.0f;
bool     scanBestValid    = false;
int8_t   scanLastDir      = 1;
uint8_t  scanCaptureCount = 0;
uint8_t  scanBlankCount   = 0;

volatile long leftEncoderCount = 0;
volatile long rightEncoderCount = 0;

IrFilter irLeft  = { false, false, false, 0 };
IrFilter irRight = { false, false, false, 0 };
BgColor bgColor = BG_UNKNOWN;

/* ============================================================
FORWARD DECLARATIONS
============================================================ */

void setMotors(int left, int right);
void stopMotors();
void readEncoders(long &left, long &right);
void resetEncoders();
long calcEncoderTravel(long startL, long startR);
void driveStraightEncoderSync(int baseSpeed, long refDiff = 0);
void driveStraightEncoderSyncGuarded(int baseSpeed, long refDiff, long startL, long startR);
void resumeFollow();
void startLost(bool forceSearch = false);
void startUturn(const char* reason);
void finishUturn();
void startCodeDecoding(long preTicks = 0, long syncDiff = 0);
void printCalibrationReport();
void updateUltrasonic();
void usEchoISR();
const char* getStateString(State s);
void transitionToState(State newState);
void handleDataStreaming();
void isrLeftEncoder();
void isrRightEncoder();
void waitForConfigValues();
void setupService();
void applySpeedScale();
bool irReadBlack(uint8_t pin, bool blackIsHigh);
bool isIrLeftOnLine();
bool isIrRightOnLine();
bool isLineReacquired();
bool isLineCaptured();
bool microCaptureStep(int8_t overshootDir, uint8_t &capCount, uint8_t &blankCount);
void resetJunctionIrLatch();
void updateJunctionIrLatch(bool irL, bool irR);
uint8_t countMaskBits(uint8_t m);
bool isLeftHalfWideTrigger();
bool isRightHalfWideTrigger();
bool isCenterExitLine();
bool decodeBitLeft();
bool decodeBitRight();
void logAction(const char* msg);
void logActionF(const __FlashStringHelper* msg);
bool missionHandleCode(uint8_t bitA, uint8_t bitB, uint8_t bitC, uint8_t bitD, bool fromGapProbe);
void startAngleScan();
void runAngleScan();

/* ============================================================
GLOBAL SPEED MULTIPLIER APPLICATION
============================================================ */

void applySpeedScale() {
  if (speedScale <= 0.0f) speedScale = 1.0f;

  speedStraight      = constrain((int)(baseSpeedStraight * speedScale), 0, 255);
  speedGentleCurve   = constrain((int)(baseSpeedGentleCurve * speedScale), 0, 255);
  speedMediumCurve   = constrain((int)(baseSpeedMediumCurve * speedScale), 0, 255);
  speedSharpCurve    = constrain((int)(baseSpeedSharpCurve * speedScale), 0, 255);
  speedMinBase       = constrain((int)(baseSpeedMinBase * speedScale), 0, 255);
  probeSpeed         = constrain((int)(baseProbeSpeed * speedScale), MIN_EFFECTIVE_PWM, 255);
  alignSpeed         = constrain((int)(baseAlignSpeed * speedScale), MIN_EFFECTIVE_PWM, 255);
  pivotSpeed         = constrain((int)(basePivotSpeed * speedScale), MIN_EFFECTIVE_PWM, 255);
  pivotCaptureSpeed  = constrain((int)(basePivotCaptureSpeed * speedScale), MIN_EFFECTIVE_PWM, 255);
  searchSpeed        = constrain((int)(baseSearchSpeed * speedScale), MIN_EFFECTIVE_PWM, 255);
  uturnSpeed         = constrain((int)(baseUturnSpeed * speedScale), MIN_EFFECTIVE_PWM, 255);
  currentBaseSpeed   = speedGentleCurve;
}

/* ============================================================
STATE TRANSITION LOGGER
============================================================ */

const char* getStateString(State s) {
  switch (s) {
    case ST_FOLLOW:      return "FOLLOW";
    case ST_JUNC_PROBE:  return "JPROBE";
    case ST_JUNC_ALIGN:  return "JALIGN";
    case ST_PIVOT:       return "PIVOT";
    case ST_CHECKER:     return "CHECKER";
    case ST_FINISH_BOX:  return "FINISH";
    case ST_LOST:        return "LOST";
    case ST_STOP:        return "STOP";
    case ST_IDLE:        return "IDLE";
    case ST_UTURN:       return "UTURN";
    case ST_DECODE_CODE: return "DECODE";
    case ST_ANGLE_SCAN:  return "ASCAN";
    default:             return "UNKNOWN";
  }
}

void transitionToState(State newState) {
  if (state != newState) {
#if DEBUG_SERIAL
    char actBuf[48];
    snprintf(actBuf, sizeof(actBuf), "[ACTION] State: %s -> %s",
             getStateString(state), getStateString(newState));
    Serial.println(actBuf);
    Serial3.println(actBuf);
    lastSerial3BurstMs = millis();
#endif
    state = newState;
    stateTimer = millis();
    if (newState != ST_FOLLOW && newState != ST_CHECKER) {
      pidPTerm = 0.0f;
      pidITerm = 0.0f;
      pidDTerm = 0.0f;
      pidOutputOut = 0;
    }
  }
}

/* ============================================================
[ACTION] DEBUG LOG HELPERS (mission / pacing / angle scan)
============================================================ */

void logAction(const char* msg) {
#if DEBUG_SERIAL
  Serial.println(msg);
  Serial3.println(msg);
  lastSerial3BurstMs = millis();
#endif
}

void logActionF(const __FlashStringHelper* msg) {
#if DEBUG_SERIAL
  Serial.println(msg);
  Serial3.println(msg);
  lastSerial3BurstMs = millis();
#endif
}

/* ============================================================
MOTOR DRIVER (HARDWARE DELIVERY TRACKING)
============================================================ */

void setMotor(uint8_t pwmPin, uint8_t in1Pin, uint8_t in2Pin, int speed, bool invert,
              const char* &outDir, int16_t &outPwm) {
  if (invert) speed = -speed;
  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, HIGH);
    analogWrite(pwmPin, speed);
    outDir = "FWD";
    outPwm = speed;
  } else if (speed < 0) {
    digitalWrite(in1Pin, HIGH);
    digitalWrite(in2Pin, LOW);
    analogWrite(pwmPin, -speed);
    outDir = "REV";
    outPwm = -speed;
  } else {
    digitalWrite(in1Pin, HIGH);
    digitalWrite(in2Pin, HIGH);
    analogWrite(pwmPin, 0);
    outDir = "STP";
    outPwm = 0;
  }
}

void setMotors(int left, int right) {
  setMotor(LEFT_PWM, LEFT_IN1, LEFT_IN2, left, leftInvert, actualDirLeft, actualPwmLeft);
  setMotor(RIGHT_PWM, RIGHT_IN1, RIGHT_IN2, right, rightInvert, actualDirRight, actualPwmRight);
}

int enforceManeuverFloor(int speed) {
  if (speed > 0 && speed < MIN_EFFECTIVE_PWM) return MIN_EFFECTIVE_PWM;
  if (speed < 0 && -speed < MIN_EFFECTIVE_PWM) return -MIN_EFFECTIVE_PWM;
  return speed;
}

void driveStraight(int speed) {
  int s = enforceManeuverFloor(speed);
  setMotors(s, s);
}

void spin(int8_t direction, int speed) {
  int s = enforceManeuverFloor(speed);
  setMotors(direction * s, -direction * s);
}

long calcEncoderTravel(long startL, long startR) {
  long lE = 0, rE = 0;
  readEncoders(lE, rE);
  long dL = abs(lE - startL);
  long dR = abs(rE - startR);
  // Protect distance tracking if one encoder stalls or misses pulses
  if (dL >= 12 && dR <= 2) return dL;
  if (dR >= 12 && dL <= 2) return dR;
  return (dL + dR) / 2;
}

void driveStraightEncoderSync(int baseSpeed, long refDiff) {
  long lTicks = 0, rTicks = 0;
  readEncoders(lTicks, rTicks);
  long encDiff = (lTicks - rTicks) - refDiff;
  int syncBase = max(abs(baseSpeed), MIN_EFFECTIVE_PWM);
  int pwmAdj = constrain((int)(encDiff * 4), -40, 40);
  int leftCmd  = constrain(syncBase - pwmAdj, MIN_EFFECTIVE_PWM, MOTOR_MAX_FORWARD);
  int rightCmd = constrain(syncBase + pwmAdj, MIN_EFFECTIVE_PWM, MOTOR_MAX_FORWARD);
  setMotors(leftCmd, rightCmd);
}

void driveStraightEncoderSyncGuarded(int baseSpeed, long refDiff, long startL, long startR) {
  long lTicks = 0, rTicks = 0;
  readEncoders(lTicks, rTicks);
  long dL = abs(lTicks - startL);
  long dR = abs(rTicks - startR);
  if ((dL >= 12 && dR <= 2) || (dR >= 12 && dL <= 2)) {
    int syncBase = max(abs(baseSpeed), MIN_EFFECTIVE_PWM);
    setMotors(syncBase, syncBase);
    return;
  }
  driveStraightEncoderSync(baseSpeed, refDiff);
}

void stopMotors() {
  setMotors(0, 0);
}

/* ============================================================
ENCODERS
============================================================ */

void isrLeftEncoder() {
  if (encLeftInvert) {
    if (digitalRead(ENC_L_B) == HIGH) leftEncoderCount--;
    else                              leftEncoderCount++;
  } else {
    if (digitalRead(ENC_L_B) == HIGH) leftEncoderCount++;
    else                              leftEncoderCount--;
  }
}

void isrRightEncoder() {
  if (encRightInvert) {
    if (digitalRead(ENC_R_B) == HIGH) rightEncoderCount--;
    else                              rightEncoderCount++;
  } else {
    if (digitalRead(ENC_R_B) == HIGH) rightEncoderCount++;
    else                              rightEncoderCount--;
  }
}

void initEncoders() {
  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP);
  pinMode(ENC_R_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeftEncoder, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRightEncoder, RISING);
}

void readEncoders(long &left, long &right) {
  uint8_t sreg = SREG;
  cli();
  left  = leftEncoderCount;
  right = rightEncoderCount;
  SREG = sreg;
}

void resetEncoders() {
  uint8_t sreg = SREG;
  cli();
  leftEncoderCount = 0;
  rightEncoderCount = 0;
  SREG = sreg;
}

/* ============================================================
TRUE NON-BLOCKING HARDWARE INTERRUPT ULTRASONIC (0us CPU WAIT)
Supports full 2cm - 400cm range; >400cm reports 400cm.
============================================================ */

void usEchoISR() {
  uint32_t nowMicros = micros();
  if (digitalRead(US_ECHO) == HIGH) {
    usEchoStartMicros = nowMicros;
  } else {
    if (usEchoStartMicros > 0) {
      usEchoDuration = nowMicros - usEchoStartMicros;
      usEchoUpdated = true;
      usEchoStartMicros = 0;
    }
  }
}

void updateUltrasonic() {
  static uint32_t lastPingMs = 0;
  uint32_t nowMs = millis();

  // 1. Process latest echo measurement captured by hardware ISR
  if (usEchoUpdated) {
    uint32_t duration;
    noInterrupts();
    duration = usEchoDuration;
    usEchoUpdated = false;
    interrupts();

    float cm = (float)duration / 58.2f;
    int16_t dist = (int16_t)(cm + 0.5f);

    if (dist >= 2 && dist <= 400) {
      ultrasonicDistanceCm = dist;
    } else if (dist > 400) {
      ultrasonicDistanceCm = 400;
    }
  }

  // 2. Trigger periodic ping every 60 ms
  if (nowMs - lastPingMs >= 60) {
    lastPingMs = nowMs;

    // Safety timeout: if previous echo never fell within 35 ms (clear path), set to 400 cm
    if (usEchoStartMicros > 0) {
      noInterrupts();
      uint32_t startUs = usEchoStartMicros;
      interrupts();
      if (startUs > 0 && (micros() - startUs > 35000)) {
        noInterrupts();
        usEchoStartMicros = 0;
        interrupts();
        ultrasonicDistanceCm = 400;
      }
    }

    // Fire 10 us trigger pulse (ZERO pulseIn waiting)
    digitalWrite(US_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(US_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(US_TRIG, LOW);
  }
}

/* ============================================================
BACKGROUND COLOUR & OUTBOARD DIGITAL IR SENSORS
============================================================ */

bool irReadBlack(uint8_t pin, bool blackIsHigh) {
  bool level = (digitalRead(pin) == HIGH);
  return blackIsHigh ? level : !level;
}

bool isIrLeftOnLine() {
  bool black = irReadBlack(IR_LEFT_PIN, IR_LEFT_BLACK_IS_HIGH);
  return isWhiteLine ? !black : black;
}

bool isIrRightOnLine() {
  bool black = irReadBlack(IR_RIGHT_PIN, IR_RIGHT_BLACK_IS_HIGH);
  return isWhiteLine ? !black : black;
}

void irFilterUpdate(IrFilter &f, bool rawBlack) {
  if (f.valid && rawBlack == f.stableBlack) {
    f.count = 0;
    return;
  }
  if (f.count == 0 || rawBlack != f.candidate) {
    f.candidate = rawBlack;
    f.count = 1;
  } else if (f.count < 255) {
    f.count++;
  }
  if (f.count >= BG_CONFIRM_COUNT) {
    f.stableBlack = f.candidate;
    f.valid = true;
    f.count = 0;
  }
}

void updateBackground() {
  irFilterUpdate(irLeft,  irReadBlack(IR_LEFT_PIN,  IR_LEFT_BLACK_IS_HIGH));
  irFilterUpdate(irRight, irReadBlack(IR_RIGHT_PIN, IR_RIGHT_BLACK_IS_HIGH));

  if (irLeft.valid && irRight.valid && irLeft.stableBlack == irRight.stableBlack) {
    bgColor = irLeft.stableBlack ? BG_BLACK : BG_WHITE;
  }
}

void resetJunctionIrLatch() {
  irLeftConfirmCount = 0;
  irRightConfirmCount = 0;
  irLeftLatched = false;
  irRightLatched = false;
}

void updateJunctionIrLatch(bool irL, bool irR) {
  uint32_t nowMs = millis();

  if (irL) {
    if (irLeftConfirmCount < 255) irLeftConfirmCount++;
    if (irLeftConfirmCount >= IR_JUNC_CONFIRM) {
      irLeftLatched = true;
      irLeftLatchTime = nowMs;
    }
  } else {
    irLeftConfirmCount = 0;
  }

  if (irR) {
    if (irRightConfirmCount < 255) irRightConfirmCount++;
    if (irRightConfirmCount >= IR_JUNC_CONFIRM) {
      irRightLatched = true;
      irRightLatchTime = nowMs;
    }
  } else {
    irRightConfirmCount = 0;
  }

  if (irLeftLatched && (uint32_t)(nowMs - irLeftLatchTime) > IR_JUNC_LATCH_MS) {
    irLeftLatched = false;
  }
  if (irRightLatched && (uint32_t)(nowMs - irRightLatchTime) > IR_JUNC_LATCH_MS) {
    irRightLatched = false;
  }
}

/* ============================================================
STREAMING & TELEMETRY (10 Hz & 5 Hz)
============================================================ */

void handleDataStreaming() {
  if (!dataStreamActive) return;

  uint32_t nowMs = millis();

  // Defer periodic telemetry briefly after [ACTION]/$CODE bursts to prevent Serial3 TX overrun
  if ((uint32_t)(nowMs - lastSerial3BurstMs) < 25) {
    return;
  }

  // 1. COMPREHENSIVE TELEMETRY PACKET: STRICTLY 5 Hz (every 200 ms)
  //    Checked first and mutually exclusive per loop tick with $POS to prevent 64-byte Serial3 TX overrun.
  if (nowMs - lastAllDataSendMs >= 200) {
    lastAllDataSendMs = nowMs;

    long encL = 0, encR = 0;
    readEncoders(encL, encR);

    bool isBlackL = irReadBlack(IR_LEFT_PIN, IR_LEFT_BLACK_IS_HIGH);
    bool isBlackR = irReadBlack(IR_RIGHT_PIN, IR_RIGHT_BLACK_IS_HIGH);

    const char* stateStr = getStateString(state);

    long pTermInt = (long)round(pidPTerm * 10000.0f);
    long iTermInt = (long)round(pidITerm * 10000.0f);
    long dTermInt = (long)round(pidDTerm * 10000.0f);

    char datBuf[160];
    snprintf(datBuf, sizeof(datBuf),
             "$DAT,%ld,%ld,%d,%d,%d,%s,%d,%s,%d,%d,%ld,%ld,%ld,%d,%s",
             encL, encR,
             isBlackL ? 1 : 0, isBlackR ? 1 : 0,
             ultrasonicDistanceCm,
             actualDirLeft, actualPwmLeft,
             actualDirRight, actualPwmRight,
             pidErrorOut,
             pTermInt, iTermInt, dTermInt,
             pidOutputOut,
             stateStr);

    Serial3.println(datBuf);

#if DEBUG_SERIAL
    Serial.println(datBuf);
#endif
    return;
  }

  // 2. POSITION PACKET: STRICTLY 10 Hz (every 100 ms), staggered from $DAT
  if (nowMs - lastPosSendMs >= 100) {
    lastPosSendMs = nowMs;

    char posBuf[32];
    snprintf(posBuf, sizeof(posBuf), "$POS,%d,%d", position, lineVisible ? 1 : 0);
    Serial3.println(posBuf);

#if DEBUG_SERIAL
    Serial.println(posBuf);
#endif
  }
}

void setupService() {
  updateUltrasonic();
  updateBackground();
}

void setupWait(uint16_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    setupService();
    delay(1);
  }
}

/* ============================================================
SENSOR PROCESSING & 2x2 CODE SAMPLING
============================================================ */

uint8_t countRuns(uint8_t sensorMask) {
  uint8_t count = 0;
  bool previous = false;
  for (uint8_t i = 0; i < 8; i++) {
    bool current = sensorMask & (1 << i);
    if (current && !previous) count++;
    previous = current;
  }
  return count;
}

uint8_t countMaskBits(uint8_t m) {
  uint8_t c = 0;
  for (uint8_t i = 0; i < 8; i++) {
    if (m & (1 << i)) c++;
  }
  return c;
}

void analyzeSensors() {
  mask = 0;
  activeCount = 0;
  strongCount = 0;
  uint16_t maxSignal = 0;
  uint16_t minSignal = 1000;
  uint32_t totalSignal = 0;

  for (uint8_t i = 0; i < 8; i++) {
    uint8_t idx = sensorReversed ? (7 - i) : i;
    uint16_t val = sensorValues[idx];
    totalSignal += val;

    if (val > maxSignal) maxSignal = val;
    if (val < minSignal) minSignal = val;

    if (val >= ACTIVE_THR) {
      mask |= (1 << i);
      activeCount++;
    }
    if (val >= STRONG_THR) {
      strongCount++;
    }
  }

  runs = countRuns(mask);
  uint16_t contrast = (maxSignal > minSignal) ? (maxSignal - minSignal) : 0;

  // Reject uniform floor noise (all sensors elevated, no real contrast)
  // Still allow valid finish boxes where strongCount >= 7
  bool validLineContrast = (contrast >= MIN_LINE_CONTRAST) || (strongCount >= 7);
  lineVisible = validLineContrast && (maxSignal >= MIN_LINE_SIGNAL) && (activeCount > 0 || totalSignal >= 450);

  if (!lineVisible) {
    mask = 0;
    activeCount = 0;
    strongCount = 0;
    runs = 0;
  }
}

void readQTRLine() {
  uint16_t rawPos;

  if (isWhiteLine) {
    rawPos = qtr.readLineWhite(sensorValues);
  } else {
    rawPos = qtr.readLineBlack(sensorValues);
  }

  if (sensorReversed) {
    rawPos = 7000 - rawPos;
  }

  analyzeSensors();

  if (lineVisible) {
    if (!prevLineVisible) {
      // Snap immediately on line re-acquisition to avoid stale-position derivative kicks
      filteredPosition = (float)rawPos;
    } else {
      filteredPosition = (POSITION_ALPHA * rawPos) + ((1.0f - POSITION_ALPHA) * filteredPosition);
    }
    position = (int16_t)(filteredPosition + 0.5f);
    lastPosition = position;
  } else {
    position = lastPosition;
  }
  prevLineVisible = lineVisible;

  pidErrorOut = position - 3500;
}

// Strict Row-1 entry triggers for 3 cm half-blocks (10xx / 01xx) using ACTIVE_THR
// Requires core 3-sensor span S1..S3 or S4..S6 with opposite side clear (rejects angled 2cm curves)
bool isLeftHalfWideTrigger() {
  uint8_t leftBits = countMaskBits(mask & 0x0F);
  bool hasCore = (mask & 0b00001110) == 0b00001110; // S1, S2, S3
  bool farRightClear = !(mask & 0b11100000);
  return lineVisible && (runs == 1) && (leftBits >= 3) && hasCore && farRightClear;
}

bool isRightHalfWideTrigger() {
  uint8_t rightBits = countMaskBits(mask & 0xF0);
  bool hasCore = (mask & 0b01110000) == 0b01110000; // S4, S5, S6
  bool farLeftClear = !(mask & 0b00000111);
  return lineVisible && (runs == 1) && (rightBits >= 3) && hasCore && farLeftClear;
}

// Detects centered ~2 cm track line (stops Row-2 sampling on exit line & confirms 0000 gap exit)
bool isCenterExitLine() {
  if (!lineVisible || runs != 1) return false;
  bool outerClear = !(mask & 0b11000011); // S0, S1, S6, S7 all white
  if (!outerClear) return false;
  bool narrowCenter = (activeCount <= 2) && (mask & CENTER_MASK) && (abs(position - 3500) <= 850);
  bool medCenter    = ((mask & CENTER_MASK) == CENTER_MASK) && (activeCount <= 4) && (abs(position - 3500) <= 550);
  return narrowCenter || medCenter;
}

// Half-array decoders used ONLY inside confirmed DECODE / LP_GAP_PROBE windows
// Rejects 2 cm centered exit line so S2..S5 bleed never turns 1000->1100 or 0011->1111
bool decodeBitLeft() {
  if (isCenterExitLine()) return false;
  uint16_t bitThr = (ACTIVE_THR > 40) ? (ACTIVE_THR - 40) : ACTIVE_THR;
  uint8_t hits = 0;
  uint8_t outerHits = 0;
  for (uint8_t i = 0; i < 4; i++) {
    uint8_t idx = sensorReversed ? (7 - i) : i;
    if (sensorValues[idx] >= bitThr) {
      hits++;
      if (i < 3) outerHits++;
    }
  }
  return (hits >= 2) && (outerHits >= 1);
}

bool decodeBitRight() {
  if (isCenterExitLine()) return false;
  uint16_t bitThr = (ACTIVE_THR > 40) ? (ACTIVE_THR - 40) : ACTIVE_THR;
  uint8_t hits = 0;
  uint8_t outerHits = 0;
  for (uint8_t i = 4; i < 8; i++) {
    uint8_t idx = sensorReversed ? (7 - i) : i;
    if (sensorValues[idx] >= bitThr) {
      hits++;
      if (i > 4) outerHits++;
    }
  }
  return (hits >= 2) && (outerHits >= 1);
}

// Legacy helper wrappers kept for readability in gap-probe line checks
bool readBitLeft() {
  return decodeBitLeft();
}

bool readBitRight() {
  return decodeBitRight();
}

void emitDecodedCode(uint8_t bitA, uint8_t bitB, uint8_t bitC, uint8_t bitD, const char* tag) {
  snprintf(lastDecodedCode, sizeof(lastDecodedCode), "%d%d%d%d", bitA, bitB, bitC, bitD);

  char codeMsg[32];
  snprintf(codeMsg, sizeof(codeMsg), "$CODE,%s", lastDecodedCode);
  Serial3.println(codeMsg);
  Serial.println(codeMsg);

#if DEBUG_SERIAL
  char dbgMsg[80];
  snprintf(dbgMsg, sizeof(dbgMsg), "[ACTION] %s Code ABCD: %s (C=%d D=%d | A=%d B=%d)",
           tag, lastDecodedCode, bitC, bitD, bitA, bitB);
  Serial.println(dbgMsg);
  Serial3.println(dbgMsg);
#endif
  lastSerial3BurstMs = millis();
}

/* ============================================================
MISSION LOGIC (First-code pacing + Node C angle target)
Returns true ONLY when it started a pacing U-turn (caller must stop touching state).
============================================================ */

bool missionHandleCode(uint8_t bitA, uint8_t bitB, uint8_t bitC, uint8_t bitD, bool fromGapProbe) {
  uint8_t value = (uint8_t)((bitA << 3) | (bitB << 2) | (bitC << 1) | bitD);

  switch (missionStage) {
    case MS_WAIT_FIRST_CODE: {
      if (value == 0) break; // 0000 never counts as the first code
      speedGateX = value;
      speedGateTargetMs = (uint32_t)value * 2000UL;
      speedGateStartMs = millis();
      missionStage = MS_PACE_TO_ZERO;
      paceLoopActive = false;
      pacePhase = PACE_IDLE;
#if DEBUG_SERIAL
      char buf[72];
      snprintf(buf, sizeof(buf), "[ACTION] MISSION: X=%u target=%lums -> PACE_TO_ZERO",
               (unsigned)value, (unsigned long)speedGateTargetMs);
      logAction(buf);
#endif
      break;
    }

    case MS_PACE_TO_ZERO: {
      // Only a genuine 0000 gap block (LP_GAP_PROBE) counts as reaching "zero"
      if (value != 0 || !fromGapProbe) break;

      uint32_t elapsedMs = millis() - speedGateStartMs;
      if (elapsedMs >= speedGateTargetMs) {
        missionStage = MS_WAIT_NODE_C;
        paceLoopActive = false;
        pacePhase = PACE_IDLE;
#if DEBUG_SERIAL
        char buf[72];
        snprintf(buf, sizeof(buf), "[ACTION] MISSION: 0000 on time (%lums>=%lums) -> WAIT_NODE_C",
                 (unsigned long)elapsedMs, (unsigned long)speedGateTargetMs);
        logAction(buf);
#endif
      } else {
        uint32_t remMs = speedGateTargetMs - elapsedMs;
        uint32_t backMs = (remMs > 1800UL) ? ((remMs - 1800UL) / 2UL) : 300UL;
        if (backMs < 300UL)  backMs = 300UL;
        if (backMs > 4000UL) backMs = 4000UL;
        paceDriveBackMs = backMs;
        paceLoopActive = true;
        pacePhase = PACE_UTURN_OUT;
#if DEBUG_SERIAL
        char buf[80];
        snprintf(buf, sizeof(buf), "[ACTION] PACE: early 0000 X=%u tgt=%lums el=%lums back=%lums",
                 (unsigned)speedGateX, (unsigned long)speedGateTargetMs,
                 (unsigned long)elapsedMs, (unsigned long)paceDriveBackMs);
        logAction(buf);
#endif
        startUturn("PACE_OUT");
        return true;
      }
      break;
    }

    case MS_WAIT_NODE_C: {
      if (value == 0) break; // first NON-0000 code after 0000
      nodeCTargetAngleDeg = (int16_t)value * 15;
      missionStage = MS_NODE_C_JUNCTION;
#if DEBUG_SERIAL
      char buf[72];
      snprintf(buf, sizeof(buf), "[ACTION] MISSION: Y=%u target=%ddeg -> NODE_C_JUNCTION",
               (unsigned)value, (int)nodeCTargetAngleDeg);
      logAction(buf);
#endif
      break;
    }

    case MS_NODE_C_JUNCTION:
    case MS_NORMAL:
    default:
      break;
  }
  return false;
}

/* ============================================================
TRACK AUTO-DETECTION & CALIBRATION (Exact 1.14.5.2 Logic)
============================================================ */

bool detectTrackType() {
  if (trackMode == TRACK_WHITE_ON_BLACK) {
    isWhiteLine = true;
#if DEBUG_SERIAL
    Serial.println(F("[TRACK] Surface Mode: WHITE Line on BLACK Background"));
    Serial3.println(F("[TRACK] Surface Mode: WHITE Line on BLACK Background"));
#endif
    return true;
  } else if (trackMode == TRACK_BLACK_ON_WHITE) {
    isWhiteLine = false;
#if DEBUG_SERIAL
    Serial.println(F("[TRACK] Surface Mode: BLACK Line on WHITE Background"));
    Serial3.println(F("[TRACK] Surface Mode: BLACK Line on WHITE Background"));
#endif
    return true;
  } else {
    qtr.readCalibrated(sensorValues);

    uint16_t c0 = sensorValues[3];
    uint16_t c1 = sensorValues[4];
    uint16_t e0 = sensorValues[0];
    uint16_t e1 = sensorValues[7];

    uint16_t centerAverage = (c0 + c1) / 2;
    uint16_t edgeAverage   = (e0 + e1) / 2;

    uint16_t centerSpread = (c0 > c1) ? (c0 - c1) : (c1 - c0);
    uint16_t edgeSpread   = (e0 > e1) ? (e0 - e1) : (e1 - e0);

    bool confident = false;

    if (centerSpread <= AUTO_DETECT_MAX_PAIR_SPREAD && edgeSpread <= AUTO_DETECT_MAX_PAIR_SPREAD) {
      if (centerAverage + AUTO_DETECT_MIN_GAP <= edgeAverage) {
        isWhiteLine = true;
        confident = true;
      } else if (edgeAverage + AUTO_DETECT_MIN_GAP <= centerAverage) {
        isWhiteLine = false;
        confident = true;
      }
    }

    if (!confident && edgeSpread <= AUTO_DETECT_MAX_PAIR_SPREAD) {
      uint16_t innerMin1 = 1000, innerMin2 = 1000;
      uint16_t innerMax1 = 0,    innerMax2 = 0;
      for (uint8_t i = 2; i <= 5; i++) {
        uint16_t v = sensorValues[i];
        if (v < innerMin1) { innerMin2 = innerMin1; innerMin1 = v; }
        else if (v < innerMin2) { innerMin2 = v; }
        if (v > innerMax1) { innerMax2 = innerMax1; innerMax1 = v; }
        else if (v > innerMax2) { innerMax2 = v; }
      }
      uint16_t brightAvg   = (innerMin1 + innerMin2) / 2;
      uint16_t brightSprd  = innerMin2 - innerMin1;
      uint16_t darkAvg     = (innerMax1 + innerMax2) / 2;
      uint16_t darkSprd    = innerMax1 - innerMax2;

      if (brightSprd <= AUTO_DETECT_MAX_PAIR_SPREAD &&
          brightAvg + AUTO_DETECT_MIN_GAP <= edgeAverage) {
        isWhiteLine = true;
        confident = true;
      } else if (darkSprd <= AUTO_DETECT_MAX_PAIR_SPREAD &&
                 edgeAverage + AUTO_DETECT_MIN_GAP <= darkAvg) {
        isWhiteLine = false;
        confident = true;
      }
    }

    if (!confident) {
#if DEBUG_SERIAL
      Serial.println(F("[TRACK] AUTO DETECT UNCERTAIN!"));
      Serial3.println(F("[TRACK] AUTO DETECT UNCERTAIN!"));
#endif
      return false;
    }

#if DEBUG_SERIAL
    if (isWhiteLine) {
      Serial.println(F("[TRACK] Surface Mode: WHITE Line on BLACK Background"));
      Serial3.println(F("[TRACK] Surface Mode: WHITE Line on BLACK Background"));
    } else {
      Serial.println(F("[TRACK] Surface Mode: BLACK Line on WHITE Background"));
      Serial3.println(F("[TRACK] Surface Mode: BLACK Line on WHITE Background"));
    }
#endif

    return true;
  }
}

bool checkCalibration() {
  bool valid = true;
  for (uint8_t i = 0; i < 8; i++) {
    uint16_t minVal = qtr.calibrationOn.minimum[i];
    uint16_t maxVal = qtr.calibrationOn.maximum[i];
    uint16_t span = (maxVal > minVal) ? (maxVal - minVal) : 0;
    if (span < MIN_CAL_SPAN) valid = false;
  }
  return valid;
}

void printCalibrationReport() {
#if DEBUG_SERIAL
  Serial.print(F(" [AUTO-THR] ACTIVE_THR: "));  Serial.print(ACTIVE_THR);
  Serial.print(F(" | STRONG_THR: "));          Serial.print(STRONG_THR);
  Serial.print(F(" | MIN_LINE: "));            Serial.println(MIN_LINE_SIGNAL);

  Serial3.print(F(" [AUTO-THR] ACTIVE_THR: ")); Serial3.print(ACTIVE_THR);
  Serial3.print(F(" | STRONG_THR: "));         Serial3.print(STRONG_THR);
  Serial3.print(F(" | MIN_LINE: "));           Serial3.println(MIN_LINE_SIGNAL);
  Serial3.flush();
  delay(12);

  Serial.println(F("\n========================================================"));
  Serial.println(F("              QTR SENSOR CALIBRATION REPORT             "));
  Serial.println(F("========================================================"));
  Serial.println(F(" Sensor |  Min Raw  |  Max Raw  |   Span   |   Status   "));
  Serial.println(F("--------------------------------------------------------"));

  Serial3.println(F("\n========================================================"));
  Serial3.flush();
  delay(8);
  Serial3.println(F("              QTR SENSOR CALIBRATION REPORT             "));
  Serial3.println(F("========================================================"));
  Serial3.flush();
  delay(8);
  Serial3.println(F(" Sensor |  Min Raw  |  Max Raw  |   Span   |   Status   "));
  Serial3.println(F("--------------------------------------------------------"));
  Serial3.flush();
  delay(12);

  uint32_t leftSpanSum = 0;
  uint32_t rightSpanSum = 0;

  for (uint8_t i = 0; i < 8; i++) {
    uint16_t minVal = qtr.calibrationOn.minimum[i];
    uint16_t maxVal = qtr.calibrationOn.maximum[i];
    uint16_t span = (maxVal > minVal) ? (maxVal - minVal) : 0;

    if (i < 4) leftSpanSum += span;
    else rightSpanSum += span;

    bool passed = (span >= MIN_CAL_SPAN);

    Serial.print(F(" S"));
    Serial.print(i);
    Serial3.print(F(" S"));
    Serial3.print(i);

    if (i == 0)      { Serial.print(F(" (Far L)|   ")); Serial3.print(F(" (Far L)|   ")); }
    else if (i == 7) { Serial.print(F(" (Far R)|   ")); Serial3.print(F(" (Far R)|   ")); }
    else             { Serial.print(F("        |   ")); Serial3.print(F("        |   ")); }

    if (minVal < 1000) Serial.print(' ');
    if (minVal < 100)  Serial.print(' ');
    Serial.print(minVal);
    if (minVal < 1000) Serial3.print(' ');
    if (minVal < 100)  Serial3.print(' ');
    Serial3.print(minVal);

    Serial.print(F("   |   "));
    if (maxVal < 1000) Serial.print(' ');
    if (maxVal < 100)  Serial.print(' ');
    Serial.print(maxVal);
    Serial3.print(F("   |   "));
    if (maxVal < 1000) Serial3.print(' ');
    if (maxVal < 100)  Serial3.print(' ');
    Serial3.print(maxVal);

    Serial.print(F("   |   "));
    if (span < 1000) Serial.print(' ');
    if (span < 100)  Serial.print(' ');
    Serial.print(span);
    Serial3.print(F("   |   "));
    if (span < 1000) Serial3.print(' ');
    if (span < 100)  Serial3.print(' ');
    Serial3.print(span);

    Serial.print(F("   |   "));
    Serial.println(passed ? F("OK") : F("WARN: LOW"));
    Serial3.print(F("   |   "));
    Serial3.println(passed ? F("OK") : F("WARN: LOW"));

    Serial3.flush();
    delay(10);
  }

  uint16_t leftAvg = leftSpanSum / 4;
  uint16_t rightAvg = rightSpanSum / 4;

  Serial.println(F("--------------------------------------------------------"));
  Serial.print(F(" Left Side Avg Span (S0-S3):  "));
  Serial.print(leftAvg);
  Serial.println(leftAvg >= MIN_CAL_SPAN ? F(" (OK)") : F(" (LOW)"));

  Serial.print(F(" Right Side Avg Span (S4-S7): "));
  Serial.print(rightAvg);
  Serial.println(rightAvg >= MIN_CAL_SPAN ? F(" (OK)") : F(" (LOW)"));
  Serial.println(F("========================================================\n"));

  // Flag calibration health warning if any sensor span < WARN_CAL_SPAN (300)
  uint8_t lowSpanMask = 0;
  for (uint8_t i = 0; i < 8; i++) {
    uint16_t minV = qtr.calibrationOn.minimum[i];
    uint16_t maxV = qtr.calibrationOn.maximum[i];
    uint16_t sp = (maxV > minV) ? (maxV - minV) : 0;
    if (sp < WARN_CAL_SPAN) lowSpanMask |= (1 << i);
  }
  if (lowSpanMask != 0) {
    char warnBuf[96];
    snprintf(warnBuf, sizeof(warnBuf),
             "[CAL_WARN] Narrow span (<%u) mask=0x%02X! Check QTR height (3-5mm) & glare.",
             WARN_CAL_SPAN, lowSpanMask);
    Serial.println(warnBuf);
    Serial3.println(warnBuf);
    Serial3.flush();
    delay(10);
  }
#endif
}

void calibrateQTR() {
  calStatus = CAL_RUNNING;

#if DEBUG_SERIAL
  Serial.println(F("[CAL] Calibrating QTR Sensors..."));
  Serial3.println(F("[CAL] Calibrating QTR Sensors..."));
#endif

  if (autoCalSweep) {
    const uint16_t HALF_SWEEP_MS = 280;
    const uint16_t FULL_SWEEP_MS = 560;
    // Fixed sweep speed (independent of LOST_CAPTURE_PWM so calibration sweep timing is unchanged)
    const uint8_t CAL_SPEED = 115;

    const uint16_t SWEEP_STAGES[] = {
      HALF_SWEEP_MS,
      (uint16_t)(HALF_SWEEP_MS + FULL_SWEEP_MS),
      (uint16_t)(HALF_SWEEP_MS + 2 * FULL_SWEEP_MS),
      (uint16_t)(HALF_SWEEP_MS + 3 * FULL_SWEEP_MS),
      (uint16_t)(HALF_SWEEP_MS + 4 * FULL_SWEEP_MS),
      (uint16_t)(HALF_SWEEP_MS + 5 * FULL_SWEEP_MS),
      (uint16_t)(2 * HALF_SWEEP_MS + 5 * FULL_SWEEP_MS)
    };
    const uint8_t NUM_STAGES = sizeof(SWEEP_STAGES) / sizeof(SWEEP_STAGES[0]);
    const int8_t STAGE_DIRS[] = { 1, -1, 1, -1, 1, -1, 1 };

    uint32_t calStart = millis();
    uint8_t currentStage = 0;

    while (currentStage < NUM_STAGES) {
      uint32_t elapsed = millis() - calStart;
      if (elapsed >= SWEEP_STAGES[currentStage]) {
        currentStage++;
        if (currentStage >= NUM_STAGES) break;
      }
      spin(STAGE_DIRS[currentStage], CAL_SPEED);
      qtr.calibrate();
      setupService();
    }
  } else {
    uint32_t calStart = millis();
    stopMotors();
    while (millis() - calStart < 4000) {
      qtr.calibrate();
      setupService();
      delay(4);
    }
  }

  stopMotors();
  setupWait(150);

  uint32_t totalSpan = 0;
  for (uint8_t i = 0; i < 8; i++) {
    uint16_t s = (qtr.calibrationOn.maximum[i] > qtr.calibrationOn.minimum[i]) ?
                 (qtr.calibrationOn.maximum[i] - qtr.calibrationOn.minimum[i]) : 0;
    totalSpan += s;
  }
  uint16_t avgSpan = totalSpan / 8;

  // Tightened auto-thresholds to reject ambient floor/tile noise
  ACTIVE_THR      = constrain(550 - (uint16_t)((uint32_t)avgSpan * 200UL / 1000UL), 380, 550);
  STRONG_THR      = constrain(ACTIVE_THR + 250, 650, 820);
  MIN_LINE_SIGNAL = constrain(ACTIVE_THR - 80,  280, 420);

  calStatus = checkCalibration() ? CAL_OK : CAL_LOW;
  printCalibrationReport();
}

/* ============================================================
PID FOLLOW (Exact 1.14.5.2 Logic + Deadband Stabilization)
============================================================ */

void resetPID() {
  integral = 0.0f;
  derivativeFiltered = 0.0f;
  lastError = (float)position - 3500.0f;
  lastRawError = lastError;
  currentBaseSpeed = speedGentleCurve;
}

void followPID() {
  if (!lineVisible) return;

  float rawError = (float)position - 3500.0f;
  float error = rawError;

  if (fabs(error) < errorDeadband) {
    error = 0.0f;
  }

  if (fabs(error) > errorDeadband && fabs(error) < integralActiveZone) {
    integral += error * dt;
    integral = constrain(integral, -maxIntegral, maxIntegral);
  }

  if ((error > 0.0f && lastError < 0.0f) || (error < 0.0f && lastError > 0.0f)) {
    integral = 0.0f;
  }

  // Normalize derivative to 2 ms reference tick (500 Hz) using continuous rawError (avoids deadband steps)
  float derivPerTick = (rawError - lastRawError) * (0.0020f / dt);
  derivativeFiltered = (dFilterAlpha * derivPerTick) + ((1.0f - dFilterAlpha) * derivativeFiltered);
  lastError = error;
  lastRawError = rawError;

  float absErr = fabs(error);
  float pTerm = Kp * error;

  if (absErr > 1500.0f) {
    float excess = absErr - 1500.0f;
    float boost = excess * excess * progressiveGain;
    if (error > 0.0f) pTerm += boost;
    else              pTerm -= boost;
  }

  float effectiveKd = (Kd < 0.05f) ? (Kd / 0.0020f) : Kd;
  float iTerm = Ki * integral;
  float dTerm = constrain(effectiveKd * derivativeFiltered, -120.0f, 120.0f);

  float correction = pTerm + iTerm + dTerm;
  correction = constrain(correction, -maxCorrection, maxCorrection);

  pidPTerm     = pTerm;
  pidITerm     = iTerm;
  pidDTerm     = dTerm;
  pidErrorOut  = (int16_t)error;
  pidOutputOut = (int16_t)correction;

  int targetSpeed;
  if (absErr > 2200.0f) {
    targetSpeed = speedSharpCurve;
  } else if (absErr > 1400.0f) {
    float factor = (absErr - 1400.0f) / 800.0f;
    targetSpeed = (int)(speedMediumCurve - factor * (speedMediumCurve - speedSharpCurve));
  } else if (absErr > 600.0f) {
    float factor = (absErr - 600.0f) / 800.0f;
    targetSpeed = (int)(speedGentleCurve - factor * (speedGentleCurve - speedMediumCurve));
  } else if (absErr > errorDeadband) {
    float factor = (absErr - errorDeadband) / (600.0f - errorDeadband);
    targetSpeed = (int)(speedStraight - factor * (speedStraight - speedGentleCurve));
  } else {
    targetSpeed = speedStraight;
  }

  if (currentBaseSpeed < targetSpeed) {
    currentBaseSpeed += accelRate * dt;
    if (currentBaseSpeed > targetSpeed) currentBaseSpeed = targetSpeed;
  } else if (currentBaseSpeed > targetSpeed) {
    currentBaseSpeed -= decelRate * dt;
    if (currentBaseSpeed < targetSpeed) currentBaseSpeed = targetSpeed;
  }

  int leftSpd  = (int)(currentBaseSpeed + correction);
  int rightSpd = (int)(currentBaseSpeed - correction);

  // Compensate motor static-friction deadband while preserving steering differential
  const int DRIVE_FLOOR_PWM = 60;
  const int REV_BRAKE_THRESH = -18;
  if (leftSpd > 0 && rightSpd > 0) {
    int minSpd = min(leftSpd, rightSpd);
    if (minSpd < DRIVE_FLOOR_PWM) {
      int shift = DRIVE_FLOOR_PWM - minSpd;
      if (max(leftSpd, rightSpd) + shift <= MOTOR_MAX_FORWARD) {
        leftSpd += shift;
        rightSpd += shift;
      } else {
        if (leftSpd < 45) leftSpd = 0;
        if (rightSpd < 45) rightSpd = 0;
      }
    }
  } else {
    if (leftSpd > 0 && leftSpd < 45) leftSpd = 0;
    else if (leftSpd < 0 && leftSpd > REV_BRAKE_THRESH) leftSpd = 0;
    else if (leftSpd <= REV_BRAKE_THRESH && leftSpd > -MIN_EFFECTIVE_PWM) leftSpd = -MIN_EFFECTIVE_PWM;

    if (rightSpd > 0 && rightSpd < 45) rightSpd = 0;
    else if (rightSpd < 0 && rightSpd > REV_BRAKE_THRESH) rightSpd = 0;
    else if (rightSpd <= REV_BRAKE_THRESH && rightSpd > -MIN_EFFECTIVE_PWM) rightSpd = -MIN_EFFECTIVE_PWM;
  }

  leftSpd  = constrain(leftSpd,  MOTOR_MAX_REVERSE, MOTOR_MAX_FORWARD);
  rightSpd = constrain(rightSpd, MOTOR_MAX_REVERSE, MOTOR_MAX_FORWARD);

  setMotors(leftSpd, rightSpd);
}

/* ============================================================
JUNCTION RESOLUTION (Exact 1.14.5.2 Logic)
============================================================ */

Turn chooseTurn(bool left, bool straight, bool right) {
  Turn pref[3];

  if (junctionPolicy == POLICY_LEFT) {
    pref[0] = T_LEFT;     pref[1] = T_STRAIGHT; pref[2] = T_RIGHT;
  } else if (junctionPolicy == POLICY_RIGHT) {
    pref[0] = T_RIGHT;    pref[1] = T_STRAIGHT; pref[2] = T_LEFT;
  } else {
    pref[0] = T_STRAIGHT; pref[1] = T_LEFT;     pref[2] = T_RIGHT;
  }

  for (uint8_t i = 0; i < 3; i++) {
    if (pref[i] == T_LEFT && left)         return T_LEFT;
    if (pref[i] == T_STRAIGHT && straight) return T_STRAIGHT;
    if (pref[i] == T_RIGHT && right)       return T_RIGHT;
  }

  return T_BACK;
}

void startJunction() {
  bool initIrL = isIrLeftOnLine() || irLeftLatched;
  bool initIrR = isIrRightOnLine() || irRightLatched;
  transitionToState(ST_JUNC_PROBE);
  jSeenL = (mask & LEFT_MASK) || initIrL;
  jSeenR = (mask & RIGHT_MASK) || initIrR;
  jChecker = false;
  jprobeBlankCount = 0;
  candCVote = 0; candDVote = 0; candSampleRow1 = 0;
  centeredFollowCount = 0;
  readEncoders(jprobeStartL, jprobeStartR);
  jprobeSyncDiff = jprobeStartL - jprobeStartR;
  resetJunctionIrLatch();
}

void startPivot(Turn turn) {
  if (turn == T_LEFT) {
    pivotDir = -1;
  } else if (turn == T_RIGHT) {
    pivotDir = 1;
  } else {
    pivotDir = uturnDir;
  }

  pivotPhase = 0;
  pivotClearCount = 0;
  pivotCaptureCount = 0;
  pivotBrakeStartMs = 0;
  transitionToState(ST_PIVOT);
}

void evaluateJunction() {
  if (jChecker) {
    transitionToState(ST_CHECKER);
    return;
  }

  if (stopAtFinish && strongCount >= 7) {
    transitionToState(ST_FINISH_BOX);
    return;
  }

  // Mission: the very next junction after Node C code is resolved by lane ANGLE, not junctionPolicy.
  // missionStage becomes MS_NORMAL inside startAngleScan(), so this fires exactly once.
  if (missionStage == MS_NODE_C_JUNCTION) {
    startAngleScan();
    return;
  }

  // Require true center-sensor continuation (S3/S4) so one-sided 90-deg turns don't exit straight
  bool straightStillExists = (mask & CENTER_MASK) && lineVisible;
  Turn selected = chooseTurn(jSeenL, straightStillExists, jSeenR);

  if (selected == T_STRAIGHT) {
    resumeFollow();
  } else {
    pendingTurn = selected;
    transitionToState(ST_JUNC_ALIGN);
  }
}

/* ============================================================
LOST-LINE RECOVERY (1.14.5.2 Logic + Non-Interfering White-Row1 Code Probe)
============================================================ */

bool isLineCentered() {
  if (!lineVisible) return false;
  bool centerSensors = (mask & (CENTER_MASK | (1 << 2) | (1 << 5)));
  return centerSensors && (abs(position - 3500) <= REACQUIRE_WINDOW);
}

bool isLineReacquired() {
  if (!lineVisible) return false;
  bool innerSensors = (mask & STRAIGHT_MASK);
  return innerSensors || (abs(position - 3500) < 1800);
}

// Line is visible AND close enough to center to hand control back to the PID without overshooting
bool isLineCaptured() {
  return lineVisible && (abs(position - 3500) <= CAPTURE_WINDOW);
}

// Shared in-place micro-capture step (ST_PIVOT phase 3 and ST_ANGLE_SCAN capture).
// overshootDir = spin direction used when the line is blind (back toward where it was overshot).
// Tolerates up to 3 blank ticks after a good tick so a single vis=0 flicker doesn't reverse the spin.
// Returns true once the line is settled in the capture window for 2 consecutive ticks.
bool microCaptureStep(int8_t overshootDir, uint8_t &capCount, uint8_t &blankCount) {
  if (isLineCaptured()) {
    blankCount = 0;
    stopMotors();
    if (++capCount >= 2) {
      capCount = 0;
      return true;
    }
  } else if (lineVisible) {
    blankCount = 0;
    capCount = 0;
    spin((position < 3500) ? -1 : 1, LOST_CAPTURE_PWM);
  } else {
    if (capCount > 0 && blankCount < 3) {
      blankCount++;
      stopMotors();
    } else {
      capCount = 0;
      spin(overshootDir, LOST_CAPTURE_PWM);
    }
  }
  return false;
}

void beginLostBrake(int8_t spinDirUsed) {
  stopMotors();
  brakeReturnDir = spinDirUsed;
  lostPhase = LP_BRAKE;
  lostCaptureCount = 0;
  stateTimer = millis();
}

void startLost(bool forceSearch) {
  // Capture the PID correction BEFORE transitionToState() zeroes pidOutputOut
  int16_t entryCorr = pidOutputOut;

  transitionToState(ST_LOST);
  lostEntryMs = millis();
  lostCaptureCount = 0;
  probedCodeEmitted = false;
  candCVote = 0; candDVote = 0; candSampleRow1 = 0;
  centeredFollowCount = 0;
  resetJunctionIrLatch();

  if (forceSearch) {
    lostDirection = uturnDir;
  } else if (lastPosition < 3300) {
    lostDirection = -1;
  } else if (lastPosition > 3700) {
    lostDirection = 1;
  } else {
    lostDirection = uturnDir;
  }

  if (lostStartValid) {
    gapProbeStartL = lostStartL;
    gapProbeStartR = lostStartR;
    lostStartValid = false;
  } else {
    readEncoders(gapProbeStartL, gapProbeStartR);
  }

  // Only probe straight ahead if line disappeared while centered and NOT already mid-turn.
  // forceSearch (after a U-turn / angle scan) skips the straight probe: the heading is not along the line.
  if (!forceSearch && abs(lastPosition - 3500) < 850 && abs(entryCorr) < 90) {
    gapProbeStartTicks = (gapProbeStartL + gapProbeStartR) / 2;
    gapProbeSyncDiff   = gapProbeStartL - gapProbeStartR;
    decodeTickOffset = 0;
    cVote = 0; dVote = 0; aVote = 0; bVote = 0;
    sampleCountRow1 = 0; sampleCountRow2 = 0;
    lostPhase = LP_GAP_PROBE;
  } else {
    lostPhase = LP_SEARCH1;
  }
}

void runLost() {
  uint32_t elapsed = millis() - stateTimer;

  if ((uint32_t)(millis() - lostEntryMs) > LOST_TOTAL_TIMEOUT_MS) {
    transitionToState(ST_STOP);
    return;
  }

  switch (lostPhase) {
    case LP_GAP_PROBE: {
      driveStraightEncoderSyncGuarded(alignSpeed, gapProbeSyncDiff, gapProbeStartL, gapProbeStartR);

      long cDist = calcEncoderTravel(gapProbeStartL, gapProbeStartR);

      // Early exit ONLY between Row 1 and Row 2 if a thin 2cm centered line reappears across a short (<3.5cm) gap
      if (cDist >= TICKS_GAP_ROW1_END && cDist < TICKS_GAP_ROW2_START && isCenterExitLine()) {
        resumeFollow();
        return;
      }

      // Midpoint-gated Row 1: C on Left, D on Right
      if (cDist < TICKS_GAP_ROW_3CM) {
        if (cDist >= TICKS_GAP_ROW1_START && cDist <= TICKS_GAP_ROW1_END) {
          if (decodeBitLeft())  cVote++;
          if (decodeBitRight()) dVote++;
          sampleCountRow1++;
        }
      }
      // Midpoint-gated Row 2: A on Left, B on Right (stop early if centered exit line is already reached)
      else if (cDist < TICKS_GAP_BLOCK_END && !(cDist >= TICKS_GAP_ROW2_START + 6 && isCenterExitLine())) {
        if (cDist >= TICKS_GAP_ROW2_START && cDist <= TICKS_GAP_ROW2_END) {
          if (decodeBitLeft())  aVote++;
          if (decodeBitRight()) bVote++;
          sampleCountRow2++;
        }
      }
      // Past block or exit line reached after Row 2: Emit decoded Row-1-white (C=0, D=0) 2x2 block
      else {
        uint8_t bitC = (sampleCountRow1 > 0 && cVote > (sampleCountRow1 / 2)) ? 1 : 0;
        uint8_t bitD = (sampleCountRow1 > 0 && dVote > (sampleCountRow1 / 2)) ? 1 : 0;
        uint8_t bitA = (sampleCountRow2 > 0 && aVote > (sampleCountRow2 / 2)) ? 1 : 0;
        uint8_t bitB = (sampleCountRow2 > 0 && bVote > (sampleCountRow2 / 2)) ? 1 : 0;

        bool exitLineSeen = isCenterExitLine() || isLineReacquired();

        if (!probedCodeEmitted && bitC == 0 && bitD == 0) {
          if (bitA || bitB) {
            probedCodeEmitted = true;
            if (paceLoopActive) {
              logActionF(F("[ACTION] PACE: gap code suppressed"));
            } else {
              emitDecodedCode(bitA, bitB, bitC, bitD, "Probed");
              missionHandleCode(bitA, bitB, bitC, bitD, true);
            }
          } else if (sampleCountRow1 > 0 && sampleCountRow2 > 0 && exitLineSeen) {
            // Emit 0000 (4 white spaces) only when centered exit line confirms a genuine ~6cm gap block
            probedCodeEmitted = true;
            if (paceLoopActive) {
              logActionF(F("[ACTION] PACE: 0000 suppressed"));
            } else {
              emitDecodedCode(0, 0, 0, 0, "Probed");
              // Mission pacing: arriving at 0000 too early starts a U-turn pacing loop
              if (missionHandleCode(0, 0, 0, 0, true)) {
                return;
              }
            }
          }
        }
        if (exitLineSeen) {
          resumeFollow();
          return;
        }
      }

      // Dead end / no line found after ~8 cm or 450 ms -> hand off to rotational search
      if (cDist >= (TICKS_GAP_BLOCK_END + 32) || elapsed > 450) {
        lostPhase = LP_SEARCH1;
        stateTimer = millis();
      }
      break;
    }

    case LP_COAST:
      driveStraight(LOST_COAST_PWM);
      if (isLineReacquired()) {
        resumeFollow();
      } else if (elapsed > 40) {
        lostPhase = LP_SEARCH1;
        stateTimer = millis();
      }
      break;

    case LP_SEARCH1:
      spin(lostDirection, searchSpeed);
      if (lineVisible) {
        beginLostBrake(lostDirection);
      } else if (elapsed > 380) {
        lostPhase = LP_SEARCH2;
        stateTimer = millis();
      }
      break;

    case LP_SEARCH2:
      spin(-lostDirection, searchSpeed);
      if (lineVisible) {
        beginLostBrake(-lostDirection);
      } else if (elapsed > 650) {
        lostPhase = LP_UTURN;
        stateTimer = millis();
      }
      break;

    case LP_UTURN:
      spin(uturnDir, uturnSpeed);
      if (elapsed > 50 && lineVisible) {
        beginLostBrake(uturnDir);
      } else if (elapsed > LOST_UTURN_TIMEOUT_MS) {
        transitionToState(ST_STOP);
      }
      break;

    case LP_BRAKE:
      // Active reverse brake pulse (22ms) + short-brake settle (to 36ms total) to kill rotational overshoot
      if (elapsed < 22) {
        spin(-brakeReturnDir, LOST_CAPTURE_PWM);
      } else if (elapsed < 36) {
        stopMotors();
      } else {
        if (isLineCaptured()) {
          resumeFollow();
          return;
        }
        lostPhase = LP_CAPTURE;
        captureDirection = lineVisible ? ((position < 3500) ? -1 : 1) : -brakeReturnDir;
        lostCaptureCount = 0;
        stateTimer = millis();
      }
      break;

    case LP_CAPTURE:
      if (isLineCaptured()) {
        stopMotors();
        if (++lostCaptureCount >= 2) {
          resumeFollow();
          return;
        }
      } else if (lineVisible) {
        lostCaptureCount = 0;
        captureDirection = (position < 3500) ? -1 : 1;
        spin(captureDirection, LOST_CAPTURE_PWM);
      } else {
        lostCaptureCount = 0;
        spin(captureDirection, LOST_CAPTURE_PWM);
      }

      if (elapsed > 450) {
        lostCaptureCount = 0;
        lostPhase = LP_SEARCH1;
        stateTimer = millis();
      }
      break;
  }
}

/* ============================================================
OBSTACLE AVOIDANCE U-TURN (From V1.15.4, Non-Interfering)
Also used by the mission pacing loop (reason "PACE_OUT" / "PACE_RETURN").
============================================================ */

void startUturn(const char* reason) {
  long lE = 0, rE = 0;
  readEncoders(lE, rE);
  uturnStartL = lE;
  uturnStartR = rE;
  resetJunctionIrLatch();
  codeCandActive = false;
  candCVote = 0; candDVote = 0; candSampleRow1 = 0;
  centeredFollowCount = 0;
  lostStartValid = false;

  if (strcmp(reason, "PACE_OUT") == 0)         uturnKind = UK_PACE_OUT;
  else if (strcmp(reason, "PACE_RETURN") == 0) uturnKind = UK_PACE_RETURN;
  else                                         uturnKind = UK_OBSTACLE;

  transitionToState(ST_UTURN);
  stateTimer = millis();
  lostCaptureCount = 0;
  uturnPhase = 0;
  pivotCaptureCount = 0;

#if DEBUG_SERIAL
  char utBuf[64];
  snprintf(utBuf, sizeof(utBuf), "[ACTION] U-Turn triggered: %s", reason);
  Serial.println(utBuf);
  Serial3.println(utBuf);
  lastSerial3BurstMs = millis();
#endif
}

// Called when a U-turn finishes its settle phase: updates pacing bookkeeping, then resumes FOLLOW
// ONLY if the line is visible. A blind exit goes to rotational LOST search instead of driving blind.
void finishUturn() {
  if (uturnKind == UK_PACE_OUT) {
    pacePhase = PACE_DRIVE_BACK;
    paceDriveStartMs = millis();
    logActionF(F("[ACTION] PACE: out U-turn done, driving back"));
  } else if (uturnKind == UK_PACE_RETURN) {
    paceLoopActive = false;
    pacePhase = PACE_IDLE;
    logActionF(F("[ACTION] PACE: return U-turn done, to 0000"));
  } else if (paceLoopActive && pacePhase == PACE_DRIVE_BACK) {
    // Obstacle U-turn during the drive-back already points the bot toward 0000 (speedGateStartMs kept)
    paceLoopActive = false;
    pacePhase = PACE_IDLE;
    logActionF(F("[ACTION] PACE: obstacle U-turn ends drive-back"));
  }

  if (lineVisible) {
    resumeFollow();
  } else {
    startLost(true);
  }
}

/* ============================================================
2x2 BINARY CODE DECODER (From V1.15.4, Non-Interfering)
============================================================ */

void startCodeDecoding(long preTicks, long syncDiff) {
  readEncoders(decodeStartL, decodeStartR);
  decodeStartTicks = (decodeStartL + decodeStartR) / 2;
  decodeSyncDiff   = syncDiff;
  transitionToState(ST_DECODE_CODE);
  decodePhase = 0;
  decodeTickOffset = preTicks;
  stateTimer = millis();
  if (preTicks > 0 && candSampleRow1 > 0) {
    cVote = candCVote;
    dVote = candDVote;
    sampleCountRow1 = candSampleRow1;
  } else {
    cVote = 0;
    dVote = 0;
    sampleCountRow1 = 0;
  }
  aVote = 0; bVote = 0;
  sampleCountRow2 = 0;
  candCVote = 0; candDVote = 0; candSampleRow1 = 0;
  resetJunctionIrLatch();
  codeCandActive = false;
  lostStartValid = false;

#if DEBUG_SERIAL
  Serial.println(F("[ACTION] Code Block Encountered! Starting Decode..."));
  Serial3.println(F("[ACTION] Code Block Encountered! Starting Decode..."));
  lastSerial3BurstMs = millis();
#endif
}

/* ============================================================
NODE C ANGLE SCAN (ST_ANGLE_SCAN)
Heading convention: angleDeg > 0 = clockwise (spin(+1): left wheel forward, right wheel reverse).
angleDeg = ((encL - scanStartL) - (encR - scanStartR)) / (2 * TICKS_PER_DEGREE)
============================================================ */

static int roundDeg(float v) {
  return (int)(v + ((v >= 0.0f) ? 0.5f : -0.5f));
}

float scanAngleDeg() {
  long lE = 0, rE = 0;
  readEncoders(lE, rE);
  return (float)((lE - scanStartL) - (rE - scanStartR)) / (2.0f * TICKS_PER_DEGREE);
}

void scanSpin(int8_t dir) {
  scanLastDir = dir;
  spin(dir, searchSpeed);
}

void beginScanCapture(uint32_t nowMs, bool braking) {
  scanPhase = 3;
  scanPhaseStartMs = nowMs;
  scanBrakeStartMs = braking ? nowMs : (uint32_t)(nowMs - 26UL); // skip brake if the robot never moved
  scanCaptureCount = 0;
  scanBlankCount = 0;
}

void beginScanFallback(uint32_t nowMs) {
  stopMotors();
  if (scanBestValid) {
    scanPhase = 2;
    scanPhaseStartMs = nowMs;
#if DEBUG_SERIAL
    char buf[80];
    snprintf(buf, sizeof(buf), "[ACTION] ANGLE_SCAN fallback: closest lane %d deg %s (err %d)",
             roundDeg(scanBestAngle), (scanBestAngle >= 0.0f) ? "CW" : "CCW", roundDeg(scanBestDiff));
    logAction(buf);
#endif
  } else {
    logActionF(F("[ACTION] ANGLE_SCAN: no lane found -> LOST"));
    startLost(true);
  }
}

void startAngleScan() {
  stopMotors();
  readEncoders(scanStartL, scanStartR);

  int16_t t = nodeCTargetAngleDeg;
  // Sweep is limited to +/-180 deg: a lane at T>180 deg one way is the same lane at 360-T the other way
  scanEffTarget = (float)((t > 180) ? (360 - t) : t);
  scanSweepLimit = scanEffTarget + ANGLE_SWEEP_EXTRA_DEG;
  if (scanSweepLimit > 180.0f) scanSweepLimit = 180.0f;

  scanPhase = 0;
  scanPhaseStartMs = millis();
  scanBrakeStartMs = 0;
  scanBestValid = false;
  scanBestDiff = 999.0f;
  scanBestAngle = 0.0f;
  scanLastDir = 1;
  scanCaptureCount = 0;
  scanBlankCount = 0;

  // The scan fires ONCE: all later junctions use the normal junctionPolicy
  missionStage = MS_NORMAL;

  resetJunctionIrLatch();
  codeCandActive = false;
  candCVote = 0; candDVote = 0; candSampleRow1 = 0;
  centeredFollowCount = 0;
  lostStartValid = false;
  transitionToState(ST_ANGLE_SCAN);

#if DEBUG_SERIAL
  char buf[80];
  snprintf(buf, sizeof(buf), "[ACTION] ANGLE_SCAN start: target=%ddeg eff=%ddeg sweep=%ddeg",
           (int)nodeCTargetAngleDeg, roundDeg(scanEffTarget), roundDeg(scanSweepLimit));
  logAction(buf);
#endif
}

void runAngleScan() {
  uint32_t nowMs = millis();

  if ((uint32_t)(nowMs - stateTimer) > ANGLE_SCAN_HARD_TIMEOUT_MS) {
    stopMotors();
    logActionF(F("[ACTION] ANGLE_SCAN hard timeout -> LOST"));
    startLost(true);
    return;
  }

  float angleDeg = scanAngleDeg();

  // ---- Phases 0 / 1: in-place sweep (CW first, then CCW back through 0 deg) ----
  if (scanPhase <= 1) {
    if (lineVisible && abs(position - 3500) <= 900) {
      float diff = fabs(fabs(angleDeg) - scanEffTarget);
      if (diff < scanBestDiff) {
        scanBestDiff = diff;
        scanBestAngle = angleDeg;
        scanBestValid = true;
      }
      if (diff <= ANGLE_MATCH_TOL_DEG) {
        stopMotors();
#if DEBUG_SERIAL
        char buf[80];
        snprintf(buf, sizeof(buf), "[ACTION] ANGLE_SCAN match: %d deg %s (target %d)",
                 roundDeg(angleDeg), (angleDeg >= 0.0f) ? "CW" : "CCW", (int)nodeCTargetAngleDeg);
        logAction(buf);
#endif
        beginScanCapture(nowMs, fabs(angleDeg) > 2.0f);
        return;
      }
    }

    if ((uint32_t)(nowMs - stateTimer) > ANGLE_SCAN_TIMEOUT_MS) {
      beginScanFallback(nowMs);
      return;
    }

    if (scanPhase == 0) {
      scanSpin(1);
      if (angleDeg >= scanSweepLimit) scanPhase = 1;
    } else {
      scanSpin(-1);
      if (angleDeg <= -scanSweepLimit) {
        beginScanFallback(nowMs);
        return;
      }
    }
    return;
  }

  // ---- Phase 2: sweep finished without an in-window match -> return to closest recorded lane ----
  if (scanPhase == 2) {
    float err = scanBestAngle - angleDeg;
    if (fabs(err) <= ANGLE_FALLBACK_TOL_DEG ||
        (uint32_t)(nowMs - scanPhaseStartMs) > ANGLE_FALLBACK_TIMEOUT_MS) {
      stopMotors();
      beginScanCapture(nowMs, true);
    } else {
      scanSpin((err > 0.0f) ? 1 : -1);
    }
    return;
  }

  // ---- Phase 3: brake + settle + micro-capture (same scheme as ST_PIVOT phase 3) ----
  uint32_t brakeElapsed = nowMs - scanBrakeStartMs;
  if (brakeElapsed < 14) {
    spin(-scanLastDir, LOST_CAPTURE_PWM);
  } else if (brakeElapsed < 26) {
    stopMotors();
  } else if (microCaptureStep(-scanLastDir, scanCaptureCount, scanBlankCount)) {
#if DEBUG_SERIAL
    char buf[64];
    snprintf(buf, sizeof(buf), "[ACTION] ANGLE_SCAN done at %d deg -> FOLLOW", roundDeg(angleDeg));
    logAction(buf);
#endif
    resumeFollow();
    return;
  }

  if ((uint32_t)(nowMs - scanPhaseStartMs) > ANGLE_CAPTURE_TIMEOUT_MS) {
    stopMotors();
    logActionF(F("[ACTION] ANGLE_SCAN capture timeout -> LOST"));
    startLost(true);
  }
}

/* ============================================================
SUPERVISOR LOOP (Exact 1.14.5.2 Line Follow + Non-Interfering 2x2 Guard)
============================================================ */

void processFollowState() {
  static uint32_t lostSince = 0;

  if (stopAtFinish && strongCount >= 7) {
    if (++finishCounter >= FINISH_CONFIRM) {
      lostSince = 0;
      lostStartValid = false;
      codeCandActive = false;
      candCVote = 0; candDVote = 0; candSampleRow1 = 0;
      transitionToState(ST_FINISH_BOX);
      return;
    }
  } else {
    finishCounter = 0;
  }

  bool leftBranch   = (mask & LEFT_MASK);
  bool rightBranch  = (mask & RIGHT_MASK);
  bool farLeftEdge  = (mask & (1 << 0));
  bool farRightEdge = (mask & (1 << 7));
  bool centerTrack  = (mask & CENTER_MASK);

  bool irL = isIrLeftOnLine();
  bool irR = isIrRightOnLine();

  bool cooldownElapsed = (uint32_t)(millis() - junctionCooldownStart) >= JUNC_COOLDOWN_MS;

  if (cooldownElapsed) {
    updateJunctionIrLatch(irL, irR);
  } else {
    resetJunctionIrLatch();
  }

  bool irTriggeredNow = irL || irR;
  bool irJunctionSeen = irLeftLatched || irRightLatched;

  // Abort code confirmation immediately if an outboard IR sees a perpendicular branch (90-deg turn / T)
  if (codeCandActive && (irLeftConfirmCount >= 2 || irRightConfirmCount >= 2 || irJunctionSeen)) {
    codeCandActive = false;
    candCVote = 0; candDVote = 0; candSampleRow1 = 0;
    lostSince = 0;
    lostStartValid = false;
    startJunction();
    return;
  }

  // 1. NON-INTERFERING 2x2 BINARY CODE BLOCK DETECTION (6x6 cm inside outboard IRs)
  //    Supports Row 1 = 11 (bothSidesWide) AND Row 1 = 10 / 01 (oneSideWide).
  //    V1.16.4: BOTH entry types now require entryAligned (>= 50 ms straight & centered driving).
  bool irBlockGuard = !irTriggeredNow && !irJunctionSeen;
  bool leftHalfWide  = isLeftHalfWideTrigger();
  bool rightHalfWide = isRightHalfWideTrigger();
  bool entryAligned  = codeCandActive ||
                       (centeredFollowCount >= CODE_ENTRY_CENTERED_TICKS &&
                        abs(prevFollowPos - 3500) <= 450 && abs(prevFollowCorr) < 55);
  bool bothSidesWide = cooldownElapsed && irBlockGuard && entryAligned &&
                       leftBranch && rightBranch && centerTrack && (activeCount >= 5);
  bool oneSideWide   = cooldownElapsed && irBlockGuard && entryAligned &&
                       (leftHalfWide ^ rightHalfWide);

  if (bothSidesWide || oneSideWide) {
    long lE = 0, rE = 0;
    readEncoders(lE, rE);
    long avgEnc = (lE + rE) / 2;

    if (!codeCandActive) {
      codeCandActive = true;
      codeCandStartTicks = avgEnc;
      codeCandStartL = lE;
      codeCandStartR = rE;
      codeCandSyncDiff = lE - rE;
      candCVote = 0;
      candDVote = 0;
      candSampleRow1 = 0;
    } else {
      long preTicks = calcEncoderTravel(codeCandStartL, codeCandStartR);
      if (preTicks >= TICKS_ROW1_START && preTicks <= TICKS_ROW1_END) {
        if (decodeBitLeft())  candCVote++;
        if (decodeBitRight()) candDVote++;
        candSampleRow1++;
      }
      if (preTicks >= TICKS_CODE_CONFIRM) {
        long syncDiff = codeCandSyncDiff;
        codeCandActive = false;
        lostSince = 0;
        lostStartValid = false;
        startCodeDecoding(preTicks, syncDiff);
        return;
      }
    }
    // Hold straight during code confirmation so half-blocks don't twist PID before DECODE
    driveStraightEncoderSyncGuarded(alignSpeed, codeCandSyncDiff, codeCandStartL, codeCandStartR);
    return;
  } else {
    codeCandActive = false;
    candCVote = 0;
    candDVote = 0;
    candSampleRow1 = 0;
  }

  // 2. JUNCTION DETECTION (paused while confirming a potential 2x2 code block)
  //    V1.16.4: QTR-only clause requires the line to be near center (rejects high-error curves).
  //    Outboard-IR clause is unchanged so genuine 90-deg turns / T-junctions still trigger immediately.
  bool branchCandidate = cooldownElapsed &&
    ((((farLeftEdge || farRightEdge) && centerTrack && activeCount >= 5 && abs(position - 3500) < 1400) ||
      (irTriggeredNow && centerTrack && activeCount >= 3 && abs(position - 3500) < 1600) ||
      (runs >= 2 && activeCount >= 5)));

  if (branchCandidate && !codeCandActive) {
    if (++junctionCounter >= JUNCTION_CONFIRM) {
      lostSince = 0;
      lostStartValid = false;
      codeCandActive = false;
      startJunction();
      return;
    }
  } else {
    junctionCounter = 0;
  }

  // 3. EXACT 1.14.5.2 CHECKER PATTERN DETECTION
  if (runs >= 2 && activeCount >= 4 && !leftBranch && !rightBranch) {
    if (++checkerCounter >= CHECKER_CONFIRM) {
      lostSince = 0;
      lostStartValid = false;
      codeCandActive = false;
      transitionToState(ST_CHECKER);
      return;
    }
  } else {
    checkerCounter = 0;
  }

  // 4. LOST LINE DETECTION (75ms for corners; 18ms when centered, latching exact gap-start encoders)
  if (!lineVisible) {
    centeredFollowCount = 0;
    if (lostSince == 0) {
      lostSince = millis();
      readEncoders(lostStartL, lostStartR);
      lostStartValid = true;
    }
    bool wasCentered = (abs(lastPosition - 3500) < 850) && (abs(pidOutputOut) < 90);
    uint32_t debounceLimit = wasCentered ? 18 : 75;

    if ((uint32_t)(millis() - lostSince) > debounceLimit) {
      lostSince = 0;
      codeCandActive = false;
      startLost();
      return;
    }
  } else {
    lostSince = 0;
    lostStartValid = false;
    followPID();
    prevFollowPos = position;
    prevFollowCorr = pidOutputOut;
    if (abs(position - 3500) <= 450 && abs(pidOutputOut) < 55) {
      if (centeredFollowCount < 255) centeredFollowCount++;
    } else {
      centeredFollowCount = 0;
    }
  }
}

void resumeFollow() {
  transitionToState(ST_FOLLOW);
  resetPID();
  junctionCounter = 0;
  checkerCounter = 0;
  finishCounter = 0;
  codeBlockCounter = 0;
  codeCandActive = false;
  candCVote = 0; candDVote = 0; candSampleRow1 = 0;
  prevFollowPos = 3500;
  prevFollowCorr = 0;
  centeredFollowCount = 0;
  lostStartValid = false;
  lostCaptureCount = 0;
  resetJunctionIrLatch();
  junctionCooldownStart = millis();
}

/* ============================================================
SETUP & CONFIG RECEIVER (24-Parameter $CFG from V1.15.4)
============================================================ */

void waitForConfigValues() {
  Serial.println(F("[CFG] Waiting for Single-Line Configuration from Serial3..."));
  Serial3.println(F("[CFG] Send $CFG,Kp,Ki,Kd,speedScale,spdStr,spdGnt,spdMed,spdShp,spdMin,spdPrb,spdAln,spdPiv,spdSch,trkMod,jncPol,stpFin,autSt,utrnDir,motLInv,motRInv,encLInv,encRInv,obsDist,autoSwp"));
  Serial3.flush();

  char cfgBuf[160];
  uint8_t cfgLen = 0;
  bool received = false;

  while (!received) {
    setupService();

    while (Serial3.available()) {
      char c = (char)Serial3.read();
      if (c == '\r') continue;

      if (c == '\n') {
        cfgBuf[cfgLen] = '\0';
        String line(cfgBuf);
        cfgLen = 0;
        line.trim();

        if (line.length() > 0) {
          Serial.print(F("[CFG] Received: "));
          Serial.println(line);
          Serial3.print(F("[CFG] Received: "));
          Serial3.flush();
          Serial3.println(line);
          Serial3.flush();
          delay(8);

          String data = line;
          if (data.startsWith(F("$CFG,")))         data = data.substring(5);
          else if (data.startsWith(F("CFG,")))     data = data.substring(4);
          else if (data.startsWith(F("$CONFIG,"))) data = data.substring(8);
          else if (data.startsWith(F("CONFIG,")))   data = data.substring(7);
          data.trim();

          int tokenIdx = 0;
          int startIdx = 0;

          while (startIdx < (int)data.length()) {
            int commaIdx = data.indexOf(',', startIdx);
            String token;
            if (commaIdx == -1) {
              token = data.substring(startIdx);
              startIdx = data.length();
            } else {
              token = data.substring(startIdx, commaIdx);
              startIdx = commaIdx + 1;
            }
            token.trim();

            if (token.length() > 0) {
              switch (tokenIdx) {
                case 0:  Kp = token.toInt() / 10000.0f; break;
                case 1:  Ki = token.toInt() / 10000.0f; break;
                case 2:  Kd = token.toInt() / 10000.0f; break;
                case 3:  speedScale = token.toInt() / 10000.0f; break;
                case 4:  baseSpeedStraight = token.toInt(); break;
                case 5:  baseSpeedGentleCurve = token.toInt(); break;
                case 6:  baseSpeedMediumCurve = token.toInt(); break;
                case 7:  baseSpeedSharpCurve = token.toInt(); break;
                case 8:  baseSpeedMinBase = token.toInt(); break;
                case 9:  baseProbeSpeed = token.toInt(); break;
                case 10: baseAlignSpeed = token.toInt(); break;
                case 11: basePivotSpeed = token.toInt(); break;
                case 12: baseSearchSpeed = token.toInt(); break;
                case 13: trackMode = token.toInt(); isWhiteLine = (trackMode == TRACK_WHITE_ON_BLACK); break;
                case 14: junctionPolicy = token.toInt(); break;
                case 15: stopAtFinish = token.toInt(); break;
                case 16: autoStart = token.toInt(); break;
                case 17: uturnDir = token.toInt(); break;
                case 18: leftInvert = token.toInt(); break;
                case 19: rightInvert = token.toInt(); break;
                case 20: encLeftInvert = token.toInt(); break;
                case 21: encRightInvert = token.toInt(); break;
                case 22: usObstacleDistCm = token.toInt(); break;
                case 23: autoCalSweep = token.toInt(); break;
              }
              tokenIdx++;
            }
          }

          if (tokenIdx >= 3) {
            applySpeedScale();
            received = true;

            Serial.println(F("[CFG] Configuration successfully loaded:"));
            Serial.print(F(" PID: Kp=")); Serial.print(Kp, 6);
            Serial.print(F(" Ki=")); Serial.print(Ki, 6);
            Serial.print(F(" Kd=")); Serial.println(Kd, 6);
            Serial.print(F(" Speed Scale=")); Serial.print(speedScale, 2);
            Serial.print(F(" | Scaled Straight=")); Serial.print(speedStraight);
            Serial.print(F(" | Scaled Min=")); Serial.println(speedMinBase);
            Serial.print(F(" | Obstacle Threshold=")); Serial.print(usObstacleDistCm); Serial.print(F("cm"));
            Serial.print(F(" | Auto Sweep Cal=")); Serial.println(autoCalSweep ? F("ENABLED") : F("DISABLED"));

            Serial3.println(F("[CFG] Configuration successfully loaded:"));
            Serial3.flush();
            delay(5);
            Serial3.print(F("[CFG] PID: Kp=")); Serial3.print(Kp, 6);
            Serial3.print(F(" Ki=")); Serial3.print(Ki, 6);
            Serial3.print(F(" Kd=")); Serial3.println(Kd, 6);
            Serial3.flush();
            delay(5);
            Serial3.print(F(" Speed Scale=")); Serial3.print(speedScale, 2);
            Serial3.print(F(" | Scaled Straight=")); Serial3.print(speedStraight);
            Serial3.print(F(" | Scaled Min=")); Serial3.println(speedMinBase);
            Serial3.flush();
            delay(5);
            Serial3.print(F("[CFG] Obstacle Threshold=")); Serial3.print(usObstacleDistCm); Serial3.print(F("cm"));
            Serial3.print(F(" | Auto Sweep Cal=")); Serial3.println(autoCalSweep ? F("ENABLED") : F("DISABLED"));
            Serial3.flush();
            delay(5);
            Serial3.println(F("[CFG] CONFIG_OK"));
            Serial3.flush();
            break;
          } else {
            Serial.println(F("[CFG] Warning: Less than 3 parameters received."));
            Serial3.println(F("[CFG] ERROR: Insufficient parameters."));
            Serial3.flush();
          }
        }
      } else if (cfgLen < sizeof(cfgBuf) - 1) {
        cfgBuf[cfgLen++] = c;
      }
    }
  }
}

void setup() {
  dataStreamActive = false;

  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

#if DEBUG_SERIAL
  Serial.begin(115200);
  Serial3.begin(115200);
  Serial3.setTimeout(50);

  Serial.println(F("[WIFI] Waiting for ESP 'CONNECTED' message (max 8s)..."));
  Serial3.println(F("[WIFI] Waiting for ESP 'CONNECTED' message..."));

  uint32_t espWaitStart = millis();
  while (true) {
    setupService();

    if (Serial3.available()) {
      String msg = Serial3.readStringUntil('\n');
      msg.trim();
      Serial.println("ESP says: " + msg);
      if (msg.indexOf("CONNECTED") != -1) {
        break;
      }
    }

    if (millis() - espWaitStart > 8000) {
      Serial.println(F("[WIFI] Timeout waiting for ESP. Continuing..."));
      Serial3.println(F("[WIFI] Timeout waiting for ESP. Continuing..."));
      break;
    }
  }

  Serial.println(F("\n=== UNIVERSAL QTR LINE FOLLOWER (V1.16.4 MEGA 2560) ==="));
  Serial3.println(F("\n=== UNIVERSAL QTR LINE FOLLOWER (V1.16.4 MEGA 2560) ==="));
#endif

  waitForConfigValues();

  pinMode(LEFT_PWM, OUTPUT);
  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_PWM, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);

  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  stopMotors();

  initEncoders();

  pinMode(IR_LEFT_PIN, IR_PIN_MODE);
  pinMode(IR_RIGHT_PIN, IR_PIN_MODE);

  pinMode(US_TRIG, OUTPUT);
  digitalWrite(US_TRIG, LOW);
  pinMode(US_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(US_ECHO), usEchoISR, CHANGE);

  ADCSRA = (ADCSRA & 0xF8) | 0x05;

  qtr.setTypeAnalog();
  qtr.setSensorPins(QTR_PINS, 8);
  qtr.setEmitterPin(EMITTER_PIN);
  qtr.setSamplesPerSensor(4);

  setupWait(300);
  setupWait(800);

  while (true) {
    qtr.resetCalibration();
    calibrateQTR();
    if (calStatus == CAL_OK) break;

    stopMotors();
    transitionToState(ST_STOP);
#if DEBUG_SERIAL
    Serial.println(F("[ERROR] Calibration failed! Retrying..."));
    Serial3.println(F("[ERROR] Calibration failed! Retrying..."));
#endif
    setupWait(500);
  }

  digitalWrite(LED_BUILTIN, HIGH);
  uint32_t syncTime = millis();

  {
    char syncBuf[32];
    snprintf(syncBuf, sizeof(syncBuf), "[SYNC] LED_ON,%lu", (unsigned long)syncTime);
    Serial.println(syncBuf);
    Serial3.println(syncBuf);
  }

#if DEBUG_SERIAL
  Serial.println(F("[AUTO] Starting in 2 seconds..."));
  Serial3.println(F("[AUTO] Starting in 2 seconds..."));
#endif
  setupWait(2000);

  if (!detectTrackType()) {
    stopMotors();
    transitionToState(ST_STOP);
#if DEBUG_SERIAL
    Serial.println(F("[ERROR] Automatic track detection failed!"));
    Serial3.println(F("[ERROR] Automatic track detection failed!"));
#endif
    while (true) {
      setupService();
      delay(1);
    }
  }

  readQTRLine();
  resetPID();
  resetEncoders();

  // Mission state machine starts at race start
  missionStage = MS_WAIT_FIRST_CODE;
  speedGateX = 0;
  speedGateTargetMs = 0;
  speedGateStartMs = 0;
  paceLoopActive = false;
  pacePhase = PACE_IDLE;
  paceDriveBackMs = 0;
  paceDriveStartMs = 0;
  nodeCTargetAngleDeg = 0;
  uturnKind = UK_OBSTACLE;

  junctionCooldownStart = millis() - JUNC_COOLDOWN_MS;
  transitionToState(ST_FOLLOW);
  lastLoopMicros = micros();

  // Stagger $POS (10Hz) and $DAT (5Hz) by 50ms to prevent concurrent TX bursts
  lastAllDataSendMs = millis();
  lastPosSendMs = lastAllDataSendMs - 50;
  dataStreamActive = true;

#if DEBUG_SERIAL
  Serial.println(F("[SYSTEM] Racing started. Telemetry active at 10Hz/5Hz."));
  Serial3.println(F("[SYSTEM] Racing started. Telemetry active at 10Hz/5Hz."));
  Serial.println(F("[ACTION] MISSION: stage WAIT_FIRST_CODE"));
  Serial3.println(F("[ACTION] MISSION: stage WAIT_FIRST_CODE"));
  lastSerial3BurstMs = millis();
#endif
}

/* ============================================================
MAIN LOOP
============================================================ */

void loop() {
  updateUltrasonic();

  uint32_t now = micros();
  if (now - lastLoopMicros < LOOP_INTERVAL_US) {
    return;
  }
  dt = (now - lastLoopMicros) * 1e-6f;
  dt = constrain(dt, 0.0010f, 0.0100f);
  lastLoopMicros = now;

  readQTRLine();
  updateBackground();

  // Ultrasonic Obstacle Check: active line following AND the straight LP_GAP_PROBE phase of LOST.
  // Deliberately NOT active in ST_UTURN / ST_PIVOT / ST_ANGLE_SCAN / rotational LP_SEARCH* phases
  // (the robot would re-trigger U-turns while spinning past the obstacle).
  if (dataStreamActive && (state == ST_FOLLOW || (state == ST_LOST && lostPhase == LP_GAP_PROBE))) {
    if (usObstacleDistCm > 0 && ultrasonicDistanceCm > 0 && ultrasonicDistanceCm <= usObstacleDistCm) {
      if (++obstacleConfirmCount >= 2) {
        obstacleConfirmCount = 0;
        startUturn("OBSTACLE");
      }
    } else {
      obstacleConfirmCount = 0;
    }
  }

  if (state != ST_FOLLOW && state != ST_CHECKER) {
    pidPTerm = 0.0f;
    pidITerm = 0.0f;
    pidDTerm = 0.0f;
    pidOutputOut = 0;
  }

  // ================= ACTION BLOCK =================
  switch (state) {
    case ST_FOLLOW:
      // Pacing loop: after the drive-back time elapses, U-turn again and head back toward 0000
      if (paceLoopActive && pacePhase == PACE_DRIVE_BACK &&
          (uint32_t)(millis() - paceDriveStartMs) >= paceDriveBackMs) {
        pacePhase = PACE_UTURN_RETURN;
        startUturn("PACE_RETURN");
        break;
      }
      processFollowState();
      break;

    case ST_DECODE_CODE: {
      if (millis() - stateTimer > 1200) {
        if (lineVisible) resumeFollow();
        else startLost();
        break;
      }

      // Closed-loop encoder-synchronized straight drive with single-encoder stall guard
      driveStraightEncoderSyncGuarded(alignSpeed, decodeSyncDiff, decodeStartL, decodeStartR);

      long distTicks = decodeTickOffset + calcEncoderTravel(decodeStartL, decodeStartR);

      // Rows 1 AND 2: abort to junction if either outboard IR latches (before any code is emitted).
      // An outboard IR hitting a curve/branch during Row 2 means this was never a real 6x6 code block.
      if (decodePhase <= 1) {
        updateJunctionIrLatch(isIrLeftOnLine(), isIrRightOnLine());
        if (irLeftLatched || irRightLatched) {
          startJunction();
          break;
        }
      }

      // Phase 0: Row 1 (C on Left, D on Right)
      if (decodePhase == 0) {
        if (distTicks < TICKS_ROW_3CM) {
          if (distTicks >= TICKS_ROW1_START && distTicks <= TICKS_ROW1_END) {
            if (decodeBitLeft())  cVote++;
            if (decodeBitRight()) dVote++;
            sampleCountRow1++;
          }
        } else {
          decodePhase = 1;
        }
      }
      // Phase 1: Row 2 (A on Left, B on Right) - stop early if centered exit line is already reached
      else if (decodePhase == 1) {
        bool exitLineReached = (distTicks >= TICKS_ROW2_START + 6) && isCenterExitLine();
        if (!exitLineReached && distTicks < TICKS_BLOCK_6CM) {
          if (distTicks >= TICKS_ROW2_START && distTicks <= TICKS_ROW2_END) {
            if (decodeBitLeft())  aVote++;
            if (decodeBitRight()) bVote++;
            sampleCountRow2++;
          }
        } else {
          uint8_t bitC = (sampleCountRow1 > 0 && cVote > (sampleCountRow1 / 2)) ? 1 : 0;
          uint8_t bitD = (sampleCountRow1 > 0 && dVote > (sampleCountRow1 / 2)) ? 1 : 0;
          uint8_t bitA = (sampleCountRow2 > 0 && aVote > (sampleCountRow2 / 2)) ? 1 : 0;
          uint8_t bitB = (sampleCountRow2 > 0 && bVote > (sampleCountRow2 / 2)) ? 1 : 0;

          if (paceLoopActive) {
            // Pacing loop: still drive through the block, but never emit / act on its code
            logActionF(F("[ACTION] PACE: block code suppressed"));
          } else {
            emitDecodedCode(bitA, bitB, bitC, bitD, "Decoded");
            missionHandleCode(bitA, bitB, bitC, bitD, false);
          }
          decodePhase = 2;
        }
      }
      // Phase 2: Exit Block - keep driving straight until inner line re-acquired
      else if (decodePhase == 2) {
        if (isCenterExitLine() || ((distTicks > TICKS_BLOCK_6CM + 6) && isLineReacquired())) {
          resumeFollow();
        } else if (distTicks > TICKS_BLOCK_6CM + 36 || (millis() - stateTimer > 1200)) {
          if (lineVisible) resumeFollow();
          else startLost();
        }
      }
      break;
    }

    case ST_UTURN: {
      uint32_t elapsed = millis() - stateTimer;
      long lL = 0, lR = 0;
      readEncoders(lL, lR);
      long spinTicks = (abs(lL - uturnStartL) + abs(lR - uturnStartR)) / 2;

      // Phase 0: Coarse Fast Spin (0 to ~120 deg)
      if (uturnPhase == 0) {
        spin(uturnDir, uturnSpeed);
        if (spinTicks >= TICKS_UTURN_BLIND || elapsed > 380) {
          uturnPhase = 1;
        }
      }
      // Phase 1: Search & Approach
      else if (uturnPhase == 1) {
        spin(uturnDir, pivotCaptureSpeed);
        bool lineNearCenter = lineVisible && (abs(position - 3500) <= 1200);

        if (lineNearCenter || spinTicks >= TICKS_UTURN_MAX) {
          stopMotors();
          uturnPhase = 2;
          pivotCaptureCount = 0;
          stateTimer = millis();
        }
      }
      // Phase 2: Settle on Line & Resume (FOLLOW only if the line is visible, otherwise LOST search)
      else if (uturnPhase == 2) {
        stopMotors();

        if (lineVisible && (abs(position - 3500) <= 1500)) {
          if (++pivotCaptureCount >= 3) {
            pivotCaptureCount = 0;
            finishUturn();
            break;
          }
        } else {
          pivotCaptureCount = 0;
        }

        if ((millis() - stateTimer) > 120) {
          finishUturn();
          break;
        }
      }

      if (elapsed > UTURN_TIMEOUT_MS && state == ST_UTURN) {
        transitionToState(ST_STOP);
      }
      break;
    }

    case ST_JUNC_PROBE: {
      driveStraightEncoderSyncGuarded(probeSpeed, jprobeSyncDiff, jprobeStartL, jprobeStartR);

      if ((mask & LEFT_MASK) || isIrLeftOnLine()) {
        jSeenL = true;
        jChecker = false;
      }

      if ((mask & RIGHT_MASK) || isIrRightOnLine()) {
        jSeenR = true;
        jChecker = false;
      }

      if (runs >= 2 && activeCount >= 4 && !jSeenL && !jSeenR) {
        jChecker = true;
      }

      long jDist = calcEncoderTravel(jprobeStartL, jprobeStartR);
      if (!lineVisible && jDist >= 12) {
        if (++jprobeBlankCount >= 2) {
          evaluateJunction();
          break;
        }
      } else {
        jprobeBlankCount = 0;
      }

      if (jDist >= TICKS_JUNC_PROBE_DIST || (millis() - stateTimer >= PROBE_MS)) {
        evaluateJunction();
      }
      break;
    }

    case ST_JUNC_ALIGN:
      driveStraight(alignSpeed);
      if (millis() - stateTimer >= ALIGN_MS) {
        startPivot(pendingTurn);
      }
      break;

    case ST_PIVOT: {
      uint32_t elapsed = millis() - stateTimer;
      bool centerCleared = !(mask & CENTER_MASK);

      if (pivotPhase == 0) {
        spin(pivotDir, pivotSpeed);
        if (centerCleared) {
          if (++pivotClearCount >= 2) {
            pivotClearCount = 0;
            pivotPhase = 1;
          }
        } else {
          pivotClearCount = 0;
        }
      } else if (pivotPhase == 1) {
        int spd = (lineVisible && abs(position - 3500) > 1200) ? max(pivotCaptureSpeed, LOST_CAPTURE_PWM) : pivotSpeed;
        spin(pivotDir, spd);
        if (isLineCentered() || (lineVisible && abs(position - 3500) <= 1200)) {
          stopMotors();
          pivotPhase = 2;
          pivotBrakeStartMs = millis();
          pivotCaptureCount = 0;
        }
      } else if (pivotPhase == 2) {
        uint32_t brakeElapsed = millis() - pivotBrakeStartMs;
        if (brakeElapsed < 14) {
          spin(-pivotDir, LOST_CAPTURE_PWM);
        } else if (brakeElapsed < 26) {
          stopMotors();
        } else {
          pivotPhase = 3;
          pivotCaptureCount = 0;
          pivotClearCount = 0; // reused as blank-tick counter in phase 3
        }
      } else {
        // Phase 3: relaxed exit (lineVisible && |pos-3500| <= 1000, 2 ticks) with single-flicker tolerance
        if (microCaptureStep(-pivotDir, pivotCaptureCount, pivotClearCount)) {
          resumeFollow();
        }
      }

      if (elapsed > PIVOT_TIMEOUT_MS && state == ST_PIVOT) {
        startLost();
      }
      break;
    }

    case ST_CHECKER: {
      static uint32_t checkerLostSince = 0;

      if (!lineVisible) {
        if (checkerLostSince == 0) {
          checkerLostSince = millis();
        }

        stopMotors();

        if ((uint32_t)(millis() - checkerLostSince) > 35) {
          checkerLostSince = 0;
          startLost();
        }
      } else {
        checkerLostSince = 0;
        followPID();

        if (runs == 1 && activeCount <= 4) {
          resumeFollow();
        } else if (millis() - stateTimer > 1200) {
          startLost();
        }
      }
      break;
    }

    case ST_FINISH_BOX:
      stopMotors();
      transitionToState(ST_STOP);
      break;

    case ST_LOST:
      runLost();
      break;

    case ST_ANGLE_SCAN:
      runAngleScan();
      break;

    case ST_STOP:
    default:
      stopMotors();
      break;
  }
  // ================= END ACTION BLOCK =================

  handleDataStreaming();
}
