/*
  CMU 24-101 | Four-ultrasonic 3-state Extended Kalman Filter
  Arduino Uno R3, no encoders or IMU.

  IMPORTANT BEFORE RUNNING:
   - All dimensions, calibration constants, mounting locations, and pin mappings
     below are EXAMPLES, not measured course-rig values.
   - The filter models ONLY a rectangular outer wall. It will be incorrect if
     shelves, packages, or other objects are inside a sonar beam. Add those
     obstacles to the ray-caster or skip those measurements.
   - This sketch does NOT drive motors. Call setMotorCommands(left, right) from
     your existing motor driver code immediately when changing motor commands.
     That ensures the prediction uses the SAME signed PWM command as hardware.
   - Four separate ultrasonic measurements are triggered sequentially.
   - Coordinates: x right, y up, theta counterclockwise from +x, meters/radians.
*/
#include <Arduino.h>
#include <math.h>

constexpr byte N = 4;
constexpr float PI_F = 3.14159265358979323846f;
constexpr float DEG2RAD = PI_F / 180.0f;

// ----- REPLACE WITH YOUR ACTUAL MEASURED WAREHOUSE DIMENSIONS (METERS) -----
constexpr float ROOM_W = 2.00f;  // example placeholder
constexpr float ROOM_H = 1.50f;  // example placeholder

// ----- REPLACE WITH YOUR INITIAL DOCKING POSE -----
constexpr float START_X = 0.25f;
constexpr float START_Y = 0.25f;
constexpr float START_THETA_DEG = 0.0f;

// ----- MEASURE ROBOT AND CALIBRATE THESE NUMBERS -----
constexpr float TRACK_WIDTH_M = 0.14f;       // left/right wheel center separation
constexpr float LEFT_MPS_AT_255 = 0.25f;      // signed left wheel speed at PWM 255
constexpr float RIGHT_MPS_AT_255 = 0.25f;     // signed right wheel speed at PWM 255

// Ultrasonic example wiring (change to match your motor shield/pins)
const byte trigPins[N] = {2, 4, 6, 8};
const byte echoPins[N] = {3, 5, 7, 9};

// Sensor mount in ROBOT frame: +x forward, +y left, measured from robot center.
// Sensor angles: front-left +30, front-right -30, left +90, right -90.
// Set sensor offsets after measuring your printed bracket / chassis.
const float sensorX[N] = {0.075f, 0.075f, 0.000f, 0.000f};
const float sensorY[N] = {0.030f,-0.030f, 0.045f,-0.045f};
const float sensorAngle[N] = {30*DEG2RAD,-30*DEG2RAD,
                               90*DEG2RAD,-90*DEG2RAD};

constexpr float MIN_RANGE_M = 0.04f;
constexpr float MAX_RANGE_M = 2.00f;
constexpr unsigned long ECHO_TIMEOUT_US = 14000UL; // ~2.4 m one-way range
constexpr unsigned long SONAR_GAP_MS = 12UL;       // increase if crosstalk persists
constexpr float SIGMA_RANGE_M = 0.05f;             // INITIAL GUESS: measure empirically
constexpr float GATE_SIGMA = 3.0f;                 // innovation gate

// If your real map includes shelves, set this false until you add them to raycast.
// Outer boundary raycast will otherwise match the wrong surface.
constexpr bool MAP_ASSUMES_NO_INTERIOR_OBSTACLES = true;

float state[3] = {START_X, START_Y, START_THETA_DEG*DEG2RAD};
float P[3][3] = {
  {0.03f*0.03f, 0, 0},
  {0, 0.03f*0.03f, 0},
  {0, 0, 0.10f*0.10f}
};
int leftCommand = 0;
int rightCommand = 0;
unsigned long lastUpdateMs = 0;
unsigned long accepted = 0, rejected = 0, timedOut = 0;

float wrapAngle(float a) {
  while (a > PI_F) a -= 2.0f * PI_F;
  while (a < -PI_F) a += 2.0f * PI_F;
  return a;
}

// Call whenever real motor PWM commands change. SIGN MATTERS.
void setMotorCommands(int signedLeftPwm, int signedRightPwm) {
  leftCommand = constrain(signedLeftPwm, -255, 255);
  rightCommand = constrain(signedRightPwm, -255, 255);
}

// Differential drive prediction with calibrated open-loop wheel-speed estimates.
void predict(float dt) {
  if (dt <= 0.0f) return;
  float vl = LEFT_MPS_AT_255 * leftCommand / 255.0f;
  float vr = RIGHT_MPS_AT_255 * rightCommand / 255.0f;
  float v = 0.5f * (vr + vl);
  float w = (vr - vl) / TRACK_WIDTH_M;
  float midTheta = state[2] + 0.5f*w*dt;
  float c = cosf(midTheta), s = sinf(midTheta);

  state[0] += v*c*dt;
  state[1] += v*s*dt;
  state[2] = wrapAngle(state[2] + w*dt);

  float F[3][3] = {{1,0,-v*s*dt}, {0,1,v*c*dt}, {0,0,1}};
  float FP[3][3] = {};
  float nextP[3][3] = {};
  for(byte i=0;i<3;i++) for(byte j=0;j<3;j++)
    for(byte k=0;k<3;k++) FP[i][j] += F[i][k] * P[k][j];
  for(byte i=0;i<3;i++) for(byte j=0;j<3;j++)
    for(byte k=0;k<3;k++) nextP[i][j] += FP[i][k] * F[j][k];

  // Heuristic uncertainties for unmeasured wheel motion. Tune with trials.
  float sigmaPos = 0.002f*sqrtf(dt) + 0.25f*fabsf(v)*dt;
  float sigmaYaw = 0.01f*sqrtf(dt) + 0.30f*fabsf(w)*dt;
  nextP[0][0] += sigmaPos*sigmaPos;
  nextP[1][1] += sigmaPos*sigmaPos;
  nextP[2][2] += sigmaYaw*sigmaYaw;
  for(byte i=0;i<3;i++) for(byte j=0;j<3;j++) P[i][j]=nextP[i][j];
}

// Ideal single-ray geometry. Measures ray intersection with rectangular walls.
// Returns NAN if outside map or no forward wall intersection.
float rangeModel(byte i, const float pose[3]) {
  float ct = cosf(pose[2]), st = sinf(pose[2]);
  float ox = pose[0] + ct*sensorX[i] - st*sensorY[i];
  float oy = pose[1] + st*sensorX[i] + ct*sensorY[i];
  float a = pose[2] + sensorAngle[i];
  float dx = cosf(a), dy = sinf(a);
  if (ox <= 0 || ox >= ROOM_W || oy <= 0 || oy >= ROOM_H) return NAN;

  float best = 1e9f;
  if (fabsf(dx)>1e-5f) {
    float t = ((dx>0 ? ROOM_W : 0.0f) - ox)/dx;
    if(t>0 && t<best) best=t;
  }
  if (fabsf(dy)>1e-5f) {
    float t = ((dy>0 ? ROOM_H : 0.0f) - oy)/dy;
    if(t>0 && t<best) best=t;
  }
  return best < 1e8f ? best : NAN;
}

// Scalar measurement EKF with numerical Jacobian and Joseph covariance update.
void updateRange(byte sensor, float measured) {
  if (!isfinite(measured) || measured<MIN_RANGE_M || measured>MAX_RANGE_M) {
    rejected++; return;
  }
  float expected = rangeModel(sensor, state);
  if (!isfinite(expected) || expected<MIN_RANGE_M || expected>MAX_RANGE_M) {
    rejected++; return;
  }
  float H[3];
  const float eps[3] = {0.001f,0.001f,0.002f};
  for (byte k=0;k<3;k++) {
    float plus[3] = {state[0],state[1],state[2]};
    float minus[3]= {state[0],state[1],state[2]};
    plus[k] += eps[k]; minus[k] -= eps[k];
    float zp = rangeModel(sensor, plus), zm = rangeModel(sensor, minus);
    if(!isfinite(zp) || !isfinite(zm)) {rejected++; return;}
    H[k] = (zp-zm)/(2.0f*eps[k]);
  }
  float PH[3] = {};
  for(byte i=0;i<3;i++) for(byte j=0;j<3;j++) PH[i]+=P[i][j]*H[j];
  float R = SIGMA_RANGE_M*SIGMA_RANGE_M;
  float S = R;
  for(byte i=0;i<3;i++) S += H[i]*PH[i];
  if(!isfinite(S) || S <= 1e-10f) {rejected++; return;}
  float innovation = measured-expected;
  if(fabsf(innovation)>GATE_SIGMA*sqrtf(S)) {rejected++; return;}
  float K[3];
  for(byte i=0;i<3;i++) K[i]=PH[i]/S;
  for(byte i=0;i<3;i++) state[i] += K[i]*innovation;
  state[2]=wrapAngle(state[2]);

  float A[3][3];
  for(byte i=0;i<3;i++) for(byte j=0;j<3;j++)
    A[i][j]=(i==j ? 1.0f:0.0f)-K[i]*H[j];
  float AP[3][3]={}; float newP[3][3]={};
  for(byte i=0;i<3;i++) for(byte j=0;j<3;j++)
    for(byte k=0;k<3;k++) AP[i][j]+=A[i][k]*P[k][j];
  for(byte i=0;i<3;i++) for(byte j=0;j<3;j++) {
    for(byte k=0;k<3;k++) newP[i][j]+=AP[i][k]*A[j][k];
    newP[i][j]+=K[i]*R*K[j];
  }
  for(byte i=0;i<3;i++) for(byte j=0;j<3;j++) P[i][j]=newP[i][j];
  accepted++;
}

float readUltrasonicMeters(byte i) {
  digitalWrite(trigPins[i], LOW); delayMicroseconds(3);
  digitalWrite(trigPins[i], HIGH);delayMicroseconds(10);
  digitalWrite(trigPins[i], LOW);
  unsigned long pulse = pulseIn(echoPins[i],HIGH,ECHO_TIMEOUT_US);
  if (pulse==0) {timedOut++;return NAN;}
  return (pulse * 0.000343f) * 0.5f; // speed of sound ~343m/s
}

void setup() {
  Serial.begin(115200);
  for(byte i=0;i<N;i++) {
    pinMode(trigPins[i],OUTPUT);
    pinMode(echoPins[i],INPUT);
    digitalWrite(trigPins[i],LOW);
  }
  setMotorCommands(0,0); // remains zero until your motor-control code updates it
  lastUpdateMs=millis();
  Serial.println(F("ms,x_m,y_m,heading_deg,sigma_x_m,sigma_y_m,accepted,rejected,timeouts"));
}

void loop() {
  // INTEGRATION POINT: run your existing nonblocking motor controller here;
  // it must call setMotorCommands(leftSignedPWM,rightSignedPWM) on changes.
  // DO NOT just update the EKF commands without commanding the actual motors.

  // Each sensor reading can block. Advance prediction before each sonar.
  for(byte i=0;i<N;i++) {
    unsigned long now=millis();
    float dt=(now-lastUpdateMs)*0.001f;
    lastUpdateMs=now;
    if(dt>0.5f) dt=0.5f;  // avoid large jump on serial pauses
    predict(dt);
    float z=readUltrasonicMeters(i);
    if(isfinite(z)) updateRange(i,z);
    delay(SONAR_GAP_MS);
  }
  Serial.print(millis());Serial.print(',');
  Serial.print(state[0],4);Serial.print(',');
  Serial.print(state[1],4);Serial.print(',');
  Serial.print(state[2]/DEG2RAD,2);Serial.print(',');
  Serial.print(sqrtf(fmaxf(0,P[0][0])),4);Serial.print(',');
  Serial.print(sqrtf(fmaxf(0,P[1][1])),4);Serial.print(',');
  Serial.print(accepted);Serial.print(',');
  Serial.print(rejected);Serial.print(',');
  Serial.println(timedOut);
}
