#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MotorShield.h>
#include <Adafruit_MCP3008.h>
#include <Adafruit_NeoPixel.h>
#include <bluefruit.h>
#include <BasicLinearAlgebra.h>
using namespace BLA;

Adafruit_MotorShield AFMS = Adafruit_MotorShield(); 
Adafruit_DCMotor* right_motor = AFMS.getMotor(1);
Adafruit_DCMotor* left_motor = AFMS.getMotor(2);
Adafruit_SSD1306 display = Adafruit_SSD1306(128, 32, &Wire);
Adafruit_MCP3008 adc;
Adafruit_NeoPixel state_pixel(1, PIN_NEOPIXEL, NEO_GRB + NEO_KHZ800);

// OTA DFU service
BLEDfu bledfu;

// Uart over BLE service
BLEUart bleuart;

// Function prototypes for packetparser.cpp
uint8_t readPacket (BLEUart *ble_uart, uint16_t timeout);
float   parsefloat (uint8_t* buffer);
int     parseshort (uint8_t* buffer);
void    printHex   (const uint8_t * data, const uint32_t numBytes);

// Packet buffer
extern uint8_t packetbuffer[];

#define RH_ENCODER_A 13
#define RH_ENCODER_B 12
#define LH_ENCODER_A 11
#define LH_ENCODER_B 10
#define BUTTON_A  9
#define BUTTON_B  6
//#define BUTTON_C  5  DO NOT USE.
#define MCP_3008_CS 5

// robot state
enum RobotState {
  GO_TO_GOAL,
  FOLLOW_WALL,
  AVOID_OBSTACLE,
  AVOID_OBSTACLE_AND_GO_TO_GOAL,
  STOPPED
};

enum FollowWallDirection {
  FOLLOW_WALL_LEFT,
  FOLLOW_WALL_RIGHT
};

RobotState robot_state = STOPPED;

float x = 0;
float y = 0;
float theta = 0;
float t = 0;
float dt = 0;

float at_goal_distance = 5;
float at_unsafe_distance = 10;
float at_obstacle_distance = 17;
float max_distance = 80;
float epsilon = 3;

float fw_distance = 20;
float fw_progress_point = 1000;
FollowWallDirection fw_direction = FOLLOW_WALL_LEFT;

long prev_right_ticks = 0;
long prev_left_ticks = 0;

// wheel encoder counts
volatile long right_count = 0;
volatile long left_count = 0;

// PID
float E_k = 0;
float e_k_prev = 0;


// robot characteristics
float R = 3.35; // diameter 68.5 mm.  R in feet 0.10991
float L = 14.923; // in cm.  5 7/8" = 0.47917 feet.
float ticks_per_rev = 3575.0855;
float cm_per_tick = 2*PI*R/ticks_per_rev;

// Measured from measureWheelSpeed
float motor_max_rps = 0.6703;    // right motors at 255.
float motor_min_rps = 0.0731;    // right motor at 50.  (lowest is left 0.0310 at 45; right 0.0368 at 34).
float motor_slope = 348.6960;   // use polyfit from matlab (x, y, 1)
long motor_intersect = 23.0365; // use polyfit from matlab (x, y, 1)

float vel_max = motor_max_rps * 2 * PI;
float vel_min = motor_min_rps * 2 * PI;

// Goal
float x_goal = 0;
float y_goal = 0;

// Sensors
const int num_sensors = 5;

BLA::Matrix<num_sensors,3> sensorGeometry = {-8.8900,  7.46125, PI/2,       // x = 5.5" - 2" (wheel) * 2.54 in cm | y = (5 7/8" / 2) * 2.54 in cm.
                                             -0.0000,  7.14375, PI/4,       // x = 2" - 2" (wheel) * 2.54 in cm | y = ((5 7/8" / 2) - 1/8) * 2.54 in cm.
                                              5.3975,  0.00000, 0,          // x= (2" + 1/8) * 2.54 in cm | y = 0
                                             -0.0000, -7.14375, -PI/4,
                                             -8.8900, -7.46125, -PI/2};

BLA::Matrix<num_sensors> sensorValue = {0, 0, 0, 0, 0};
BLA::Matrix<num_sensors> sensorDistance = {0, 0, 0, 0, 0};

BLA::Matrix<num_sensors, 2> sensorWorldPos = {0, 0,
                                              0, 0,
                                              0, 0,
                                              0, 0,
                                              0, 0};

const uint16_t sensor_readings = 2;
const uint16_t sensor_reading_delay = 10;
const uint16_t sensor_readings_rolling_average = 2; 

void setup() {
  Serial.begin(9600);
 
  // SSD1306_SWITCHCAPVCC = generate display voltage from 3.3V internally
  display.begin(SSD1306_SWITCHCAPVCC, 0x3C); // Address 0x3C for 128x32
  
  // Show image buffer on the display hardware.
  // Since the buffer is intialized with an Adafruit splashscreen
  // internally, this will display the splashscreen.
  display.display();
  delay(1000);
 
  // Clear the buffer.
  display.clearDisplay();
  display.display();
 
  pinMode(BUTTON_A, INPUT_PULLUP);
  pinMode(BUTTON_B, INPUT_PULLUP);
  //pinMode(BUTTON_C, INPUT_PULLUP);

  pinMode(RH_ENCODER_A, INPUT_PULLUP);
  pinMode(RH_ENCODER_B, INPUT_PULLUP);
  pinMode(LH_ENCODER_A, INPUT_PULLUP);
  pinMode(LH_ENCODER_B, INPUT_PULLUP);

  Bluefruit.begin();
  Bluefruit.setTxPower(4);    // Check bluefruit.h for supported values
  Bluefruit.setName("Robot");

  // To be consistent OTA DFU should be added first if it exists
  bledfu.begin();

  // Configure and start the BLE Uart service
  bleuart.begin();

  // Set up and start advertising
  startAdv();

  attachInterrupt(digitalPinToInterrupt(RH_ENCODER_A), rightEncoderEvent, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RH_ENCODER_B), rightEncoderEvent, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LH_ENCODER_A), leftEncoderEvent, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LH_ENCODER_B), leftEncoderEvent, CHANGE);
  
  // text display tests
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0,0);
  display.display(); // actually display all of the above

  AFMS.begin();
  adc.begin(MCP_3008_CS);
  state_pixel.begin();
}

void startAdv(void)
{
  // Advertising packet
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  
  // Include the BLE UART (AKA 'NUS') 128-bit UUID
  Bluefruit.Advertising.addService(bleuart);

  // Secondary Scan Response packet (optional)
  // Since there is no room for 'Name' in Advertising packet
  Bluefruit.ScanResponse.addName();

  /* Start Advertising
   * - Enable auto advertising if disconnected
   * - Interval:  fast mode = 20 ms, slow mode = 152.5 ms
   * - Timeout for fast mode is 30 seconds
   * - Start(timeout) with timeout = 0 will advertise forever (until connected)
   * 
   * For recommended advertising interval
   * https://developer.apple.com/library/content/qa/qa1931/_index.html   
   */
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);    // in unit of 0.625 ms
  Bluefruit.Advertising.setFastTimeout(30);      // number of seconds in fast mode
  Bluefruit.Advertising.start(0);                // 0 = Don't stop advertising after n seconds  
}

// Start Run.
void runGoal(float x_g, float y_g, boolean reset_position) { 
    if (reset_position == true) {
      Serial.println("resetting position");
      x = 0;
      y = 0;
      theta = 0;  
    }

    robot_state = GO_TO_GOAL;
    
    fw_progress_point = 1000;
    fw_direction = FOLLOW_WALL_LEFT;   
    
    prev_right_ticks = 0;
    prev_left_ticks = 0;
  
    right_count = 0;
    left_count = 0;

    E_k = 0;
    e_k_prev = 0;
    
    x_goal = x_g * 12 * 2.54; // cm
    y_goal = y_g * 12 * 2.54; // cm
    
    display.setCursor(0,0);
    display.clearDisplay();
    display.print("X = ");
    display.println(x_g);
    display.print("y = ");
    display.println(y_g);
    display.print("theta = ");
    display.println(theta);
    display.display();
    delay(3000);
    
    t = millis();
    dt = 0;
}

void updatePosition() {
  long right_ticks = right_count;
  long left_ticks = left_count;
  
  float d_right = (right_ticks - prev_right_ticks) * cm_per_tick;
  float d_left = (left_ticks - prev_left_ticks) * cm_per_tick;
  float d_center = (d_right + d_left)/2;
  float phi = (d_right - d_left)/L;

  float x_dt = d_center*cos(theta);
  float y_dt = d_center*sin(theta);
  float theta_dt = phi;

  x = x + x_dt;
  y = y + y_dt;
  float new_theta = theta + theta_dt;
  theta = atan2(sin(new_theta), cos(new_theta));

  prev_right_ticks = right_ticks;
  prev_left_ticks = left_ticks;
}

// Sensor Readings ==================
double approxRollingAverage (double avg, double new_sample) {
    avg -= avg / sensor_readings_rolling_average;
    avg += new_sample / sensor_readings_rolling_average;

    return avg;
}

float convert_to_cm_1080 (float value) {
  float cm = pow((value / 1023.0) * 3.3, -1.2045) * 27.728;

  if (cm > 80) {
    cm = 80;    // cap at 80... this is as far as the sensor should measure.  TODO CHANGE
  }
  return cm;
}

BLA::Matrix<3> rotate_translate(BLA::Matrix<3> p, float x_ref, float y_ref, float theta_ref) {
  BLA::Matrix<3,3> R = {cos(theta_ref), -sin(theta_ref), x_ref,
                        sin(theta_ref), cos(theta_ref), y_ref,
                        0, 0, 1};
  return R*p;
}

void updateSensorState() {
  for (int readingIx = 0; readingIx < sensor_readings; readingIx++) {
    for (int sensorIx = 0; sensorIx < num_sensors; sensorIx++) {
      sensorValue(sensorIx) = approxRollingAverage(sensorValue(sensorIx), adc.readADC(sensorIx));
      sensorDistance(sensorIx) = convert_to_cm_1080(sensorValue(sensorIx));
      if (sensorIx == 4) {
        sensorDistance(4) = 80;
      }
      //Serial << "sensor("<<sensorIx<<"): " << sensorDistance(sensorIx) << " | ";
      BLA::Matrix<3> sensorPos = {sensorDistance(sensorIx), 0, 1};
      float sensor_x = sensorGeometry(sensorIx, 0);
      float sensor_y = sensorGeometry(sensorIx, 1);
      float sensor_theta = sensorGeometry(sensorIx, 2);
      BLA::Matrix<3> sensorRobotPos = rotate_translate(sensorPos, sensor_x, sensor_y, sensor_theta);
      BLA::Matrix<3> worldPos = rotate_translate(sensorRobotPos, x, y, theta);
      sensorWorldPos(sensorIx, 0) = worldPos(0);
      sensorWorldPos(sensorIx, 1) = worldPos(1);
    }
    //Serial.println();
    delay(sensor_reading_delay);
  }
}

// Robot Mechanics
int sign(float val) {
 if (val < 0) return -1;
 return 1;
}

void uniToDiff(float v, float w, float* vr, float* vl) {
  // Speeds in radians per sec.
  *vr = (2*v+w*L)/(2*R);
  *vl = (2*v-w*L)/(2*R);
}

void diffToUni(float vel_r, float vel_l, float* v, float* w) {
  *v = R/2*(vel_r+vel_l);
  *w = R/L*(vel_r-vel_l);
}

void computeVelocitiesFromVector(BLA::Matrix<2> vector, float Kp, float* w, float dt) {
  float Ki = 0;
  float Kd = 0;
  float theta_goal = atan2(vector(1), vector(0));

  float e_k = theta_goal-theta;
  e_k = atan2(sin(e_k), cos(e_k));

  float e_P = e_k;

  float e_I = E_k + e_k*dt;

  float e_D = 0;
  if (dt != 0) {
    e_D = (e_k - e_k_prev)/dt;
  } 

  *w = Kp*e_P + Ki * e_I + Kd * e_D;

  E_k = e_I;
  e_k_prev = e_k;
}

void computeWheelVelocities (float v, float w, int* r_speed, int* l_speed) {
  float vel_r = 0;
  float vel_l = 0;
  
  if (abs(v) > 0) {    
    // 1. Limit v to be some value between the combined motors output to be vel_max and vel_min.
    //    Plug in vel_r = vel_max and vel_l = vel_max into diffToUni to get (R/2)*(2*vel_max) or R*vel_max
    //    Plug in vel_r = vel_min and vel_l = vel_min into diffToUni to get (R/2)*(2*vel_min) or R*vel_min
    float v_lim = max(min(abs(v), R*vel_max), R*vel_min);
    //if (v_lim != abs(v)) {
    //  Serial.print("Clip v = ");
    //  Serial.print(v);
    //  Serial.print(" to ");
    //  Serial.println(v_lim);
    //}

    // 2. Limit w to be some value between the combined motors output to be within vel_max and vel_min
    //    Plug in vel_r = vel_max and vel_l = vel_min into diffToUni to get R/L*(vel_max-vel_min).
    //    The minimum is simply 0.
    float w_lim = max(min(abs(w), (R/L)*(vel_max-vel_min)), 0);
    //if (w_lim != abs(w)) {
    //  Serial.print("Clip w = ");
    //  Serial.print(w);
    //  Serial.print(" to ");
    //  Serial.println(w_lim);
    //}
    
    // 3. With these clipped values, compute the right and left wheel velocities.
    float vel_r_d = 0;
    float vel_l_d = 0;
    uniToDiff(v_lim, w_lim, &vel_r_d, &vel_l_d);
    
    // 4. Take the max and min for any shifting and adjust.
    float vel_rl_max = max(vel_r_d, vel_l_d);
    float vel_rl_min = min(vel_r_d, vel_l_d);

    // 5. Shift vel_r and vel_l if they exceed max/min vel
    if (vel_rl_max > vel_max) {
        //Serial.print("Additional Shift down: vel_rl_max= ");
        //Serial.print(vel_rl_max);
        //Serial.print(" | vel_max= ");
        //Serial.println(vel_max);
        vel_r = vel_r_d - (vel_rl_max-vel_max);
        vel_l = vel_l_d - (vel_rl_max-vel_max);
    } else if (vel_rl_min < vel_min) {
        vel_r = vel_r_d + (vel_min-vel_rl_min);
        vel_l = vel_l_d + (vel_min-vel_rl_min);
        //Serial.println("Additional Shift up");
    } else {
        vel_r = vel_r_d;
        vel_l = vel_l_d;
    }
    
    // 6. Fix signs (Always either both positive or negative)
    float v_shift = 0;
    float w_shift = 0;
    diffToUni(vel_r, vel_l, &v_shift, &w_shift);
    
    v = sign(v)*v_shift;
    w = sign(w)*w_shift;
  } else {
    // Robot is stationary, so we can either not rotate, or
    // rotate with some minimum/maximum angular velocity
    float w_min = R/L*(2*vel_min);
    float w_max = R/L*(2*vel_max);
    
    if (abs(w) > w_min) {
        w = sign(w)*max(min(abs(w), w_max), w_min);
    } else {
        w = 0;
    }
  }
  
  uniToDiff(v, w, &vel_r, &vel_l);

  // Double check motor velocities are within safe range.
  float vel_r_safe = max(min(abs(vel_r), vel_max), vel_min);
  float vel_l_safe = max(min(abs(vel_l), vel_max), vel_min);

  //if (abs(vel_r) != vel_r_safe) {
  //  Serial.print("vel_r is outside of safe: ");
  //  Serial.println(vel_r);
  //}

  //if (abs(vel_l) != vel_l_safe) {
  //  Serial.print("vel_l is outside of safe: ");
  //  Serial.println(vel_l);
  //}

  // Convert to motor speed.
  float r_speed_calc = floor(((vel_r_safe / (2 * PI)) * motor_slope) + motor_intersect);
  float l_speed_calc = floor(((vel_l_safe / (2 * PI)) * motor_slope) + motor_intersect);

  long r_speed_safe = max(min(abs(r_speed_calc), 255), 50);
  long l_speed_safe = max(min(abs(l_speed_calc), 255), 50);

  //if (r_speed_calc != r_speed_safe) {
  //  Serial.print("r_speed is outside of safe: ");
  //  Serial.println(r_speed_calc);
  //}

  //if (l_speed_calc != l_speed_safe) {
  //  Serial.print("l_speed is outside of safe: ");
  //  Serial.println(l_speed_calc);
  //}

  *r_speed = sign(vel_r)*r_speed_safe;
  *l_speed = sign(vel_l)*l_speed_safe;
}

// Behaviors
BLA::Matrix<2> computeGoToGoal() {
  return BLA::Matrix<2> {x_goal - x, y_goal - y};
}

BLA::Matrix<2> computeAvoidObstacle() {
  BLA::Matrix<num_sensors> sensorGain = {1, 1, 0.5, 1, 1};
  float u_x = 0;
  float u_y = 0;

  for (int sensorIx = 0; sensorIx < num_sensors; sensorIx++) {
    u_x += (sensorWorldPos(sensorIx, 0) - x) * sensorGain(sensorIx);
    u_y += (sensorWorldPos(sensorIx, 1) - y) * sensorGain(sensorIx);
  }

  return BLA::Matrix<2> {u_x, u_y };
}

float norm(BLA::Matrix<2> matrix) {
  return sqrt(pow(matrix(0), 2) + pow(matrix(1), 2));
}

void selectFollowWallPoints(FollowWallDirection fwDirection, int* p1Ix, int* p2Ix);
void selectFollowWallPoints(FollowWallDirection fwDirection, int* p1Ix, int* p2Ix) { 
  int centerSensitivity = 20; 
  int sortedDistances[3];
  if (fwDirection == FOLLOW_WALL_LEFT) {
    sortedDistances[0] = 0;
    sortedDistances[1] = 1;
    sortedDistances[2] = 2;
  } else {
    sortedDistances[0] = 4;
    sortedDistances[1] = 3;
    sortedDistances[2] = 2;
  }

  float tempDistance = sensorDistance(2);
  if (sensorDistance(2) > centerSensitivity) {
    sensorDistance(2) = max_distance;
  }
 
  int sensors = 3;
  boolean sorted = false;
  while (!sorted) {
    sorted = true;
    for (int sensorIx = 0; sensorIx < sensors-1; sensorIx++) {
      if (sensorDistance(sortedDistances[sensorIx]) > sensorDistance(sortedDistances[sensorIx+1])) {
        int swap = sortedDistances[sensorIx];
        sortedDistances[sensorIx] = sortedDistances[sensorIx+1];
        sortedDistances[sensorIx+1] = swap;
        sorted = false;
      }
    }    
  }

  // P2 must be "in front" of P1 on the robot.
  if (fwDirection == FOLLOW_WALL_LEFT) {
    if(sortedDistances[0] > sortedDistances[1]) {
        *p1Ix = sortedDistances[1];
        *p2Ix = sortedDistances[0];
    }
    else {
        *p1Ix = sortedDistances[0];
        *p2Ix = sortedDistances[1];
    }
  } else {
    if(sortedDistances[0] < sortedDistances[1]) {
        *p1Ix = sortedDistances[1];
        *p2Ix = sortedDistances[0];
    }
    else {
        *p1Ix = sortedDistances[0];
        *p2Ix = sortedDistances[1];
    }
  }  
  sensorDistance(2) = tempDistance;
}

boolean isSlidingMode (FollowWallDirection fwDirection, BLA::Matrix<2> u_gtg, BLA::Matrix<2> u_ao);
boolean isSlidingMode (FollowWallDirection fwDirection, BLA::Matrix<2> u_gtg, BLA::Matrix<2> u_ao) {
  boolean sliding = false;
  int p1Ix, p2Ix;
  selectFollowWallPoints(fwDirection, &p1Ix, &p2Ix);

  BLA::Matrix<2> p1 = { sensorWorldPos(p1Ix, 0), sensorWorldPos(p1Ix, 1) };
  BLA::Matrix<2> p2 = { sensorWorldPos(p2Ix, 0), sensorWorldPos(p2Ix, 1) };


  BLA::Matrix<2> u_fw_t = p2-p1;
  float theta_fw = atan2(u_fw_t(1), u_fw_t(0));

  BLA::Matrix<2> u_fw = { x + cos(theta_fw), y+sin(theta_fw) };

  float sigma1 = (u_ao(0)*u_fw(1) - u_ao(1)*u_fw(0))/(u_ao(0)*u_gtg(1) - u_ao(1)*u_gtg(0));
  float sigma2 = (u_fw(0)*u_gtg(1) - u_fw(1)*u_gtg(0))/(u_ao(0)*u_gtg(1) - u_ao(1)*u_gtg(0));

  if (sigma1 > 0 && sigma2 > 0) {
    sliding = true;
  }

  return sliding;
}

BLA::Matrix<2> computeFollowWall(FollowWallDirection fwDirection);
BLA::Matrix<2> computeFollowWall(FollowWallDirection fwDirection) {
  int p1Ix, p2Ix;
  selectFollowWallPoints(fwDirection, &p1Ix, &p2Ix);
  
  BLA::Matrix<2> p1 = { sensorWorldPos(p1Ix, 0), sensorWorldPos(p1Ix, 1) };
  BLA::Matrix<2> p2 = { sensorWorldPos(p2Ix, 0), sensorWorldPos(p2Ix, 1) };
  
  // 1. Compute u_fw_t: follow wall tangental, and normalize u_fw_tp.
  BLA::Matrix<2> u_fw_t = p2-p1;
  BLA::Matrix<2> u_fw_tp = u_fw_t/norm(u_fw_t);

  // 2. Pick a point on the follow wall vector (for ease, just choose p1, but could also pick p2).
  //    Pick a point on the robot in the world.
  //    Compute a vector that points from the robot to the closest point on the wall.
  //    This is u_fw_p or follow wall perpendicular, and normalize u_fw_pp
  BLA::Matrix<2> u_a = p1;
  BLA::Matrix<2> u_p = { x, y };

  BLA::Matrix<2> u_fw_p = (u_a-u_p)-(u_fw_tp*(~(u_a-u_p)*u_fw_tp)) ;
  BLA::Matrix<2> u_fw_pp = u_fw_p/norm(u_fw_p);

  // 3. Find a vector that goes in the opposite direction and multiple by the follow wall distance. 
  BLA::Matrix<2> u_fw = (u_fw_tp*fw_distance)+(u_fw_p-u_fw_pp*fw_distance);
    
  return u_fw;
}

// Gates
boolean isAtGoal() {
  BLA::Matrix<2> toGoal { x - x_goal, y - y_goal };
  return norm(toGoal) < at_goal_distance;
}

float minSensorDistance() {
  float minDistance = max_distance;
    for (int sensorIx = 0; sensorIx < num_sensors; sensorIx++) {
    if (sensorDistance(sensorIx) < minDistance) {
      minDistance = sensorDistance(sensorIx);
    }
  }
  return minDistance;  
}

void setProgressPoint() {
  BLA::Matrix<2> toGoal = { x - x_goal, y - y_goal };
  fw_progress_point = min(norm(toGoal), fw_progress_point);
}

boolean hasMadeProgress() {
  BLA::Matrix<2> toGoal = { x - x_goal, y - y_goal };
  return norm(toGoal) < (fw_progress_point - epsilon);
}

// Main Loop
void loop() {
  // put your main code here, to run repeatedly:
  if(!digitalRead(BUTTON_A)) {
    runGoal(8, 0, true);
  }
  if(!digitalRead(BUTTON_B)) {
      robot_state = STOPPED;
      right_motor->run(RELEASE);
      left_motor->run(RELEASE);
      state_pixel.setPixelColor(0, state_pixel.Color(5, 0, 5)); // PURPLE
  }

  if (robot_state != STOPPED) {
    updatePosition();
    updateSensorState();

    if (!isAtGoal()) {
      float min_distance = minSensorDistance();
      
      BLA::Matrix<2> u_gtg = computeGoToGoal();
      BLA::Matrix<2> u_ao = computeAvoidObstacle(); 
      BLA::Matrix<2> u_fw_l = computeFollowWall(FOLLOW_WALL_LEFT);
      BLA::Matrix<2> u_fw_r = computeFollowWall(FOLLOW_WALL_RIGHT);
      BLA::Matrix<2> u_gtg_ao = (u_ao*0.3)+(u_gtg*0.7);

      if (robot_state == GO_TO_GOAL) {
        if (min_distance <= at_unsafe_distance) {
          robot_state = AVOID_OBSTACLE;
        } else if (min_distance <= at_obstacle_distance) {
          robot_state = FOLLOW_WALL;
          fw_direction = FOLLOW_WALL_LEFT;
          setProgressPoint();
          if (isSlidingMode (FOLLOW_WALL_LEFT, u_gtg, u_ao)) {
            fw_direction = FOLLOW_WALL_LEFT;
          } else if (isSlidingMode (FOLLOW_WALL_RIGHT, u_gtg, u_ao)) {
            fw_direction = FOLLOW_WALL_RIGHT;
          } 
        }
      } else if (robot_state == FOLLOW_WALL) {
        boolean stillSliding = isSlidingMode(fw_direction, u_gtg, u_ao);
        if (!stillSliding && hasMadeProgress() && min_distance >= at_obstacle_distance) {
          robot_state = AVOID_OBSTACLE_AND_GO_TO_GOAL;
        }
      } else {
        if (min_distance < at_unsafe_distance) {
          robot_state = AVOID_OBSTACLE;
        } else if (min_distance < at_obstacle_distance+epsilon) {
          robot_state = AVOID_OBSTACLE_AND_GO_TO_GOAL;
        } else {
          robot_state = GO_TO_GOAL;
        }      
      }

      float Kp = 0;
      float v = 0.0;
      BLA::Matrix<2> vector;
      switch (robot_state) {
        case GO_TO_GOAL: {
          Kp = 2;
          v = 12.0;
          vector = u_gtg; 
          state_pixel.setPixelColor(0, state_pixel.Color(0, 5, 0)); // GREEN
          break;
        }
        case FOLLOW_WALL: {
          Kp = 1.2;
          v = 12.0;
          if (fw_direction == FOLLOW_WALL_LEFT) {
            vector = u_fw_l;
            state_pixel.setPixelColor(0, state_pixel.Color(5, 5, 0)); // YELLOW
          } else {
            vector = u_fw_r;
            state_pixel.setPixelColor(0, state_pixel.Color(0, 0, 5)); // BLUE
          }
          break;
        }
        case AVOID_OBSTACLE_AND_GO_TO_GOAL: {
          Kp = 3;
          v = 10.0;
          vector = u_gtg_ao; 
          state_pixel.setPixelColor(0, state_pixel.Color(10, 5, 0)); // ORANGE
          break;
        }
        case AVOID_OBSTACLE: {
          Kp = 3;
          v = 5.0;
          vector = u_ao; 
          state_pixel.setPixelColor(0, state_pixel.Color(5, 0, 0)); // RED
          break;
        }
        default: {
          //Serial.println("WHAT THE HELL");
        }
      }
      
      // Convert vector to linear and angular velocities using PID.
      float w = 0;
      computeVelocitiesFromVector(vector, Kp, &w, dt);

      // Compute wheel velocities.
      int r_speed = 0;
      int l_speed = 0;
      computeWheelVelocities(v, w, &r_speed, &l_speed);
      right_motor->setSpeed(abs(r_speed));
      left_motor->setSpeed(abs(l_speed));

      // Run motors at desired speeds for 30 ms, then repeat.
      if (r_speed >= 0) {
        right_motor->run(FORWARD);
      } else {
        right_motor->run(BACKWARD);
      }
      
      if (l_speed >= 0) {
        left_motor->run(FORWARD);
      } else {
        left_motor->run(BACKWARD);
      }
  
      //delay(15);  updateSensorState provides the delay by taking multiple readings at fixed intervals.
      dt = (millis() - t) / 1000.0; // in milliseconds.
      t = millis();
    } else {
      robot_state = STOPPED;
      right_motor->run(RELEASE);
      left_motor->run(RELEASE);
      state_pixel.setPixelColor(0, state_pixel.Color(5, 0, 5)); // PURPLE
    }
  } else {
      x_goal = 10;
      y_goal = 0;
      updateSensorState();
      BLA::Matrix<2> u_gtg = computeGoToGoal();
      float theta_gtg = atan2(u_gtg(1), u_gtg(0)) * 180 / PI;
      BLA::Matrix<2> u_ao = computeAvoidObstacle();
      float theta_ao = atan2(u_ao(1), u_ao(0)) * 180 / PI;
      BLA::Matrix<2> u_fw_l = computeFollowWall(FOLLOW_WALL_LEFT);
      float theta_fw_l = atan2(u_fw_l(1), u_fw_l(0)) * 180 / PI;
      BLA::Matrix<2> u_fw_r = computeFollowWall(FOLLOW_WALL_RIGHT);
      float theta_fw_r = atan2(u_fw_r(1), u_fw_r(0)) * 180 / PI;
      boolean isSlidingLeft = isSlidingMode (FOLLOW_WALL_LEFT, u_gtg, u_ao);
      boolean isSlidingRight = isSlidingMode (FOLLOW_WALL_RIGHT, u_gtg, u_ao);

      Serial << "gtg = " << theta_gtg << " | ao = " << theta_ao << " | fw_l = " << theta_fw_l << " | fw_r = " << theta_fw_r << " | slidingLeft = " << isSlidingLeft << " | slidingRight = " << isSlidingRight << "\n";
      
      // Wait for new data to arrive
      uint8_t len = readPacket(&bleuart, 500);
      if (len != 0) {
        // Goal
        if (packetbuffer[1] == 'G') {
          short x, y, reset_position, avoid_obstacles;
          x = parseshort(packetbuffer+2);
          y = parseshort(packetbuffer+4);
          reset_position = parseshort(packetbuffer+6);
          avoid_obstacles = parseshort(packetbuffer+8);
          float velocity = parsefloat(packetbuffer+10);
          Serial.print("Goal\t");
          Serial.print(x); Serial.print('\t');
          Serial.print(y); Serial.print('\t');
          Serial.print(reset_position); Serial.print('\t');
          Serial.print(avoid_obstacles); Serial.print('\t');
          Serial.print(velocity,4); Serial.print("\t");
          runGoal(x, y, (reset_position == 1));
        }
      }
      state_pixel.setPixelColor(0, state_pixel.Color(5, 0, 5)); // PURPLE
    }
    state_pixel.show();
    display.setCursor(0,0);
    display.clearDisplay();
    display.print("x: ");
    display.println(x/12/2.54);
    display.print("y: ");
    display.println(y/12/2.54); 
    display.print("theta: ");
    display.println(theta);  
    display.display();
}

// Interrupt Service Routines
void leftEncoderEvent() {
  static uint8_t encoder_value = 0;
  static int8_t lookup_table[] = {0,-1,1,0,1,0,0,-1,-1,0,0,1,0,1,-1,0};

  encoder_value = encoder_value << 2;
  encoder_value = encoder_value | (digitalRead(LH_ENCODER_A)<<1) | digitalRead(LH_ENCODER_B);
  encoder_value = encoder_value & 0b1111;

  left_count = left_count + lookup_table[encoder_value];
}

void rightEncoderEvent() {
  static uint8_t encoder_value = 0;
  static int8_t lookup_table[] = {0,-1,1,0,1,0,0,-1,-1,0,0,1,0,1,-1,0};

  encoder_value = encoder_value << 2;
  encoder_value = encoder_value | (digitalRead(RH_ENCODER_A)<<1) | digitalRead(RH_ENCODER_B);
  encoder_value = encoder_value & 0b1111;

  right_count = right_count - lookup_table[encoder_value];
}

// Diagnostics
void measureWheelSpeed(Adafruit_DCMotor* motor, volatile long* counter) {
  // Spin left motor to get wheel encoder calibrated.
  motor->setSpeed(128);
  motor->run(FORWARD);
  delay(1000);
  motor->run(RELEASE);
  delay(100);

  // Spin and increment until we see some movement (measured in left_count > 0).
  Serial.println();
  Serial.print("[");
  for (uint16_t speedIx = 5; speedIx <= 255; speedIx+=5) {
    *counter = 0;
    motor->setSpeed(speedIx);
    motor->run(FORWARD);
    t = millis();
    delay(1000);
    motor->run(RELEASE);
    dt = (millis()-t)/1000.0;

    float computed_speed = *counter / ticks_per_rev / dt;
    Serial.print(computed_speed, 4);
    if (speedIx != 255) {
      Serial.print(", ");
    }
  }
  Serial.println("]");
}
