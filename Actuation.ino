
//Micontroller device is NodeMCU-32S, Actuation code for service Robot Anika
//Author: Jonathan Leonard Crespo Eslava
//2026/12/31
#include <Wire.h>  //enable I2C Communication
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <map>
#include <string>
//#include <utility/imumaths.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <Adafruit_VL53L0X.h>

//-----------------------
// Define the pins to use
//-----------------------
constexpr PROGMEM uint8_t IN1{ 27 };         // Input#2 pin for direction motor B
constexpr PROGMEM uint8_t IN2{ 26 };         // Input#1 pin for direction motor B
constexpr PROGMEM uint8_t IN3{ 25 };         // Input#2 pin for direction motor A
constexpr PROGMEM uint8_t IN4{ 33 };         // Input#1 pin for direction motor A
constexpr PROGMEM uint8_t EN1{ 32 };         // PWM pin for speed control, EN1 motor A
constexpr PROGMEM uint8_t EN2{ 23 };         // PWM pin for speed control, EN2 motor B
constexpr PROGMEM uint8_t INT_PIN_LE{ 14 };  // Interrupt pin for LEFT Encoder DAGU SR030 Simple encoder Kit
constexpr PROGMEM uint8_t INT_PIN_RE{ 13 };  // Interrupt pin for RIGHT Encoder DAGU SR030 Simple encoder Kit
constexpr PROGMEM uint8_t XSHUT_PINS[] = {15, 16, 19}; //XSHUT pins for tof sensors address change
constexpr PROGMEM uint8_t SIG_PIN{   };       // Output pin for Solenoid
// pins 21-22 correspond to I2C SDA,SCL 
//-----------------------
//Declare constants at compile time
//-----------------------
//derived by manual tunning
constexpr PROGMEM float K_P_LIN{ 3 };
constexpr PROGMEM float K_P_ROT_IMU{ 1.7 };
constexpr PROGMEM float K_D_ROT_IMU{ 0.05 };

constexpr PROGMEM uint16_t MAX_PWM{ 255 };
constexpr PROGMEM uint8_t MIN_PWM{ 150 };
constexpr PROGMEM uint8_t MAX_CORR{ 150 };
constexpr PROGMEM float MAX_ANGLE{ 360.0f }; // degrees
constexpr PROGMEM float MAX_DIST{ 80.0f }; //in cm
constexpr PROGMEM uint8_t MAX_ATTEMPTS{ 10 }; //in cm


// 1tick/cm equal to 2*PI*R/8 ,where are is 3.25 cm radius of the wheel and 8 is the encoder ticks per wheel rev
constexpr PROGMEM float MIN_RESOLUTION_LIN{ 2.5525f };  
constexpr PROGMEM uint8_t ERROR_STEPS{ 1 };
constexpr PROGMEM float ERROR_ANGLE{ 2.5f };

//Anika radius of robot aprox 7.5cm 
constexpr PROGMEM float RAD_ROBOT{ 7.5f };

constexpr uint8_t NUM_TOF_SENSORS{2};// have exactly the # Tof I2C distance Sensors declared or setup will fail
constexpr uint8_t TOF_I2C_ADDR[NUM_TOF_SENSORS] = {0x30, 0x31};

enum MotorSide { LEFT, RIGHT };
/* defined two arrays with a list of pins for each motor */
const PROGMEM uint8_t motor_left[3] = { IN1, IN2, EN1 };
const PROGMEM uint8_t motor_right[3] = { IN3, IN4, EN2 };

/* Constants Model -------------------------------------------------------- */
const std::map<uint8_t, std::string> LABELS_MODEL = {
  {0,"background"},
  { 1, "can_bottle"},
  { 2,"plastic_bottle"},
  { 3,"cardboard"},
  {4,"deposit"},
  { 5,"home"},
  {6,"pickup"},
  { 7,"recharge"}
};

// Structure to send data
// Must match the receiver structure, pragma packed to solve padding errors.
#pragma pack(push, 1)
typedef struct payload_perception {
  float distance{ 0.0f };
  float angle_turn{ 0.0f }; //info from camera
  int8_t left_wheel{ 0 };   // from -100 to 100
  int8_t right_wheel{ 0 };  // from -100 to 100
  uint8_t state{ 0 }; // stop = 0, autonomous = 1 , gesture = 2, teleop =3, picker =4, depot =5
  uint8_t gesture{ 0 };  // 0 = N, 1 = F, 2 = B, 3 = L, 4 = R
  uint8_t label_code{ 0 };
} payload_perception;
#pragma pack(pop)

//-----------------------
//Define static variables for BN0555
//-----------------------
Adafruit_BNO055 bno = Adafruit_BNO055(55);
// static float error{0.0};
// static float prev_error{0.0};
// static float sum_error{0.0};
static float yaw_imu{ 0.0 };

//-----------------------
//Encoder variables
//-----------------------
volatile long l_pulses{ 0 };   // number of pulses measured in left encoder
volatile long r_pulses{ 0 };   // number of pulses measured in right encoder
volatile bool l_state{ LOW };  //left encoder state
volatile bool r_state{ LOW };  //left encoder state



//--------
//State variables
//-------------
static payload_perception data_perception;  // data_to_receive
static esp_now_peer_info_t peer_info;       // peer information
static bool gesture_in_progress{ false };   // Prevents repeating the same gesture
static uint8_t last_gesture{ 0 };            // Remember last received gesture
static uint8_t current_gesture{ 0 };         // Remember current gesture
static uint8_t last_mode{ MAX_PWM };            // impossible value at start
static uint8_t current_robot_mode{ 0 };  // stop = 0, autonomous = 1 , gesture = 2, teleop =3
static uint8_t attempts{MAX_ATTEMPTS}; //such the robot doesn't end in an infinite find and seek loop


//--------
//TOF sensor variables, 
//--------
Adafruit_VL53L0X lox1;
Adafruit_VL53L0X lox2;

//idx 0 - left, idx 1 - right, idx 2 back
Adafruit_VL53L0X* sensors[] = { &lox1, &lox2 }; // references to objects, don't do this declaration result in errors of memory 

static uint16_t dist_tof_sensors[NUM_TOF_SENSORS] = {0, 0};

//--------
//odom variable
//--------

static float odom_orientation{0.0f};

//--------
//path planning exploration variables
//--------
constexpr uint8_t ANGLE_SEARCH{45}; //resolution of angle to search 
constexpr uint8_t TURNS_FOR_SEARCH{static_cast<uint8_t>(round(360/ANGLE_SEARCH))}; // number of directions to check 

//-----------------------
//ESP NOW Protocol functions- receiver mode
//-----------------------

// callback function that will be executed when data is received
// NEW CORRECT CALLBACK FOR ESP32 Arduino core ≥ 2.0.14 / 3.x
void OnDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *incoming_data, int len) {
  // Optional: get sender MAC if needed
  // uint8_t *mac = recv_info->src_addr;

  if (len == sizeof(data_perception)) {
    memcpy(&data_perception, incoming_data, sizeof(data_perception));
    // Update mode immediately when new data arrives
    current_robot_mode = data_perception.state;
    current_gesture = data_perception.gesture;
  }
}


// //Get the unique MAC Address of the device in order to communicate using the protocol ESP NOW
// void readMacAddress(){
//   uint8_t baseMac[6];
//   esp_err_t ret = esp_wifi_get_mac(WIFI_IF_STA, baseMac);
//   if (ret == ESP_OK) {
//     Serial.printf("%02x:%02x:%02x:%02x:%02x:%02x\n",
//                   baseMac[0], baseMac[1], baseMac[2],
//                   baseMac[3], baseMac[4], baseMac[5]);
//   } else {
//     Serial.println("Failed to read MAC address");
//   }
// }


//-----------------------
//Encoder interrupt functions
//-----------------------

//======================================================= ISR for left encoder =======================================================
void left_encoder_detect() {
  l_pulses++;
}

//======================================================= ISR for right encoder ======================================================
void right_encoder_detect() {
  r_pulses++;
}

//-----------------------
//Motors functions
//-----------------------

//Using L298N module
void setVelocity(int pwm_pin, int duty_cycle) {
  analogWrite(pwm_pin, duty_cycle);
}

void setStop() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  setVelocity(EN1, 0);
  setVelocity(EN2, 0);
}

void setBackward(int duty_cycle) {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  setVelocity(EN1, duty_cycle);
  setVelocity(EN2, duty_cycle);
}
void setForward(int duty_cycle) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  setVelocity(EN1, duty_cycle);
  setVelocity(EN2, duty_cycle);
}


void pivotLeft(int duty_cycle) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  setVelocity(EN1, duty_cycle);
  setVelocity(EN2, duty_cycle);
}

void pivotRight(int duty_cycle) {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  setVelocity(EN1, duty_cycle);
  setVelocity(EN2, duty_cycle);
}
//-----------------------
//Control Law Functions
//-----------------------

static void ControlMoveLinear(float desired_dist) {
  if(desired_dist == 0) return;
  //Optional: CHECK FOR MODE CHANGE — STOP IMMEDIATELY!
  // if (last_mode != current_robot_mode) {
  //   setStop();
  //   Serial.println("Lin action:MODE CHANGED DURING MOVE → STOPPED!");
  //   delay(1000);
  //   return;
  // }
  if (desired_dist == 0.0) return;
  if (desired_dist > 0.0) setForward(MIN_PWM);
  if (desired_dist < 0.0) setBackward(MIN_PWM);
  long ticks_total = abs(round(desired_dist / MIN_RESOLUTION_LIN));
  Serial.printf("Ticks to reach the desired ditance are %ld \n",ticks_total);
  //reset encoders safely
  noInterrupts();
  l_pulses = 0;
  r_pulses = 0;
  interrupts();
  long ticks = 0;
  long error_ticks{ 0 };
  //Move forward or backward until reach target
  while (ticks < ticks_total) {
    Serial.printf("Ticks--> %ld / %ld \n", ticks, ticks_total);
    error_ticks = l_pulses - r_pulses;  //diff between counter when they are equal robot goes straight, positive = left wheel ahead
    Serial.print("Error Lin thicks: ");
    Serial.println(error_ticks); // Outputs: 1
    //get proportional
    int correction = (int)constrain(abs(error_ticks) * K_P_LIN, 0, MAX_CORR);
    uint16_t left_pwm = MAX_PWM;
    uint16_t right_pwm = MAX_PWM;
    if (error_ticks > ERROR_STEPS) {
      left_pwm = MAX_PWM - correction;  // slow down the faster wheel (left)
    } else if (error_ticks < -ERROR_STEPS) {
      right_pwm = MAX_PWM - correction;  // slow down the faster wheel (right)
    }
    setVelocity(EN1, left_pwm);   // Motor A – left
    setVelocity(EN2, right_pwm);  // Motor B – right
    delay(5);  // ~200 Hz loop – smooth and responsive
    ticks = (l_pulses + r_pulses) / 2;
  }
  setStop();
  //register orientation, translation is not perfect straight forward 
  sensors_event_t event;
  bno.getEvent(&event);
  odom_orientation = event.orientation.x;  // Current absolute heading (0–360°)
  Serial.println("distance reached");
  delay(500);
}

//moves the robot by the specified angle considering also its current angle to get the new one as ref to apply the PD LAW
static void ControlMoveRot(int relative_angle) {
  //Optional: CHECK FOR MODE CHANGE — STOP IMMEDIATELY!
  // if (last_mode != current_robot_mode) {
  //   setStop();
  //   Serial.println("Rot action: MODE CHANGED DURING MOVE → STOPPED!");
  //   delay(1000);
  //   return;
  // }
  if (relative_angle == 0) return;
  // Read current yaw at the start of the turn
  sensors_event_t event;
  bno.getEvent(&event);
  float start_yaw = event.orientation.x;  // Current absolute heading (0–360°)
  float current_yaw = start_yaw;
  float target_yaw = fmod(start_yaw + relative_angle + 3600.0f, 360.0f);  // +3600 to avoid negative

  Serial.print("Turning ");
  Serial.print(relative_angle);
  Serial.print("° → from ");
  Serial.print(start_yaw);
  Serial.print("° to ");
  Serial.println(target_yaw);

  float error = 0.0f;
  float prev_error = 0.0f;
  float derivative = 0.0f;
  float output = 0.0f;
  unsigned long prev_time = millis();

  while (true) {
    // Update current yaw
    bno.getEvent(&event);
    current_yaw = event.orientation.x;
    // Calculate shortest error (-180 to +180)
    error = target_yaw - current_yaw;
    if (error > 180.0f) error -= 360.0f;
    if (error < -180.0f) error += 360.0f;
    Serial.print("Error Rot: ");
    Serial.println(error, 2); // Outputs: 1
    // Stop if close enough
    if (abs(error) <= ERROR_ANGLE) {
      setStop();
      Serial.println("Turn complete!");
      odom_orientation = current_yaw;
      delay(500);
      return;
    }
    // PD Controller
    unsigned long now = millis();
    float dt = (now - prev_time) / 1000.0f;
    if (dt < 0.001f) dt = 0.001f;

    derivative = (error - prev_error) / dt;
    output = K_P_ROT_IMU * error + K_D_ROT_IMU * derivative;

    // Convert to PWM (with sign for direction)
    int motor_speed = (int)fabs(output);
    motor_speed = constrain(motor_speed, MIN_PWM, MAX_PWM);

    // Apply direction
    if (output > 0) {
      pivotRight(motor_speed);  // positive error → turn right
    } else {
      pivotLeft(motor_speed);  // negative error → turn left
    }

    prev_error = error;
    prev_time = now;

    delay(10);  // ~100 Hz control loop — smooth and stable
  }
}


//-----------------------
//Teleoperation mode
//-----------------------

// for teleoperation mode assign velocity and direction to the wheels
void Wheel(MotorSide side, int vel) {
  const uint8_t *motor = (side == LEFT) ? motor_left : motor_right;

  // Invert right wheel if needed
  if (side == RIGHT) vel = -vel;
  if (vel > 0) {
    digitalWrite(motor[0], HIGH);
    digitalWrite(motor[1], LOW);
    analogWrite(motor[2], vel * 2.55);
  } else if (vel < 0) {
    digitalWrite(motor[0], LOW);
    digitalWrite(motor[1], HIGH);
    analogWrite(motor[2], (-vel) * 2.55);
  } else {
    digitalWrite(motor[0], LOW);
    digitalWrite(motor[1], LOW);
    analogWrite(motor[2], 0);
  }
}

//
//-----------------------
//Gesture mode Functions
//-----------------------

void Gesture_Control(const uint8_t gesture_recv) {
  // 0 = N, 1 = F, 2 = B, 3 = L, 4 = R
  gesture_in_progress = true;
  switch (gesture_recv) {
    case 1:
      ControlMoveLinear(30);
      break;  // move forward
    case 2:
      ControlMoveLinear(-30);
      break;
      break;  // move back 
    case 3:
      ControlMoveRot(-90);
      ControlMoveLinear(30);
      break;  // turn left then advance
    case 4:
      ControlMoveRot(90);
      ControlMoveLinear(30);
      break;  // turn right then advance
    default:
      setStop();
      gesture_in_progress = false;
      break;
  }
}

//-----------------------
// TOF Sensor 
//-----------------------

void checkSideDistances(){
    //loop through sensors to read them 
  for(uint8_t idx = 0; idx < NUM_TOF_SENSORS ; idx++){
    VL53L0X_RangingMeasurementData_t measure;
    sensors[idx]->rangingTest(&measure, false); // pass in 'true' to get debug data printout!
    if (measure.RangeStatus != 4) { // phase failures have incorrect data
      dist_tof_sensors[idx] = measure.RangeMilliMeter;//there might be an offset to adjust
      //Serial.printf("Sensor %u ", idx);
      //Serial.print(measure.RangeMilliMeter);
      //Serial.println(" mm  ");
    } else {
      Serial.printf("Sensor %u out of range  \n", idx);
    }
    delay(50);
  }
}

bool search_Target(uint8_t target){
  Serial.print ("Search for target ");
  Serial.println(LABELS_MODEL.at(target).c_str());
  if(target == 0) return false;
  for(uint8_t idx= 0; idx < TURNS_FOR_SEARCH; idx++){
    delay(8000);
    Serial.printf("Search Turn # : %u", idx);
    if(target == data_perception.label_code){
      Serial.print("the Target ");
      Serial.print(LABELS_MODEL.at(target).c_str());
      Serial.println(" was found");
      return true;
    }
    ControlMoveRot(ANGLE_SEARCH);
  }
  return false;


}

void setup() {
  //Begin Serial
  Serial.begin(115200);
  while (!Serial) {
    delay(10);
  }

  //Set up I2C
  Wire.begin();               // Explicitly start I2C
  Wire.setClock(100000);      // 100kHz — more reliable with multiple sensors

  // Solenoid
  pinMode(SIG_PIN,OUTPUT); // 
  digitalWrite(SIG_PIN, LOW); //initialize off
  //motor driver pins
  pinMode(EN1, OUTPUT);  //PWM
  pinMode(EN2, OUTPUT);  //PWM
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  //interruptions
  pinMode(INT_PIN_LE, INPUT_PULLUP);  //LEFT ENCODER
  pinMode(INT_PIN_RE, INPUT_PULLUP);  //RIGHT ENCODER
  attachInterrupt(digitalPinToInterrupt(INT_PIN_LE), left_encoder_detect, CHANGE);
  attachInterrupt(digitalPinToInterrupt(INT_PIN_RE), right_encoder_detect, CHANGE);
  // Set device as a Wi-Fi Station
  WiFi.mode(WIFI_STA);
  // Init ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }
  // Once ESPNow is successfully Init, we will register for recv CB to
  // get recv packer info
   esp_now_register_recv_cb(OnDataRecv);
  //Enable mobile app macro
  //RemoteXY_Init();  // initialization by macros
  /* Initialise the IMU sensor */
  if (!bno.begin()) {
    Serial.println("Ooops, no BNO055 detected ... Check your wiring or I2C ADDR!");
    while (1)
      ;
  }
  delay(1000);
  bno.setExtCrystalUse(true);

  //--Setup left/right ToF sensors
    // Shut down all sensors
  for(uint8_t idx = 0; idx < NUM_TOF_SENSORS; idx++){
    pinMode(XSHUT_PINS[idx], OUTPUT);
    digitalWrite(XSHUT_PINS[idx], LOW);
    delay(10);
    Serial.printf("shut down DONE for sensor %u \n",idx);
  }
  // Turn on and assign new addresses one by one
  for (uint8_t idx = 0; idx < NUM_TOF_SENSORS; idx++) {
    Serial.printf("\nStarting sensor %u...\n", idx);

    digitalWrite(XSHUT_PINS[idx], HIGH);
    delay(50);  // Time to boot

    // Init with new address (only this sensor is alive → safe)
    if (!sensors[idx]->begin(TOF_I2C_ADDR[idx])) {
      Serial.printf("Failed to boot sensor %u at 0x%02X\n", idx, TOF_I2C_ADDR[idx]);
      while (true) delay(1);
    }
    Serial.printf("Sensor %u OK at 0x%02X\n", idx, TOF_I2C_ADDR[idx]);
  }

  Serial.println("\nAll TOF sensors initialized!");


  //always begin idling
  setStop();
}

//to get the proper offsets
void checkCalibration() {
  uint8_t system, gyro, accel, mag;
  system = gyro = accel = mag = 0;
  bno.getCalibration(&system, &gyro, &accel, &mag);
  Serial.print("Calibration -- System: ");
  Serial.print(system);
  Serial.print(" Gyro: ");
  Serial.print(gyro);
  Serial.print(" Accel: ");
  Serial.print(accel);
  Serial.print(" Mag: ");
  Serial.println(mag);
}

void loop() {
  // stop = 0, autonomous = 1 , gesture = 2, teleop =3
  const uint8_t new_mode = current_robot_mode;  
  const uint8_t gesture = current_gesture;
  delay(100);
  Serial.printf("New Mode is %u \n", new_mode);
  if (attempts <= 0 ){
    attempts = MAX_ATTEMPTS;
  }
  switch(new_mode){
    case 1:
      Serial.println("autonomous mode");
      last_gesture = 0;
      gesture_in_progress = false;
      // //Simple obstacle avoidance
      // if (data_perception.distance < 20.0f) {
      //   ControlMoveRot(90);  // turn right
      // } else {
      //   ControlMoveLinear(15);  // keep going
      // }
      //if nothing close (<10 cm) keep moving forward
      if (data_perception.distance > 10.0f){
        setForward((int)(MAX_PWM*0.80));
      }else{
        setStop();
        //if close to collide check best direction to turn 
        //the best direction is considered where more distance is free to go
        checkSideDistances();
        Serial.printf("dist left: to %u cm, dist right: %u cm",dist_tof_sensors[0], dist_tof_sensors[1]);
        if(dist_tof_sensors[0] > dist_tof_sensors[1]) {
          // Turn left
          ControlMoveRot(-90);
        }else {
          //Turn Right
          ControlMoveRot(90);
        }
        
      }

      break;
    case 2:
      Serial.printf("mode 2 with gesture equal to %u", gesture);
      //Only act on NEW gesture
      if(gesture_in_progress) break;
      Gesture_Control(gesture);
      gesture_in_progress = false;
      break;
    case 3:
      Serial.println("mode 3 TELEOPERATION");
      gesture_in_progress = false;
      Wheel(LEFT, data_perception.left_wheel);
      Wheel(RIGHT, data_perception.right_wheel);
      break;
    case 4: {
      
      Serial.println("mode 4 find and pick up");
      //TODO: refine searchprocess overall after more testing, add/delete break when needed
      break;
      attempts--;
      if (attempts == 0) {
        setStop();
        Serial.println("Anika needs help! reset mode");     
      }
      bool find_pickup = false;
      //look for the pick up place where cans are
      find_pickup = search_Target(6);
      if(!find_pickup){
        ControlMoveLinear(MAX_DIST);
        break;
      }
      //align and move closer to search for the can
      const float angle_to_pickup = data_perception.angle_turn;
      ControlMoveRot(angle_to_pickup);
      ControlMoveLinear(MAX_DIST);
      delay(5000); //some delay to continue motion
      //routine to get the can 
      bool find_can_bottle = data_perception.label_code == 1;
      if(!find_can_bottle){
        ControlMoveLinear(-MAX_DIST);
      }
      const float angle_go = data_perception.angle_turn;
      ControlMoveRot(angle_go);
      //when close enough to the can turn as magnet is at the back of the robot
      const float distance_go = data_perception.distance - RAD_ROBOT == 0 ? 0: data_perception.distance - RAD_ROBOT ;
      ControlMoveLinear(distance_go);
      ControlMoveRot(180);//
      digitalWrite(SIG_PIN, HIGH);//take the object

      bool home_reached = false;
      //move to home and check that the object is still attached
      while(!home_reached && (dist_tof_sensors[2] < 5)){
        checkSideDistances();
        bool find_home = search_Target(5);
        if(!find_home){
          ControlMoveLinear(MAX_DIST);
          break;
        }
        const float angle_home = data_perception.angle_turn;
        ControlMoveRot(angle_home);
        const float distance_home = data_perception.distance;
        //keep moving until close for home area
        while(distance_home - data_perception.distance <= 7.5){
          setForward((int)(MAX_PWM*0.90));
        }
        home_reached = true;

      }
      ControlMoveRot(180);
      digitalWrite(SIG_PIN, LOW);//deactivate magnet
      while(current_robot_mode == 4) {
        setStop();
      }

      break;
    }
    case 5: {
      Serial.println("mode 5 take can or plastic and place it");
      //TODO: refine searchprocess overall after more testing, add/delete break when needed
      break;
      attempts--;
      if (attempts == 0) {
        setStop();
        Serial.println("Anika needs help! reset mode");
        break;
      }
      setStop();
      //turn on magnet
      digitalWrite(SIG_PIN, HIGH);//take the object
      //verify with distance sensor there is a can or plastic connected
      checkSideDistances();
      if(dist_tof_sensors[2] > 5) {
        digitalWrite(SIG_PIN, LOW);//turn off magnet until object reaches
        break;
      }
      // search algortihm for deposit symbol 
      bool find_deposit{false};
      find_deposit = search_Target(4);
      //keep advancing until found 
      if(!find_deposit){
        ControlMoveLinear(MAX_DIST);
        break;
      }
      //align before move
      const float angle_to_deposit = data_perception.angle_turn;
      ControlMoveRot(angle_to_deposit);
      delay(2000);
      //idea: loop until symbol is not seen anymore?
      //default just check the current distance and go 
      const float distance_go_station = data_perception.distance - RAD_ROBOT == 0 ? 0: data_perception.distance - RAD_ROBOT ;
      ControlMoveLinear(distance_go_station);
      //turn 180 degrees
      ControlMoveRot(180);
      // turn off magnet
      digitalWrite(SIG_PIN, LOW);//drop can
      //look for home symbol again , when you stop seeing it you arrived and turn off.
      bool home_reached = false;
      //move to home and check that the can is still attached
      while(!home_reached && (dist_tof_sensors[2] < 5)){
        bool find_home = search_Target(5);
        if(!find_home){
          ControlMoveLinear(MAX_DIST);
          break;
        }
        const float angle_home = data_perception.angle_turn;
        ControlMoveRot(angle_home);
        const float distance_home = data_perception.distance;
        //keep moving until close for home area
        while(distance_home - data_perception.distance <= 7.5){
          setForward((int)(MAX_PWM*0.90));
        }
        home_reached = true;

      }
      //stop until user change current mode
      while(current_robot_mode == 5) {
        setStop();
      }
      break;
    }
    default:
        Serial.println("mode 0 zzzz");
        digitalWrite(SIG_PIN, LOW);
        setStop();
        break;      

  }
  last_mode = new_mode;

  delay(10);
}
