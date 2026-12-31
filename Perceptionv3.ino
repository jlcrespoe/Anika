//Micontroller device is NodeMCU-32S, Perception-interactive code for service Robot Anika
//Author: Jonathan Leonard Crespo Eslava
//2026/12/31
#include <map>
#include <string>
#include <Wire.h>
#include <Adafruit_PCD8544.h>
#include <NeoPixelBus.h>
#include <Adafruit_APDS9960.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <NewPing.h>

//////////////////////////////////////////////
//        RemoteXY include library          //
//////////////////////////////////////////////

// you can enable debug logging to Serial at 115200
//#define REMOTEXY__DEBUGLOG    

// RemoteXY select connection mode and include library 
#define REMOTEXY_MODE__ESP32CORE_BLUETOOTH

#include <BluetoothSerial.h>

// RemoteXY connection settings 
#define REMOTEXY_BLUETOOTH_NAME "Anika"


#include <RemoteXY.h>

// RemoteXY GUI configuration  
#pragma pack(push, 1)  
uint8_t const PROGMEM RemoteXY_CONF_PROGMEM[] =   // 80 bytes V19 
  { 255,3,0,4,0,73,0,19,0,0,0,0,16,1,106,200,1,1,5,0,
  5,22,97,60,60,2,2,26,31,3,12,20,77,14,134,2,26,67,32,178,
  40,10,77,2,26,3,129,14,37,71,13,64,64,83,45,65,45,71,45,84,
  45,80,45,68,0,129,42,171,23,6,64,64,68,105,115,116,32,99,109,0 };
  
// this structure defines all the variables and events of your control interface 
struct {

    // input variables
  int8_t joystick_01_x; // from -100 to 100
  int8_t joystick_01_y; // from -100 to 100
  uint8_t selectorSwitch_01; // from 0 to 6

    // output variables
  float dist_on_app;

    // other variable
  uint8_t connect_flag;  // =1 if wire connected, else =0

} RemoteXY;   
#pragma pack(pop)
 
/////////////////////////////////////////////
//           END RemoteXY include          //
/////////////////////////////////////////////



// Structure to send data to actuation model
// Must match the receiver structure
#pragma pack(push, 1)
typedef struct payload_perception {
  float distance{ 0.0f };
  float angle_turn{ 0.0f }; //info from camera
  int8_t left_wheel{ 0 };   // from -100 to 100
  int8_t right_wheel{ 0 };  // from -100 to 100
  uint8_t state{ 0 };       // stop = 0, autonomous = 1 , gesture = 2, teleop =3, picker =4, depot =5
  uint8_t gesture{0};  // 0 = N, 1 = F, 2 = B, 3 = L, 4 = R
  uint8_t label_code{0};
} payload_perception;
#pragma pack(pop)

// Structure to receive model data from camera frame capture-information
// Must match the sender structure
#pragma pack(push, 1)
typedef struct payload_camera {
  float confidence{ 0.0f };
  float angle_align{ 0.0f };
  uint8_t label_code{ 0 };
  uint8_t center_x{ 0 };  // for 240x240  camera resolution
  uint8_t center_y{ 0 };  // for 240x240 camera resolution
} payload_camera;
#pragma pack(pop)

//-----------------------
// Define the pins and constans to use
//-----------------------
constexpr PROGMEM uint8_t CLK{ 18 };                                                   // Nokia LCD 5510 CLK SPI pin
constexpr PROGMEM uint8_t DIN{ 23 };                                                   // Nokia LCD 5510 DIN SPI pin
constexpr PROGMEM uint8_t D_C{ 19 };                                                   // Nokia LCD 5510 DC SPI pin
constexpr PROGMEM uint8_t CE{ 15 };                                                    // Nokia LCD 5510 CE SPI pin
constexpr PROGMEM uint8_t RST{ 4 };                                                    // Nokia LCD 5510 RST SPI pin
constexpr PROGMEM uint8_t RGB_PIN{ 32 };                                               // RGB LED
constexpr PROGMEM uint8_t NUM_LEDS{ 1 };                                               // Numbers Led
constexpr PROGMEM uint8_t BUZZ_PIN{ 33 };                                              //Active Buzzer pin
constexpr PROGMEM uint8_t CONTRAST_VALUE{ 60 };                                        // Default Contrast Value
constexpr PROGMEM uint8_t TRIG_PIN{ 26 };                                              //HCRS04 Trigger pin
constexpr PROGMEM uint8_t ECHO_PIN{ 25 };                                              //HCRS04 Echo pin-- pin of voltage divider
constexpr PROGMEM float MAX_DIST{ 80.0f };                                              // Default Max distance
constexpr PROGMEM float DET_DIST{ 20.0f };                                             // Default Min detection Distance to trigger buzzer
constexpr PROGMEM uint8_t SAMPLE_DIST{ 20 };                                           //sample numbers to average distance
// pins 21-22 correspond to I2C SDA,SCL 
constexpr uint8_t BROADCAST_ADDR[6] = { 0x68, 0x25, 0xDD, 0x32, 0x9D, 0xF0 };  //68:25:dd:32:9d:f0 ,address actuation nodemcu-32s module

//-----------------------
// Define for display teleop
//-----------------------
// 'happy_face', 84x48px
const unsigned char epd_bitmap_happy_face [] PROGMEM = {
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0xe0, 0x01, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xe0, 0x01, 0xc0, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xe0, 0x01, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0xe0, 0x01, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xe0, 0x01, 0xc0, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xe0, 0x01, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0xe0, 0x01, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xe0, 0x01, 
	0xc0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xe0, 0x01, 0xc0, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0xe0, 0x01, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xe0, 
	0x01, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xe0, 0x01, 0xc0, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0xe0, 0x01, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1c, 0x00, 
	0xe0, 0x01, 0xc0, 0x03, 0x80, 0x00, 0x00, 0x00, 0x00, 0x1c, 0x00, 0xe0, 0x01, 0xc0, 0x03, 0x80, 
	0x00, 0x00, 0x00, 0x00, 0x1c, 0x00, 0xe0, 0x01, 0xc0, 0x03, 0x80, 0x00, 0x00, 0x00, 0x00, 0x1c, 
	0x00, 0x00, 0x01, 0xc0, 0x03, 0x80, 0x00, 0x00, 0x00, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x00, 0x03, 
	0x80, 0x00, 0x00, 0x00, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x00, 0x03, 0x80, 0x00, 0x00, 0x00, 0x00, 
	0x1c, 0x00, 0x00, 0x00, 0x00, 0x03, 0x80, 0x00, 0x00, 0x00, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x00, 
	0x03, 0x80, 0x00, 0x00, 0x00, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x00, 0x03, 0x80, 0x00, 0x00, 0x00, 
	0x00, 0x1c, 0x00, 0x00, 0x00, 0x00, 0x03, 0x80, 0x00, 0x00, 0x00, 0x00, 0x1c, 0x00, 0x00, 0x00, 
	0x00, 0x03, 0x80, 0x00, 0x00, 0x00, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x00, 0x03, 0x80, 0x00, 0x00, 
	0x00, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x00, 0x03, 0x80, 0x00, 0x00, 0x00, 0x00, 0x1c, 0x00, 0x00, 
	0x00, 0x00, 0x03, 0x80, 0x00, 0x00, 0x00, 0x00, 0x1f, 0xff, 0xff, 0xff, 0xff, 0xff, 0x80, 0x00, 
	0x00, 0x00, 0x00, 0x1f, 0xff, 0xff, 0xff, 0xff, 0xff, 0x80, 0x00, 0x00, 0x00, 0x00, 0x1f, 0xff, 
	0xff, 0xff, 0xff, 0xff, 0x80, 0x00, 0x00, 0x00, 0x00, 0x07, 0xff, 0xff, 0xff, 0xff, 0xfc, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x03, 0xff, 0xff, 0xff, 0xff, 0xf8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

//-----------------------
// RGB Colors for LED
//-----------------------
const RgbColor COLOR_WHITE(200, 200, 220);    // Doing Setup       – cool white
const RgbColor COLOR_RED(255, 20, 20);        // Error             – warm red
const RgbColor COLOR_GREEN(0, 210, 80);       // Connected         – lime green
const RgbColor COLOR_BLUE(0, 100, 255);       // Auto mode         – electric blue
const RgbColor COLOR_YELLOW(255, 200, 0);     // Teleop mode       – amber
const RgbColor COLOR_CYAN(0, 230, 180);       // Gesture A         – teal
const RgbColor COLOR_MAGENTA(200, 0, 255);    // Gesture B         – violet
const RgbColor COLOR_ORANGE(255, 80, 0);      // Gesture C         – deep orange
const RgbColor COLOR_PURPLE(100, 0, 200);     // Gesture D         – indigo
const RgbColor COLOR_PINK(255, 100, 150);     // Waiting gesture   – hot pink
const RgbColor COLOR_MINT(0, 255, 150);       // found by camera object to pick - Fresh mint green
const RgbColor COLOR_CORAL(255, 60, 50);      // found by camera object to pick - Coral red-orange  
const RgbColor COLOR_GOLD(255, 180, 0);       // found by camera object to pick - Rich gold
const RgbColor COLOR_OFF(0, 0, 0);           // Black / LED off
const RgbColor COLOR_DIM_WHITE(50, 50, 50); // Stop mode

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




//-----------------------
// Define variables
//-----------------------

/* Declare LCD object for SPI
  Adafruit_PCD8544(CLK,DIN,D/C,CE,RST); */
Adafruit_PCD8544 display = Adafruit_PCD8544(CLK, DIN, D_C, CE, RST);
NeoPixelBus<NeoGrbFeature, NeoEsp32Rmt0Ws2811Method> strip(NUM_LEDS, RGB_PIN);  // note: older WS2811 and longer strip
Adafruit_APDS9960 apds;
//int adcValue = 0;
// Define APDS9960 chip ID register
uint8_t symbol_gesture{ 0 };
float distance_cm{ 0.0f };
NewPing sonar(TRIG_PIN, ECHO_PIN, 200);  // Max distance 400 cm
//for ESP NOW Protocol
static payload_perception data_perception;  // data_to_send
static payload_camera data_camera;//data to receive 
static esp_now_peer_info_t peer_info;       // peer information
//Buzzer
static unsigned long buzzer_last_toggle{ 0 };
static bool buzzer_state{ false };
static bool last_connect_state{ false };  // remember previous state
static bool first_run{ true };            // for setup-like one-time action
// LED state tracking
static unsigned long ledFlashTime{ 0 };
static bool ledFlashState{ false };
static uint8_t current_robot_mode{ 0 };  // stop = 0, autonomous = 1 , gesture = 2, teleop =3, picker = 4, dropper = 5
static String word_display{ " " };
static uint8_t cursor_row{ 0 };
static uint8_t cursor_col{ 0 };
static String dist_display{" "};
static String model_display{" "};

//-----------------------
// Display LCD functions
//-----------------------

void showBitmap(const unsigned char *bitmap) {
  display.clearDisplay();
  display.drawBitmap(0, 0, bitmap, 84, 48, BLACK);
  display.display();
}

void displaySentence(String words, uint8_t cursor_x = 0, uint8_t cursor_y = 0) {
  display.clearDisplay();
  display.setCursor(cursor_x, cursor_y);
  display.setTextSize(1);
  display.println(words);
  display.display();
}

//-----------------------
// RGB LED functions
//-----------------------
void setColorRGBLED(const RgbColor& color_show) {
  strip.SetPixelColor(0, color_show);
  strip.Show();
}

//-----------------------
// ESP NOW Functions- sender and receiver mode 
//-----------------------
void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  Serial.printf(" Sent to %02x:%02x:%02x:%02x:%02x:%02x\n",
                mac_addr[0], mac_addr[1], mac_addr[2],
                mac_addr[3], mac_addr[4], mac_addr[5]);
}

// NEW CORRECT CALLBACK FOR ESP32 Arduino core ≥ 2.0.14 / 3.x
void OnDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *incoming_data, int len) {
  // Optional: get sender MAC if needed
  // uint8_t *mac = recv_info->src_addr;

  if (len == sizeof(data_camera)) {
    memcpy(&data_camera, incoming_data, sizeof(data_camera));
    //print info received
    Serial.printf(" Received from camera \n \
    Confidence: %.2f \n \
    Label: %u \n \
    Center: (%u, %u) pix \n \
    Angle: %.3f deg \n", data_camera.confidence, data_camera.label_code, data_camera.center_x,data_camera.center_y,data_camera.angle_align);
    data_perception.angle_turn = data_camera.angle_align;
    data_perception.label_code = data_camera.label_code;
  }
}
//-----------------------
// Gesture APDS9960 Functions
//-----------------------

void handleGesture() {
  // Gesture engine is active — read it
  uint8_t gesture = apds.readGesture();
  // 0 = N, 1 = F, 2 = B, 3 = L, 4 = R
  switch (gesture) {
      case APDS9960_UP: symbol_gesture = 2; break;
      case APDS9960_DOWN: symbol_gesture = 1; break;
      case APDS9960_RIGHT: symbol_gesture = 3; break;
      case APDS9960_LEFT: symbol_gesture = 4; break;
      default: symbol_gesture = 0; break;
    }
}

//-----------------------
// HCSR04 Distance sonar sensor Functions
//-----------------------
float averageDistance() {
  float distance_record{ 0.0f };
  for (uint8_t idx = 0; idx < SAMPLE_DIST; idx++) {
    sensorDistance();
    distance_record += distance_cm;
  }
  return distance_record / SAMPLE_DIST;
}

void sensorDistance() {
  delay(29);  // Recommended: wait at least 29ms between pings
  static unsigned long lastPing = 0;
  if (millis() - lastPing < 50) return;  // min 50ms between pings
  lastPing = millis();
  unsigned int micro_duration = sonar.ping();
  distance_cm = (micro_duration == 0) ? MAX_DIST : (float(micro_duration) / US_ROUNDTRIP_CM);
  //if (distance_cm > MAX_DIST) distance_cm = MAX_DIST;
}

//-----------------------
// Buzzer Functions
//-----------------------

void updateBuzzer() {
  // 1. SILENT IN STOP
  if (RemoteXY.selectorSwitch_01 == 0 ) {
    digitalWrite(BUZZ_PIN, LOW);
    buzzer_state = false;
    return;
  }
  // 2. ONLY BEEP WHEN < 20 cm (your DET_DIST)
  if (distance_cm < DET_DIST) {
    unsigned long now = millis();
    // Fast beep: on 60ms, off 60ms → 120ms cycle
    if (now - buzzer_last_toggle >= 120) {
      buzzer_state = !buzzer_state;
      digitalWrite(BUZZ_PIN, buzzer_state ? HIGH : LOW);
      buzzer_last_toggle = now;
    }
  } else {
    // Far away → silent
    digitalWrite(BUZZ_PIN, LOW);
    buzzer_state = false;
  }
}

//======================================================= FreeRTOS tasks ======================================================
void displayLCDtask(void *pvParameters) {
  for (;;) {
    if (word_display.equals(" ")) {
      cursor_row = 0;
      cursor_col = 0;
    } else if (word_display.equals("happy")) {
      showBitmap(epd_bitmap_happy_face);
    } else if (word_display.equals("Found")) {
        String first_row = String(LABELS_MODEL.at(data_camera.label_code).c_str()) ;
        String second_row = String("by ") + String(data_camera.confidence) + " %"; 
        String third_row = String("at ") + "( " + String(data_camera.center_x) +", " + String(data_camera.center_y) +  ")";
        display.clearDisplay();
        display.setCursor(0, 0);
        display.println(first_row);
        display.setCursor(0, 20);
        display.println(second_row);
        display.setCursor(0, 40);
        display.println(third_row);
        display.display();
        vTaskDelay(100 / portTICK_PERIOD_MS);  //refresh every 100 ms,to see it longer
    } else {
      displaySentence(word_display, cursor_row, cursor_col);
    }
    vTaskDelay(30 / portTICK_PERIOD_MS);  //refresh every 30 ms
  }
}

void gestureTask(void *pvParameters) {
  for (;;) {
    handleGesture();
    vTaskDelay(30 / portTICK_PERIOD_MS);  // check every 30ms
  }
}
// --- FreeRTOS task: ESPNOW sending data ---
void ESPNOWTask(void *pvParameters) {
  for (;;) {
    //Prepare data for send if gesture was detected
    const uint8_t current_gesture = symbol_gesture;
    data_perception.gesture = current_gesture;
    data_perception.distance = averageDistance();
    int8_t left = RemoteXY.joystick_01_y + RemoteXY.joystick_01_x;
    int8_t right = RemoteXY.joystick_01_y - RemoteXY.joystick_01_x;
    data_perception.left_wheel = constrain(left, -100, 100);
    data_perception.right_wheel = constrain(right, -100, 100);
    data_perception.state = current_robot_mode;
    // Send message via ESP-NOW
    esp_err_t result = esp_now_send(BROADCAST_ADDR, (uint8_t *)&data_perception, sizeof(data_perception));

    if (result == ESP_OK) {
      Serial.println(F("Sent with success"));
    } else {
      Serial.println(F("Error sending the data"));
    }

    // Reset gesture after sending so we don't spam the same one
    if (current_gesture != 0) {
      symbol_gesture = 0;  // <<< THIS IS KEY
    }
  }
  vTaskDelay(10 / portTICK_PERIOD_MS);  // small delay
}


//-----------------------
// Remote XY event functions
//-----------------------
void RemoteXY_selectorSwitch_01_event() {
  //RemoteXY.selectorSwitch_01 was changed
  // stop = 0, autonomous = 1 , gesture = 2, teleop =3, pickup=4, drop=5
   current_robot_mode = RemoteXY.selectorSwitch_01;
}


void setup() {
  pinMode(BUZZ_PIN, OUTPUT);     //Set the output mode
  strip.Begin();
  setColorRGBLED(COLOR_WHITE);  // ← force white
    /* Initialize the Display*/
  display.begin();
  display.invertDisplay(false);
  display.setRotation(2);  //invert display 1
  display.setContrast(CONTRAST_VALUE);
  display.setTextColor(BLACK);
  /* Clear the buffer */
  display.clearDisplay();
  display.display();
  delay(100);
  /* Now let us display some text for settings */
  displaySentence("Hi I'm Anika!");
  delay(2000);
  Serial.begin(115200);
  displaySentence("Serial ready");
  delay(500);
  Wire.begin();
  displaySentence("I2C ready");
  delay(500);
  if (!apds.begin()) {
    displaySentence("Fail apds");
    delay(500);
  } else {
    displaySentence("apds init!");
    delay(500);
    //start with gesture proximity must be enable
    apds.enableProximity(true);
    displaySentence("Proximity set");
    delay(500);
    apds.enableGesture(true); 
    // Set ADC gain to high (16x) for better color sensitivity
    displaySentence("Gesture Ready");
    delay(500);
  }
  //setting wifi
  WiFi.mode(WIFI_STA);
  // Init ESP-NOW
  //Can't get out unless it's set
  while (esp_now_init() != ESP_OK) {
    displaySentence("NO ESP_NOW X_X");
    delay(500);
  }
  displaySentence("ESP NOW Ready");
  delay(500);
  // Once ESPNow is successfully Init, we will register for Send CB to
  // get the status of Trasnmitted packet
  esp_now_register_send_cb(esp_now_send_cb_t(onDataSent));
  displaySentence("Sender ready");
  //register for recv CB to
  // get recv packer info
  esp_now_register_recv_cb(OnDataRecv);
  displaySentence("Receiver ready");
  delay(500);
  // Register peer
  memcpy(peer_info.peer_addr, BROADCAST_ADDR, 6);
  peer_info.channel = 0;
  peer_info.encrypt = false;

  // Add peer
  if (esp_now_add_peer(&peer_info) != ESP_OK) {
    //Serial.println(F("Failed to add peer"));
    return;
  }
  displaySentence("Peer ready");
  delay(500);
  //app setup
  RemoteXY_Init();  // initialization by macros
  RemoteXYEngine.addVariableEvent(RemoteXY.selectorSwitch_01, RemoteXY_selectorSwitch_01_event);
  displaySentence("App init ready");
  delay(500);
  // --- Create FreeRTOS tasks---
  xTaskCreate(gestureTask, "GestureTask", 2048, NULL, 1, NULL);
  xTaskCreate(ESPNOWTask, "ESPNOWTask", 2048, NULL, 2, NULL);
  xTaskCreate(displayLCDtask, "displayLCDtask", 2048, NULL, 1, NULL);
  displaySentence("Taks ready");
  delay(500);
  displaySentence("Done :D ");
  delay(500);
  setColorRGBLED(COLOR_OFF);  // ← force turn off
}

void loop() {
  RemoteXYEngine.handler();
  //sensorDistance();
  updateBuzzer();
  //show distance on app
  RemoteXY.dist_on_app = distance_cm; 
  unsigned long now = millis();
  bool connected = (RemoteXY.connect_flag == 1);
  // 1. Connection change → show message once
  if (first_run || connected != last_connect_state) {
    if (connected) {
      word_display = "CONNECTED!";  
      setColorRGBLED(COLOR_GREEN);
      RemoteXYEngine.delay(1000);
    } else {
      cursor_row = 10;
      cursor_col = 20;
      word_display = "NO PHONE :(";
      setColorRGBLED(COLOR_RED);  // red = no phone
      RemoteXY.selectorSwitch_01 = 0;
      current_robot_mode = 0;  // force stop
      RemoteXYEngine.delay(1000);
    }
    last_connect_state = connected;
    first_run = false;
  }

  if(connected) {
    switch (current_robot_mode) {
      // stop = 0, autonomous = 1 , gesture = 2, teleop =3, picker =4
      case 0:
        setColorRGBLED(COLOR_DIM_WHITE);
        RemoteXYEngine.delay(10);
        word_display = "zzzzz";
        break; 
      case 1:
        setColorRGBLED(COLOR_BLUE);
        RemoteXYEngine.delay(10);
        dist_display = "dist:" + String(distance_cm) + "cm\n";
        cursor_row = 10;
        cursor_col = 10;
        word_display = dist_display;
        break;  
      case 2:
        cursor_row = 24;
        cursor_col = 30;
        switch (symbol_gesture) {
          // 0 = N, 1 = F, 2 = B, 3 = L, 4 = R
          case 1:
            setColorRGBLED(COLOR_CYAN);
            word_display = "v FRONT v";
            break;  
          case 2:
            setColorRGBLED(COLOR_MAGENTA);
            word_display = "^ BACK ^";
            break;  
          case 3:
            setColorRGBLED(COLOR_PURPLE);
            word_display = "RIGHT ->";
            break;
          case 4:
            setColorRGBLED(COLOR_ORANGE);
            word_display = "<- LEFT";
            break;
          default:
            cursor_row = 0;
            cursor_col = 0;
            word_display = "MOVE HAND >D";
            setColorRGBLED(COLOR_PINK);
            break;
        }
        RemoteXYEngine.delay(25);//50
        break;  
      case 3:
        // TELEOP MODE → show happy face (or special icon later)
        setColorRGBLED(COLOR_YELLOW); 
        RemoteXYEngine.delay(10);
        word_display = "happy";       
        break;
      case 4:
         // OBJ  MODE → detection of objects 
        setColorRGBLED(COLOR_CORAL);
        RemoteXYEngine.delay(10);
        model_display = data_camera.label_code > 0 ? "Found" : "Searching...";
        word_display = model_display;
        break;
      case 5:
         // OBJ  MODE → detection of objects 
        setColorRGBLED(COLOR_GOLD);
        RemoteXYEngine.delay(10);
        model_display = data_camera.label_code > 0 ? "Found" : "Searching...";
        word_display = model_display;
        break;
      default:
          setColorRGBLED(COLOR_RED);
          RemoteXYEngine.delay(100);
          word_display = "ERROR!";
          last_connect_state = false;
        break;
    }
  }else{
    setColorRGBLED(COLOR_OFF);
    RemoteXYEngine.delay(1000);
    last_connect_state = false;
  }

  RemoteXYEngine.delay(10);
}