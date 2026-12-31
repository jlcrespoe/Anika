
//Micontroller device is  ESP32CAM -> ESP-32S, FOMO Object Recognition Model
//Author: Jonathan Leonard Crespo Eslava
//2026/12/31
/* Includes ---------------------------------------------------------------- */
#define EI_CLASSIFIER_TFLITE_ENABLE_PSRAM 1
#include <Anika_Object_Recognition_inferencing.h>
#include "edge-impulse-sdk/dsp/image/image.hpp"
#include "esp_camera.h"
#include "esp32-hal-ledc.h"

#include <WiFi.h>
//#include <esp_wifi.h> //for getting MAC ADDRESS
#include <esp_now.h>

#include <map>
#include <string>
// Select camera model - find more camera models in camera_pins.h file here
// https://github.com/espressif/arduino-esp32/blob/master/libraries/ESP32/examples/Camera/CameraWebServer/camera_pins.h

#define CAMERA_MODEL_AI_THINKER // Has PSRAM //Don't forget to enable PSRAM or ESP32 CAM will never work 
//THIS IS INTENDED FOR ESP32 CAM NOT ESP32 EYE
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// 4 for flash led or 33 for normal led
#define LED_GPIO_NUM   4

/* Constant defines -------------------------------------------------------- */
#define EI_CAMERA_RAW_FRAME_BUFFER_COLS           240
#define EI_CAMERA_RAW_FRAME_BUFFER_ROWS           240
#define EI_CAMERA_FRAME_BYTE_SIZE                 3


/* Constant ESP NOW -------------------------------------------------------- */
constexpr uint8_t BROADCAST_ADDR[6] = { 0x00, 0x4B, 0x12, 0xEF, 0x10, 0x68 };  //00:4b:12:ef:10:68 , address perception nodemcu-32s module 

/* Constants Model -------------------------------------------------------- */
const std::map<std::string, uint8_t> LABELS_MODEL = {
  {"background", 0},
  {"can_bottle", 1},
  {"plastic_bottle", 2},
  {"cardboard", 3},
  {"deposit", 4},
  {"home", 5},
  {"pickup", 6},
  {"recharge", 7}
};

constexpr float PIXEL_ANGLE_RATIO {0.1816} ; // 1 pixel equal this value in degrees at the horizontal with respect to the center of the camera. 

/* Private variables ------------------------------------------------------- */
static bool debug_nn = false; // Set this to true to see e.g. features generated from the raw signal
static bool is_initialised = false;
uint8_t *snapshot_buf = nullptr;; //points to the output of the capture

static camera_config_t camera_config = {
    .pin_pwdn = PWDN_GPIO_NUM,
    .pin_reset = RESET_GPIO_NUM,
    .pin_xclk = XCLK_GPIO_NUM,
    .pin_sscb_sda = SIOD_GPIO_NUM,
    .pin_sscb_scl = SIOC_GPIO_NUM,

    .pin_d7 = Y9_GPIO_NUM,
    .pin_d6 = Y8_GPIO_NUM,
    .pin_d5 = Y7_GPIO_NUM,
    .pin_d4 = Y6_GPIO_NUM,
    .pin_d3 = Y5_GPIO_NUM,
    .pin_d2 = Y4_GPIO_NUM,
    .pin_d1 = Y3_GPIO_NUM,
    .pin_d0 = Y2_GPIO_NUM,
    .pin_vsync = VSYNC_GPIO_NUM,
    .pin_href = HREF_GPIO_NUM,
    .pin_pclk = PCLK_GPIO_NUM,

    //XCLK 20MHz or 10MHz for OV2640 double FPS (Experimental)
    .xclk_freq_hz = 21000000ULL,
    .ledc_timer = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,

    .pixel_format = PIXFORMAT_JPEG, //YUV422,GRAYSCALE,RGB565,JPEG
    .frame_size = FRAMESIZE_240X240,    //QQVGA-UXGA Do not use sizes above QVGA when not JPEG

    .jpeg_quality = 12, //0-63 lower number means higher quality
    .fb_count = 1,       //if more than one, i2s runs in continuous mode. Use only with JPEG
    .fb_location = CAMERA_FB_IN_PSRAM,
    .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
};


// Structure to send model data from camera frame capture-information
// Must match the receiver structure
#pragma pack(push, 1)
typedef struct payload_camera {
  float confidence{ 0.0f };
  float angle_align {0.0f};
  uint8_t label_code{ 0 };
  uint8_t center_x{ 0 };  // for 240x240 camera resolution     
  uint8_t center_y{0};  // for 240x240 camera resolution
} payload_camera;
#pragma pack(pop)

static payload_camera data_camera;  // data_to_send
static esp_now_peer_info_t peer_info;       // peer information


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


/* Function definitions ------------------------------------------------------- */
bool ei_camera_init(void);
void ei_camera_deinit(void);
bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf) ;


//-----------------------
// ESP NOW Functions- sender mode 
//-----------------------
void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  //Serial.printf("Sent message, state : %u \n", status);
  Serial.printf(" Sent to %02x:%02x:%02x:%02x:%02x:%02x\n",
                mac_addr[0], mac_addr[1], mac_addr[2],
                mac_addr[3], mac_addr[4], mac_addr[5]);
}

/* Function definitions ------------------------------------------------------- */
/**
 * @brief   Setup image sensor & start streaming
 *
 * @retval  false if initialisation failed
 */
bool ei_camera_init(void) {

    if (is_initialised) return true;

    //initialize the camera
    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK) {
      Serial.printf("Camera init failed with error 0x%x\n", err);
      return false;
    }

    sensor_t * s = esp_camera_sensor_get();
    // initial sensors are flipped vertically and colors are a bit saturated
    if (s->id.PID == OV3660_PID) {
      Serial.println("Camera is OV3660");
      s->set_vflip(s, 1); // flip it back //CHECK IF NEEDED
      s->set_brightness(s, 1); //
      s->set_saturation(s, 0); //
      s->set_lenc(s, 1);         // enable lens correction
      // s->set_contrast(s, -2);
      // s->set_quality(s,35);
    }


    is_initialised = true;
    return true;
}

/**
 * @brief      Stop streaming of sensor data
 */
void ei_camera_deinit(void) {

    //deinitialize the camera
    esp_err_t err = esp_camera_deinit();

    if (err != ESP_OK)
    {
        ei_printf("Camera deinit failed\n");
        return;
    }

    is_initialised = false;
    return;
}

/**
 * @brief      Capture, rescale and crop image
 *
 * @param[in]  img_width     width of output image
 * @param[in]  img_height    height of output image
 * @param[in]  out_buf       pointer to store output image, NULL may be used
 *                           if ei_camera_frame_buffer is to be used for capture and resize/cropping.
 *
 * @retval     false if not initialised, image captured, rescaled or cropped failed
 *
 */
bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf) {
    bool do_resize = false;

    if (!is_initialised) {
        ei_printf("ERR: Camera is not initialized\r\n");
        return false;
    }

    camera_fb_t *fb = esp_camera_fb_get();

    if (!fb) {
        ei_printf("Camera capture failed\n");
        return false;
    }

   bool converted = fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, snapshot_buf);

   esp_camera_fb_return(fb);

   if(!converted){
       ei_printf("Conversion failed\n");
       return false;
   }

    if ((img_width != EI_CAMERA_RAW_FRAME_BUFFER_COLS)
        || (img_height != EI_CAMERA_RAW_FRAME_BUFFER_ROWS)) {
        do_resize = true;
    }

    if (do_resize) {
        ei::image::processing::crop_and_interpolate_rgb888(
        out_buf,
        EI_CAMERA_RAW_FRAME_BUFFER_COLS,
        EI_CAMERA_RAW_FRAME_BUFFER_ROWS,
        out_buf,
        img_width,
        img_height);
    }


    return true;
}

static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr)
{
    // we already have a RGB888 buffer, so recalculate offset into pixel index
    size_t pixel_ix = offset * 3;
    size_t pixels_left = length;
    size_t out_ptr_ix = 0;

    while (pixels_left != 0) {
        // Swap BGR to RGB here
        // due to https://github.com/espressif/esp32-camera/issues/379
        out_ptr[out_ptr_ix] = (snapshot_buf[pixel_ix + 2] << 16) + (snapshot_buf[pixel_ix + 1] << 8) + snapshot_buf[pixel_ix];

        // go to the next pixel
        out_ptr_ix++;
        pixel_ix+=3;
        pixels_left--;
    }
    // and done!
    return 0;
}

#if !defined(EI_CLASSIFIER_SENSOR) || EI_CLASSIFIER_SENSOR != EI_CLASSIFIER_SENSOR_CAMERA
#error "Invalid model for current sensor"
#endif


void setupLedFlash() {
#if defined(LED_GPIO_NUM)
  ledcAttach(LED_GPIO_NUM, 5000, 8);
#else
  log_i("LED flash is disabled -> LED_GPIO_NUM undefined");
#endif
}


void setup() {
    // put your setup code here, to run once:
    Serial.begin(115200);

    while (!Serial);
    Serial.println("Edge Impulse Inferencing Demo");
        //SETUP ESP NOW 
    //setting wifi
    WiFi.mode(WIFI_STA);
    // Init ESP-NOW
    //Can't get out unless it's set
    while (esp_now_init() != ESP_OK) {
      Serial.println("NO ESP_NOW X_X");
      delay(50);
    }
    Serial.println("ESP NOW Ready");
    delay(50);
    // Once ESPNow is successfully Init, we will register for Send CB to
    // get the status of Trasnmitted packet
    esp_now_register_send_cb(esp_now_send_cb_t(onDataSent));
    Serial.println("Sender ready");
    delay(50);
    // Register peer
    memcpy(peer_info.peer_addr, BROADCAST_ADDR, 6);
    peer_info.channel = 0;
    peer_info.encrypt = false;

    // Add peer
    if (esp_now_add_peer(&peer_info) != ESP_OK) {
      Serial.println(F("Failed to add peer"));
      return;
    }
    Serial.println("Peer ready");
    delay(50);
    // //Sleep mode for energy consumption
    // esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();
    
    // switch(wakeup_reason) {
    //     case ESP_SLEEP_WAKEUP_EXT0:
    //         ei_printf("Wakeup by GPIO pin\r\n");
    //         break;
    //     case ESP_SLEEP_WAKEUP_UNDEFINED:
    //         ei_printf("First boot\r\n");
    //         break;
    //     default:
    //         ei_printf("Other wakeup\r\n");
    //         break;
    // }
    
    //pinMode(GPIO_NUM_13, INPUT_PULLDOWN);

    //Setup LED FLash if LED pin is defined 
    #if defined(LED_GPIO_NUM)
      setupLedFlash();
      ledcWrite(LED_GPIO_NUM, 15);
      delay(500);
      ledcWrite(LED_GPIO_NUM, 0);
    #endif

    if (ei_camera_init() == false) {
        ei_printf("Failed to initialize Camera!\r\n");
    }
    else {
        ei_printf("Camera initialized\r\n");
    }

    ei_printf("\nStarting continuous inference in 2 seconds...\n");
    ei_sleep(2000);
    snapshot_buf = (uint8_t*)ps_malloc(EI_CAMERA_RAW_FRAME_BUFFER_COLS * EI_CAMERA_RAW_FRAME_BUFFER_ROWS * EI_CAMERA_FRAME_BYTE_SIZE);

    // check if allocation was successful
    if(snapshot_buf == nullptr) {
        ei_printf("ERR: Failed to allocate snapshot buffer!\n");
        return;
    }

}


void loop() {
    data_camera = {};
    // instead of wait_ms, we'll wait on the signal, this allows threads to cancel us...
    if (ei_sleep(5) != EI_IMPULSE_OK) {
        return;
    }


    ei::signal_t signal;
    signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
    signal.get_data = &ei_camera_get_data;

    ledcWrite(LED_GPIO_NUM, 45);
    ei_sleep(5);

    if (ei_camera_capture((size_t)EI_CLASSIFIER_INPUT_WIDTH, (size_t)EI_CLASSIFIER_INPUT_HEIGHT, snapshot_buf) == false) {
        ei_printf("Failed to capture image\r\n");
        //free(snapshot_buf);
        return;
    }

    // Run the classifier
    ei_impulse_result_t result = { 0 };
    //ei_printf("Free heap before inference: %d\n", ESP.getFreeHeap());
    ei_printf("Running classifier...\n");
    EI_IMPULSE_ERROR err = run_classifier(&signal, &result, debug_nn);
    //
    ei_printf("Classifier done!\n");
    if (err != EI_IMPULSE_OK) {
        ei_printf("ERR: Failed to run classifier (%d)\n", err);
        return;
    }

    // print the predictions
    ei_printf("Predictions (DSP: %d ms., Classification: %d ms., Anomaly: %d ms.): \n",
                result.timing.dsp, result.timing.classification, result.timing.anomaly);

  ei_impulse_result_bounding_box_t object_found{nullptr, 0, 0, 0, 0, 0.0f};
  #if EI_CLASSIFIER_OBJECT_DETECTION == 1
      ei_printf("Object detection bounding boxes:\r\n");
      for (uint32_t i = 0; i < result.bounding_boxes_count; i++) {

          ei_impulse_result_bounding_box_t bb = result.bounding_boxes[i];
          // Nothing found 
          if (bb.value == 0) {
              continue;
          }
          ei_printf("  %s (%f) [ x: %u, y: %u, width: %u, height: %u ]\r\n",
                  bb.label,
                  bb.value,
                  bb.x,
                  bb.y,
                  bb.width,
                  bb.height);
          //if it's not a can or plastic bottle 
          const uint8_t label_code_model{(bb.label != nullptr) ? LABELS_MODEL.at(bb.label) : 0};  //assume is background by default
          if (label_code_model == 0 ){// only background detected
            ei_printf("No actual object or tag identified");
            continue;
          }
          if (bb.value < 0.33) {//ideally 85
            ei_printf("Object %s with confidence %f discarded /n", bb.label, bb.value);
              continue;
          }
          //  if(bb.value <= object_found.value){
          //   ei_printf("Current bounding box has higher confidence");
          //   continue; // not better than current best
          //  } 
          object_found = bb; //save the object found with highest confidence


      }

      //Prepare data to send if found valid and has the highest confidence
      if(object_found.value > 0.0f){
        data_camera.confidence = object_found.value;
        data_camera.label_code = LABELS_MODEL.at(object_found.label);
        //calculate centroid of object valid to pick and angle to turn
        uint32_t center_x = object_found.x + (object_found.width / 2);
        uint32_t center_y = object_found.y + (object_found.height / 2);
        data_camera.angle_align = ( (EI_CAMERA_RAW_FRAME_BUFFER_COLS/2)  - (float)center_x) * PIXEL_ANGLE_RATIO; //angle + left image , angle - right image
        data_camera.center_x = center_x;
        data_camera.center_y = center_y;
        //confirm with a blink that an object was sent!
        ledcWrite(LED_GPIO_NUM, 0);
      }

      //Send message via ESP-NOW
      esp_err_t send_result = esp_now_send(BROADCAST_ADDR, (uint8_t *)&data_camera, sizeof(data_camera));
      if (send_result == ESP_OK) {
        Serial.println(F("Data sent :  \n"));
        Serial.printf("Sent Data -> Label Code: %u, Conf: %.2f, Angle: %.2f\n", 
                          data_camera.label_code, 
                          data_camera.confidence, 
                          data_camera.angle_align);
      }else{
        Serial.println(F("Error sending the data"));
      }
  #endif


    //free(snapshot_buf);
    // // then sleep TODO: SETUP FUNCTION TOO 
    // esp_sleep_enable_ext0_wakeup(GPIO_NUM_13, 1);
    // esp_deep_sleep_start();  // ← goes to sleep here

}




