
#include <Math.h>

#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ------------------------------------------------------------------------------------------------------

// Max size of this struct is 32 bytes - NRF24L01 buffer limit
//Needs to be synchronised so the same as in the receiver side code
struct Transmission_Data {
  int FL = 0;
  int FR = 0;
  int BL = 0;
  int BR = 0;
};

// ------------------------------------------------------------------------------------------------------

const bool DEBUG = false;
const bool SCREEN = true;

//JoyStick
#define JS_BUTTON A11
#define JS_UD A9 //UP/DOWN
#define JS_LR A10 //LEFT/RIGHT
#define JS_YAW A8 //TWIST

//Radio
RF24 radio(7, 8); // CE, CSN
const byte address[6] = "00001";

//OLED screen
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
#define SCREEN_SDA_PIN 20SDA  //Has to be on MEGA
#define SCREEN_SCL_PIN 21SCL //Has to be on MEGA
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

//Loop
//#define UPDATE_INTERVALL 30
#define UPDATE_INTERVALL 60
//Data
int js_ud = -1;     // UP / ODWN
int js_lr = -1;     // LEFT / RIGHT
int js_yaw = -1;    // YAW
int js_button = -1; //BUTTON
int js_button_data = 2; //aka high speed mode (if == 2), slow mode if == 1

const int js_data_center_adjust = 420;
const int js_data_center_cutoff = 50; //LOW THEN THIS WILL SET TO 0
const int js_data_limit_cutoff = 400; //HIGH THEN THIS WILL BE LIMITED TO THIS
int max_possible_input = js_data_limit_cutoff-js_data_center_cutoff; //SO THERE WILL BE A TOTAL RANGE OF 0 TO (js_data_limit_cutoff-js_data_center_cutoff) or 350 currently

//MotorSpeeds
const int MIN_MS_SPEED = 90; //LOWER AND THE MOTORS WONT TURN AT ALL
int max_possible_ms = 255-90; //SO THE REAL RANGE IS FROM -165 to 165
int FL = 0;
int FR = 0;
int BL = 0;
int BR = 0;

void setup() {

  Serial.begin(9600);
  Serial.println("Starting ROBO_BOB_CONTROLLER V2 - Juhu");

  //Init joystick
  pinMode(JS_BUTTON, INPUT_PULLUP);

  //Init radio
  radio.begin();
  radio.openWritingPipe(address);
  radio.setPALevel(RF24_PA_MAX); //Set power usage, min or max or something between
  radio.stopListening(); //Sender - not receiving

  //OLED display
  //Quelle: https://38-3d.co.uk/de/blogs/blog/so-verwenden-sie-ein-0-91-zoll-oled-display-mit-arduino?currency=EUR&srsltid=AfmBOoqIj9Wnm4KpKObnjLKeQzDcpvI0PivSC67GCo3Zy3qcXv162tsC
  //Mit Problemfix: You will also need to install the latest Adafruit BusIO library. Search for "Adafruit BusIO" from https://github.com/adafruit/Adafruit-GFX-Library
  bool display_init = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  drawScreen("Initialising...", "");
  delay(750);
  
  //Internal LED
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  
  Serial.println("Startup complete!");
  
}

// ------------------------------------------------------------------------------------------------------

void loop() {

  readJoystickValues();

  calcMotorSpeeds();

  sendToRobot();

  debugData();

  delay(UPDATE_INTERVALL); //Always on a delay
  
}

// ------------------------------------------------------------------------------------------------------
// GET DATA FROM JOYSTICK

void readJoystickValues() {
  
  //SOURCE: https://www.crazy-logic.co.uk/archives/1053
  
  js_ud = filter_read( ( analogRead(JS_UD) - js_data_center_adjust ) * (-1) );
  js_lr = filter_read( ( analogRead(JS_LR) - js_data_center_adjust ) * (-1) );
  js_yaw = filter_read( analogRead(JS_YAW) - js_data_center_adjust );
  
  int old_js_button = js_button;
  js_button = analogRead(JS_BUTTON);

  if( (old_js_button - js_button) > 500) {
    //Click detected
    js_button_data += 1;
    if(js_button_data > 2) {
      js_button_data = 1;
    }
  }
  
}

int filter_read(int raw_value) {

  if(raw_value > js_data_center_cutoff*(-1) && raw_value < js_data_center_cutoff) {
    //IN CUTOFF RANGE
    return 0;
  }else if(raw_value > js_data_limit_cutoff) {
    //TOP MAX LIMIT
    return js_data_limit_cutoff - js_data_center_cutoff;
  }else if(raw_value < js_data_limit_cutoff*(-1)) {
    //BOTTOM MAX LIMIT
    return js_data_limit_cutoff*(-1) + js_data_center_cutoff;
  }else {
    //ADJUSTED TO LOWER CUTTOFF
    if(raw_value < 0) {
      return raw_value + js_data_center_cutoff;
    }else {
      return raw_value - js_data_center_cutoff;
    }
  }
  
}

// ------------------------------------------------------------------------------------------------------
// CALC MOTOR SPEEDs

// INPUT RANGE: -350 to 350
// MOTOR RANGE: -165 to 165
void calcMotorSpeeds() {

  if(js_yaw != 0) {
    //CRAWL MODE
    calcCrawlMode();
  }else {
    //NORMAL DRIVE MODE
    calcDriveMode();
  }
  
}

const double frontBuff = 1.0;
const double backBuff = 0.9;

void calcCrawlMode() {

  int inputSpeed = corrolateInputAndSpeed(js_yaw, max_possible_input, getMaxSpeed(true));
  int frontSpeed = (int) (inputSpeed*frontBuff);
  int backSpeed = (int) (inputSpeed*backBuff);
  FL = frontSpeed*(-1); //When positive input, turn backwards (because of mecanum wheels)
  FR = frontSpeed*(1);  //When positive input, turn forward (because of mecanum wheels)
  BL = backSpeed*(1);   //When positive input, turn forward (because of mecanum wheels)
  BR = backSpeed*(-1); //When positive input, turn backwards (because of mecanum wheels)
  if(DEBUG) { Serial.println(" > CrawlMode"); }
  
}

void calcDriveMode() {

  int speed_ud = corrolateInputAndSpeed(js_ud, max_possible_input, getMaxSpeed(false));
  int speed_lr = corrolateInputAndSpeed(js_lr, max_possible_input, getMaxSpeed(false));

  int speed_leftside = speed_ud-(speed_lr/2);
  int speed_rightside = speed_ud+(speed_lr/2);
  
  FL = (int) (speed_leftside*frontBuff);
  FR = (int) (speed_rightside*frontBuff);
  BL = (int) (speed_leftside*backBuff);
  BR = (int) (speed_rightside*backBuff);
  if(DEBUG) { Serial.println(" > DriveMode"); }
  
}

int corrolateInputAndSpeed(int input, int max_input, int max_speed) {

  double percentage = ((double) max_speed) / ((double) max_input);
  return (int) (percentage * input);
  
}

int getMaxSpeed(bool strave) {

  if(js_button_data == 1) {
    //Slow speed mode
    if(strave == true) {
      //STRAVE
      return (int) max_possible_ms/3.0;
    }else {
      //DRIVE
      return (int) max_possible_ms/6.0; 
    }
  }else {
    //Normal (full) speed mode
    return max_possible_ms;
  }
  
}

// ------------------------------------------------------------------------------------------------------
// SEND VIA RADIO

void sendToRobot() {

  Transmission_Data data = createTransmittionData();

  digitalWrite(LED_BUILTIN, HIGH);
  radio.write(&data, sizeof(Transmission_Data));
  delay(20);
  digitalWrite(LED_BUILTIN, LOW);
  
}

//Packs the given data into the data struct, size limit: 32 bytes!
Transmission_Data createTransmittionData() {
  Transmission_Data data; //New struct
  data.FL = FL;
  data.FR = FR;
  data.BL = BL;
  data.BR = BR;
  return data;
}

// ------------------------------------------------------------------------------------------------------
// DEBUG

void debugData() {
  
  //DEBUG (serial plotter):
  if(DEBUG) { 
    Serial.println("UD: " + String(js_ud) + " | LR: " + String(js_lr) + " | YAW: " + String(js_yaw) + " | BUTTON: " + String(js_button_data));
    Serial.println("FL: " + String(FL) + " FR: " + String(FR) + " BL: " + String(BL) + " BR: " + String(BR));
    Serial.println("--------------------------------------------------------------");
  }
  
  //DEBUG (display)
  if(SCREEN) { 
    String st_joystick = "" + String(js_ud) + " | " + String(js_lr) + " | " + String(js_yaw);
    String st_ms = "" + String(FL) + "|" + String(FR) + " | " + String(BL) + "|" + String(BR);
    drawScreen(st_joystick, st_ms);
  }
  
}

// ------------------------------------------------------------------------------------------------------
// SCREEN

void drawScreen(String message_1, String message_2) {
  
  display.clearDisplay();
  display.setTextSize(1);  // Text size
  display.setTextColor(SSD1306_WHITE);
  display.fillRect(1, 1, SCREEN_WIDTH, 1, SSD1306_WHITE); // x, y, width, height, color
  display.fillRect(1, SCREEN_HEIGHT-1, SCREEN_WIDTH, 1, SSD1306_WHITE); // x, y, width, height, color
  display.setCursor(8, 7);
  display.println(message_1);
  display.setCursor(8, 20);
  display.println(message_2);
  if(js_yaw == 0) {
    //Normal drive mode (aka not crawl mode)
    display.fillRect(1, 1, 5, SCREEN_HEIGHT, SSD1306_WHITE); // x, y, width, height, color
  }
  if(js_button_data == 2) {
    //Normaö speed mode (aka not slow mode)
    display.fillRect((SCREEN_WIDTH-5), 1, 5, SCREEN_HEIGHT, SSD1306_WHITE); // x, y, width, height, color
  }
  display.display();
  
}

/*

//Disable flag
bool disable_all = false;

//Joystick
#define JS_BUTTON 6 //Joystick - button - digital
#define JS_X A0 //Joystick - x-axis - analog
#define JS_Y A1 //Joystick - y-axis - analog
#define JS_X_CENTER 503
#define JS_Y_CENTER 513
int js_x = 0; //The offset from the center pos
int js_y = 0; //The offset from the center pos
bool js_button = false;
bool js_button_toggle = false;

//Radio
RF24 radio(7, 8); // CE, CSN
const byte address[6] = "00001";

//LEDs
#define L_MODE 9
#define L_STRENGTH_1 10
#define L_STRENGTH_2 11
#define L_STRENGTH_3 12

//Button
#define B_PIN 22
bool b_state = false;
bool b_state_toggle = false;
int b_strength_counter = 1; //1, 2 or 3

//General
#define UPDATE_INTERVALL 50 //The intervall in ms in which we scan and send the new data
#define DEBUG false 

// ------------------------------------------------------------------------------------------------------

// Max size of this struct is 32 bytes - NRF24L01 buffer limit
//Needs to be synchronised so the same as in the receiver side code
struct Transmission_Data {
  bool t = false;   //Button toggle
  int s = 1;        //Strength level
  int x = 0;        //x-axis
  int y = 0;        //y-axis
};

// ------------------------------------------------------------------------------------------------------
//https://howtomechatronics.com/tutorials/arduino/arduino-wireless-communication-nrf24l01-tutorial/

void setup() {

  disable_all = false;

  Serial.begin(9600);
  Serial.println("Starting ROBO_BOB_CONTROLLER - Juhu");
  Serial.print("Update intervall: "); Serial.println(UPDATE_INTERVALL);

  //Init joystick
  pinMode(JS_BUTTON, INPUT);
  digitalWrite(JS_BUTTON, HIGH);

  //Init radio
  radio.begin();
  radio.openWritingPipe(address);
  radio.setPALevel(RF24_PA_MAX); //Set power usage, min or max or something between
  radio.stopListening(); //Sender - not receiving

  //LEDs
  pinMode(L_MODE, OUTPUT);
  digitalWrite(L_MODE, LOW);
  pinMode(L_STRENGTH_1, OUTPUT);
  digitalWrite(L_STRENGTH_1, LOW);
  pinMode(L_STRENGTH_2, OUTPUT);
  digitalWrite(L_STRENGTH_2, LOW);
  pinMode(L_STRENGTH_3, OUTPUT);
  digitalWrite(L_STRENGTH_3, LOW);

  //Button
  pinMode(B_PIN, INPUT);
  
  //Internal LED
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  
  Serial.println("Startup complete!");
  
}

// ------------------------------------------------------------------------------------------------------

void loop() {

  updateButtonState(); //Enables / Disables everything so keep checking
  if(disable_all == false) {
    updateJoystickData();
    Transmission_Data data = createTransmittionData(js_button_toggle, b_strength_counter, js_x, js_y);
    sendData(data); 
    updateVisuals();
    delay(UPDATE_INTERVALL);
  }else {
    updateVisuals(); //Keep updating visuals
    delay(UPDATE_INTERVALL); //Always on a delay
  }
  
}

// ------------------------------------------------------------------------------------------------------

//Reads the values from the joystick and updates the representing vars js_x, js_y, js_button
void updateJoystickData() {
  bool tmp_js_button = (digitalRead(JS_BUTTON)-1)*(-1); //Invert the LOW (0) signal on press to a true (1) signal in variable
  if(tmp_js_button != js_button) {
    //Button state change
    js_button_action(tmp_js_button);
  }
  js_button = tmp_js_button;
  js_x = removeZeroJiggle(analogRead(JS_X)-JS_X_CENTER);
  js_y = removeZeroJiggle(analogRead(JS_Y)-JS_Y_CENTER);
  if(DEBUG == true) {
    Serial.print("> Joystick read: x=");
    Serial.print(js_x);
    Serial.print(" | y=");
    Serial.print(js_y);
    Serial.print(" | strength=");
    Serial.print(b_strength_counter);
    Serial.print(" | toggle=");
    Serial.print(js_button_toggle);
    Serial.println(""); 
  }
}

//Executes the given button action depending on the new button state
void js_button_action(bool newState) {
  if(newState == 1) {
    //Now pressed
  }else {
    //Now released
    js_button_toggle = !js_button_toggle;
  }
}

//Remove jiggle from value around 0
int removeZeroJiggle(int value) {
  if(value >= -2 && value <= 2) {
    return 0;
  }
  return value;
}

// ------------------------------------------------------------------------------------------------------

long time_counter = 0;
//Reads the values from the external button and updates the representing vars
void updateButtonState() {

  bool newState = digitalRead(B_PIN);
  
  if(newState != b_state) {
    //Some change of state
    time_counter = 0; //Reset on change
    if(disable_all == false) {
      //If not disabled do normal action
      if(newState == true) {
        //Now pressed
        b_state_toggle = true;
      }else {
        //Now released
        b_state_toggle = false;

        //Do toggle action here
        b_strength_counter = b_strength_counter+1;
        if(b_strength_counter > 3) {
          b_strength_counter = 1;
        }
        
      } 
    }
  }else {
    //Same state
    if(newState == true && time_counter >= 50) { //50 is a try and error delay for a long button press in correlation to the delay during disable time
      //Button is pressed for some while
      if(disable_all == true) {
        //Only reduce once to counter button update on release
        b_strength_counter = b_strength_counter-1;
      }
      disable_all = !disable_all;
      time_counter = 0; //Reset after update
      Serial.print("New active state: "); Serial.println(disable_all);
    }else {
      time_counter++;
    }
  }
  b_state = newState;
  
}

// ------------------------------------------------------------------------------------------------------

//Packs the given data into the data struct, size limit: 32 bytes!
Transmission_Data createTransmittionData(boolean button_toggle, int strength_level, int x, int y) {
  Transmission_Data data; //New struct
  data.t = button_toggle;
  data.s = strength_level;
  data.x = x*(-1); //x is inverted from the joystick
  data.y = y;
  return data;
}

//Send the given Transmission_Data struct over the radio connection, size limit: 32 bytes!
void sendData(Transmission_Data data) {
  digitalWrite(LED_BUILTIN, HIGH);
  radio.write(&data, sizeof(Transmission_Data));
  delay(20);
  digitalWrite(LED_BUILTIN, LOW);
}

// ------------------------------------------------------------------------------------------------------

//Debug in console and set display led states
void updateVisuals() {
  if(DEBUG == true) {
    if(disable_all == false) {
      Serial.print("Data send [Size = "); Serial.print(sizeof(Transmission_Data)); Serial.println(" bytes]"); 
    }else {
      Serial.println("Actions disabled!"); 
    }
  }
  //MODE
  if(disable_all == false) {
    if(js_button_toggle == true) {
      digitalWrite(L_MODE, HIGH);
    }else {
      digitalWrite(L_MODE, LOW);
    }
    //STRENGTH
    if(b_strength_counter == 1) {
      digitalWrite(L_STRENGTH_1, HIGH);
      digitalWrite(L_STRENGTH_2, LOW);
      digitalWrite(L_STRENGTH_3, LOW);
    }else if(b_strength_counter == 2) {
      digitalWrite(L_STRENGTH_1, HIGH);
      digitalWrite(L_STRENGTH_2, HIGH);
      digitalWrite(L_STRENGTH_3, LOW);
    }else if(b_strength_counter == 3) {
      digitalWrite(L_STRENGTH_1, HIGH);
      digitalWrite(L_STRENGTH_2, HIGH);
      digitalWrite(L_STRENGTH_3, HIGH);
    }else {
      digitalWrite(L_STRENGTH_1, LOW);
      digitalWrite(L_STRENGTH_2, LOW);
      digitalWrite(L_STRENGTH_3, LOW);
    }
  }else {
    //Show deactive state
    digitalWrite(L_MODE, LOW);
    digitalWrite(L_STRENGTH_1, LOW);
    digitalWrite(L_STRENGTH_2, LOW);
    digitalWrite(L_STRENGTH_3, LOW);
  }
}
*/


