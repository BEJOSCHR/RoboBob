
#include <Math.h>

#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

// ------------------------------------------------------------------------------------------------------

#define M_FL 1 //FrontLeft
#define M_FR 2 //FrontRight
#define M_BL 3 //BackLeft
#define M_BR 4 //BackRight

#define FORWARD 1
#define BACKWARD 2
#define BRAKE 3

//Motors
// > FL
#define M_FL_IN1_D 28 //Motor - FrontLeft - Richtung_1 - Digital
#define M_FL_IN2_D 26 //Motor - FrontLeft - Richtung_2 - Digital
#define M_FL_SPEED_A 4 //Motor - FrontLeft - Speed - Analog
int m_fl_speed = 0; //Motor - FrontLeft - speed - int
int m_fl_direction = BRAKE; //Motor - FrontLeft - direction - int 
// > FR
#define M_FR_IN1_D 30 //Motor - FrontRight - Richtung_1 - Digital
#define M_FR_IN2_D 32 //Motor - FrontRight - Richtung_2 - Digital
#define M_FR_SPEED_A 6 //Motor - FrontRight - Speed - Analog
int m_fr_speed = 0; //Motor - FrontRight - speed - int
int m_fr_direction = BRAKE; //Motor - FrontRight - direction - int 
// > BL
#define M_BL_IN1_D 24 //Motor - BackLeft - Richtung_1 - Digital
#define M_BL_IN2_D 22 //Motor - BackLeft - Richtung_2 - Digital
#define M_BL_SPEED_A 5 //Motor - BackLeft - Speed - Analog
int m_bl_speed = 0; //Motor - BackLeft - speed - int
int m_bl_direction = BRAKE; //Motor - BackLeft - direction - int 
// > BR
#define M_BR_IN1_D 34 //Motor - BackRight - Richtung_1 - Digital
#define M_BR_IN2_D 36 //Motor - BackRight - Richtung_2 - Digital
#define M_BR_SPEED_A 7 //Motor - BackRight - Speed - Analog
int m_br_speed = 0; //Motor - BackRight - speed - int
int m_br_direction = BRAKE; //Motor - BackRight - direction - int 

//Speed
//#define MIN_SPEED 74 // So speeds given from 1 = 128 to 181 = 255 (Range: 1 to 181 aka 75 to 255)
#define MIN_SPEED 90 // So speeds given from 1 = 128 to 165 = 255 (Range: 1 to 165 aka 91 to 255)
int strength_level = 1; //1, 2 or 3 - low, medium and high
int MAX_POWER = 130; //init on low strength level
int MAX_SPEED = MAX_POWER-MIN_SPEED;
const int MAX_SPEED_UP = 503;
const int MAX_SPEED_DOWN = 517;
int MAX_TURN = MAX_POWER-MIN_SPEED;
const int MAX_TURN_LEFT = 505;
const int MAX_TURN_RIGHT = 511;

//Break
#define BRAKE_REVERSE_DELAY 20 //When breaking give a short impulse in the opposite direction to stop the motor
int brake_delay = 0;

//Radio
RF24 radio(2, 3); // CE, CSN
const byte address[6] = "00001";
#define MAX_NONE_RECEIVES 5 
int noneReceives = MAX_NONE_RECEIVES; //Set to max, so it gives a sound on connect

//Sound
#define SOUND_PIN 10

#define UPDATE_INTERVALL 70 //The intervall in ms in which we scan and send the new data
#define DEBUG false 

// ------------------------------------------------------------------------------------------------------

// Max size of this struct is 32 bytes - NRF24L01 buffer limit
//Needs to be synchronised so the same as in the receiver side code
struct Transmission_Data {
  int FL = 0;
  int FR = 0;
  int BL = 0;
  int BR = 0;
};

Transmission_Data last_data;

// ------------------------------------------------------------------------------------------------------

void setup() {

  Serial.begin(9600);
  Serial.println("Starting ROBO_BOB V2 - Jippi");

  // M_FL
  pinMode(M_FL_IN1_D, OUTPUT);
  pinMode(M_FL_IN2_D, OUTPUT);
  pinMode(M_FL_SPEED_A, OUTPUT);
  digitalWrite(M_FL_IN1_D, LOW);
  digitalWrite(M_FL_IN2_D, LOW);
  // M_FR
  pinMode(M_FR_IN1_D, OUTPUT);
  pinMode(M_FR_IN2_D, OUTPUT);
  pinMode(M_FR_SPEED_A, OUTPUT);
  digitalWrite(M_FR_IN1_D, LOW);
  digitalWrite(M_FR_IN2_D, LOW);
  // M_BL
  pinMode(M_BL_IN1_D, OUTPUT);
  pinMode(M_BL_IN2_D, OUTPUT);
  pinMode(M_BL_SPEED_A, OUTPUT);
  digitalWrite(M_BL_IN1_D, LOW);
  digitalWrite(M_BL_IN2_D, LOW);
  // M_BR
  pinMode(M_BR_IN1_D, OUTPUT);
  pinMode(M_BR_IN2_D, OUTPUT);
  pinMode(M_BR_SPEED_A, OUTPUT);
  digitalWrite(M_BR_IN1_D, LOW);
  digitalWrite(M_BR_IN2_D, LOW);

  //Radio
  radio.begin();
  radio.openReadingPipe(0, address);
  radio.setPALevel(RF24_PA_MAX);
  radio.startListening();

  //Sound
  pinMode(SOUND_PIN, OUTPUT);
  digitalWrite(SOUND_PIN, LOW);

  //Internal LED
  pinMode(LED_BUILTIN, OUTPUT);

  Serial.println("Startup complete!");
  
}

// ------------------------------------------------------------------------------------------------------
//https://howtomechatronics.com/tutorials/arduino/arduino-wireless-communication-nrf24l01-tutorial/

void loop() {

  // Check whether there is data to be received
  if(radio.available()) {

    fineConnection();
        
    Transmission_Data data = receiveData();

    //Do stuff
    int FL = data.FL;
    int FR = data.FR;
    int BL = data.BL;
    int BR = data.BR;
    adjustMotors(FL, FR, BL, BR);
    
    last_data = data;    
    if(DEBUG == true) {
      Serial.println(" > FL: " + String(FL) + " FR: " + String(FR) + " BL: " + String(BL) + " BR: " + String(BR));
    }
  }else {
    
    noConnection();
    
  }

  delay(UPDATE_INTERVALL);
  
}

// ===================================================================
//Motor adjust

void adjustMotors(int FL, int FR, int BL, int BR) {

  motorAction(M_FL, commandFromSpeed(FL), adjustedSpeed(FL));
  motorAction(M_FR, commandFromSpeed(FR), adjustedSpeed(FR));
  motorAction(M_BL, commandFromSpeed(BL), adjustedSpeed(BL));
  motorAction(M_BR, commandFromSpeed(BR), adjustedSpeed(BR));
  
}

//From a given motor speed calc forward, backward or break
int commandFromSpeed(int speed) {

  if(speed == 0) {
     return BRAKE;
  }else if(speed < 0) {
    return BACKWARD;
  }else {
    return FORWARD;
  }
  
}

//Adjust speed to RANGE and ONLY POSITIVE
int adjustedSpeed(int speed) {

  speed = abs(speed)+MIN_SPEED;

  if(speed > 255) {
    // LIMIT SPEED
    speed = 255;
  }

  return speed;
  
}

//Change the speed and the direction of the given motor 
//Uses enmus motor=M_FL,M_FR,M_BL,M_BR and command=FORWARD,BACKWARD,BRAKE
void motorAction(int motor, int command, int speed) {
  
  switch(motor) {
    case M_FL:
      motorDirection(M_FL_IN1_D, M_FL_IN2_D, command, m_fl_direction);
      analogWrite(M_FL_SPEED_A, speed);
      m_fl_direction = command;
      m_fl_speed = speed;
      break;
    case M_FR:
      motorDirection(M_FR_IN1_D, M_FR_IN2_D, command, m_fr_direction);
      analogWrite(M_FR_SPEED_A, speed);
      m_fr_direction = command;
      m_fr_speed = speed;
      break;
    case M_BL:
      motorDirection(M_BL_IN1_D, M_BL_IN2_D, command, m_bl_direction);
      analogWrite(M_BL_SPEED_A, speed);
      m_bl_direction = command;
      m_bl_speed = speed;
      break;
    case M_BR:
      motorDirection(M_BR_IN1_D, M_BR_IN2_D, command, m_br_direction);
      analogWrite(M_BR_SPEED_A, speed);
      m_br_direction = command;
      m_br_speed = speed;
      break;
  }
  
}

//Change the direction on the given motor pins 
//Uses enmus command=FORWARD,BACKWARD,BRAKE
void motorDirection(int pin_in1, int pin_in2, int command, int last_command) {
  switch(command) {
    case FORWARD:
      digitalWrite(pin_in1, LOW);
      digitalWrite(pin_in2, HIGH);
      break;
    case BACKWARD:
      digitalWrite(pin_in1, HIGH);
      digitalWrite(pin_in2, LOW);
      break;
    case BRAKE:
      //If a delay is set, Give a short imulse with previous set speed int the opposite direction to enhance breaking power for the given delay time
      if(brake_delay > 0) {
        if(last_command == FORWARD) {
          digitalWrite(pin_in1, HIGH);
          digitalWrite(pin_in2, LOW);
          delay(brake_delay);
        }else if(last_command == BACKWARD) {
          digitalWrite(pin_in1, LOW);
          digitalWrite(pin_in2, HIGH);
          delay(brake_delay);
        }
      }
      digitalWrite(pin_in1, LOW);
      digitalWrite(pin_in2, LOW);
      break;
  }
}

// ===================================================================
// Connection

void noConnection() {
  if(noneReceives > MAX_NONE_RECEIVES) {
    //Blink
    digitalWrite(LED_BUILTIN, HIGH);
    delay(50);
    digitalWrite(LED_BUILTIN, LOW);
  }else{
    noneReceives += 1;
    if(noneReceives == MAX_NONE_RECEIVES) {
      //First disconnect - 3x SOUND and break
      adjustMotors(0, 0, 0, 0); //BREAK
      for(int i = 3 ; i > 0 ; i--) {
        digitalWrite(SOUND_PIN, HIGH);
        delay(30);
        digitalWrite(SOUND_PIN, LOW);
        delay(60);
      }
    }
  }
  if(DEBUG == true) {
    Serial.println("Nothing received");
  }
}

void fineConnection() {
  if(noneReceives >= MAX_NONE_RECEIVES) {
    //First connect - 1x SOUND
    digitalWrite(SOUND_PIN, HIGH);
    delay(30);
    digitalWrite(SOUND_PIN, LOW);
  }
  noneReceives = 0;
}

// ------------------------------------------------------------------------------------------------------

//Receive a given Transmission_Data struct over the radio connection, size limit: 32 bytes!
Transmission_Data receiveData() {
  Transmission_Data data;
  radio.read(&data, sizeof(Transmission_Data)); // Read the whole data and store it into the 'data' structure
  return data;
}

