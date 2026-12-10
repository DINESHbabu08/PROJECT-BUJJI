/*
 PROJECT BUJJI - ESP32 DevKit V1
 Required libraries: U8g2, TinyGPSPlus, ESP32Servo.
 BLE library is included with Espressif ESP32 Arduino core.
 Pin mapping from the project wiring notes.
 IMPORTANT: HC-SR04 ECHO must go through a voltage divider to 3.3V.
*/
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <TinyGPSPlus.h>
#include <ESP32Servo.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

const int PWMA=25, AIN1=26, AIN2=27, PWMB=14, BIN1=32, BIN2=33, STBY=13;
const int SERVO_PIN=23, TRIG_PIN=18, ECHO_PIN=19;
const int GPS_RX=16, GPS_TX=17, ENC_L=34, ENC_R=35;
const float PULSES_PER_CM=12.75f; // Earlier estimate; recalibrate on actual wheel.
const float STOP_CM=20.0f;
const uint32_t CMD_TIMEOUT=1500, TELEMETRY_MS=500, SONAR_MS=100;
const char* BLE_NAME="PROJECT_BUJJI";
const char* SERVICE_UUID="7b2e0001-8f4a-4b8d-a2b7-2d7c6e5f0001";
const char* DATA_UUID="7b2e0002-8f4a-4b8d-a2b7-2d7c6e5f0001";

U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0,U8X8_PIN_NONE);
TinyGPSPlus gps; HardwareSerial gpsSerial(2); Servo scanServo;
BLECharacteristic* dataChar=nullptr;
volatile uint32_t leftCount=0,rightCount=0;
bool connected=false, enabled=false, obstacle=false;
int speedValue=160, servoAngle=90;
float distanceCm=-1;
String modeName="STANDBY", rxLine="";
uint32_t lastCommand=0,lastNotify=0,lastSonar=0;

void IRAM_ATTR leftISR(){leftCount++;}
void IRAM_ATTR rightISR(){rightCount++;}

void stopMotors(){
  analogWrite(PWMA,0); analogWrite(PWMB,0);
  digitalWrite(AIN1,LOW); digitalWrite(AIN2,LOW);
  digitalWrite(BIN1,LOW); digitalWrite(BIN2,LOW);
  digitalWrite(STBY,LOW); modeName="STOPPED";
}
void side(int pwm,int in1,int in2,int v){
  v=constrain(v,-255,255);
  digitalWrite(in1,v>0); digitalWrite(in2,v<0);
  analogWrite(pwm,abs(v));
}
void drive(String d){
  if(!enabled){stopMotors();return;}
  if(d=="FWD" && obstacle){stopMotors();modeName="OBSTACLE_STOP";return;}
  digitalWrite(STBY,HIGH); int s=constrain(speedValue,0,255);
  if(d=="FWD"){side(PWMA,AIN1,AIN2,s);side(PWMB,BIN1,BIN2,s);modeName="FORWARD";}
  else if(d=="REV"){side(PWMA,AIN1,AIN2,-s);side(PWMB,BIN1,BIN2,-s);modeName="REVERSE";}
  else if(d=="LEFT"){side(PWMA,AIN1,AIN2,-s);side(PWMB,BIN1,BIN2,s);modeName="LEFT";}
  else if(d=="RIGHT"){side(PWMA,AIN1,AIN2,s);side(PWMB,BIN1,BIN2,-s);modeName="RIGHT";}
  else stopMotors();
}
float readSonar(){
  digitalWrite(TRIG_PIN,LOW);delayMicroseconds(3);
  digitalWrite(TRIG_PIN,HIGH);delayMicroseconds(10);digitalWrite(TRIG_PIN,LOW);
  unsigned long us=pulseIn(ECHO_PIN,HIGH,25000UL);
  return us?us*0.0343f/2.0f:-1.0f;
}
void updateSonar(){
  if(millis()-lastSonar<SONAR_MS)return;lastSonar=millis();
  float d=readSonar(); if(d>0&&d<400)distanceCm=d;
  obstacle=(distanceCm>0&&distanceCm<STOP_CM);
  if(modeName=="FORWARD"&&obstacle){stopMotors();modeName="OBSTACLE_STOP";}
}
void updateGps(){while(gpsSerial.available())gps.encode(gpsSerial.read());}

String strField(const String&s,const char*k){
  String p=String("\"")+k+"\":";int i=s.indexOf(p);if(i<0)return "";
  i+=p.length();while(i<s.length()&&s[i]==' ')i++;
  if(i>=s.length()||s[i]!='"')return "";int e=s.indexOf('"',i+1);
  return e<0?"":s.substring(i+1,e);
}
int intField(const String&s,const char*k,int def){
  String p=String("\"")+k+"\":";int i=s.indexOf(p);if(i<0)return def;
  i+=p.length();while(i<s.length()&&s[i]==' ')i++;
  int e=i;if(e<s.length()&&s[e]=='-')e++;
  while(e<s.length()&&isDigit(s[e]))e++;
  return e==i?def:s.substring(i,e).toInt();
}
void command(const String&s){
  lastCommand=millis();String c=strField(s,"cmd");
  if(c=="STOP"){enabled=false;stopMotors();}
  else if(c=="START"){enabled=true;stopMotors();modeName="READY";}
  else if(c=="SPEED")speedValue=constrain(intField(s,"speed",speedValue),80,255);
  else if(c=="SERVO"){servoAngle=constrain(intField(s,"angle",servoAngle),0,180);scanServo.write(servoAngle);}
  else if(c=="MOVE"){speedValue=constrain(intField(s,"speed",speedValue),80,255);drive(strField(s,"dir"));}
}
class ServerCB:public BLEServerCallbacks{
 void onConnect(BLEServer*)override{connected=true;enabled=false;stopMotors();lastCommand=millis();}
 void onDisconnect(BLEServer*)override{connected=false;enabled=false;stopMotors();BLEDevice::startAdvertising();}
};
class DataCB:public BLECharacteristicCallbacks{
 void onWrite(BLECharacteristic*c)override{
  std::string v=c->getValue();
  for(char ch:v){if(ch=='\n'||ch=='\r'){if(rxLine.length()){command(rxLine);rxLine="";}}
  else if(rxLine.length()<150)rxLine+=ch;else rxLine="";}
 }
};
void setupBLE(){
 BLEDevice::init(BLE_NAME);BLEServer* server=BLEDevice::createServer();server->setCallbacks(new ServerCB());
 BLEService* service=server->createService(SERVICE_UUID);
 dataChar=service->createCharacteristic(DATA_UUID,BLECharacteristic::PROPERTY_READ|BLECharacteristic::PROPERTY_WRITE|BLECharacteristic::PROPERTY_NOTIFY);
 dataChar->addDescriptor(new BLE2902());dataChar->setCallbacks(new DataCB());dataChar->setValue("{\"mode\":\"STANDBY\"}");
 service->start();BLEAdvertising* adv=BLEDevice::getAdvertising();adv->addServiceUUID(SERVICE_UUID);adv->setScanResponse(true);BLEDevice::startAdvertising();
}
void telemetry(){
 if(!connected||!dataChar||millis()-lastNotify<TELEMETRY_MS)return;lastNotify=millis();
 uint32_t l,r;noInterrupts();l=leftCount;r=rightCount;interrupts();
 uint32_t pulses=(l+r)/2;float meters=(pulses/PULSES_PER_CM)/100.0f;
 bool fix=gps.location.isValid()&&gps.location.age()<10000;
 double lat=fix?gps.location.lat():0,lon=fix?gps.location.lng():0;
 String j="{\"distance\":"+String(distanceCm,1)+",\"obstacle\":"+(obstacle?"true":"false");
 j+=",\"angle\":"+String(servoAngle)+",\"pulses\":"+String(pulses)+",\"meters\":"+String(meters,2);
 j+=",\"lat\":"+String(lat,6)+",\"lon\":"+String(lon,6);
 j+=",\"sats\":"+String(gps.satellites.isValid()?gps.satellites.value():0);
 j+=",\"gpsAge\":"+String(gps.location.isValid()?gps.location.age():999999);
 j+=",\"mode\":\""+modeName+"\"}";
 dataChar->setValue(j.c_str());dataChar->notify();
}
void oledUpdate(){
 static uint32_t t=0;if(millis()-t<500)return;t=millis();
 oled.clearBuffer();oled.setFont(u8g2_font_6x10_tf);oled.drawStr(0,10,"PROJECT BUJJI");
 oled.drawHLine(0,13,128);String a="BLE: "+String(connected?"CONNECTED":"WAITING");oled.drawStr(0,25,a.c_str());
 a="Mode: "+modeName;oled.drawStr(0,37,a.substring(0,20).c_str());
 a="Dist: "+String(distanceCm,1)+" cm";oled.drawStr(0,49,a.c_str());
 a="Servo: "+String(servoAngle)+" deg";oled.drawStr(0,61,a.c_str());oled.sendBuffer();
}
void setup(){
 Serial.begin(115200);
 pinMode(PWMA,OUTPUT);pinMode(AIN1,OUTPUT);pinMode(AIN2,OUTPUT);pinMode(PWMB,OUTPUT);pinMode(BIN1,OUTPUT);pinMode(BIN2,OUTPUT);pinMode(STBY,OUTPUT);
 pinMode(TRIG_PIN,OUTPUT);pinMode(ECHO_PIN,INPUT);pinMode(ENC_L,INPUT);pinMode(ENC_R,INPUT);
 attachInterrupt(digitalPinToInterrupt(ENC_L),leftISR,RISING);attachInterrupt(digitalPinToInterrupt(ENC_R),rightISR,RISING);
 stopMotors();Wire.begin(21,22);oled.begin();
 scanServo.setPeriodHertz(50);scanServo.attach(SERVO_PIN,500,2400);scanServo.write(servoAngle);
 gpsSerial.begin(9600,SERIAL_8N1,GPS_RX,GPS_TX);setupBLE();lastCommand=millis();
 Serial.println("PROJECT BUJJI BLE ready; motors disabled.");
}
void loop(){
 updateGps();updateSonar();
 if(connected&&enabled&&millis()-lastCommand>CMD_TIMEOUT){enabled=false;stopMotors();modeName="COMMAND_TIMEOUT";}
 if(!connected&&enabled){enabled=false;stopMotors();}
 telemetry();oledUpdate();delay(2);
}
