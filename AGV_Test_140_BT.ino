/*
 AGV_Test_140_BT.ino | ESP32 Dev Module (WROOM-32D) | Arduino-ESP32 4.0.0
 Library: MFRC522 1.4.12. Classic Bluetooth SPP: AGV_TEST_BT.
 No Blynk token or Wi-Fi needed. Use one ASCII command per send.
 ? status | a arm, wait for ARM READY | s stop + lock
 f/b forward/reverse jog | l/r left/right 90 deg | t 100 cm | z zero
 n bypass one centered box (20 cm across, 10 cm deep) | c resume after CHECK LINE
 RFID read-only from terminal. Station docking is not a verified function.
 Report calibration fixed below; old NVS calibration is deliberately ignored.
 Disconnect motor supply during upload. First test with wheels raised.
 Check stop switch and clear the swept area before motion. No rear sonar.
 Start with box front 85 cm from axle midpoint O. Nominal finish O = 140 cm.
 A valid echo is required even in open space. Do not bypass stop guards.
*/
#include <Arduino.h>
enum Phase : int;
#include <SPI.h>
#include <MFRC522.h>
#include <atomic>
#include <BluetoothSerial.h>

BluetoothSerial SerialBT;

// Front faces the caster. Check both directions with wheels raised.
const int motorPin[]={26,27,33,14}, polarity[]={1,1};
const int trigPin[]={16,25,32}, echoPin[]={17,39,36}; // F L R, each ECHO through divider
const int PWM_START=240, PWM_RUN=200;  // Report, section 3
const float TRACK=13.5f, TRIP=140, OFFSET=40, PASS_CM=80;
const int STOP_CM=30;
MFRC522 reader(21,22);
String lastUID;
bool readerOK=false, hw=false;
const float k[2]={1.1025f,1.1093f}, gain90[2]={0.937f,0.953f};
volatile uint32_t ticks[2]={};
void IRAM_ATTR leftEdge(){++ticks[0];}
void IRAM_ATTR rightEdge(){++ticks[1];}

struct Cmd {int pin; double value; uint32_t at;};
struct Report {char msg[110],uid[30]; int range[3];uint32_t count[2];};
QueueHandle_t commands, reports;
std::atomic<bool> killNow(false), online(false);
std::atomic<uint32_t> lastNet(0);
void sendCmd(int p,double v){
 if(p==4){if(v>0) killNow=true;return;}
 if(v==0 && p>3)return;
 Cmd c={p,v,millis()};
 if(xQueueSend(commands,&c,0)!=pdTRUE)killNow=true;
}
void networkTask(void*) {
  if(!SerialBT.begin("AGV_TEST_BT")){killNow=true;vTaskDelete(nullptr);return;}

  unsigned long pub = 0;
  bool wasConnected = false;

  for (;;) {
    bool ok = SerialBT.hasClient();

    if (ok != wasConnected) {
      killNow = true;
      wasConnected = ok;
    }

    online = ok;

    if (ok) {
      lastNet = millis();

      for(int budget=16; budget>0 && SerialBT.available(); --budget) {
        char c = SerialBT.read();
        if(c=='\r'||c=='\n'||c==' ')continue;
        if(c>='A'&&c<='Z')c+='a'-'A';
        if(c=='s'){sendCmd(4,1);SerialBT.println("STOP requested");continue;}
        SerialBT.printf("RX %c\n",c);

        switch (c) {
          case 'a': sendCmd(5, 1); break;
          case '?': pub=millis()-1000; break;
          default: SerialBT.println("Use a s f b l r t z n c ?"); break;
          case 'f': sendCmd(0, 1); break;
          case 'b': sendCmd(1, 1); break;
          case 'l': sendCmd(6, 1); break;
          case 'r': sendCmd(7, 1); break;
          case 't': sendCmd(8, 1); break;
          case 'z': sendCmd(9, 1); break;
          case 'n': sendCmd(17, 1); break;
          case 'c': sendCmd(19, 1); break;
        }
      }

      if (millis() - pub >= 500) {
        Report r;

        if (xQueuePeek(reports, &r, 0) == pdTRUE) {
          pub = millis();

          SerialBT.println(r.msg);

          SerialBT.printf(
            "L=%lu | R=%lu\n",
            (unsigned long)r.count[0],
            (unsigned long)r.count[1]
          );

          SerialBT.printf(
            "TRUOC=%d | TRAI=%d | PHAI=%d cm\n",
            r.range[0],
            r.range[1],
            r.range[2]
          );

          SerialBT.printf("UID=%s\n\n", r.uid);
        }
      }
    }

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}
enum Phase : int {IDLE,JOG,LINE,LEFT90,RIGHT90,APPROACH,TURN_OUT,OUTWARD,
 PARALLEL_TURN,PARALLEL,TURN_IN,INWARD,RESTORE,PAUSE_LINE,FINISH_LINE};
Phase phase=IDLE;
uint32_t zeroAt[2],base[2],prevCount[2],pulseAt[2],goal[2];
int direction[2], held=-1;
bool moving=false,permit=false,paused=false;
uint32_t began,stoppedAt,armedAt,quietAt,seen[2],lastUIDat;
int cm[3]={-1,-1,-1}, side=1;
uint32_t pingAt=0,sampled[3]={},freshFrom,rfAt;
int pingIndex=0;
float sHit=0, across=0, along=0, remaining=0;
String stateText="LOCK";
bool netOK(){return online && millis()-lastNet.load()<650;}
void outputWheel(int i,int sign,int pwm){
 sign*=polarity[i];
 int a=motorPin[2*i],b=motorPin[2*i+1];
 if(sign>0){ledcWrite(b,0);ledcWrite(a,pwm);}
 else{ledcWrite(a,0);ledcWrite(b,sign<0?pwm:0);}
}
void off(){
 if(hw){outputWheel(0,0,0);outputWheel(1,0,0);}
 moving=false;held=-1;stoppedAt=millis();
}
void abortTest(String why){
 off();permit=false;paused=false;phase=IDLE;stateText=why;
}
void resetCount(){for(int i=0;i<2;i++)zeroAt[i]=ticks[i];}
void sonar(){
 if(millis()-pingAt<65)return;
 int i=pingIndex;pingIndex=(i+1)%3;pingAt=millis();
 digitalWrite(trigPin[i],HIGH);delayMicroseconds(10);digitalWrite(trigPin[i],LOW);
 unsigned long us=pulseIn(echoPin[i],HIGH,24000);
 cm[i]=(us>=116 && us<=23200)?int((us+29)/58):-1;
 sampled[i]=millis();
}
bool validRange(int i){return cm[i]>=2 && millis()-sampled[i]<320;}
void pollTag(){
 if(!readerOK||moving||millis()-rfAt<170)return;
 rfAt=millis();byte answer[2],n=2;
 auto result=reader.PICC_WakeupA(answer,&n);
 if(result!=MFRC522::STATUS_OK || !reader.PICC_ReadCardSerial())return;
 String id;
 for(int i=0;i<reader.uid.size;i++){
   byte x=reader.uid.uidByte[i];if(x<16)id+='0';id+=String(x,HEX);
 }
 id.toUpperCase();lastUID=id;lastUIDat=millis();
 reader.PICC_HaltA();reader.PCD_StopCrypto1();
}
bool freshUID(){return lastUID.length()>0 && millis()-lastUIDat<600;}
bool calibrated(){return k[0]>0 && k[1]>0;}
float distanceO(){return ((ticks[0]-base[0])*k[0]+(ticks[1]-base[1])*k[1])*0.5f;}
bool pivot(){return direction[0]!=direction[1];}
bool autoPhase(){return phase>=APPROACH && phase<=FINISH_LINE;}
void stopLeg(){
 off();paused=true;freshFrom=millis();
}
void startLeg(Phase next,int spin,float dist,const char* label){
 // spin +1 left, -1 right, 0 straight
 if(!netOK()||killNow||!permit||!calibrated()){abortTest("LOCK / K?");return;}
 if(!spin && (!validRange(0)||cm[0]<=STOP_CM)){abortTest("FRONT BLOCK / ECHO");return;}
 float length=spin ? TRACK*PI/4*gain90[spin>0?0:1] : dist;
 if(length<=0||length>TRIP){abortTest("BAD LENGTH");return;}
 phase=next;paused=false;stateText=label;began=millis();
 for(int i=0;i<2;i++){
   goal[i]=lroundf(length/k[i]);
   if(goal[i]<2){abortTest("TOO FEW TICKS");return;}
   direction[i]=spin?(i?spin:-spin):1;
   base[i]=prevCount[i]=ticks[i];pulseAt[i]=began;
 }
 moving=true;
}
void advanceAuto(){
 if(!paused || millis()-freshFrom<420)return;
 if(millis()-freshFrom>1400){abortTest("SETTLE TIMEOUT");return;}
 if(millis()-quietAt<170)return;
 paused=false;
 if(phase==LINE||phase==LEFT90||phase==RIGHT90||phase==FINISH_LINE){
   abortTest(phase==FINISH_LINE?"END 140 - CHECK FLOOR":"DONE");return;
 }
 // Only for one known 20 x 10 cm box, centered in a pre-cleared test area.
 // Each pivot requires a pre-checked swept disk, radius >=21 cm about O.
 if(!validRange(0)||!validRange(1)||!validRange(2)){abortTest("NO ECHO F/L/R");return;}
 if(cm[1]<15||cm[2]<15||cm[0]<12){abortTest("CLEARANCE");return;}
 switch(phase){
 case APPROACH:
   sHit=distanceO();
   if(cm[0]>STOP_CM+3 || sHit<15 || sHit>95 || cm[0]<20){abortTest("CHECK BOX / BRAKE");return;}
   side=cm[1]>=cm[2]?1:-1;
   if(cm[side>0?1:2]<65){abortTest("SIDE <65");return;}
   startLeg(TURN_OUT,side,0,side>0?"OUT LEFT":"OUT RIGHT");break;
 case TURN_OUT:
   if(cm[0]<OFFSET+35){abortTest("EXIT BLOCKED");return;}
   startLeg(OUTWARD,0,OFFSET,"OFFSET 40");break;
 case OUTWARD:
   across=distanceO();
   if(across<36||across>47){abortTest("OFFSET ERROR");return;}
   startLeg(PARALLEL_TURN,-side,0,"FACE ROUTE");break;
 case PARALLEL_TURN:
   if(cm[0]<PASS_CM+35){abortTest("PASS BLOCKED");return;}
   startLeg(PARALLEL,0,PASS_CM,"PASS 80");break;
 case PARALLEL:
   along=distanceO();
   if(along<78||along>85||cm[side>0?2:1]<across+35){abortTest("NO RETURN SPACE");return;}
   if(sHit + along + 4 > TRIP){
    abortTest("NO ROOM TO 140");
    return;
}
   startLeg(TURN_IN,-side,0,"TURN IN");break;
 case TURN_IN:
   if(cm[0]<across+35){abortTest("RETURN BLOCKED");return;}
   startLeg(INWARD,0,across,"BACK TO LINE");break;
 case INWARD:
   if(fabs(distanceO()-across)>4){abortTest("OFFSET MISMATCH");return;}
   startLeg(RESTORE,side,0,"RESTORE HEADING");break;
 case RESTORE:
   remaining=TRIP-sHit-along;
   if(remaining<4){abortTest("END / CHECK");return;}
   off();phase=PAUSE_LINE;armedAt=millis();stateText="CHECK LINE: c "+String(remaining,1)+"cm";break;
 default:abortTest("STATE ERROR");
 }
}
void runMotion(){
 if(!moving)return;
 uint32_t now=millis(),dt=now-began;
 if(phase==JOG){
   if(dt>=(held==1?180u:350u)){
     int was=held;off();phase=IDLE;stateText="JOG END";
     if(was==1){stateText="REVERSE END / SCAN UID";}
     return;
   }
   if(held==0 && (!validRange(0)||cm[0]<=STOP_CM)){abortTest("FRONT STOP");return;}
   return;
 }
 if(dt>(pivot()?3000u:15000u)){abortTest("TIMEOUT");return;}
 if(!pivot()){
   if(!validRange(0)){abortTest("NO FRONT ECHO");return;}
   if(cm[0]<=STOP_CM){
     if(phase==APPROACH)stopLeg();else abortTest("FRONT STOP");
     return;
   }
 }
 if(autoPhase()){
   if(!validRange(1)||!validRange(2)){abortTest("SIDE ECHO");return;}
   if(cm[1]<10||cm[2]<10||(pivot()&&(!validRange(0)||cm[0]<8))){abortTest("TOO CLOSE");return;}
 }
 uint32_t n[2]={ticks[0]-base[0],ticks[1]-base[1]};
 if(n[0]>=goal[0] && n[1]>=goal[1]){
   if(phase==APPROACH)abortTest("NO BOX / LIMIT");else stopLeg();return;
 }
 float diff=n[0]*k[0]-n[1]*k[1];
 if(fabs(diff)>5){abortTest("WHEEL DIFF");return;}
 for(int i=0;i<2;i++){
   if(n[i]>=goal[i]){outputWheel(i,0,0);continue;}
   if(prevCount[i]!=ticks[i]){prevCount[i]=ticks[i];pulseAt[i]=now;}
   if(now-pulseAt[i]>450){abortTest("NO ENCODER");return;}
   float lag=i?diff:-diff;
   int pwm=dt<85?PWM_START:PWM_RUN+constrain((int)(lag*10),-22,28);
   outputWheel(i,direction[i],pwm);
 }
}
void command(int p,double v){
 if(killNow || !netOK()){abortTest("STOP");return;}
 if(p<4 && !v){
   if(phase==JOG && held==p){
     off();phase=IDLE;stateText="JOG END";
     if(p==1){stateText="REVERSE END / SCAN UID";}
   }
   return;
 }
 if(p==19 && phase!=PAUSE_LINE){if(phase==IDLE)stateText="NOT AT CHECK LINE";return;}
 if(p==19 && phase==PAUSE_LINE && permit){
   startLeg(FINISH_LINE,0,remaining,"FINAL STRAIGHT");return;
 }
 if(phase!=IDLE || moving || paused)return;
 if(p==9){resetCount();stateText="COUNTS ZERO";return;}
 if(p==5){
   if(!hw||!netOK()||killNow||millis()-quietAt<250){stateText="CHECK HW / WAIT";return;}
   permit=true;armedAt=millis();stateText="READY";return;
 }
 if(!permit){stateText="SEND a FIRST";return;}
 if(millis()-stoppedAt<250 || millis()-quietAt<150){stateText="WAIT FOR STOP";return;}
 armedAt=millis();
 if(p<=3){
   if(p==0&&(!validRange(0)||cm[0]<=STOP_CM)){abortTest("FRONT STOP");return;}
   held=p;phase=JOG;began=millis();moving=true;stateText="JOG";
   outputWheel(0,(p==1||p==2)?-1:1,PWM_START);
   outputWheel(1,(p==1||p==3)?-1:1,PWM_START);return;
 }
 if(p==6||p==7||p==8||p==17){
   if(!calibrated()){abortTest("CHECK k");return;}
   resetCount();
   if(p==6||p==7)startLeg(p==6?LEFT90:RIGHT90,p==6?1:-1,0,p==6?"LEFT 90":"RIGHT 90");
   if(p==8)startLeg(LINE,0,100,"LINE 100");
   if(p==17){
     if(!validRange(1)||!validRange(2)||min(cm[1],cm[2])<20||!validRange(0)||cm[0]<45||cm[0]>110){
       abortTest("CHECK TEST AREA");return;
     }
     startLeg(APPROACH,0,100,"SEEK BOX");
   }
 }
}
void setup(){
 for(int pin:motorPin){pinMode(pin,OUTPUT);digitalWrite(pin,LOW);}
 hw=true;
 for(int pin:motorPin){if(!ledcAttach(pin,18000,8))hw=false;else ledcWrite(pin,0);}
 pinMode(34,INPUT);pinMode(35,INPUT);
 attachInterrupt(34,leftEdge,RISING);attachInterrupt(35,rightEdge,RISING);
 for(int i=0;i<3;i++){pinMode(trigPin[i],OUTPUT);digitalWrite(trigPin[i],LOW);pinMode(echoPin[i],INPUT);}
 SPI.begin(18,19,23,21);reader.PCD_Init();
 byte version=reader.PCD_ReadRegister(MFRC522::VersionReg);
 readerOK=version!=0 && version!=255;
 commands=xQueueCreate(16,sizeof(Cmd));reports=xQueueCreate(1,sizeof(Report));
 if(!commands||!reports){while(true)delay(1000);}
 xTaskCreatePinnedToCore(networkTask,"bt",12288,nullptr,1,nullptr,0);
}
void loop(){
 static uint32_t statusAt=0;
 for(int i=0;i<2;i++)if(seen[i]!=ticks[i]){seen[i]=ticks[i];quietAt=millis();}
 bool stop=killNow.exchange(false);
 if(stop || !netOK()){
   if(stop||permit||moving||phase!=IDLE)abortTest(stop?"STOP":"LINK LOST");
   xQueueReset(commands);
 }else{
   if(permit && (phase==IDLE||phase==PAUSE_LINE) && millis()-armedAt>30000)abortTest("ARM TIMEOUT");
   Cmd c;
   if(xQueueReceive(commands,&c,0)==pdTRUE && millis()-c.at<400)command(c.pin,c.value);
   if(killNow||!netOK())abortTest("STOP");else{runMotion();advanceAuto();}
 }
 sonar();pollTag();
 if(millis()-statusAt>=120){
   statusAt=millis();Report r={};
   snprintf(r.msg,sizeof(r.msg),"%s %s k%.4f/%.4f g%.3f/%.3f",
     permit?"ARM":"OFF",hw?stateText.c_str():"PWM FAIL",k[0],k[1],gain90[0],gain90[1]);
   snprintf(r.uid,sizeof(r.uid),"%s",!readerOK?"READER ERROR":freshUID()?lastUID.c_str():"NO TAG");
   for(int i=0;i<3;i++)r.range[i]=validRange(i)?cm[i]:-1;
   for(int i=0;i<2;i++)r.count[i]=ticks[i]-zeroAt[i];
   xQueueOverwrite(reports,&r);
 }
 delay(2);
}


