#include <math.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <esp_timer.h>

const int NTC=34, SP=35, FAULT=32;
const int HEATER=25, SERVO=19, LED=26, BUZZER=27;
const float Kh=2.0, Kc=1.5, tau=30.0, dt=0.02;
const float Kp=0.08, Ki=0.003, Kd=0.015, alpha=0.1;

Adafruit_SSD1306 display(128,64,&Wire,-1);
QueueHandle_t telemetryQueue, commandQueue;
TaskHandle_t controlHandle, monitorHandle;

float temp=25, ambient=25, sp=45, raw=25, pv=25;
float bias=0, noise=0, residual=0;
float error=0, P=0, I=0, D=0, prevPV=25, pid=0;
float heater=0, cooler=0;
int pwm=0, angle=0, faultCount=0;
int alarmState=0, tripReason=0, resetStatus=0;
bool ntcOK=true, oledOK=false, trip=false;
bool filterInit=false, pidInit=false, aw=false;
bool buzzer=false, sensorWarning=false;

uint32_t samples=0, exec=0, maxExec=0;
uint32_t interval=20000, jitter=0, overruns=0, noDelay=0;

struct ProcessData {
  float time,sp,pv,temp,raw,ambient,error,pid;
  float heater,cooler,P,I,D,bias,noise,residual;
  int pwm,angle,alarm,reset,core;
  bool trip,buzzer,aw,ntcOK;
  uint32_t exec,maxExec,interval,jitter,overruns,noDelay;
};

void updateOLED(const ProcessData &d);
void printData(const ProcessData &d);

float readNTC() {
  int adc=analogRead(NTC);
  if(adc<=0 || adc>=4095) return NAN;
  return 1.0/(log(1.0/(4095.0/adc-1.0))/3950.0
              +1.0/298.15)-273.15;
}

float readSetpoint() {
  return 30.0+analogRead(SP)*30.0/4095.0;
}

float readBias() {
  float b=analogRead(FAULT)*16.0/4095.0-8.0;
  return fabs(b)<0.15 ? 0.0 : b;
}

void updatePlant() {
  temp+=dt*(Kh*heater-Kc*cooler-(temp-ambient)/tau);
}

void readMeasurement() {
  noise=random(-50,51)/100.0;
  raw=temp+bias+noise;
  pv=filterInit ? alpha*raw+(1-alpha)*pv : raw;
  filterInit=true;
  residual=raw-temp;
}

void resetPID() {
  P=I=D=0;
  error=sp-pv;
  aw=false;
  pidInit=false;
}

float calculatePID() {
  error=sp-pv;
  P=Kp*error;
  if(!pidInit) {
    prevPV=pv;
    pidInit=true;
  }
  D=-Kd*(pv-prevPV)/dt;
  float newI=I+Ki*error*dt;
  float u=P+newI+D;
  aw=(u>1 && error>0)||(u<-1 && error<0);
  if(!aw) I=newI;
  prevPV=pv;
  return constrain(P+I+D,-1.0f,1.0f);
}

void updateActuators() {
  pwm=round(heater*255);
  angle=round(cooler*180);
  ledcWrite(HEATER,pwm);
  float pulse=500.0+angle*1900.0/180.0;
  ledcWrite(SERVO,round(pulse*65536.0/20000.0));
}

const char* alarmText(int a) {
  switch(a) {
    case 1: return "WARN: SENSOR";
    case 2: return "WARN: HIGH TEMP";
    case 3: return "TRIP: HIGH TEMP";
    case 4: return "TRIP: NTC ERROR";
    default: return "STATUS: NORMAL";
  }
}

void evaluateAlarms(bool reset) {
  if(fabs(residual)>2.0) {
    if(faultCount<50) faultCount++;
  } else faultCount=0;

  sensorWarning=faultCount>=50;

  if(!ntcOK) {
    trip=true;
    tripReason=4;
  } else if((pv>=70 || temp>=70) && !trip) {
    trip=true;
    tripReason=3;
  }

  if(reset) {
    if(ntcOK && pv<60 && temp<60 &&
       fabs(residual)<1.0 && !sensorWarning) {
      trip=false;
      tripReason=0;
      resetStatus=1;
      resetPID();
    } else resetStatus=2;
  }

  alarmState=trip ? tripReason :
             (pv>=65 || temp>=65) ? 2 :
             sensorWarning ? 1 : 0;
}

void updateAlarmOutputs() {
  digitalWrite(LED,alarmState!=0);
  buzzer=trip || (alarmState!=0 && millis()%1000<250);
  ledcWrite(BUZZER,buzzer ? 128 : 0);
}

void updateOLED(const ProcessData &d) {
  if(!oledOK) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setTextWrap(false);
  display.setCursor(18,0);
  display.print("THERMAL CONTROL");
  display.setCursor(0,9);
  display.printf("SP:%.1f PV:%.1f",d.sp,d.pv);
  display.setCursor(0,18);
  display.printf("TRUE:%.1f C",d.temp);
  display.setCursor(0,27);
  display.printf("HEAT:%.0f%% COOL:%.0f%%",d.heater,d.cooler);
  display.setCursor(0,36);
  display.printf("PID:%+.1f%%",d.pid);
  display.setCursor(0,45);
  display.printf("BIAS:%+.1f C",d.bias);
  display.setCursor(0,56);
  display.print(alarmText(d.alarm));
  display.display();
}

void controlTask(void *parameter) {
  TickType_t lastWake=xTaskGetTickCount();
  int64_t prevStart=0;

  while(true) {
    int64_t start=esp_timer_get_time();
    if(prevStart!=0) {
      interval=start-prevStart;
      uint32_t j=abs((int32_t)interval-20000);
      if(j>jitter) jitter=j;
    }
    prevStart=start;

    float a=readNTC();
    ntcOK=isfinite(a);
    if(ntcOK) ambient=a;
    sp=readSetpoint();
    bias=readBias();

    bool reset=false;
    char cmd;
    while(xQueueReceive(commandQueue,&cmd,0)==pdTRUE) {
      if(cmd=='R') reset=true;
      if(cmd=='T') temp=72.0;
    }

    float trueTemp=temp;
    readMeasurement();
    evaluateAlarms(reset);

    if(trip) {
      resetPID();
      pid=-1.0;
    } else pid=calculatePID();

    heater=max(0.0f,pid);
    cooler=max(0.0f,-pid);

    updateActuators();
    updateAlarmOutputs();
    updatePlant();

    ProcessData d={};
    d.time=samples*dt;
    d.sp=sp; d.pv=pv; d.temp=trueTemp;
    d.raw=raw; d.ambient=ambient;
    d.error=error; d.pid=pid*100;
    d.heater=heater*100; d.cooler=cooler*100;
    d.P=P; d.I=I; d.D=D;
    d.bias=bias; d.noise=noise; d.residual=residual;
    d.pwm=pwm; d.angle=angle;
    d.alarm=alarmState; d.reset=resetStatus;
    d.trip=trip; d.buzzer=buzzer;
    d.aw=aw; d.ntcOK=ntcOK;
    d.core=xPortGetCoreID();

    exec=esp_timer_get_time()-start;
    if(exec>maxExec) maxExec=exec;
    if(exec>=20000) overruns++;

    d.exec=exec; d.maxExec=maxExec;
    d.interval=interval; d.jitter=jitter;
    d.overruns=overruns; d.noDelay=noDelay;

    xQueueOverwrite(telemetryQueue,&d);
    samples++;

    if(xTaskDelayUntil(&lastWake,pdMS_TO_TICKS(20))==pdFALSE)
      noDelay++;
  }
}

void printData(const ProcessData &d) {
  Serial.printf(
    "{\"time\":%.2f,\"sp\":%.2f,\"pv\":%.2f,"
    "\"model\":%.2f,\"raw\":%.2f,\"ambient\":%.2f,"
    "\"error\":%.2f,\"pid\":%.2f,\"heater\":%.2f,"
    "\"cooler\":%.2f,\"pwm\":%d,\"angle\":%d,"
    "\"bias\":%.2f,\"noise\":%.2f,\"residual\":%.2f,"
    "\"alarm\":%d,\"trip\":%d,\"buzzer\":%d,"
    "\"reset\":%d,\"ntc_ok\":%d,\"aw\":%d,"
    "\"p\":%.3f,\"i\":%.3f,\"d\":%.3f,"
    "\"control_core\":%d,\"monitor_core\":%d,"
    "\"exec_us\":%lu,\"max_exec_us\":%lu,"
    "\"interval_us\":%lu,\"jitter_us\":%lu,"
    "\"overruns\":%lu,\"no_delay\":%lu}\n",
    d.time,d.sp,d.pv,d.temp,d.raw,d.ambient,
    d.error,d.pid,d.heater,d.cooler,d.pwm,d.angle,
    d.bias,d.noise,d.residual,d.alarm,d.trip,d.buzzer,
    d.reset,d.ntcOK,d.aw,d.P,d.I,d.D,
    d.core,(int)xPortGetCoreID(),
    (unsigned long)d.exec,(unsigned long)d.maxExec,
    (unsigned long)d.interval,(unsigned long)d.jitter,
    (unsigned long)d.overruns,(unsigned long)d.noDelay);
}

void monitoringTask(void *parameter) {
  TickType_t lastWake=xTaskGetTickCount();
  ProcessData d;

  while(true) {
    for(int i=0;i<16 && Serial.available();i++) {
      char c=Serial.read();
      if(c=='r') c='R';
      if(c=='t') c='T';
      if(c=='R'||c=='T') {
        if(xQueueSend(commandQueue,&c,0)!=pdTRUE)
          Serial.println("Command Queue Full");
      }
    }

    if(xQueuePeek(telemetryQueue,&d,0)==pdTRUE) {
      updateOLED(d);
      printData(d);
    }
    xTaskDelayUntil(&lastWake,pdMS_TO_TICKS(200));
  }
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  pinMode(NTC,INPUT);
  pinMode(SP,INPUT);
  pinMode(FAULT,INPUT);
  pinMode(LED,OUTPUT);
  digitalWrite(LED,LOW);

  bool h=ledcAttach(HEATER,1000,8);
  bool s=ledcAttach(SERVO,50,16);
  bool b=ledcAttachChannel(BUZZER,2000,8,8);

  if(!h || !s || !b) {
    Serial.println("PWM Initialization Failed");
    if(h) ledcWrite(HEATER,0);
    if(b) ledcWrite(BUZZER,0);
    digitalWrite(LED,HIGH);
    while(true) delay(100);
  }

  updateActuators();
  ledcWrite(BUZZER,0);
  Wire.begin(21,22);
  Wire.beginTransmission(0x3C);
  if(Wire.endTransmission()==0)
    oledOK=display.begin(SSD1306_SWITCHCAPVCC,0x3C);

  Serial.println(oledOK ? "OLED Initialized" : "OLED Failed");

  float a=readNTC();
  ntcOK=isfinite(a);
  if(ntcOK) ambient=a;
  temp=pv=prevPV=ambient;

  telemetryQueue=xQueueCreate(1,sizeof(ProcessData));
  commandQueue=xQueueCreate(4,sizeof(char));

  if(!telemetryQueue||!commandQueue) {
    Serial.println("Queue Creation Failed");
    while(true) delay(100);
  }

  Serial.println("Phase 7: Industrial Thermal Controller");
  Serial.println("T = Simulated Trip, R = Reset");

  if(xTaskCreatePinnedToCore(monitoringTask,"Monitor",
     8192,NULL,1,&monitorHandle,0)!=pdPASS) {
    Serial.println("Monitoring Task Failed");
    while(true) delay(100);
  }

  if(xTaskCreatePinnedToCore(controlTask,"PID",
     4096,NULL,3,&controlHandle,1)!=pdPASS) {
    vTaskDelete(monitorHandle);
    Serial.println("Control Task Failed");
    while(true) delay(100);
  }
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}