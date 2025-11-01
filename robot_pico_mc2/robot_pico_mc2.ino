/* 
 * This file is part of the XXX distribution (https://github.com/xxxx or http://xxx.github.io).
 * Copyright (c) 2015 Liviu Ionescu.
 * 
 * This program is free software: you can redistribute it and/or modify  
 * it under the terms of the GNU General Public License as published by  
 * the Free Software Foundation, version 3.
 *
 * This program is distributed in the hope that it will be useful, but 
 * WITHOUT ANY WARRANTY; without even the implied warranty of 
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU 
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License 
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 */


/*
 * Code for the raspberry pico motor control
 * this code receive commands from the raspberry on its serail
 * and positions from the encoder pico on the other serial
 * double PID loop (speed/position) is not yet implemented
 * but since it works pretty well like this, we'll wait a little
 * 
 * UTSL for the commands, for example:
 *   mdva,[motorN],[dest],[speed],[accel]: move the specified motor
 *    (sorry: v is for vitesse in French)
 *   mdpt,[motorN],[direction],[pwm],[time]: apply a single current
 *    on a the selected motor during time ms (useful for the plier)
 *   es:  forward cmd to the encoder pico
 *   
 * When mdva is called, an accel phase, stable phase if enough travel, decel phase curve are calculated
 * the motor is then asked to follow this curve
 * you can play with the planner: http://sl8500.saitis.net/mc/mc.html
 * motor 0 and 1 are actually simply linked and only upper encoder is used (should be upgraded in the future)
 */


#include <PID_v1.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/irq.h"

#define VERSION "pico_mc2_2025-10-09"

#define relayBatPin 6

#define PIN_SERIAL_TX2 (8ul)
#define PIN_SERIAL_RX2 (9ul)
#define motN 6

#define UART0_RX_LEN 2048 

#define amux_sdo 2
#define amux_latch 3
#define amux_clock 4
#define amux_sdi 5
#define amux_oe 22

#define cmdPort Serial

int minBatDV = 150; // minimum voltage before turning BAT off: decivolt 150 = 15V

volatile int pos[motN] = { 0, 0, 0, 0, 0, 0};  // global positions register
volatile int serialPErrors = 0;
volatile int encConfDone = 0;
volatile int encLineRX = 0;
volatile char encRXBuf[1024];
volatile int posCount = 0;

volatile int nUartRx0 = 0;
volatile char uart0RxBuf[UART0_RX_LEN];
volatile int uart0RxLen = 0;
int uart0RxRPos =0;
volatile int uart0RxWPos = 0;

int serDeb = 0;

int posRate = 0;
int shift_errors = 0;
int sendStats = 1;

int loopRate = 0;

const int motPwmPin[motN] = { 10, 12, 14, 16, 18, 20 };
const int motDirPin[motN] = { 11, 13, 15, 17, 19, 21 };

double Setpoint[motN], Input[motN], Output[motN];

double Kp[motN] = { 3, 3, 3, 1, 3, 3 };
double Ki[motN] = { 5, 5, 5, 5, 5, 5 };
double consKi[motN] = { 0, 0, 0, 1, 0, 5 };
double Kd[motN] = { 0, 0, 0, 0, 0, 0 };

int invDir[motN] = { 0, 0, 0, 0, 0, 0 };
int pwmMax[motN] = { 100, 100, 100, 100, 255, 100 }; // forward direction
int pwmMin[motN] = { -100, -100, -100, -100, -255, -100 }; // backward direction
int pidON[motN] = {0, 0, 0, 0, 0, 0};
int distAgKi[motN]= {50, 50, 50, 250, 50, 50};

int maxMoveErr[motN] = { 0, 0, 0, 0, 0, 0 };
int maxAllowedMoveErr[motN] = { 1000, 1000, 1000, 1000, 1000, 1000 };
int blDcCtrlOut = 0x3FFFC0; 
int muxLedStat;

int testPwmDuration[motN]= {0, 0, 0, 0, 0, 0};
unsigned int testPwmStartMillis[motN]= {0, 0, 0, 0, 0, 0};


//Stream *cmdPort = (Stream *)Serial;
//HardwareSerial& cmdPort = Serial;

PID m0PID(&Input[0], &Output[0], &Setpoint[0], Kp[0], Ki[0], Kd[0], DIRECT);
PID m2PID(&Input[2], &Output[2], &Setpoint[2], Kp[2], Ki[2], Kd[2], DIRECT);
PID m3PID(&Input[3], &Output[3], &Setpoint[3], Kp[3], Ki[3], Kd[3], DIRECT);
PID m4PID(&Input[4], &Output[4], &Setpoint[4], Kp[4], Ki[4], Kd[4], DIRECT);
PID m5PID(&Input[5], &Output[5], &Setpoint[5], Kp[5], Ki[5], Kd[5], DIRECT);



void setup() {
  Serial.begin(115200); // usb for control cmds
  //Serial1.begin(115200); // gpio 0, 1 for control cmds
  uart_init(uart0, 115200);
  gpio_set_function(0, GPIO_FUNC_UART);
  gpio_set_function(1, GPIO_FUNC_UART);
  uart_set_format(uart0, 8, 1, UART_PARITY_NONE);
  uart_set_hw_flow(uart0, false, false);
  uart_set_fifo_enabled(uart0, false);

  irq_set_exclusive_handler(UART0_IRQ, uart0_irq_routine);
  irq_set_enabled(UART0_IRQ, true);
  uart_set_irq_enables(uart0, true, false);

  pinMode(relayBatPin, OUTPUT);

  pinMode(amux_sdi, OUTPUT);
  pinMode(amux_clock, OUTPUT);
  pinMode(amux_latch, OUTPUT);
  pinMode(amux_oe, OUTPUT);
  digitalWrite(amux_oe,LOW);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN,HIGH);
  analogWriteFreq(20000);
  for(int m=0; m<motN; m++) {
    pinMode(motPwmPin[m], OUTPUT);
    pinMode(motDirPin[m], OUTPUT);
  }

  setup_PID();
}

void setup_PID () {
  m0PID.SetMode(AUTOMATIC); m0PID.SetSampleTime(1);  m0PID.SetOutputLimits(pwmMin[0], pwmMax[0]); m0PID.SetTunings(Kp[0], Ki[0], Kd[0]);
  m2PID.SetMode(AUTOMATIC); m2PID.SetSampleTime(1);  m2PID.SetOutputLimits(pwmMin[2], pwmMax[2]); m2PID.SetTunings(Kp[2], Ki[2], Kd[2]);
  m3PID.SetMode(AUTOMATIC); m3PID.SetSampleTime(1);  m3PID.SetOutputLimits(pwmMin[3], pwmMax[3]); m3PID.SetTunings(Kp[3], Ki[3], Kd[3]);
  m4PID.SetMode(AUTOMATIC); m4PID.SetSampleTime(1);  m4PID.SetOutputLimits(pwmMin[4], pwmMax[4]); m4PID.SetTunings(Kp[4], Ki[4], Kd[4]);
  m5PID.SetMode(AUTOMATIC); m5PID.SetSampleTime(1);  m5PID.SetOutputLimits(pwmMin[5], pwmMax[5]); m5PID.SetTunings(Kp[5], Ki[5], Kd[5]);  
}

void setup1() {
  Serial2.begin(460800); // encoder pico, too lazy to implement it via SPI
  delay(1000);
  Serial2.print("as,1\n");

}

void loop() {
  static int loopc = 0;
  static int oldtime = millis()/1000;
  static int loopCount = 0;

  int inputs[16];

  get_inputs(inputs);
  
  int thisTime;
  loopc++;
  thisTime = 0;
  if((loopc & 0xFF) == 0xFF) {
    thisTime = 1;
    if(inputs[11] < minBatDV) {
        digitalWrite(relayBatPin, LOW);
    }
  }
  
  if(encLineRX) {
    uart0_printf("esrx,%s\r",encRXBuf);
    encLineRX = 0;
  }
  
  if(sendStats && thisTime) {
    Serial.printf("status,");
    uart0_printf("status,");

    for(int i=0; i<motN; i++) {
     Serial.printf("%i,",pos[i]);
     uart0_printf("%i,",pos[i]);
    }
    for(int i=0; i<12; i++) {
     Serial.printf("%i,",inputs[i]);
     uart0_printf("%i,",inputs[i]);
    }    
    Serial.printf("%i,%i,%i,%i\r\n",serialPErrors,encConfDone,shift_errors,nUartRx0);
    uart0_printf("%i,%i,%i,%i\r\n",serialPErrors,encConfDone,shift_errors,nUartRx0);
    if(serDeb){
         uart0_printf("uart0RxRPos %i, uart0RxWPos %i, uart0RxLen %i\n",uart0RxRPos,uart0RxWPos,uart0RxLen);
         for (int ll = 0; ll < 512; ll+= 16) {
             uart0_printf("%4X ",ll);
             for(int cc = 0; cc < 16; cc++) {
                  uart0_printf("%2X%c",uart0RxBuf[ll+cc],uart0RxRPos%512==(ll+cc)?'<':' ');
             }
             for(int cc = 0; cc < 16; cc++) {
                  uart0_printf("%c",uart0RxBuf[ll+cc]>31?uart0RxBuf[ll+cc]:'.');
             }
             uart0_printf("\n");
         }
    }
  }

  for(int m=0; m<motN; m++) {
     Input[m] = pos[m];
     moveCompute(m, 0, &Setpoint[m], 0, 0, 0);
  }  

  if(pidON[0]) { m0PID.SetTunings(Kp[0], (abs(Input[0]-Setpoint[0]) < distAgKi[0])?Ki[0]:0, Kd[0]); m0PID.Compute(); }
  if(pidON[2]) { m2PID.SetTunings(Kp[2], (abs(Input[2]-Setpoint[2]) < distAgKi[2])?Ki[2]:0, Kd[2]); m2PID.Compute(); }
  if(pidON[3]) { m3PID.SetTunings(Kp[3], (abs(Input[3]-Setpoint[3]) < distAgKi[3])?Ki[3]:0, Kd[3]); m3PID.Compute(); }
  if(pidON[4]) { m4PID.SetTunings(Kp[4], (abs(Input[4]-Setpoint[4]) < distAgKi[4])?Ki[4]:0, Kd[4]); m4PID.Compute(); }
  if(pidON[5]) { m5PID.SetTunings(Kp[5], (abs(Input[5]-Setpoint[5]) < distAgKi[5])?Ki[5]:0, Kd[5]); m5PID.Compute(); }

  for(int m=0; m<motN; m++) {
     if(pidON[m]) {
        int e = abs(Setpoint[m] - pos[m]);
        if (maxMoveErr[m] < e) { maxMoveErr[m] = e; }
        if (e > maxAllowedMoveErr[m] && m != 1) {
          pidON[m]=0;
          if(m == 0) pidON[1]=0; // hack: also stop second lower lateral motor
          uart0_printf("maxErrStopMove,%i,%i\r\n",m,e);
        }
        if(m == 1) { // hack: replicate tork on second lower lateral motor
          digitalWrite(motDirPin[m],(Output[0]<0)^invDir[m]);
          analogWrite(motPwmPin[m],abs(Output[0]));          
        } else {
          digitalWrite(motDirPin[m],(Output[m]<0)^invDir[m]);
          analogWrite(motPwmPin[m],abs(Output[m]));
        }
     } else if(testPwmDuration[m] == 0) {
        analogWrite(motPwmPin[m],0);
     }
     
     if(testPwmDuration[m] && millis() - testPwmStartMillis[m] > testPwmDuration[m]) {
        analogWrite(motPwmPin[m],0);
        testPwmDuration[m] = 0;
     }
     
  }
  
  handle_serial();

  if((millis()&512) == 512) {
      digitalWrite(LED_BUILTIN,HIGH);
      muxLedStat = 0x800000;
  } else {
      digitalWrite(LED_BUILTIN,LOW);
      muxLedStat = 0x400000;
  }

  if(oldtime != millis()/1000) {
     oldtime = millis()/1000;
     posRate = posCount;
     posCount = 0;
     loopRate = loopCount;
     loopCount = 0;
  }

  loopCount++;
}

void loop1() {
  // second core is dedicated to poll the encoder serial port and 
  // checking/updating the global positions variables
  // hardware serial buffer of pico is 32 bytes, we don't want to loose
  // messages
  // not a definitive design, more an artistic one ;)
  // at least the main loop have always up to date positions and parsing is not made
  // in interrupts
  static int pline = 0; // line is complete
  static char s[1024];
  static int sp = 0;

  char ib;
  
  while (Serial2.available() && pline == 0) {
     ib = Serial2.read();
     if (ib) {
      s[sp++] = ib;     
      if (sp > 1000) sp = 1000;
     }
     if (ib == 13 || ib == 10) { pline = 1; }
  }     
  
  if (pline) {
    s[sp]=0;
    sp=0;
    pline=0;
    
    if (strncmp(s, "P,", 2) == 0) {
        int p0, p1, p2, p3, p4, p5, sum, cfg;
        if (sscanf(s,"P,%i,%i,%i,%i,%i,%i,%i,%i",
            &p0, &p1, &p2, &p3, &p4, &p5, &sum, &cfg) == 8) {
            if((p0 + p1 + p2 + p3 + p4 + p5)%1000 == sum) {
               pos[0] = p0; pos[1] = p1; pos[2] = p2; 
               pos[3] = p3; pos[4] = p4; pos[5] = p5;
            } else {
               serialPErrors++;
            }
        } else {
            encConfDone++;
        }
        posCount++;
    } else {
      strncpy((char *)encRXBuf,s,1000);
      encLineRX = 1;
    }
  }
 
}


void get_inputs(int * inp) {
  int i=0;

  // bits on serial shift registers module
  // AM1_0 AM1_1 AM1_2 AM2_0 AM2_1 AM2_2 DO 8  DO 9
  // DO10  DO 1  DO 2  DO 3  DO 4  DO 5  DO 6  DO 7
  // DO11  DO12  DO13  DO14  DO15  DO16  DO17  DO18
  // D1-6 BDLC /sleep
  // D9-14 BDLC /brake

  for(int c=0; c<6; c++) { // 6 bdlc fail state
     shiftIO_amux(c | muxLedStat | blDcCtrlOut);
     delayMicroseconds(100);
     inp[i++] = (analogRead(A1) > 300);
     //if(sendStats && thisTime) cmdPort.printf("%3i,",analogRead(A1)/10);
  }
  //if(sendStats && thisTime) cmdPort.printf(" - ");
  for(int c=0; c<3; c++) { // 3 signals from loading head
     shiftIO_amux((c<<3) | muxLedStat | blDcCtrlOut);
     delayMicroseconds(50);
     inp[i++] = (analogRead(A0) > 300);
     //if(sendStats && thisTime) cmdPort.printf("%3i,",analogRead(A0)/10);
  }
  //if(sendStats && thisTime ) cmdPort.printf(" - ");

  for(int c=3; c<8; c+=2) { // 3 voltages (rail, battery, motor power supply)
     shiftIO_amux((c<<3) | muxLedStat | blDcCtrlOut);
     delayMicroseconds(50);
     // deci volts (res div is 1k2/22k) and div on AD is 100K/56K
     
     inp[i++] = (analogRead(A0)*33*(12+220)/12*(100+56)/100/1024);
     //if(sendStats && thisTime) cmdPort.printf("%3i,",analogRead(A0)/10);
  }
  


  inp[7] ^= 1;
  inp[8] ^= 1;
}


void handle_serial() {
   static char s[1024];
   static int sp = 0;
   static int pline = 0;
   
   
   char ib;
  
//   while (cmdPort.available() && pline == 0) {
//    ib = cmdPort.read();

   while (uart0RxLen > 0 && pline == 0) {
    ib = get_uart0_chr();

    if (ib) {
      s[sp++] = ib;
      
      if (sp > 1000) sp = 1000;
    }
    if (ib == 13 || ib == 10) {
      pline = 1;
    }
  }

  if (pline) {
    s[sp] = 0;
    sp = 0;

    pline = 0;

    //cmdPort.printf("You sent %s",s);
    if (strncmp(s, "gver", 4) == 0) {
        uart0_printf("gver,%s\r\n",VERSION);
    } else if (strncmp(s, "mdpt", 4) == 0) {
        int m,d,p,t;
        if (sscanf(s, "mdpt,%i,%i,%i,%i", &m, &d, &p, &t) == 4 && m >= 0 && m < motN) {    
           pidON[m]=0;
           digitalWrite(motDirPin[m],d^invDir[m]);
           analogWrite(motPwmPin[m],p);
           testPwmDuration[m]= t;
           testPwmStartMillis[m]= millis();
           uart0_printf("apply pwm: %i to motor: %i dir: %i during: %i ms (bmil: %i)\r\n",p,m,d,t,testPwmStartMillis[m]);
        } else {
           uart0_printf("Cannot parse %s\n",s);
        }
    } else if(strncmp(s, "ss,1", 4) == 0) {
       sendStats = 1;
    } else if(strncmp(s, "ss,0", 4) == 0) {
       sendStats = 0;
    } else if(strncmp(s, "serdeb,1", 8) == 0) {
       serDeb = 1;
    } else if(strncmp(s, "serdeb,0", 8) == 0) {
       serDeb = 0;
    } else if(strncmp(s, "pidon", 5) == 0) {
       int m;
       if (sscanf(s, "pidon,%i", &m) == 1 && m >=0 && m < motN) {
          Setpoint[m]=pos[m];
          pidON[m]=1;
       }
       
    } else if(strncmp(s, "pidonks", 7) == 0) {
       int m;
       if (sscanf(s, "pidonks,%i", &m) == 1 && m >=0 && m < motN) {
          pidON[m]=1;
       }
    } else if(strncmp(s, "pidoff", 4) == 0) {
       int m;
       if (sscanf(s, "pidoff,%i", &m) == 1 && m >=0 && m < motN) {
          pidON[m]=0;
       }
    } else if (strncmp(s, "relsp", 5) == 0) {
      int m,d;
      if (sscanf(s, "relsp,%i,%i", &m, &d) == 2 && m >=0 && m < motN) {
          Setpoint[m]=pos[m]+d;
          pidON[m]=1;
      }
    } else if (strncmp(s, "abssp", 5) == 0) {
      int m,d;
      if (sscanf(s, "abssp,%i,%i", &m, &d) == 2 && m >=0 && m < motN) {
          Setpoint[m]=d;
          pidON[m]=1;
      }
    } else if (strncmp(s, "getsp", 5) == 0) {
      int m;
      if (sscanf(s, "getsp,%i", &m) == 1 && m >=0 && m < motN) {
          uart0_printf("setpoint,%i,%lf\r\n",m,Setpoint[m]);
      }
    } else if (strncmp(s, "mdva", 4) == 0 || strncmp(s, "mdsa", 4) == 0) {
      int m;
      double dest,vmax, accel; //, startpos;
      //startpos = 0;
      if (sscanf(s, "mdva,%i,%lf,%lf,%lf", &m, &dest, &vmax, &accel) == 4 && m >= 0 && m < motN) {
         Setpoint[m]=pos[m];
         moveCompute(m, 1, &Setpoint[m], dest, vmax, accel); 
         maxMoveErr[m]=0;
         pidON[m]=1;
         if(m==0) { pidON[1]=1; maxMoveErr[m]=1; }  // hack also start down lateral motor
      } else {
         uart0_printf("Cannot parse %s\n",s);  
      }
                
    } else if (strncmp(s, "rmdva", 5) == 0) {
      int m;
      double dest,vmax, accel; //, startpos;
      if (sscanf(s, "rmdva,%i,%lf,%lf,%lf", &m, &dest, &vmax, &accel) == 4 && m >= 0 && m < motN) {
         Setpoint[m]=pos[m];
         moveCompute(m, 1, &Setpoint[m], pos[m] + dest, vmax, accel); 
         maxMoveErr[m]=0;
         pidON[m]=1;
         if(m==0) { pidON[1]=1; maxMoveErr[m]=1; }  // hack also start down lateral motor
      } else {
         uart0_printf("Cannot parse %s\n",s);  
      }
                
    } else if (strncmp(s, "invdir", 6) == 0) {
      int m, id;
      if (sscanf(s, "invdir,%i,%i", &m, &id) == 2 && m >=0 && m < motN) {
         invDir[m] = id;
         uart0_printf("invdir setted to %i for m=%i\r\n",id,m);
      } else {
         uart0_printf("Cannot parse %s\r\n",s);
      }
    } else if (strncmp(s, "minmax", 6) == 0) {
      int m, mi, ma;
      if (sscanf(s, "minmax,%i,%i,%i", &m, &mi, &ma) == 3 && m >=0 && m < motN) {
         pwmMax[m] = ma;
         pwmMin[m] = mi;
         setup_PID();
         uart0_printf("min,max setted to %i,%i for m=%i\r\n",mi,ma,m);
      } else {
         uart0_printf("Cannot parse %s\r\n",s);
      }    
    } else if(strncmp(s,"drvr",4) == 0) {
      shiftIO_amux(0);
      uart0_printf("reseting bldc drivers\r\n");
      delay(1000);
    } else if(strncmp(s, "gpid", 4) == 0) {
      int m;
      if (sscanf(s, "gpid,%i", &m) == 1 && m >= 0 && m < motN) {
         uart0_printf("M: %i P: %f I: %f D: %f\r\n",m,Kp[m],Ki[m],Kd[m]);
      }
    } else if(strncmp(s, "spid", 4) == 0) {
      int m;
      double lKp, lKi, lKd;
      if (sscanf(s, "spid,%i,%lf,%lf,%lf", &m, &lKp, &lKi, &lKd) == 4 && m >=0 && m < motN) {
         Kp[m] = lKp; Ki[m] = lKi; Kd[m] = lKd;
         setup_PID();
         uart0_printf("set P: %lf I: %lf D: %lf for M: %i\r\n",lKp,lKi,lKd,m);
      } else {
         uart0_printf("Cannot parse %s\r\n",s);  
      }
    } else if(strncmp(s, "sdagki", 6) == 0) {
      int m, d;
      if (sscanf(s, "sdagki,%i,%i", &m, &d) == 2 && m >=0 && m < motN) {
         distAgKi[m] = d;
         uart0_printf("set dist for aggressive Ki to %i for M: %i\r\n",d,m);
      } else {
         uart0_printf("Cannot parse %s\r\n",s);  
      }
    } else if(strncmp(s, "smaxe", 5) == 0) {
      int m, e;
      if (sscanf(s, "smaxe,%i,%i", &m, &e) == 2 && m >=0 && m < motN) {
          maxAllowedMoveErr[m] = e;
          uart0_printf("set maxErr to: %i for m: %i\r\n",e,m);
      } else {
          uart0_printf("Cannot parse %s\r\n",s);
      }
    } else if(strncmp(s, "gstats", 6) == 0) {
        uart0_printf("shift_errors=%i, serialPErrors=%i, posRate=%i, loopRate=%i, millis=%i\r\n",
           shift_errors, serialPErrors, posRate, loopRate, millis());
    } else if(strncmp(s, "es,", 3) == 0) {
        Serial2.printf(s+3);
    } else if(strncmp(s,"baton",5) == 0) {
        digitalWrite(relayBatPin, HIGH);
        uart0_printf("baton\r\n");
    } else if(strncmp(s,"batoff",6) == 0) {
        digitalWrite(relayBatPin, LOW);
        uart0_printf("batoff\r\n");
    } else if(strncmp(s,"sbatv",5) == 0) {
      int bv;
      if (sscanf(s, "sbatv,%i", &bv) == 1) {
          minBatDV = bv;
          uart0_printf("batv set to: %i\r\n", minBatDV);
      } else {
          uart0_printf("Cannot parse %s\r\n",s);
      }        
    } else if(strncmp(s,"gbatv",5) == 0) {
        uart0_printf("batv: %i\r\n", minBatDV);
    } else {
        uart0_printf("Cannot parse %s\r\n",s);  
    }
   }
  
}


void moveCompute (int m, int conf, double *setPoint, double dest, double vmax, double accel) {
    static double accel2VmaxTime[motN]; // full acceleration time in ms
    static double finalPossibleAccelDecelTime[motN]; // final acceleration time if move is to small to get to Vmax
    static double totalMoveTime[motN];  // total time of move
    static double accel2VmaxDist[motN];
    static double Vmax[motN];
    static double dist2travel[motN];
    static double startPos[motN];
    static double endPos[motN];
    static double A[motN];
    static double constantSpeedD2Travel[motN];
    static unsigned int moveStartTime[motN];
    static int moving[motN];
    static int dir[motN];

    if(conf) { // configure
        A[m] = accel;
        Vmax[m] = vmax;
        startPos[m] = *setPoint;
        endPos[m] = dest;
        dist2travel[m] = abs( endPos[m] - startPos[m] );

        uart0_printf("motor move planner for m=%i\r\n",m);
        //dist2travel = document.getElementById("endpos").value;
        uart0_printf("dist2travel for %lf\r\n",dist2travel[m]);

        accel2VmaxTime[m] = Vmax[m] / (2 * A[m]);
        uart0_printf("full accel time [ms]: %lf\r\n",accel2VmaxTime[m]);

        accel2VmaxDist[m] = accel2VmaxTime[m] * accel2VmaxTime[m] * A[m];

        uart0_printf("distance traveled to reach full speed: %lf\r\n",accel2VmaxDist[m]);

        constantSpeedD2Travel[m] = dist2travel[m] - 2 * accel2VmaxDist[m];

        if(constantSpeedD2Travel[m] > 0) { // distance is enough to get to max speed
            totalMoveTime[m] = 2*accel2VmaxTime[m] + constantSpeedD2Travel[m] / Vmax[m];
            finalPossibleAccelDecelTime[m] = accel2VmaxTime[m];
            uart0_printf("Constant speed possible during [ms]: %lf\r\n",constantSpeedD2Travel[m]);
        } else {  // accel and decel curve should be connected in the middle
            finalPossibleAccelDecelTime[m] = sqrt(dist2travel[m]/2/A[m]);
            totalMoveTime[m] = 2*finalPossibleAccelDecelTime[m];
            uart0_printf("No constant speed possible, accel will connect to decel directly\r\n");
        }

        uart0_printf("Final accel/delec time [ms]: %lf\r\n",finalPossibleAccelDecelTime[m]);
        uart0_printf("Total move time [ms]: %lf\r\n",totalMoveTime[m]);

        moveStartTime[m] = millis();
        moving[m] = 1;
        startPos[m] = *setPoint;
        dir[m] = endPos[m] > startPos[m]?1:-1; 
        
    } else if(moving[m] && (millis() - moveStartTime[m] < totalMoveTime[m])) { // calculate setpoint
        unsigned int t = millis() - moveStartTime[m];
        if(t < finalPossibleAccelDecelTime[m]) {  // accel phase
             *setPoint = startPos[m] + (t * t * A[m]) * dir[m];
        } else if((totalMoveTime[m] - t) < finalPossibleAccelDecelTime[m]) { //decel phase
             *setPoint = startPos[m] + (dist2travel[m] - ((totalMoveTime[m]-t) * (totalMoveTime[m]-t) * A[m])) * dir[m];
        } else { // contant speed 
             *setPoint = startPos[m] + ((Vmax[m] * (t-accel2VmaxTime[m])) + accel2VmaxDist[m]) * dir[m];
        }
    } else {
        if (moving[m]) {
           uart0_printf("move_done,%i,maximum_error,%i,setPoint at end=%lf,endPos=%lf\r\n",m,maxMoveErr[m],*setPoint,endPos[m]);
        }
        moving[m] = 0;
    }
}


unsigned int shiftIO_amux(int out) {
  int in = 0;
  static int last_shift_in;
  
  for (int b = 24; b >= 0; b--) {
    gpio_put(amux_sdi, (out & (1 << b)) ? HIGH : LOW);
    in |= (gpio_get(amux_sdo) ? (1 << b) : 0);

    gpio_put(amux_clock, HIGH);
    __asm volatile ("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n");

    //delayMicroseconds(1);
    gpio_put(amux_clock, LOW);
    __asm volatile ("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n");

  }
  gpio_put(amux_latch, HIGH);
  __asm volatile ("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n");


  gpio_put(amux_latch, LOW);
  __asm volatile ("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n");


  in >>= 1;

  if (last_shift_in != in) shift_errors++;
  
  last_shift_in = out;

  return in;
}

int get_uart0_chr() {
   //static int uart0RxRPos = 0;
   //uart0_printf("A uart0RxRPos %i, buf '%s', uart0RxLen %i\n",uart0RxRPos,uart0RxBuf,uart0RxLen);
   if(uart0RxLen > 0) {
       int c = uart0RxBuf[uart0RxRPos];
       uint32_t ints = save_and_disable_interrupts();
       uart0RxLen--;
       restore_interrupts(ints);
       uart0RxRPos++;
       if(uart0RxRPos >= UART0_RX_LEN) uart0RxRPos = 0;
       //uart0_printf("A uart0RxRPos %i, buf '%s', uart0RxLen %i\n",uart0RxRPos,uart0RxBuf,uart0RxLen);
       return c;
   } else {
       return -1;
   }
}

void uart0_irq_routine(void) {
    //static int uart0RxWPos = 0;

    while (uart_is_readable(uart0)) {
       char c = uart_getc(uart0);
       if(uart0RxLen < UART0_RX_LEN) {
          uart0RxBuf[uart0RxWPos] = c;
          uart0RxWPos++;
          if(uart0RxWPos >= UART0_RX_LEN) uart0RxWPos = 0;
          uart0RxLen++;
          nUartRx0++;
       } // else: we need to trash, sorry : bufferOverrun++ ?
    }
} 

void uart0_printf( const char* format, ... )
{
  char vbuf[1024];
  
  va_list arglist;

  va_start( arglist, format );
  vsnprintf(vbuf, 1024, format, arglist );
  va_end( arglist );

  // we should perhaps add output buffering to prevent blocking writing
  // too long, but seems to work now, a big line like the status one @ ~80char
  // is about 8ms
  char *c = vbuf;
  while(*c) {
    while( ! uart_is_writable(uart0));  
    uart_putc(uart0,*c);
    c++;
  }
}
