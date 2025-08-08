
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
 * Code for the raspberry pico encoder
 * this code just broadcast permanently the position of 6 encoders
 * direction, boradcast speed, position setting/reset can be made via simple serial
 * commands. UTSL
 */


#define motN 6 // you should modify all the rest if you plan to add or remove the number of encoders


#define motA_encA_pin 10
#define motA_encB_pin 11
#define motB_encA_pin 12
#define motB_encB_pin 13
#define motC_encA_pin 14
#define motC_encB_pin 15
#define motD_encA_pin 16
#define motD_encB_pin 17
#define motE_encA_pin 18
#define motE_encB_pin 19
#define motF_encA_pin 20
#define motF_encB_pin 21

#define PIN_SERIAL_TX2 (8ul)
#define PIN_SERIAL_RX2 (9ul)


volatile int pos[motN] = { 0, 0, 0, 0, 0, 0};  // global positions register
volatile int inv[motN] = { 0, 0, 0, 0, 0, 0};  // if direction should be inverted
volatile long long int iCnt = 0; // total number of interrupts
int autoSend[2] = {0, 0};  // if positions should be sent regulary on serial ports
int loopDelay = 10;  // self-explenatory
int configured = 0;


void readEnc_motA () {
   if(gpio_get(motA_encA_pin)^inv[0]) {
     if(gpio_get(motA_encB_pin)) pos[0]++; else pos[0]--;
   } else {
     if(gpio_get(motA_encB_pin)) pos[0]--; else pos[0]++;
   }
   iCnt++;
}

void readEnc_motB () {
   if(gpio_get(motB_encA_pin)^inv[1]) {
     if(gpio_get(motB_encB_pin)) pos[1]++; else pos[1]--;
   } else {
     if(gpio_get(motB_encB_pin)) pos[1]--; else pos[1]++;
   }
   iCnt++;
}

void readEnc_motC () {
   if(gpio_get(motC_encA_pin)^inv[2]) {
     if(gpio_get(motC_encB_pin)) pos[2]++; else pos[2]--;
   } else {
     if(gpio_get(motC_encB_pin)) pos[2]--; else pos[2]++;
   }
   iCnt++;
}

void readEnc_motD () {
   if(gpio_get(motD_encA_pin)^inv[3]) {
     if(gpio_get(motD_encB_pin)) pos[3]++; else pos[3]--;
   } else {
     if(gpio_get(motD_encB_pin)) pos[3]--; else pos[3]++;
   }
   iCnt++;
}

void readEnc_motE () {
   if(gpio_get(motE_encA_pin)^inv[4]) {
     if(gpio_get(motE_encB_pin)) pos[4]++; else pos[4]--;
   } else {
     if(gpio_get(motE_encB_pin)) pos[4]--; else pos[4]++;
   }
   iCnt++;
}

void readEnc_motF () {
   if(gpio_get(motF_encA_pin)^inv[5]) {
     if(gpio_get(motF_encB_pin)) pos[5]++; else pos[5]--;
   } else {
     if(gpio_get(motF_encB_pin)) pos[5]--; else pos[5]++;
   }
   iCnt++;
}


void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN,HIGH);

  // we use actually one half of the encoder precison
  // could be updated in the future, also to a PIO implementation
  // but we are at some tenth of kHz, not a CNC machine going fast
  // with one step per micro meter, interrupts are so simple and
  // very small,
  // it's definetely not a problem for a 32 bit cpu that run > 100Mhz
  attachInterrupt(motA_encA_pin, readEnc_motA, CHANGE);
  attachInterrupt(motB_encA_pin, readEnc_motB, CHANGE);
  attachInterrupt(motC_encA_pin, readEnc_motC, CHANGE);
  attachInterrupt(motD_encA_pin, readEnc_motD, CHANGE);
  attachInterrupt(motE_encA_pin, readEnc_motE, CHANGE);
  attachInterrupt(motF_encA_pin, readEnc_motF, CHANGE);

  Serial.begin(115200); // usb fo debug
  Serial2.begin(460800); // motion control pico, too lazy to implement it via SPI
}

void loop() {
   static int ledTimeTog = 0;
   static long long int ledIntTog = 0;
   
   const char md[motN] = { 'A', 'B', 'C', 'D', 'E', 'F' };

   for(int s=0; s<2; s++) {
     if(autoSend[s] == 2) {
       serPrintf(s, "iCnt=%lli, ",iCnt);
       for(int i=0; i<motN; i++) {
         serPrintf(s, "%c=%8.0i, ",md[i],pos[i]);
       }
       serPrintf(s, "\n");
     } else if(autoSend[s] == 1) {
       int sum = 0;
       serPrintf(s, "P,");
       for(int i=0; i<motN; i++) {
         int p = pos[i];
         serPrintf(s, "%i,",p);
         sum += p;
       }
       serPrintf(s, "%i,%i\n",sum%1000,configured);  
     }
   }
   
   ledTimeTog += loopDelay;
   if(iCnt > ledIntTog) {
       digitalWrite(LED_BUILTIN,digitalRead(LED_BUILTIN)?LOW:HIGH);
       ledIntTog = iCnt + 500;    
       ledTimeTog = 0;
   } else if(ledTimeTog > 500) {
       digitalWrite(LED_BUILTIN,digitalRead(LED_BUILTIN)?LOW:HIGH);
       ledTimeTog = 0;
   }
   handle_multi_serial(0);
   handle_multi_serial(1);
   delay(loopDelay);
}


void handle_multi_serial(int serialId) {
   
   static char s[2][1024];
   static int sp[2] = {0, 0};
   static int pline[2] = {0, 0}; // pline for process line when it's complete: a CR or an LF has been received.
  
   char ib;
  
   // Since Serial/Serial2 object are blessed somewhere else (thanks L. W. for the term)
   // I hacked this that way, I don't like C++, the rest of the code shows it obviously
   // I hope I will have time in my life to use the native rp2040 serial primitives
   // meantime I've understood it's an HardwareSerial object that can be put in an array....
   if(serialId == 0) {
    while (Serial.available() && pline[serialId] == 0) {
     ib = Serial.read();
     if (ib) {
      s[serialId][sp[serialId]++] = ib;     
      if (sp[serialId] > 1000) sp[serialId] = 1000;
     }
     if (ib == 13 || ib == 10) { pline[serialId] = 1; }
   }
  } else if(serialId == 1) {
    while (Serial2.available() && pline[serialId] == 0) {
     ib = Serial2.read();
     if (ib) {
      s[serialId][sp[serialId]++] = ib;     
      if (sp[serialId] > 1000) sp[serialId] = 1000;
     }
     if (ib == 13 || ib == 10) { pline[serialId] = 1; }
   }     
  }

  if (pline[serialId]) {
    s[serialId][sp[serialId]] = 0;
    sp[serialId] = 0;

    pline[serialId] = 0;

    //serPrintf(serialId,"You sent %s",s);
    if (strncmp(s[serialId], "sp", 2) == 0) {
        int mot, p;
        if (sscanf(s[serialId], "sp,%d,%d", &mot, &p) == 2) {
           if(mot >=0 && mot < motN) {
              pos[mot] = p;
              serPrintf(serialId,"mot %i setted at %i\n",mot,p);
           } else {
              serPrintf(serialId,"mot must be >=0 && < %i\n",s[serialId],motN);
           }
        } else {
           serPrintf(serialId,"cannot parse sp cmd %s\n",s[serialId]);
        }
    } else if (strncmp(s[serialId], "inv", 3) == 0) {
        int mot, in;
        if (sscanf(s[serialId], "inv,%d,%d", &mot, &in) == 2) {
           if(mot >=0 && mot < motN) {
              inv[mot] = in?1:0;
              serPrintf(serialId,"mot inv %i setted at %i\n",mot,inv[mot]);
           } else {
              serPrintf(serialId,"mot must be >=0 && < %i\n",s[serialId],motN);
           }
        } else {
           serPrintf(serialId,"cannot parse inv cmd %s\n",s[serialId]);
        }
    } else if (strncmp(s[serialId], "ginv", 4) == 0) {
           for(int mot=0; mot<motN; mot++) {
              serPrintf(serialId,"%i,",inv[mot]);
           }
           serPrintf(serialId,"\n");
    } else if (strncmp(s[serialId], "as", 2) == 0) {
        int asent;
        if (sscanf(s[serialId], "as,%d", &asent) == 1) {
           if(asent >= 0 && asent <= 2) {
             autoSend[serialId] = asent;
             serPrintf(serialId,"as setted to %i for serialId = %i\n",autoSend[serialId],serialId);
           } else {
             serPrintf(serialId,"invalid asent should be 0, 1, or 2\n");
           }
        } else {
           serPrintf(serialId,"cannot parse as cmd %s\n",s[serialId]);
        }    
    } else if (strncmp(s[serialId], "sld", 3) == 0) {
        int sld;
        if (sscanf(s[serialId], "sld,%d", &sld) == 1) {
           if(sld >0 && sld <= 1000) {
              loopDelay = sld;
              serPrintf(serialId,"loopDelay setted to %i\n",loopDelay);
           } else {
              serPrintf(serialId,"sd be >0 && <= 1000\n",s[serialId]);
           }

        } else {
           serPrintf(serialId,"cannot parse as cmd %s\n",s[serialId]);
        }    
    } else if (strncmp(s[serialId], "sc", 2) == 0) {
       configured = 1;
       serPrintf(serialId,"configured=1\n");
    } else if (strncmp(s[serialId], "uc", 2) == 0) {
       configured = 0;
       serPrintf(serialId,"configured=0\n");
    } else {
       serPrintf(serialId,"unknown cmd %s\n",s[serialId]);
    }
  }
  
}


void serPrintf( int serialId, const char* format, ... )
{
  char vbuf[1024];
  
  va_list arglist;

  va_start( arglist, format );
  vsprintf(vbuf, format, arglist );
  va_end( arglist );

  if(serialId==0) {
     Serial.print(vbuf);
  } else if(serialId==1) {
     Serial2.print(vbuf);
  }
}
