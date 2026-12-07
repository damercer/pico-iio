// pico-iio for RP240 XIAO
// 11/07/2026
#include <Arduino.h>
#include "pico/stdlib.h"
#include <ADCInput.h>
#include "hardware/adc.h"
#include "hardware/pwm.h"
#include <hardware/timer.h>
#include <hardware/irq.h>
#include <hardware/pio.h>
#include <hardware/dma.h>
#include "hardware/clocks.h"
#include <SPI.h>
#include "pico/multicore.h"
#include <FreqCountRP2.h>

#define PWM_SLICE 0 // Choose any unused slice (0 to 7)

//#define ALARM_NUM 1
//#define ALARM_IRQ TIMER_IRQ_1

uint8_t scopea[16384]; // 2 X 8192 analog input channels buffer
uint8_t scoped[8192]; // digital input buffer
byte AWGBuffer[8192];
uint16_t awgouta[4096]; // AWG A wave form buffer
uint16_t awgoutb[4096]; // AWG B wave form buffer
int Num_Bytes = 2048;
short Ain1 = 26; // pin number for A1
short Ain2 = 27; // pin number for A2
short Ain3 = 28; // pin number for A3
short Ain4 = 29; // pin number for A4
short led = 25;
short awgona;
short awgonb;
short awgtpa;
short awgtpb;
short randalow = 0;
short randahi = 4095;
short randblow = 0;
short randbhi = 4095;
short awgdata;
short awgres;
short awgval;
short smode;
long randNumber;
short n;
short m;
short swon = 0;
uint32_t tg;
short sync = 0;
short point = 0;
float Step;
short bmax=4096;
short amax=4096;
short bs=1024;
short dy=1;
uint16_t Awg_Size_a = 1024;
uint16_t Awg_Size_b = 1024;
long st=500000; // default ADC sample rate
long st2;
long dt=500000; // default digital sample rate
long dt2;
int measa;
int measb;
int measc;
int measd;
int digmeas;
int VDD;
uint16_t SamplesCollected;
uint16_t Sample_Size;
uint16_t Sample_bytes;
String buffer_count = " ";
String ADC_scale = "2.44140625";
String ADC_offset = "2048";
// Global storage matching your MicroPython input_buffer list structure
char input_buffer[64]; // Fixed buffer holding up to 63 characters + null terminator
int buffer_index = 0;  // Tracks the current position/length
int debug_mode = 3;
// Define the maximum number of words you expect to parse
const int MAX_WORDS = 10; 
String CommandArray[MAX_WORDS]; // The parser commands destination array
int CommandCount = 0;           // Keeps track of how many commands were actually found
String inputString = "This is Temporary";

// On RP2040, a standard const char* literal is efficient and safe.
const char* IIO_XML = R"(<?xml version="1.0" encoding="utf-8"?>
<!DOCTYPE context [
<!ELEMENT context (device | context-attribute)*>
<!ELEMENT context-attribute EMPTY>
<!ELEMENT device (channel | buffer | attribute | debug-attribute | event-attribute | buffer-attribute)*>
<!ELEMENT channel (scan-element?, attribute*, event-attribute*)>
<!ELEMENT buffer (attribute*, channel*)>
<!ELEMENT attribute EMPTY>
<!ELEMENT scan-element EMPTY>
<!ELEMENT debug-attribute EMPTY>
<!ELEMENT event-attribute EMPTY>
<!ELEMENT buffer-attribute EMPTY>
<!ATTLIST context name CDATA #REQUIRED description CDATA #IMPLIED>
<!ATTLIST context-attribute name CDATA #REQUIRED value CDATA #REQUIRED>
<!ATTLIST device id CDATA #REQUIRED name CDATA #IMPLIED label CDATA #IMPLIED>
<!ATTLIST channel id CDATA #REQUIRED type (input|output) #REQUIRED name CDATA #IMPLIED>
<!ATTLIST scan-element index CDATA #REQUIRED format CDATA #REQUIRED scale CDATA #IMPLIED>
<!ATTLIST attribute name CDATA #REQUIRED filename CDATA #IMPLIED>
<!ATTLIST debug-attribute name CDATA #REQUIRED>
<!ATTLIST event-attribute name CDATA #REQUIRED>
<!ATTLIST buffer-attribute name CDATA #REQUIRED>
]>
<context name="pico-micropython" description="RP2040 IIO Unified Client">
<device id="iio:device0" name="rp2040-ADC-channels">
  <channel id="voltage0" name="voltage" type="input" >
    <scan-element index="0" format="le:s12/16>>0" />
    <attribute name="raw"/>
    <attribute name="scale"/>
    <attribute name="offset"/>
  </channel>
  <channel id="voltage1" name="voltage" type="input" >
    <scan-element index="1" format="le:s12/16>>0" />
    <attribute name="raw"/>
    <attribute name="scale"/>
    <attribute name="offset"/>
  </channel>
  <channel id="voltage2" name="voltage" type="input" >
    <scan-element index="2" format="le:s12/16>>0" />
    <attribute name="raw"/>
    <attribute name="scale"/>
    <attribute name="offset"/>
  </channel>
  <channel id="voltage3" name="voltage" type="input" >
    <scan-element index="3" format="le:s12/16>>0" />
    <attribute name="raw"/>
    <attribute name="scale"/>
    <attribute name="offset"/>
  </channel>
  <attribute name="sampling_frequency" />
  <attribute name="sampling_length" />
</device>
<device id="iio:device1" name="mcp4922-DAC-channel">
  <channel id="voltage0" name="voltage" type="output" >
    <scan-element index="0" format="le:u12/16>>0" />
    <attribute name="raw"/>
    <attribute name="sampling_length" />
  </channel>
  <attribute name="sampling_frequency" />
</device>
<device id="iio:device2" name="mcp4922-DAC-channel">
  <channel id="voltage0" name="voltage" type="output" >
    <scan-element index="1" format="le:u12/16>>0" />
    <attribute name="raw"/>
    <attribute name="sampling_length" />
  </channel>
  <attribute name="sampling_frequency" />
</device>
</context>)";
//
int Channels_Matrix[16][4] = {
  {0, 0, 0, 0},
  {1, 0, 0, 0},
  {1, 1, 0, 0},
  {2, 0, 1, 0},
  {1, 2, 0, 0},
  {2, 0, 2, 0},
  {2, 1, 2, 0},
  {3, 0, 1, 2},
  {1, 3, 0, 0},
  {2, 0, 3, 0},
  {2, 1, 2, 0},
  {3, 0, 2, 3},
  {2, 2, 3, 0},
  {3, 0, 2, 3},
  {3, 1, 2, 3},
  {4, 0, 0, 0}};
int ch_mask = 1;
String ch_mask_str = "00000001";
String ch_mask_str_a = "00000001";
String ch_mask_str_b = "00000001";
int awg_mask_a;
int awg_mask_b;
int NTERLEAVED_SAMPLES_DAC = 4096;
int MAX_DAC_SAMPLES = 4096;
long Awg_Rate = 500000;
// Global hardware handlers
int dma_chan;
dma_channel_config dma_conf; // Moved to global so loop() can access it
PIO pio = pio0;
uint sm = 0;
uint offset; // Moved to global to manage state machine resets

// Explicit PIO program to sample pins into the RX FIFO
// It pulls exactly 5 bits from the configured input base pin
const uint16_t capture_program_instructions[] = {
    0x4008, // 0: in pins, 5  (Read exactly 5 pins)
};

const struct pio_program capture_program = {
    .instructions = capture_program_instructions,
    .length = 1,
    .origin = -1,
};

// Create the standard ADCInput object
ADCInput adc(26, 27, 28); // Start with just GPIO 26, A1
// New DAC timing based on frequency vs time Interrupt Service Routine
//void on_pwm_wrap() {
static void __not_in_flash_func(on_pwm_wrap)(void) { // Use RAM for faster execution
  // 1. Clear the interrupt flag for this specific slice
  pwm_clear_irq(PWM_SLICE);
  // 2. Your periodic interrupt code goes here
  if (awgona == 1){ // send data to DAC A
    if (n >= Awg_Size_a) n = 0;
    SPI.transfer16(awgouta[n] | 0b0001000000000000); // address DACA 2X REF MCP4822
    n++;
  } else if (awgona == 2) {
    randNumber = random(randalow, randahi);
    randNumber = randNumber | 0b0001000000000000; // address DACA 2X REF MCP4822
    SPI.transfer16(randNumber);
  } else if (awgona == 3) {
    if (n >= Awg_Size_a) n = 0;
    awgval = (awgouta[n] << 8);
    gpio_put_masked(0x0FF00, awgval);
    n++;
  } else if (awgona == 4) {
    awgval = random(0, 255);
    awgval = (awgval << 8);
    gpio_put_masked(0x0FF00, awgval);
  } else {
    n = 0;
  }
  if (awgonb == 1) { // send data to DAC B
    if (m >= Awg_Size_b) m = 0;
    SPI.transfer16(awgoutb[m] | 0b1001000000000000); // address DACA 2X REF MCP4822
    m++;
  } else if (awgonb == 2) {
    randNumber = random(randblow, randbhi);
    randNumber = randNumber | 0b1001000000000000; // address DACA 2X REF MCP4822
    SPI.transfer16(randNumber);
  } else if (awgonb == 3) {
    if (m >= Awg_Size_b) m = 0;
    awgval = (awgoutb[m] << 8);
    gpio_put_masked(0x0FF00, awgval);
    m++;
     } else if (awgonb == 4) {
    awgval = random(0, 255);
    awgval = (awgval << 8);
    gpio_put_masked(0x0FF00, awgval);
  } else {
    m = 0;
  }
}
void set_frequency_interrupt(float target_freq_hz) {
  // Disable slice while configuring
  pwm_set_enabled(PWM_SLICE, false);
  // Clear any pending interrupt and enable IRQ for this slice
  pwm_clear_irq(PWM_SLICE);
  pwm_set_irq_enabled(PWM_SLICE, true);
  irq_set_exclusive_handler(PWM_IRQ_WRAP, on_pwm_wrap);
  irq_set_enabled(PWM_IRQ_WRAP, true);
  // Calculate divider and wrap value from master clock (clk_sys)
  uint32_t sys_clock = clock_get_hz(clk_sys);
  float divider = 1.0f;
  uint32_t wrap = (uint32_t)(sys_clock / target_freq_hz) - 1;
  // If wrap exceeds 16-bit max (65535), scale up the clock divider
  if (wrap > 65535) {
    divider = (float)sys_clock / (target_freq_hz * 65536.0f);
    if (divider > 255.9375f) divider = 255.9375f; // Max hardware divider
    wrap = (uint32_t)(sys_clock / (target_freq_hz * divider)) - 1;
  }
  pwm_config config = pwm_get_default_config();
  pwm_config_set_clkdiv(&config, divider);
  pwm_config_set_wrap(&config, (uint16_t)wrap);
  // Initialize and start the slice immediately
  pwm_init(PWM_SLICE, &config, true);
}

static void Capture_ADC_One(){
  Ain1 = Channels_Matrix[ch_mask][1] + 26;
  // if sync is on reset start of awg buffer pointer
  adc.setPins(Ain1);     // Switch to capturing on Ain1
  if (sync > 0 ) {
    if (awgona == 1 || awgonb == 1){
      awgtpa = awgona;
      awgtpb = awgonb;
      awgona = 0;
      awgonb = 0;
      while ( n != point || m != point ) {
        n = point;
        m = point;
      }
      delayMicroseconds(6);
      awgona = awgtpa;
      awgonb = awgtpb;
      delayMicroseconds(sync);
    }
  }
  adc.begin(st); // Start ADC DMA at st sample rate
  SamplesCollected = 0;
  Sample_bytes = Num_Bytes; // Sample_Size * 2;
  while(SamplesCollected < Sample_bytes) {
    if (adc.available() >= 1) {
      measa = adc.read();
      scopea[SamplesCollected] = (measa & 0xFF00) >> 8; //MS Byte first
      scopea[SamplesCollected+1] = measa & 0xFF;
      SamplesCollected = SamplesCollected + 2;
    }else{
      delayMicroseconds(1);
    }
  }
  digitalWrite(led, HIGH); // Toggel LED High while sending data
  Serial.print(Sample_bytes);
  Serial.print('\n');
  Serial.print(ch_mask_str);
  Serial.print('\n');
  // dump buffer over serial
  Serial.write(scopea, Sample_bytes);
  Serial.print('\n');
  //
  digitalWrite(led, LOW);
  adc.end();               // Must stop ADC DMA
  adc.setBuffers(4, 48);
}
static void Capture_ADC_Two(){
  Ain1 = Channels_Matrix[ch_mask][1] + 26;
  Ain2 = Channels_Matrix[ch_mask][2] + 26;
  adc.setPins(Ain1, Ain2);     // Switch to capturing on Ain1 and Ain2
  if (sync > 0 ) {
    if (awgona == 1 || awgonb == 1){
      awgtpa = awgona;
      awgtpb = awgonb;
      awgona = 0;
      awgonb = 0;
      while ( n != point || m != point ) {
        n = point;
        m = point;
      }
      delayMicroseconds(6);
      awgona = awgtpa;
      awgonb = awgtpb;
      delayMicroseconds(sync);
    }
  }
  adc.begin(st); // Start ADC DMA at 1/2 st sample rate for 2 channels
  SamplesCollected = 0;
  Sample_bytes = Num_Bytes; // Sample_Size * 4;
  while(SamplesCollected < Sample_bytes) {
    if (adc.available() >= 2) {
      measa = adc.read();
      measb = adc.read();
      scopea[SamplesCollected] = (measa & 0xFF00) >> 8;
      scopea[SamplesCollected+1] = measa & 0xFF;
      scopea[SamplesCollected+2] = (measb & 0xFF00) >> 8;
      scopea[SamplesCollected+3] = measb & 0xFF;
      SamplesCollected = SamplesCollected + 4;
    }else{
      delayMicroseconds(1);
    }
  }
  digitalWrite(led, HIGH); // Toggel LED High while sending data
  Serial.print(Sample_bytes);
  Serial.print('\n');
  Serial.print(ch_mask_str);
  Serial.print('\n');
  // Dump Buffer over serial
  Serial.write(scopea, Sample_bytes);
  Serial.print('\n');
  //
  digitalWrite(led, LOW);  // turn the LED off (HIGH is the voltage level)
  adc.end();               // Must stop ADC DMA
  adc.setBuffers(4, 48);
}
static void Capture_ADC_Three(){
  Ain1 = Channels_Matrix[ch_mask][1] + 26;
  Ain2 = Channels_Matrix[ch_mask][2] + 26;
  Ain3 = Channels_Matrix[ch_mask][3] + 26;
  // if sync is on reset start of awg buffer pointer
  adc.setPins(Ain1, Ain2, Ain3);     // Switch to capturing on Ain1, Ain2 and Ain3
  if (sync > 0 ) {
    if (awgona == 1 || awgonb == 1){
      awgtpa = awgona;
      awgtpb = awgonb;
      awgona = 0;
      awgonb = 0;
      while ( n != point || m != point ) {
        n = point;
        m = point;
      }
      delayMicroseconds(6);
      awgona = awgtpa;
      awgonb = awgtpb;
      delayMicroseconds(sync);
    }
  }
  adc.begin(st); // Start ADC DMA at 1/3 st sample rate for 3 channels
  SamplesCollected = 0;
  Sample_bytes = Num_Bytes; // Sample_Size * 6;
  while(SamplesCollected < Sample_bytes) {
    if (adc.available() >= 3) {
      measa = adc.read();
      measb = adc.read();
      measc = adc.read();
      scopea[SamplesCollected] = (measa & 0xFF00) >> 8;
      scopea[SamplesCollected+1] = measa & 0xFF;
      scopea[SamplesCollected+2] = (measb & 0xFF00) >> 8;
      scopea[SamplesCollected+3] = measb & 0xFF;
      scopea[SamplesCollected+4] = (measc & 0xFF00) >> 8;
      scopea[SamplesCollected+5] = measc & 0xFF;
      SamplesCollected = SamplesCollected + 6;
    }else{
      delayMicroseconds(1);
    }
  }
  digitalWrite(led, HIGH); // Toggel LED High while sending data
  Serial.print(Sample_bytes);
  Serial.print('\n');
  Serial.print(ch_mask_str);
  Serial.print('\n');
  // Dump Buffer over serial
  Serial.write(scopea, Sample_bytes);
  Serial.print('\n');
  //
  digitalWrite(led, LOW);  // turn the LED off (HIGH is the voltage level)
  adc.end();               // Must stop ADC DMA
  adc.setBuffers(4, 48);
}
static void Capture_ADC_Four(){
  Ain1 = 26;
  Ain2 = 27;
  Ain3 = 28;
  Ain4 = 29;
  // if sync is on reset start of awg buffer pointer
  adc.setPins(Ain1, Ain2, Ain3);     // Switch to capturing on Ain1, Ain2 and Ain3
  if (sync > 0 ) {
    if (awgona == 1 || awgonb == 1){
      awgtpa = awgona;
      awgtpb = awgonb;
      awgona = 0;
      awgonb = 0;
      while ( n != point || m != point ) {
        n = point;
        m = point;
      }
      delayMicroseconds(6);
      awgona = awgtpa;
      awgonb = awgtpb;
      delayMicroseconds(sync);
    }
  }
  adc.begin(st); // Start ADC DMA at 1/3 st sample rate for 3 channels
  SamplesCollected = 0;
  Sample_bytes = Num_Bytes; // Sample_Size * 6;
  while(SamplesCollected < Sample_bytes) {
    if (adc.available() >= 3) {
      measa = adc.read();
      measb = adc.read();
      measc = adc.read();
      measd = adc.read();
      scopea[SamplesCollected] = (measa & 0xFF00) >> 8;
      scopea[SamplesCollected+1] = measa & 0xFF;
      scopea[SamplesCollected+2] = (measb & 0xFF00) >> 8;
      scopea[SamplesCollected+3] = measb & 0xFF;
      scopea[SamplesCollected+4] = (measc & 0xFF00) >> 8;
      scopea[SamplesCollected+5] = measc & 0xFF;
      scopea[SamplesCollected+6] = (measd & 0xFF00) >> 8;
      scopea[SamplesCollected+7] = measd & 0xFF;
      SamplesCollected = SamplesCollected + 8;
    }else{
      delayMicroseconds(1);
    }
  }
  digitalWrite(led, HIGH); // Toggel LED High while sending data
  Serial.print(Sample_bytes);
  Serial.print('\n');
  Serial.print(ch_mask_str);
  Serial.print('\n');
  // Dump Buffer over serial
  Serial.write(scopea, Sample_bytes);
  Serial.print('\n');
  //
  digitalWrite(led, LOW);  // turn the LED off (HIGH is the voltage level)
  adc.end();               // Must stop ADC DMA
  adc.setBuffers(4, 48);
}
static void handle_print(){
  // Print the XML string back to the host
  Serial.print(strlen(IIO_XML));
  Serial.print('\n');
  Serial.print(IIO_XML);
  Serial.print('\n');
}
static void handle_version(){
  Serial.print("1.1.0000000");
  Serial.print('\n');
}
static void handle_gettrig(){
  //Serial.println("Found GETTRIG");
  if (inputString.indexOf(" iio:device0") >= 0) {
    Serial.print("-2");
    Serial.print('\n');
  } else if (inputString.indexOf(" iio:device1") >= 0) {
    Serial.print("-2");
    Serial.print('\n');
  } else if (inputString.indexOf(" iio:device2") >= 0) {
    Serial.print("-2");
    Serial.print('\n');
  } else {
    Serial.print("-22");
    Serial.print('\n');
  }
}
static void handle_set(){
  if (inputString.indexOf(" iio:device0") >= 0) {
    if (inputString.indexOf(" BUFFERS_COUNT") >= 0) {
      buffer_count = CommandArray[CommandCount];
      Serial.print("0");
      Serial.print('\n');
    }
  } else if (inputString.indexOf(" iio:device1") >= 0) {
    if (inputString.indexOf(" BUFFERS_COUNT") >= 0) {
      buffer_count = CommandArray[CommandCount];
      Serial.print("0");
      Serial.print('\n');
    }
  } else {
    Serial.print("-22");
    Serial.print('\n');
  }
}
static void handle_open(){
  if (inputString.indexOf(" iio:device0") >= 0) {
    Sample_Size = CommandArray[2].toInt();
    ch_mask_str = CommandArray[3];
    ch_mask = CommandArray[3].toInt();
    Sample_Size = Sample_Size * Channels_Matrix[ch_mask][0];
    Serial.print("0");
    Serial.print('\n');
    return;
  } else if (inputString.indexOf(" iio:device1") >= 0) {
    Awg_Size_a = CommandArray[2].toInt();
    awg_mask_a = CommandArray[3].toInt();
    Serial.print("0");
    Serial.print('\n');
    return;
  } else if (inputString.indexOf(" iio:device2") >= 0) {
    Awg_Size_a = CommandArray[2].toInt();
    awg_mask_b = CommandArray[3].toInt();
    Serial.print("0");
    Serial.print('\n');
    return;
  } else {
    Serial.print("-22");
    Serial.print('\n');
  }
}
static void handle_close(){
  if (inputString.indexOf(" iio:device1") >= 0) {
    awgona = 0;
  } else if (inputString.indexOf(" iio:device2") >= 0) {
    awgonb = 0;
  }
  Serial.print("0");
  Serial.print('\n');
}
static void handle_read(){
  //Serial.println(inputString);
  if (inputString.indexOf(" iio:device0") >= 0) {
    if (inputString.indexOf(" INPUT") >= 0) {
      if (inputString.indexOf(" raw") >= 0) {
        if (inputString.indexOf(" voltage0") >= 0) {
          adc_select_input(Ain1);
          measa = adc_read();
        } else if (inputString.indexOf(" voltage1") >= 0) {
          adc_select_input(Ain2);
          measa = adc_read();
        } else if (inputString.indexOf(" voltage2") >= 0) {
          adc_select_input(Ain3);
          measa = adc_read();
        } else if (inputString.indexOf(" voltage3") >= 0) {
          adc_select_input(Ain4);
          measa = adc_read();
        } else {
          measa = 0;
        }
        String MeasStr = String(measa);
        Serial.print(MeasStr.length());
        Serial.print('\n');
        Serial.print(MeasStr);
        Serial.print('\n');
      } else if (inputString.indexOf(" scale") >= 0) {
        Serial.print(ADC_scale.length());
        Serial.print('\n');
        Serial.print(ADC_scale);
        Serial.print('\n');
      } else if (inputString.indexOf(" offset") >= 0) {
        Serial.print(ADC_offset.length());
        Serial.print('\n');
        Serial.print(ADC_offset);
        Serial.print('\n');
      }
    } else if (inputString.indexOf(" sampling_frequency") >= 0) {
      String StStr = String(st);
      Serial.print(StStr.length());
      Serial.print('\n');
      Serial.print(StStr);
      Serial.print('\n');
    } else if (inputString.indexOf(" sampling_length") >= 0) {
      String StStr = String(Sample_Size);
      Serial.print(StStr.length());
      Serial.print('\n');
      Serial.print(StStr);
      Serial.print('\n');
    }
  } else if (inputString.indexOf(" iio:device1") >= 0) {
    if (inputString.indexOf(" OUTPUT") >= 0) {
      if (inputString.indexOf(" raw") >= 0) {
        if (inputString.indexOf(" voltage0 ") >= 0) {
          Serial.print(2);
          Serial.print('\n');
          Serial.print(10);
          Serial.print('\n');
        }
      } else if (inputString.indexOf(" sampling_length") >= 0) {
        String AWGStr = String(Awg_Size_a);
        Serial.print(AWGStr.length());
        Serial.print('\n');
        Serial.print(AWGStr);
        Serial.print('\n');
      }
    } else if (inputString.indexOf(" sampling_frequency") >= 0) {
      String AWGStr = String(Awg_Rate);
      Serial.print(AWGStr.length());
      Serial.print('\n');
      Serial.print(AWGStr);
      Serial.print('\n');
    }
  } else if (inputString.indexOf(" iio:device2") >= 0) {
    if (inputString.indexOf(" OUTPUT") >= 0) {
      if (inputString.indexOf(" raw") >= 0) {
        if (inputString.indexOf(" voltage0 ") >= 0) {
          Serial.print(2);
          Serial.print('\n');
          Serial.print(20);
          Serial.print('\n');
        }
      } else if (inputString.indexOf(" sampling_length") >= 0) {
        String AWGStr = String(Awg_Size_b);
        Serial.print(AWGStr.length());
        Serial.print('\n');
        Serial.print(AWGStr);
        Serial.print('\n');
      }
    } else if (inputString.indexOf(" sampling_frequency") >= 0) {
      String AWGStr = String(Awg_Rate);
      Serial.print(AWGStr.length());
      Serial.print('\n');
      Serial.print(AWGStr);
      Serial.print('\n');
    }
  } else {
    Serial.print("-22");
    Serial.print('\n');
  }
}
static void handle_write(){

  if (inputString.indexOf(" iio:device0 ") >= 0) {

    if (inputString.indexOf(" sampling_frequency ") >= 0) {
    
    } else if (inputString.indexOf(" sampling_length ") >= 0) {

    }
    Serial.print("0");
    Serial.print('\n');
    return;
  } else if (inputString.indexOf(" iio:device1 ") >= 0) {

    if (inputString.indexOf(" sampling_frequency ") >= 0) {
    
    } else if (inputString.indexOf(" sampling_length ") >= 0) {

    }
    Serial.print("0");
    Serial.print('\n');
    return;
  }
  Serial.print("-22");
  Serial.print('\n');
}
static void handle_readbuf(){
  Num_Bytes = CommandArray[2].toInt();
  if (inputString.indexOf(" iio:device0 ") >= 0) {
    if (Channels_Matrix[ch_mask][0] == 1) {
      Capture_ADC_One();
    } else if (Channels_Matrix[ch_mask][0] == 2) {
      Capture_ADC_Two();
    } else if (Channels_Matrix[ch_mask][0] == 3) {
      Capture_ADC_Three();
    } else if (Channels_Matrix[ch_mask][0] == 4) {
      Capture_ADC_Four();
    }
  } else {
    Serial.print("-22");
    Serial.print('\n');
  }
}
static void handle_writebuf(){
  if (inputString.indexOf(" iio:device1") >= 0) { // DAC A buffer
    // Send acknowlagement back
    Serial.print("0");
    Serial.print('\n');
    // strip extra new line character (\n) sent by libiio
    char dummy = Serial.read();
    // 2. Read in a tight loop until EVERY byte has arrived
    while (Serial.available() > 0) {
      // This will block until 2 * ns bytes arrive OR 10ms pass without data
      // Cast the int16_t array pointer to a byte pointer for readBytes
      int bytesRead = Serial.readBytes((byte*)awgouta, Awg_Size_a*2);
      // address DACA 2X REF MCP4822
    } 
  // finally turn on awg channels
    awgona = 1;
  } else if (inputString.indexOf(" iio:device2") >= 0) { //DAC B buffer
    // Send acknowlagement back
    Serial.print("0");
    Serial.print('\n');
    // strip extra new line character (\n) sent by libiio
    char dummy = Serial.read();
    // 2. Read in a tight loop until EVERY byte has arrived
    while (Serial.available() > 0) {
      // This will block until 2 * ns bytes arrive OR 10ms pass without data
      // Cast the int16_t array pointer to a byte pointer for readBytes
      int bytesRead = Serial.readBytes((byte*)awgouta, Awg_Size_b*2);
      // address DACA 2X REF MCP4822
    }
    awgonb = 1;
  } else {
    Serial.print("-22");
    Serial.print('\n');
  }
}

void parse_and_execute(char* cleaned_line);

void setup1() {
  awgona = 0; // default AWG A off
  awgonb = 0; // default AWG B off
  SPI.begin(true); // Start up SPI for DAC
  SPI.beginTransaction(SPISettings(30000000, MSBFIRST, SPI_MODE0));  
  randomSeed(1024);
  //alarm_in_us(at);
  set_frequency_interrupt(Awg_Rate);
}

void loop1() {
  
}

void setup() {
  Serial.begin(2000000);
  pinMode(led, OUTPUT);
  adc_init();
  adc_gpio_init(26); // ADC0
  adc_gpio_init(27); // ADC1
  adc_gpio_init(28); // ADC2
  adc_gpio_init(29); // ADC3
  adc_select_input(0);

  // Explicitly clear the buffer at startup
  memset(input_buffer, 0, sizeof(input_buffer));
}

void loop() {
    if (Serial.available() > 0) {
        char ch = Serial.read();

        // 1. DROP ALL UNWANTED CONTROL CHARACTERS FIRST
        if ((int)ch < 32 && ch != '\n' && ch != '\r') {
            // Do nothing
        }
        // 2. NOW CHECK FOR LINE TERMINATION SAFELY
        else if (ch == '\n' || ch == '\r') {
            if (buffer_index > 0) {
                // Ensure the string is explicitly null-terminated
                input_buffer[buffer_index] = '\0'; 
                // Pass the true, accumulated string array
                parse_and_execute(input_buffer);
                // Reset safely for the next clean token (similar to .clear())
                buffer_index = 0;
                memset(input_buffer, 0, sizeof(input_buffer));
            }
        } else { // 3. ACCUMULATE PURE TEXT CHARACTERS 
            // Prevent buffer overflow by checking limits (leaving space for '\0')
            if (buffer_index < (sizeof(input_buffer) - 1)) {
                input_buffer[buffer_index] = ch; // Insert character at the next location
                buffer_index++;                  // Move the index forward to accumulate
                
                // Echo character back to PuTTY
                // Serial.print(ch); 
            }
        }
    }
}

void parse_and_execute(char* cleaned_line) {
    inputString = String(cleaned_line);
    // parse input string into individual arguments
    int stringLength = inputString.length();
    int startPos = 0;
    CommandCount = 0;
    // Loop through the string to find spaces and extract words
    while (startPos < stringLength && CommandCount < MAX_WORDS) {
      // Find the position of the next space character
      int spacePos = inputString.indexOf(' ', startPos);
      // If no more spaces are found, grab the remainder of the string
      if (spacePos == -1) {
        CommandArray[CommandCount] = inputString.substring(startPos, stringLength);
        CommandCount++;
        break; // Exit the loop
      }
      // Extract the substring between the current position and the space
      CommandArray[CommandCount] = inputString.substring(startPos, spacePos);
      CommandCount++;
      // Move the starting position past the space we just found
      startPos = spacePos + 1;
    }
    //Serial.println(CommandArray[0]);
    //Serial.println(CommandArray[0].length());
    if (CommandArray[0] == "PRINT"){ // Return xml context
      handle_print();
    } else if (CommandArray[0] =="VERSION") { // return firmware version
      handle_version();
    } else if (CommandArray[0] == "GETTRIG") { // GETTRIG command
      handle_gettrig();
    } else if (CommandArray[0] == "SET") { // SET command
      handle_set();
    } else if (CommandArray[0] == "OPEN") { // OPEN command
      handle_open();
    } else if (CommandArray[0] == "CLOSE") { // OPEN command
      handle_close();
    } else if (CommandArray[0] == "READ") { // READ command
      handle_read();
    } else if (CommandArray[0] == "WRITE") { // WRITE command
      handle_write();
    } else if (CommandArray[0] == "READBUF") { // READBUF command
      handle_readbuf();
    } else if (CommandArray[0] == "WRITEBUF") { // WRITE command
      handle_writebuf();
    }
}
