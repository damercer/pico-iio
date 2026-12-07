//XIAO iio Scope2 1/2/3 channel scope 1 internal awg (11/16/2026)
//#include "arduino_m0_tweak.hpp"
#include <TimerTC3.h>

#ifndef MULTIPLE_PIN_OPS_H
#define MULTIPLE_PIN_OPS_H
//
void multiplePinMode(const int *pins, const int numberOfPins, uint8_t mode);
void multipleDigitalWrite(const int *pins, const int numberOfPins, uint16_t number);
uint64_t multipleDigitalRead(const int *pins, const int numberOfPins);
void multipleAnalogRead(const int *pins, const int numberOfPins, int *values);
void multipleAnalogWrite(const int *pins, const int numberOfPins, uint8_t* values);

#endif // MULTIPLE_PIN_OPS_H
uint8_t scopea[20480];
unsigned int awgouta[2048];;
int Num_Bytes = 2048;
int Len_Bytes = 8;
int bytes_received = 0;
int bytesRead = 0;
char Read_buffer[16];
int awgon = 0; // default AWG off
int measa;
int measb;
int measc;
int measd;
int digmeas;
//int VDD;
uint32_t ta, TotalReal, StartReal;
int addr;
int awgdata;
int n;
int sync = 0;
float Step;
unsigned int at2, st2, stReal;
unsigned int st=11;
unsigned int at=20;
int bmax=2048;
int bs=1024;
int ns=1024;
uint16_t Awg_Size_a = 1024;
uint16_t Awg_Value_a = 2048;
uint16_t SamplesCollected;
uint16_t Sample_Size = 1024;
uint16_t Sample_bytes;
String buffer_count = " ";
String ADC_scale = "2.44140625";
String ADC_offset = "2048";
String TempStr = "1024";
// Global storage matching your MicroPython input_buffer list structure
char input_buffer[64]; // Fixed buffer holding up to 63 characters + null terminator
int buffer_index = 0;  // Tracks the current position/length
// Define the maximum number of words you expect to parse
const int MAX_WORDS = 10; 
String CommandArray[MAX_WORDS]; // The parser commands destination array
int CommandCount = 0;           // Keeps track of how many commands were actually found
String inputString = "This is Temporary";
//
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
<context name="pico-Arduino" description="XIAO SAMD21 IIO Unified Client">
<device id="iio:device0" name="xiao-ADC-channels">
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
<device id="iio:device1" name="xiao-DAC">
  <channel id="voltage0" name="voltage" type="output" >
    <scan-element index="0" format="le:u12/16>>0" />
    <attribute name="raw"/>
  </channel>
  <attribute name="sampling_length" />
  <attribute name="sampling_frequency" />
</device>
</context>)";
//
byte Channels_Matrix[16][4] = {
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
int awg_mask_a;
long Awg_Rate = 125000;

//
void multiplePinMode(const int *pins, const int numberOfPins, uint8_t mode) {
  for (uint8_t i  = 0; i < numberOfPins; i++) {
    if (mode == INPUT_PULLUP) pinMode(pins[i], INPUT_PULLUP);
    else if (mode == OUTPUT) pinMode(pins[i], OUTPUT);
    else pinMode(pins[i], INPUT);
  }
}

uint64_t multipleDigitalRead(const int *pins, const int numberOfPins) {
  uint16_t value = 0;
  for (uint8_t i = 0; i < numberOfPins; i++) {
    if (digitalRead(pins[i])) {
      value += (uint16_t) (1 << i);
    }
  }
  return value;
}
// DAC output timer function fixed length of 1024 for now
void updatedac() {
  if (awgon) {
    if (n >= ns) n = 0;
    analogWrite(A0, awgouta[n]);
    n++;
  } else {
    analogWrite(A0, 0);
    n = 0;
  }
}
static void Capture_ADC_One(){
  //Ain1 = Channels_Matrix[ch_mask][1] + 26;
  // if sync is on reset start of awg buffer pointer
  // do scope ch a single capture
  // if sync is on reset start of awg buffer pointer
  if (sync > 0 ) {
    n = 0;
    delayMicroseconds(10);
  }
  SamplesCollected = 0;
  Sample_bytes = bs * 2;
  ta = micros();
  StartReal = ta;
  while(SamplesCollected < Sample_bytes) { // Fill Buffer
    measa = analogRead(A1) - 2048;
    scopea[n+1] = (measa & 0xFF00) >> 8;
    scopea[n] = measa & 0xFF;
    SamplesCollected = SamplesCollected + 2;
    ta+=st;
    while (ta>micros());
  }
  TotalReal=micros()-StartReal;
  stReal=TotalReal/bs; // calculate the average time for each reading
  digitalWrite(LED_BUILTIN, LOW);  // turn the LED on (HIGH is the voltage level)
  Serial.print(Sample_bytes);
  Serial.print('\n');
  Serial.print(ch_mask_str);
  Serial.print('\n');
  // dump buffer over serial
  Serial.write(scopea, Sample_bytes);
  Serial.print('\n');
  //
  digitalWrite(LED_BUILTIN, HIGH);  // turn the LED off (HIGH is the voltage level)
}
static void Capture_ADC_Two(){
  //Ain1 = Channels_Matrix[ch_mask][1] + 26;
  //Ain2 = Channels_Matrix[ch_mask][2] + 26;
  // if sync is on reset start of awg buffer pointer
  if (sync > 0 ) {
    n = 0;
    delayMicroseconds(10);
  }
  SamplesCollected = 0;
  Sample_bytes = bs * 4;
  ta = micros();
  StartReal = ta;
  while(SamplesCollected < Sample_bytes) { // Fill Buffer
    measa = analogRead(A1) - 2048;
    measb = analogRead(A2) - 2048;
    scopea[n+1] = (measa & 0xFF00) >> 8;
    scopea[n] = measa & 0xFF;
    scopea[n+1] = (measb & 0xFF00) >> 8;
    scopea[n] = measb & 0xFF;
    SamplesCollected = SamplesCollected + 4;
    ta+=st;
    while (ta>micros());
  }
  TotalReal=micros()-StartReal;
  stReal=TotalReal/bs; // calculate the average time for each reading
  digitalWrite(LED_BUILTIN, LOW);  // turn the LED on (HIGH is the voltage level)
  Serial.print(Sample_bytes);
  Serial.print('\n');
  Serial.print(ch_mask_str);
  Serial.print('\n');
  // dump buffer over serial
  Serial.write(scopea, Sample_bytes);
  Serial.print('\n');
  //
  digitalWrite(LED_BUILTIN, HIGH);  // turn the LED off (HIGH is the voltage level)
}
static void Capture_ADC_Three(){
  //Ain1 = Channels_Matrix[ch_mask][1];
  //Ain2 = Channels_Matrix[ch_mask][2];
  //Ain3 = Channels_Matrix[ch_mask][3];
  // if sync is on reset start of awg buffer pointer
  if (sync > 0 ) {
    n = 0;
    delayMicroseconds(10);
  }
  SamplesCollected = 0;
  Sample_bytes = bs * 6;
  ta = micros();
  StartReal = ta;
  while(SamplesCollected < Sample_bytes) { // Fill Buffer
    measa = analogRead(A1) - 2048;
    measb = analogRead(A2) - 2048;
    measc = analogRead(A3) - 2048;
    scopea[n+1] = (measa & 0xFF00) >> 8;
    scopea[n] = measa & 0xFF;
    scopea[n+1] = (measb & 0xFF00) >> 8;
    scopea[n] = measb & 0xFF;
    scopea[n+1] = (measc & 0xFF00) >> 8;
    scopea[n] = measc & 0xFF;
    SamplesCollected = SamplesCollected + 6;
    ta+=st;
    while (ta>micros());
  }
  TotalReal=micros()-StartReal;
  stReal=TotalReal/bs; // calculate the average time for each reading
  digitalWrite(LED_BUILTIN, LOW);  // turn the LED on (HIGH is the voltage level)
  Serial.print(Sample_bytes);
  Serial.print('\n');
  Serial.print(ch_mask_str);
  Serial.print('\n');
  // dump buffer over serial
  Serial.write(scopea, Sample_bytes);
  Serial.print('\n');
  //
  digitalWrite(LED_BUILTIN, HIGH);  // turn the LED off (HIGH is the voltage level)
}
static void Capture_ADC_Four(){
  
  // if sync is on reset start of awg buffer pointer
  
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
  } else {
    Serial.print("-22");
    Serial.print('\n');
  }
}
static void handle_set(){
  if (inputString.indexOf(" iio:device0") >= 0) {
    if (inputString.indexOf(" BUFFERS_COUNT") >= 0) {
      buffer_count = CommandArray[CommandCount-1];
      Serial.print("0");
      Serial.print('\n');
    }
  } else if (inputString.indexOf(" iio:device1") >= 0) {
    if (inputString.indexOf(" BUFFERS_COUNT") >= 0) {
      buffer_count = CommandArray[CommandCount-1];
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
  } else {
    Serial.print("-22");
    Serial.print('\n');
  }
}
static void handle_close(){
  if (inputString.indexOf(" iio:device1") >= 0) {
    awgon = 0;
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
          measa = analogRead(A1);
        } else if (inputString.indexOf(" voltage1") >= 0) {
          measa = analogRead(A2);
        } else if (inputString.indexOf(" voltage2") >= 0) {
          measa = analogRead(A3);
        } else if (inputString.indexOf(" voltage3") >= 0) {
          measa = analogRead(A4);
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
        if (inputString.indexOf(" voltage0") >= 0) {
          String MeasStr = String(Awg_Value_a);
          Serial.print(MeasStr.length());
          Serial.print('\n');
          Serial.print(MeasStr);
          Serial.print('\n');
        }
      }
    } else if (inputString.indexOf(" sampling_length") >= 0) {
      String AWGStr = String(Awg_Size_a);
      Serial.print(AWGStr.length());
      Serial.print('\n');
      Serial.print(AWGStr);
      Serial.print('\n');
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
  if (inputString.indexOf(" iio:device0") >= 0) {
    bytes_received = 0;
    Len_Bytes = CommandArray[CommandCount-1].toInt();
    while (bytes_received < Len_Bytes) { // Serial.parseInt() ?
      // Cast the int16_t array pointer to a byte pointer for readBytes
      char ch = Serial.read();
      Read_buffer[bytes_received] = ch; // Insert character at the next location
      bytes_received++;
    }
    if (inputString.indexOf(" sampling_frequency") >= 0) {
      TempStr = String(Read_buffer);
      Awg_Rate = TempStr.toInt();
      at = int(1000000 / Awg_Rate); // calculate closeest number of uSec from frequency
      if (at < 8) {
        at = 8;
      }
    } else if (inputString.indexOf(" sampling_length") >= 0) {
      TempStr = String(Read_buffer);
      Len_Bytes = TempStr.toInt();
    }
    Serial.print("0");
    Serial.print('\n');
    return;
  } else if (inputString.indexOf(" iio:device1") >= 0) {
    //Serial.print(CommandArray[CommandCount-1]);
    //Serial.print('\n');
    bytes_received = 0;
    Len_Bytes = CommandArray[CommandCount-1].toInt();
    while (bytes_received < Len_Bytes) {
      // Cast the int16_t array pointer to a byte pointer for readBytes
      char ch = Serial.read();
      if (ch != '\n') {
        Read_buffer[bytes_received] = ch; // Insert character at the next location
      }
      bytes_received++;
    }
    if (inputString.indexOf(" OUPUT") >= 0) {
      if (inputString.indexOf(" raw") >= 0) {
        if (inputString.indexOf(" voltage0") >= 0) {
          TempStr = String(Read_buffer);
          Awg_Value_a = TempStr.toInt();
          analogWrite(A0, Awg_Value_a);
        }
      }
    } else if (inputString.indexOf(" sampling_frequency") >= 0) {
      TempStr = String(Read_buffer);
      Awg_Rate = TempStr.toInt();
      at = int(1000000 / Awg_Rate); // calculate closeest number of uSec from frequency
      if (at < 8) {
        at = 8;
      }
    } else if (inputString.indexOf(" sampling_length") >= 0) {
      TempStr = String(Read_buffer);
      Awg_Size_a = TempStr.toInt();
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
    // 2. Read in a tight loop until EVERY byte has arrived
    delay(1);
    //bytesRead = Serial.available();
    while (Serial.available() > 0) {
      char dummy = Serial.read();
      // This will block until 2 * ns bytes arrive OR 10ms pass without data
      // Cast the int16_t array pointer to a byte pointer for readBytes
      // bytesRead = Serial.readBytes((byte*)awgouta, Awg_Size_a*2);
      bytesRead = Serial.readBytes((char*)awgouta, Awg_Size_a*2);
      // address DACA 2X REF MCP4822
    }
    Serial.print(bytesRead);
    Serial.print('\n');
  // finally turn on awg channels
    awgon = 1;
  } else {
    Serial.print("-22");
    Serial.print('\n');
  }
}

void parse_and_execute(char* cleaned_line);

//
void setup() {
  Serial.begin(2000000);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  
  //
  const int numberOfInputPins = 6;
  const int inputPins[numberOfInputPins] = {D4, D5, D6, D7, D8, D9}; // pins to use as inputs
  multiplePinMode(inputPins, numberOfInputPins, INPUT);
  // start AWG timer
  TimerTc3.initialize(at);
  TimerTc3.attachInterrupt(updatedac);
  //
  //m0tweak::cpuFrequency(64);
  //m0tweak::adcPrecision(12);
  analogWriteResolution(10);
  analogReadResolution(12);
  //ADC->CTRLB.reg = ADC_CTRLB_PRESCALER_DIV32;
  pinMode(A1, INPUT);
  pinMode(A2, INPUT);
  pinMode(A3, INPUT);
  pinMode(A4, INPUT);
}
//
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

void loop() {
  if (Serial.available() > 0) {
    char ch = Serial.read();
    // 1. DROP ALL UNWANTED CONTROL CHARACTERS FIRST
    if ((int)ch < 32 && ch != '\n' && ch != '\r') {
      // Do nothing
    // 2. NOW CHECK FOR LINE TERMINATION SAFELY
    } else if (ch == '\n' || ch == '\r') {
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
