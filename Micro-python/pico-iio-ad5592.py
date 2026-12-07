# pico-iio device client running on Seeed Studio XIAO RP2040
# With AD5592R connected to SPI port 0
import sys
import struct
import micropython
import select
import machine
from machine import Pin, SPI
import rp2
import time
import math
from array import array
import uctypes
from uctypes import addressof

# Overclock the RP2040 to exactly 240 MHz
machine.freq(240000000)
# print("New Overclocked Freq:", machine.freq())
#
adc0 = machine.ADC(26) # Reading a voltage from an analog pin
adc1 = machine.ADC(27)
adc2 = machine.ADC(28)
adc3 = machine.ADC(29)
gpio0 = Pin(0, mode=Pin.OUT, value=0)
gpio6 = Pin(6, mode=Pin.OUT, value=0)
gpio7 = Pin(7, mode=Pin.OUT, value=0)
Sample_Size = 2048
Sample_Rate = 500000 # RP2040 ADC max sample rate
unknown_commands_log = []
debug_mode = 0
ADC_scale = 2.44140625
ADC_offset = 2048
buffer_count = 1

# Initialize SPI0 on the XIAO RP2040
# Verified hardware pin mapping to ad5592
SCK_PIN  = 2 # SCK -> GPIO 2
MOSI_PIN = 3 # SDI (MOSI) -> GPIO 3
MISO_PIN = 4 # MISO is Pin(4)
CS_PIN   = 1
# Mode 2 (polarity=1, phase=0) matching verified idling high clock
spi0 = SPI(0,
           baudrate=10000000,
           polarity=1,
           phase=0,
           sck=Pin(SCK_PIN),
           mosi=Pin(MOSI_PIN),
           miso=Pin(MISO_PIN))

cs_pin_num = CS_PIN # cs = Pin(1, mode=Pin.OUT, value=1) GP3
#
# Comprehensive XML detailing both input (ADC) and output (DAC) streaming endpoints
#
IIO_XML = (
    '<?xml version="1.0" encoding="utf-8"?>'
    '<!DOCTYPE context ['
    '<!ELEMENT context (device | context-attribute)*>'
    '<!ELEMENT context-attribute EMPTY>'
    '<!ELEMENT device (channel | buffer | attribute | debug-attribute | event-attribute | buffer-attribute)*>'
    '<!ELEMENT channel (scan-element?, attribute*, event-attribute*)>'
    '<!ELEMENT buffer (attribute*, channel*)>'
    '<!ELEMENT attribute EMPTY>'
    '<!ELEMENT scan-element EMPTY>'
    '<!ELEMENT debug-attribute EMPTY>'
    '<!ELEMENT event-attribute EMPTY>'
    '<!ELEMENT buffer-attribute EMPTY>'
    '<!ATTLIST context name CDATA #REQUIRED description CDATA #IMPLIED>'
    '<!ATTLIST context-attribute name CDATA #REQUIRED value CDATA #REQUIRED>'
    '<!ATTLIST device id CDATA #REQUIRED name CDATA #IMPLIED label CDATA #IMPLIED>'
    '<!ATTLIST channel id CDATA #REQUIRED type (input|output) #REQUIRED name CDATA #IMPLIED>'
    '<!ATTLIST scan-element index CDATA #REQUIRED format CDATA #REQUIRED scale CDATA #IMPLIED>'
    '<!ATTLIST attribute name CDATA #REQUIRED filename CDATA #IMPLIED>'
    '<!ATTLIST debug-attribute name CDATA #REQUIRED>'
    '<!ATTLIST event-attribute name CDATA #REQUIRED>'
    '<!ATTLIST buffer-attribute name CDATA #REQUIRED>'
    ']>'
    '<context name="pico-micropython" description="PICO IIO Unified Client">'
    '<context-attribute name="fw_version" value="1.0.0" />'
    '<context-attribute name="fw_carrier" value="Seeed Studio XIAO" />'
    '<device id="iio:device0" name="rp2040-ADC-channels">'
    '  <channel id="voltage0" name="voltage" type="input" >'
    '    <scan-element index="0" format="le:s12/16>>0" />'
    '    <attribute name="raw"/>'
    '    <attribute name="scale"/>'
    '    <attribute name="offset"/>'
    '  </channel>'
    '  <channel id="voltage1" name="voltage" type="input" >'
    '    <scan-element index="1" format="le:s12/16>>0" />'
    '    <attribute name="raw"/>'
    '    <attribute name="scale"/>'
    '    <attribute name="offset"/>'
    '  </channel>'
    '  <channel id="voltage2" name="voltage" type="input" >'
    '    <scan-element index="2" format="le:s12/16>>0" />'
    '    <attribute name="raw"/>'
    '    <attribute name="scale"/>'
    '    <attribute name="offset"/>'
    '  </channel>'
    '  <channel id="voltage3" name="voltage" type="input" >'
    '    <scan-element index="3" format="le:s12/16>>0" />'
    '    <attribute name="raw"/>'
    '    <attribute name="scale"/>'
    '    <attribute name="offset"/>'
    '  </channel>'
    '  <attribute name="sampling_frequency" />'
    '  <attribute name="sampling_length" />'
    '  <attribute name="gpio0_direction" />'
    '  <attribute name="gpio0_raw" />'
    '  <attribute name="gpio6_direction" />'
    '  <attribute name="gpio6_raw" />'
    '  <attribute name="gpio7_direction" />'
    '  <attribute name="gpio7_raw" />'
    '</device>'
    '<device id="iio:device1" name="ad5592-channels">'
    '  <channel id="voltage0" name="voltage0" type="output" >'
    '    <scan-element index="0" format="le:u12/16>>0" />'
    '    <attribute name="raw" />'
    '    <attribute name="scale" value="0.61035156" />'
    '    <attribute name="offset" value="0" />'
    '  </channel>'
    '  <channel id="voltage1" name="voltage1" type="output" >'
    '    <scan-element index="1" format="le:u12/16>>0" />'
    '    <attribute name="raw" value="313" />'
    '    <attribute name="scale" value="0.61035156" />'
    '    <attribute name="offset" value="0" />'
    '  </channel>'
    '  <channel id="voltage2" name="voltage2" type="output" >'
    '    <scan-element index="2" format="le:u12/16>>0" />'
    '    <attribute name="raw" value="4095" />'
    '    <attribute name="scale" value="0.61035156" />'
    '    <attribute name="offset" value="0" />'
    '  </channel>'
    '  <channel id="voltage3" name="voltage3" type="output" >'
    '    <scan-element index="3" format="le:u12/16>>0" />'
    '    <attribute name="raw" value="4095" />'
    '    <attribute name="scale" value="0.61035156" />'
    '    <attribute name="offset" value="0" />'
    '  </channel>'
    '  <channel id="voltage4" name="voltage4" type="output" >'
    '    <scan-element index="4" format="le:u12/16>>0" />'
    '    <attribute name="raw" value="4095" />'
    '    <attribute name="scale" value="0.61035156" />'
    '    <attribute name="offset" value="0" />'
    '  </channel>'
    '  <channel id="voltage5" name="voltage5" type="output" >'
    '    <scan-element index="5" format="le:u12/16>>0" />'
    '    <attribute name="raw" value="4095" />'
    '    <attribute name="scale" value="0.61035156" />'
    '    <attribute name="offset" value="0" />'
    '  </channel>'
    '  <channel id="voltage6" name="voltage6" type="output" >'
    '    <scan-element index="6" format="le:u12/16>>0" />'
    '    <attribute name="raw" value="4095" />'
    '    <attribute name="scale" value="0.61035156" />'
    '    <attribute name="offset" value="0" />'
    '  </channel>'
    '  <channel id="voltage7" name="voltage7" type="output" >'
    '    <scan-element index="7" format="le:u12/16>>0" />'
    '    <attribute name="raw"  value="18" />'
    '    <attribute name="scale"  value="0.61035156" />'
    '    <attribute name="offset"  value="0" />'
    '  </channel>'
    '  <attribute name="REG_NOP" value=" " />'
    '  <attribute name="REG_ADC_SEQ" value=" " />'
    '  <attribute name="REG_GEN_CTRL" value=" " />'
    '  <attribute name="REG_ADC_CONFIG" value=" " />'
    '  <attribute name="REG_DAC_CONFIG" value=" " />'
    '  <attribute name="REG_PULLDOWN" value=" " />'
    '  <attribute name="REG_READBACK" value=" " />'
    '  <attribute name="REG_GPIO_CONFIG" value=" " />'
    '  <attribute name="REG_GPIO_OUTPUT" value=" " />'
    '  <attribute name="REG_GPIO_INPUT" value=" " />'
    '  <attribute name="REG_POWER_REF" value=" " />'
    '</device>'
    '</context>'
)
#
Channels_Matrix = [[0],[1, 0],[1, 1],[2, 0, 1],
                   [1, 2],[2, 0, 2],[2, 1, 2],[3, 0, 1, 2],
                   [1, 3],[2, 0, 3],[2, 1, 2],[3, 0, 2, 3],
                   [2, 2, 3],[3, 0, 2, 3],[3, 1, 2, 3],[4]]
# --- Register Mapping (RP2040 Hardware Addresses) ---
ADC_BASE = 0x4004C000
ADC_CS   = ADC_BASE + 0x00     # Control and Status
ADC_FCS  = ADC_BASE + 0x08     # FIFO Control and Status
ADC_FIFO = ADC_BASE + 0x0C     # FIFO Data Register
ADC_DIV  = ADC_BASE + 0x10     # Clock Divider Register

DREQ_ADC = 0x24  # Data request pacing pacing channel for ADC

# ==========================================
# AD5592R SPI Register Bit Definitions
# ==========================================
REG_NOP          = 0x0
REG_ADC_SEQ      = 0x2
REG_GEN_CTRL     = 0x3
REG_ADC_CONFIG   = 0x4
REG_DAC_CONFIG   = 0x5
REG_PULLDOWN     = 0x6
REG_READBACK     = 0x7
REG_GPIO_CONFIG  = 0x8
REG_GPIO_OUTPUT  = 0x9
REG_GPIO_INPUT   = 0x0A
REG_POWER_REF    = 0x0B

DAC0_val = DAC1_val = DAC2_val = DAC3_val = DAC4_val = DAC5_val = DAC6_val  = DAC7_val = 0

class AD5592R:
    def __init__(self, spi, cs_pin):
        self.spi = spi
        self.cs = Pin(cs_pin, Pin.OUT, value=1)
        self.init_chip()

    def write_reg(self, reg_addr, data_11bit):
        """Writes to a 9-bit control register (Bit 15 = 0)."""
        word = ((reg_addr & 0x0F) << 11) | (data_11bit & 0x07FF)
        buf = bytearray([(word >> 8) & 0xFF, word & 0xFF])
        self.cs.value(0)
        self.spi.write(buf)
        self.cs.value(1)

    def write_dac(self, channel, value_12bit):
        """Writes direct 12-bit data to a DAC channel (Bit 15 = 1)."""
        word = 0x8000 | ((channel & 0x07) << 12) | (value_12bit & 0x0FFF)
        buf = bytearray([(word >> 8) & 0xFF, word & 0xFF])
        self.cs.value(0)
        self.spi.write(buf)
        self.cs.value(1)

    def init_chip(self):
        """Initializes internal 2.5V VREF and clears configurations."""
        # Enable Internal Reference (Set Bit 9 to 1 in Powerdown/Ref Register)
        self.write_reg(REG_POWER_REF, 0x0200) 
        time.sleep_ms(10)

    def configure_channels(self, dac_mask, adc_mask, gpio_mask):
        """
        Configures the 8 channels (0-7) using bitmasks.
        Example: 0b00000011 enables channels 0 and 1.
        """
        self.write_reg(REG_DAC_CONFIG, dac_mask & 0xFF)
        self.write_reg(REG_ADC_CONFIG, adc_mask & 0xFF)
        self.write_reg(REG_GPIO_CONFIG, gpio_mask & 0xFF)

    def read_adc(self, channel):
        """Starts a sequence read conversion for a single ADC channel."""
        # Configure sequence register to target only the chosen channel
        self.write_reg(REG_ADC_SEQ, 1 << channel)
        
        # Perform a dummy read/write operation to clock out the conversion data
        buf_out = bytearray([0x00, 0x00]) # NOP command
        buf_in = bytearray(2)
        
        self.cs.value(0)
        self.spi.write_readinto(buf_out, buf_in)
        self.cs.value(1)
        
        # The first 4 MSBs indicate channel metadata; next 12 bits are data
        adc_data = ((buf_in[0] & 0x0F) << 8) | buf_in[1]
        return adc_data

    def write_gpios(self, pin_states_mask):
        """Sets the digital output states for pins configured as GPIO."""
        self.write_reg(REG_GPIO_OUTPUT, pin_states_mask & 0xFF)

    def read_gpios(self):
        """Reads back the input values of all GPIO pins."""
        # 1. Point the readback register to the GPIO Input register map
        # REG_READBACK address structure: (REG_READBACK << 11) | (TARGET_REG << 2) | 0b10 (for read)
        # readback_cmd = (REG_READBACK << 11) | (REG_GPIO_INPUT << 2) | 0x02
        readback_cmd = (REG_GPIO_INPUT << 11) | (1 << 10) | 0xFC
        buf_out = bytearray([(readback_cmd >> 8) & 0xFF, readback_cmd & 0xFF])
        
        self.cs.value(0)
        self.spi.write(buf_out)
        self.cs.value(1)
        # 2. Clock out data using a standard NOP
        buf_nop = bytearray([0x00, 0x00])
        buf_in = bytearray(2)
        
        self.cs.value(0)
        self.spi.write_readinto(buf_nop, buf_in)
        self.cs.value(1)
        
        return ((buf_in[0] & 0x01) << 8) | buf_in[1]
#
def parse_and_execute(raw_command):
    global Sample_Size, Sample_Rate
    global Channels_Matrix
    global unknown_commands_log, debug_mode, ADC_scale, ADC_offset
    # Clean the command and split it into words by space
    # parts = raw_command.strip().upper().split(" ")
    parts = raw_command.strip().split()
    if debug_mode == 1:
        unknown_commands_log.append(raw_command)
    if debug_mode == 2:
        with open("iio_log.txt", "a") as f:
            f.write(f"CMD RECVD: {repr(raw_command)}\n")
    cmd = parts[0]
    args = parts[1:] if len(parts) > 1 else []
    # --- Command Handler Functions ---
    def handel_debug():
        global debug_mode
        
        if len(args) > 0:
            debug_mode = int(args[0])
        if debug_mode == 1:
            print(unknown_commands_log)
        if debug_mode == -1:
            # Construct a clean string payload containing everything your firmware
            # transmitted to stdout prior to this command executing.
            history_str = "|".join(unknown_commands_log).replace("\n", "[N]")
            print(history_str)
        
    def handle_version(): # VERSION Fetches the version running on the hardware.
        # sys.stdout.buffer.write(b"1.1.0000000 data_interface=binary\n")
        sys.stdout.write("1.1.0000000\n")
        # sys.stdout.write("0\n")

    def handle_gettrig(): # GETTRIG [dev]
        # Hardware based triggering not supported
        if "iio:device0" in args:
            sys.stdout.buffer.write(b"-2\n")
            return
        elif "iio:device1" in args:
            sys.stdout.buffer.write(b"-2\n")
            return
        else:
            sys.stdout.buffer.write(b"-22\n")
        
    def handle_rst():
        sys.exit()
        # Add other reset logic here
       
    def handle_scan():
        sys.stdout.buffer.write(b"0\n")
        
    def handle_help():
        # Multi-line string outlining your custom parser's entire API vocabulary
        help_text = (
            "HELP\n"
            "VERSION\n"
            "GETTRIG\n"
            "SCAN\n"
            "OPEN\n"
            "CLOSE\n"
            "SET\n"
            "REFILL\n"
            "PUSH\n"
            "PRINT\n"
            "READ\n"
            "WRITE\n"
        )
        # The IIO protocol mandates an extra final trailing newline to signal END-OF-RESPONSE
        sys.stdout.write(f"{help_text}\n")

    def handle_print(): # PRINT	Requests the device map XML schema.
        global IIO_XML
        sys.stdout.write(f"{len(IIO_XML)}\n{IIO_XML}\n")

    def handle_exit():
        # sys.exit()
        micropython.kbd_intr(3)
        
    def handle_set():
        global buffer_count
        if "iio:device0" in args:
            if "BUFFERS_COUNT" in args:
                buffer_count = args[-1]
            sys.stdout.buffer.write(b"0\n")
        elif "iio:device1" in args:
            if "BUFFERS_COUNT" in args:
                buffer_count = args[-1]
            sys.stdout.buffer.write(b"0\n")
        else:
            sys.stdout.buffer.write(b"-22\n")
        
    def handle_open(): # OPEN [dev] [samples] [mask]
        global Sample_Size, Scope_Channels, ch_mask_str, Channels_Matrix
        global awg_mask, awg_mask_str, Awg_Size 
        global waveform_addr_DAC, interleaved_waveform_DAC
        global TOTAL_INTERLEAVED_SAMPLES_DAC
        
        if "iio:device0" in args:
            Sample_Size = int(args[1])
            ch_mask_str = args[2]
            ch_mask = int(ch_mask_str, 16)
            Scope_Channels = Channels_Matrix[ch_mask]
            Sample_Size = Sample_Size * Scope_Channels[0]
            if debug_mode > 3:
                with open("iio_log.txt", "a") as f:
                    f.write(f"VALUE RECVD: {repr(Sample_Size)} {repr(Scope_Channels)}\n")
            sys.stdout.buffer.write(b"0\n")
            return
        elif "iio:device1" in args:
            
            if debug_mode > 3:
                with open("iio_log.txt", "a") as f:
                    f.write(f"VALUE RECVD: {repr(Awg_Size)} {repr(awg_mask_str)}\n")
            
            sys.stdout.buffer.write(b"0\n")
            return
        else:
            sys.stdout.buffer.write(b"-22\n")
            
    def handle_close(): # CLOSE [dev] del buffer
        global Sample_Size, Scope_Channels, ch_mask_str, Channels_Matrix
        global awg_mask, awg_mask_str, Awg_Size 
        global waveform_addr_DAC, interleaved_waveform_DAC
        global TOTAL_INTERLEAVED_SAMPLES_DAC
        
        Scope_Channels = Channels_Matrix[0]
        sys.stdout.buffer.write(b"0\n")
        
    def handle_readbuf(): # READBUF [dev] [bytes] Streams a block of binary samples from the device.
        global buffer_samples, Scope_Channels, ch_mask_str, debug_mode
        # HOST READS ADC DATA FROM PICO
        Num_Bytes = int(args[1])
        if "iio:device0" in args:
            if debug_mode > 3:
                with open("iio_log.txt", "a") as f:
                    f.write(f"CHANNELS: {repr(Num_Bytes)} {repr(Scope_Channels)}\n")
            if Scope_Channels[0] == 1:
                chanum = Scope_Channels[1]
                payload = str(Num_Bytes) + "\n"
                sys.stdout.buffer.write(payload)
                payload = ch_mask_str + "\n"
                sys.stdout.buffer.write(payload)
                Capture_ADC_One(chanum)
            elif Scope_Channels[0] == 2:
                chan1 = Scope_Channels[1]
                chan2 = Scope_Channels[2]
                payload = str(Num_Bytes) + "\n"
                sys.stdout.buffer.write(payload)
                payload = ch_mask_str + "\n"
                sys.stdout.buffer.write(payload)
                Capture_ADC_Two(chan1, chan2)
            elif Scope_Channels[0] == 3:
                chan1 = Scope_Channels[1]
                chan2 = Scope_Channels[2]
                chan3 = Scope_Channels[3]
                payload = str(Num_Bytes) + "\n"
                sys.stdout.buffer.write(payload)
                payload = ch_mask_str + "\n"
                sys.stdout.buffer.write(payload)
                Capture_ADC_Three(chan1, chan2, chan3)
            elif Scope_Channels[0] == 4:
                payload = str(Num_Bytes) + "\n"
                sys.stdout.buffer.write(payload)
                payload = ch_mask_str + "\n"
                sys.stdout.buffer.write(payload)
                Capture_ADC_Four()
            # sys.stdout.buffer.write(b"0\n")
            return
        else:
            sys.stdout.buffer.write(b"-22\n")
        
    def handle_writebuf(): # WRITEBUF [dev] [bytes] responds with 0\n, reads byte array responds with num bytes \n
        global waveform_addr_DAC, interleaved_waveform_DAC
        global awg_mask, awg_mask_str, Awg_Size
        global TOTAL_INTERLEAVED_SAMPLES_DAC
        global SINGLE_CHANNEL_SAMPLES_DAC, MAX_DAC_SAMPLES
        # HOST SENDS DAC DATA TO PICO
        Num_Bytes = int(args[1])
        if "iio:device1" in args:
            if debug_mode > 3:
                with open("iio_log.txt", "a") as f:
                    f.write(f"CHANNELS: {repr(Num_Bytes)} {repr(args)}\n")
            # Send acknowlagement back
            sys.stdout.buffer.write(b"0\n")
            # 1. Pre-allocate a bytearray to store incoming data safely
            binary_payload = bytearray(Num_Bytes)
            bytes_received = 0
            # strip extra new line character (\n) sent by libiio
            dummy_read = sys.stdin.buffer.read(1)
            # 2. Read in a tight loop until EVERY byte has arrived
            while bytes_received < Num_Bytes:
                # Read whatever is currently available in the hardware FIFO
                chunk = sys.stdin.buffer.read(Num_Bytes - bytes_received)        
                if chunk:
                    # Copy the chunk directly into its correct slot in our buffer
                    binary_payload[bytes_received:bytes_received + len(chunk)] = chunk
                    bytes_received += len(chunk)
                else:
                    # Give the USB hardware buffer a brief moment to refill
                    time.sleep_ms(1)
            # Acknowledge completion back to the host engine so it unlocks text mode
            payload = str(bytes_received) + "\n"
            sys.stdout.buffer.write(payload)
            CHANNEL_SAMPLES_DAC = int(len(binary_payload)/2)
            # 3. Unpack the fully assembled bytearray into your integer tuple <le >be
            DAC_waveform = struct.unpack(f'<{CHANNEL_SAMPLES_DAC}H', binary_payload)
            
            if debug_mode == 2:
                with open("iio_log.txt", "a") as f:
                    f.write(f"interleaved_waveform_DAC length: {repr(len(interleaved_waveform_DAC))}\n")
                    f.write(f"Min Max: {repr(min(interleaved_waveform_DAC))} {repr(max(interleaved_waveform_DAC))}\n")
            dma_data_DAC.active(True)
            dma_ctrl_DAC.active(True)
            # sm_DAC.active(1)
        else:
            sys.stdout.buffer.write(b"-22\n")
                
    def handle_read(): # READ [dev] [chan] [attr] Fetches a single on-demand value from a channel.
        global IIO_XML, adc0, adc1, adc2, adc3, led_pin
        global gpio0, gpio6, gpio7
        global ADC_scale, ADC_offset
        global Sample_Size, Sample_Rate
        
        if "iio:device0" in args:
            if "INPUT" in args:
                if "raw" in args:
                    if "voltage0" in args:
                        adc0 = machine.ADC(26) # Reading a voltage from an analog pin
                        # 1. Read the ADC bits and turn it into a standard string
                        adc_val = str(adc0.read_u16() >> 4) 
                    elif "voltage1" in args:
                        adc1 = machine.ADC(27)
                        adc_val = str(adc1.read_u16() >> 4) # Convert to string 
                    elif "voltage2"in args:
                        adc2 = machine.ADC(28)
                        adc_val = str(adc2.read_u16() >> 4) # Convert to string
                    elif "voltage3" in args:
                        adc3 = machine.ADC(29)
                        adc_val = str(adc3.read_u16() >> 4) # Convert to string
                    payload_len = str(len(adc_val)) # + "\n"
                    payload = payload_len + "\n" + adc_val + "\n"
                    sys.stdout.buffer.write(payload)
                    return
                elif "scale" in args:
                    scale_val = str(ADC_scale)
                    payload_len = str(len(scale_val)) # + "\n"
                    payload = payload_len + "\n" + scale_val + "\n"
                    sys.stdout.buffer.write(payload)
                    return
                elif "offset" in args:
                    offset_val = str(ADC_offset)
                    payload_len = str(len(offset_val)) # + "\n"
                    payload = payload_len + "\n" + offset_val + "\n"
                    sys.stdout.buffer.write(payload)
                    return
                elif "gpio_pin0_raw" in args:
                    sys.stdout.buffer.write(b"0\n")
                    sys.stdout.write(f"{gpio0.value()}\n")
                    return
                elif "gpio_pin6_raw" in args:
                    sys.stdout.buffer.write(b"0\n")
                    sys.stdout.write(f"{gpio6.value()}\n")
                    return
                elif "gpio_pin7_raw" in args:
                    sys.stdout.buffer.write(b"0\n")
                    sys.stdout.write(f"{gpio7.value()}\n")
                    return
                else:
                    sys.stdout.buffer.write(b"-22\n")
            elif "sampling_frequency" in args:
                rate_val = str(Sample_Rate)
                payload_len = str(len(rate_val)) # + "\n"
                payload = payload_len + "\n" + rate_val + "\n"
                sys.stdout.buffer.write(payload)
                return
            elif "sampling_length" in args:
                len_val = str(Sample_Size)
                payload_len = str(len(len_val)) # + "\n"
                payload = payload_len + "\n" + len_val + "\n"
                sys.stdout.buffer.write(payload)
                return
        elif "iio:device1" in args:
            if "OUTPUT" in args:
                if "raw" in args:
                    if "voltage0" in args:
                        DAC_val = DAC0_val
                    elif "voltage1" in args:
                        DAC_val = DAC1_val
                    elif "voltage2" in args:
                        DAC_val = DAC2_val
                    elif "voltage3" in args:
                        DAC_val = DAC3_val
                    elif "voltage4" in args:
                        DAC_val = DAC4_val
                    elif "voltage5" in args:
                        DAC_val = DAC5_val
                    elif "voltage6" in args:
                        DAC_val = DAC6_val
                    dac_str = str(DAC_val)
                    payload_len = str(len(dac_str)) # + "\n"
                    payload = payload_len + "\n" + dac_str + "\n"
                    sys.stdout.buffer.write(payload)
                    return

            elif "sampling_frequency" in args:
                rate_val = str(Awg_Rate)
                payload_len = str(len(rate_val)) # + "\n"
                payload = payload_len + "\n" + rate_val + "\n"
                sys.stdout.buffer.write(payload)
                return
            elif "sampling_length" in args:
                len_val = str(SINGLE_CHANNEL_SAMPLES_DAC)
                payload_len = str(len(len_val)) # + "\n"
                payload = payload_len + "\n" + len_val + "\n"
                sys.stdout.buffer.write(payload)
                return
        else:
            sys.stdout.buffer.write(b"-22\n")
            return
                
    def handle_write(): # WRITE [dev] [chan] [attr] [len] Writes a single value to a target channel/attribute.
        global DAC_cs, DAC_spi, unknown_commands_log, debug_mode, dev
        global Sample_Rate, Sample_Size, Awg_Rate, SINGLE_CHANNEL_SAMPLES_DAC
        global DAC0_val, DAC1_val, DAC2_val, DAC3_val, DAC4_val, DAC5_val, DAC6_val, DAC7_val
        attr = args[1]
        val = args[2]
        if "iio:device0" in args:
            bytes_received = 0
            length = int(args[-1]) # + 1
            read_buffer = []
            while bytes_received < length:
                char = sys.stdin.read(1)
                bytes_received = bytes_received + 1
                if char != '\n':
                    read_buffer.append(char)
                    # Line termination detected! Process the built string
            clean_text = "".join(read_buffer)
            if debug_mode == 2:
                with open("iio_log.txt", "a") as f:
                    f.write(f"VALUE STR EXTR: {repr(clean_text)}\n")
            if "sampling_frequency" in args:
                Sample_Rate = int(clean_text)
            elif "sampling_length" in args:
                Sample_Size = int(clean_text)
            sys.stdout.buffer.write(b"0\n")
            return
        elif "iio:device1" in args:
            bytes_received = 0
            length = int(args[-1]) # + 1
            read_buffer = []
            while bytes_received < length:
                char = sys.stdin.read(1)
                bytes_received = bytes_received + 1
                if char != '\n':
                    read_buffer.append(char)
                    # Line termination detected! Process the built string
            clean_text = "".join(read_buffer)
            if "OUTPUT" in args:
                level = int(clean_text)
                if debug_mode == 2:
                    with open("iio_log.txt", "a") as f:
                        f.write(f"VALUE INT EXTR: {repr(level)}\n")
                if "voltage0" in args:
                    DAC0_val = level
                    dev.write_dac(0, DAC0_val)
                elif "voltage1" in args:
                    DAC1_val = level
                    dev.write_dac(1, DAC1_val)
                elif "voltage2" in args:
                    DAC2_val = level
                    dev.write_dac(2, DAC2_val)
                elif "voltage3" in args:
                    DAC3_val = level
                    dev.write_dac(3, DAC3_val)
                elif "voltage4" in args:
                    DAC4_val = level
                    dev.write_dac(4, DAC4_val)
                elif "voltage5" in args:
                    DAC5_val = level
                    dev.write_dac(5, DAC5_val)
                elif "voltage6" in args:
                    DAC6_val = level
                    dev.write_dac(6, DAC6_val)
                elif "voltage7" in args:
                    DAC7_val = level
                    dev.write_dac(7, DAC7_val)
                sys.stdout.buffer.write(b"0\n")
                return
            elif "REG_NOP" in args:
                data_11bit = int(clean_text)
                dev.write_reg(REG_NOP, data_11bit)
            elif "REG_ADC_SEQ" in args:
                data_11bit = int(clean_text)
                dev.write_reg(REG_ADC_SEQ, data_11bit)
            elif "REG_GEN_CTRL" in args:
                data_11bit = int(clean_text)
                dev.write_reg(REG_GEN_CTRL, data_11bit)
            elif "REG_ADC_CONFIG" in args:
                data_11bit = int(clean_text)
                dev.write_reg(REG_ADC_CONFIG, data_11bit)
            elif "REG_DAC_CONFIG" in args:
                data_11bit = int(clean_text)
                dev.write_reg(REG_DAC_CONFIG, data_11bit)
            elif "REG_PULLDOWN" in args:
                data_11bit = int(clean_text)
                dev.write_reg(REG_PULLDOWN, data_11bit)
            elif "REG_READBACK" in args:
                data_11bit = int(clean_text)
                dev.write_reg(REG_READBACK, data_11bit)
            elif "REG_GPIO_CONFIG" in args:
                data_11bit = int(clean_text)
                dev.write_reg(REG_GPIO_CONFIG, data_11bit)
            elif "REG_GPIO_OUTPUT" in args:
                data_11bit = int(clean_text)
                dev.write_reg(REG_GPIO_OUTPUT, data_11bit)
            elif "REG_GPIO_INPUT" in args:
                data_11bit = int(clean_text)
                dev.write_reg(REG_GPIO_INPUT, data_11bit)
            elif "REG_POWER_REF" in args:
                data_11bit = int(clean_text)
                dev.write_reg(REG_POWER_REF, data_11bit)
            elif "sampling_frequency" in args:
                Awg_Rate = int(clean_text)
            elif "sampling_length" in args:
                SINGLE_CHANNEL_SAMPLES_DAC = int(clean_text)
            sys.stdout.buffer.write(b"0\n")
            return     
        else:
            sys.stdout.buffer.write(b"-22\n")
            return
        #
    def handle_unknown():
        sys.stdout.buffer.write(b"-22")

    # --- The Dictionary Dispatch Engine ---
    # Maps SCPI string commands to their corresponding functions
    iio_commands = {
        "PRINT": handle_print,
        "VERSION": handle_version,
        "HELP": handle_help,
        "GETTRIG": handle_gettrig,
        "SCAN": handle_scan,
        "READ": handle_read,
        "WRITE": handle_write,
        "OPEN": handle_open,
        "CLOSE": handle_close,
        "SET": handle_set,
        "READBUF": handle_readbuf,
        "WRITEBUF": handle_writebuf,
        "*RST": handle_rst,
        "*EXIT": handle_exit,
        "DEBUG": handel_debug,
    }
    # Retrieve and execute the matching function, or default to handle_unknown
    handler = iio_commands.get(cmd, handle_unknown)
    handler()
#
##
def setup_dma_adc(channels, sample_count, sampling_rate_hz=500000):
    """
    Configures ADC and DMA for high-speed automated reading.
    :param channels: List of integers [0, 1, 2] indicating pins GP26, GP27, GP28
    :param sample_count: Total entries to capture across all active channels
    :param sampling_rate_hz: Aggregated throughput rate (Max 500,000)
    """
    # --- ADD THIS SYSTEM RESET BLOCK AT THE VERY START ---
    # Trigger a hardware subsystem reset to the ADC block via the RESET register.
    # The ADC reset bit lives at bit 0 of the RESETS_RESET register (0x4000c000).
    # Writing a 1 forces a hardware reset; clearing it lets the block start clean.
    RESET_BASE = 0x4000c000
    machine.mem32[RESET_BASE] |= (1 << 0)   # Assert hardware reset to ADC
    machine.mem32[RESET_BASE] &= ~(1 << 0)  # Deassert hardware reset to ADC
    # Wait until the hardware block reports it is fully awake and out of reset
    # (Bit 0 of RESETS_RESET_DONE register at 0x4000c008)
    while (machine.mem32[RESET_BASE + 8] & (1 << 0)) == 0:
        pass
    # ----------------------------------------------------
    # 1. Initialize GPIO pins for analog mode
    for ch in channels:
        machine.ADC(26 + ch)  # Instantiating sets the pin's analog mux state
    # 2. Reset and Disable ADC logic before configuration
    machine.mem32[ADC_CS] = 0
    machine.mem32[ADC_FCS] = 0
    # 3. Configure Clock Divider (48MHz base clock / target_rate)
    # The converter requires 96 cycles natively per conversion cycle
    if sampling_rate_hz >= 500000:
        machine.mem32[ADC_DIV] = 0  # 0 yields maximum rate (500ksps)
    else:
        div_val = int((48000000 / sampling_rate_hz) * 256) - 1
        machine.mem32[ADC_DIV] = div_val
    # 4. Generate Round-Robin Bitmask and Base Channel Choice
    # RROBIN uses bits [20:16] of CS register. We flag active channels.
    rrobin_mask = 0
    for ch in channels:
        rrobin_mask |= (1 << ch)
    first_channel = channels[0]
    # 6. Allocate Output Target Vector (16-bit unsigned integers)
    # Each sample is a 12-bit data block packed into 2-bytes
    data_buffer = array('H', [0] * sample_count)
    # 5. Configure the FIFO Control Register
    # - EN (bit 0): Enable FIFO
    # - DREQ_EN (bit 3): Enable DMA pacing request
    # - THRESH (bits 27:24): Fire DREQ when FIFO has >= 1 sample
    machine.mem32[ADC_FCS] = (1 << 24) | (1 << 3) | 1
    # Write initial channel and round robin mask to CS register (Enable ADC bit = 1)
    machine.mem32[ADC_CS] = (rrobin_mask << 16) | (first_channel << 12) | 1
    # 7. Configure Native MicroPython DMA Controller
    dma = rp2.DMA()
    ctrl = dma.pack_ctrl(
        size=1,           # 1 = 16-bit word transfers (halfword)
        inc_read=False,   # Source address stays fixed (reading from the ADC FIFO)
        inc_write=True,   # Increment destination pointer to step through array
        treq_sel=DREQ_ADC # Pace transfer using ADC DREQ signal
    )
    dma.config(
        read=ADC_FIFO,
        write=data_buffer,
        count=sample_count,
        ctrl=ctrl
    )
    return dma, data_buffer
#
def execute_capture(dma):
    # Fire off the transfer pipeline
    dma.active(True)
    time.sleep_ms(1)
    # Enable the free-running conversion bit in the ADC (START_MANY = bit 3)
    machine.mem32[ADC_CS] |= (1 << 3)
    # Wait efficiently without CPU load until DMA finishes filling the array
    while dma.active():
        pass    
    # Clear the free-running conversion bit to pause the ADC (START_MANY = 0)
    machine.mem32[ADC_CS] &= ~(1 << 3)
    # Flush residual elements out of FIFO to ready it for subsequent capture sessions
    machine.mem32[ADC_FCS] |= (1 << 1)

# --- Execution Configurations ---
def Capture_ADC_One(chanum):
    global Sample_Size, Sample_Rate, ADC_offset
    # Example A: Single Channel Capture (ADC0 on GP26)
    # Running at full 500ksps throughput rate
    # print("--- Execution A: Channel 0 Sampling (500ksps) ---")
    dma1, buf1 = setup_dma_adc(channels=[chanum], sample_count=Sample_Size, sampling_rate_hz=Sample_Rate)
    execute_capture(dma1)
    #
    data_len = len(buf1)
    sbuf1 = array('h', (x - ADC_offset for x in buf1))
    # micropython.kbd_intr(-1) # temporarily disable ctrl-C
    payload = memoryview(sbuf1)
    sys.stdout.buffer.write(payload)
    dma1.close()
    # Re-enable keyboard interrupts if you need to drop back to REPL later
    # micropython.kbd_intr(3)
#
def Capture_ADC_Two(Chan1, Chan2):
    global Sample_Size, Sample_Rate, debug_mode, ADC_offset
    # global dma2, buf2
    # Example B: Two Channels (ADC0 on GP26, ADC1 on GP27)
    # Aggregated 500ksps total -> Splits to 250ksps per channel 
    # print("\n--- Execution B: Channel 0 & 1 Interleaved Sampling (250ksps/ch) ---")
    dma2, buf2 = setup_dma_adc(channels=[Chan1, Chan2], sample_count=Sample_Size, sampling_rate_hz=Sample_Rate)
    execute_capture(dma2)
    #
    data_len = len(buf2)
    sbuf2 = array('h', (x - ADC_offset for x in buf2))
    # micropython.kbd_intr(-1) # temporarily disable ctrl-C
    payload = memoryview(sbuf2)
    sys.stdout.buffer.write(payload)
    dma2.close()
    # Re-enable keyboard interrupts if you need to drop back to REPL later
    # micropython.kbd_intr(3)
#
def Capture_ADC_Three(Chan1, Chan2, Chan3):
    global Sample_Size, Sample_Rate, ADC_offset
    # Example C: Three Channels (ADC0 on GP26, ADC1 on GP27, ADC2 on GP28)
    # Aggregated 500ksps total -> Splits to 166.6ksps per channel
    # print("\n--- Execution C: Channel 0, 1 & 2 Interleaved Sampling (166.6ksps/ch) ---")
    dma3, buf3 = setup_dma_adc(channels=[Chan1, Chan2, Chan3], sample_count=Sample_Size, sampling_rate_hz=Sample_Rate)
    execute_capture(dma3)
    #
    data_len = len(buf3)
    sbuf3 = array('h', (x - ADC_offset for x in buf3))
    #micropython.kbd_intr(-1) # temporarily disable ctrl-C
    payload = memoryview(sbuf3)
    sys.stdout.buffer.write(payload)
    dma3.close()
    # Re-enable keyboard interrupts if you need to drop back to REPL later
    #micropython.kbd_intr(3)
#
def Capture_ADC_Four():
    global Sample_Size, Sample_Rate, ADC_offset
    # print("\n--- Execution C: Channel 0, 1 & 2 Interleaved Sampling (166.6ksps/ch) ---")
    dma4, buf4 = setup_dma_adc(channels=[0, 1, 2, 3], sample_count=Sample_Size, sampling_rate_hz=Sample_Rate)
    execute_capture(dma4)
    #
    data_len = len(buf4)
    sbuf4 = array('h', (x - ADC_offset for x in buf4))
    #micropython.kbd_intr(-1) # temporarily disable ctrl-C
    payload = memoryview(sbuf4)
    sys.stdout.buffer.write(payload)
    dma4.close()
    # Re-enable keyboard interrupts if you need to drop back to REPL later
    #micropython.kbd_intr(3)
# Main loop
# Instantiate the ad5592 board controller
dev = AD5592R(spi0, cs_pin_num)

# Set up polling object
poll_object = select.poll()
poll_object.register(sys.stdin, select.POLLIN)
micropython.kbd_intr(-1) 
# Storage for the command string currently being built
input_buffer = []
while True:
    # A small poll timeout (e.g., 1ms) keeps the loop efficient
    if poll_object.poll(1): 
        # CRITICAL: Read exactly ONE character at a time.
        # This prevents MicroPython from swallowing trailing serial data into hidden buffers.
        char = sys.stdin.read(1)
        if debug_mode == 3:
            with open("iio_log.txt", "a") as f:
                f.write(f"CHR: {repr(char)}")
        if char:
            # 1. DROP ALL UNWANTED CONTROL CHARACTERS FIRST
            # Except for \n (10) and \r (13), discard everything under 32 (like \x00 or \x03)
            if ord(char) < 32 and char != '\n' and char != '\r':
                continue  # Bypass instantly before it can touch the buffer logic!                
            # 2. NOW CHECK FOR LINE TERMINATION SAFELY
            if char == '\n':
                if input_buffer:
                    cleaned_line = "".join(input_buffer)
                    input_buffer.clear() # Reset safely for the next clean token
                    
                    # This will now receive an uncorrupted, pure text string
                    parse_and_execute(cleaned_line)                    
            elif char == '\r':
                continue                
            # 3. ACCUMULATE PURE TEXT CHARACTERS
            else:
                input_buffer.append(char)
