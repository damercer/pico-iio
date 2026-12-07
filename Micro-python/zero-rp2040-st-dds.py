# pico-iio for RP2040 based boards (Waveshare Zero) with software triggering
# 11/30/2026
import sys
import gc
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
Sample_Size = 2048
Sample_Rate = 500000
unknown_commands_log = []
debug_mode = 0
ADC_scale = 2.44140625
ADC_offset = 2048
buffer_count = 1
CS_PIN   = 13
SCK_PIN  = 14 # SCK -> GPIO 14
MOSI_PIN = 15 # SDI (MOSI) -> GPIO 15
# MISO_PIN = 4 # MISO is Pin(4)
DAC_cs = Pin(CS_PIN, mode=Pin.OUT, value=1)

DAC_spi = SPI(
    1, 
    baudrate=30000000,  # 30 MHz clock speed
    polarity=0,         # SPI_MODE0: Clock idles LOW
    phase=0,            # SPI_MODE0: Data sampled on rising edge
    sck=Pin(SCK_PIN),        # SCK -> GPIO 14
    mosi=Pin(MOSI_PIN)        # SDI (MOSI) -> GPIO 15
    # MISO is omitted because the MCP4822 is write-only
)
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
    '<context name="pico-micropython" description="RP2040 IIO Unified Client">'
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
    '  <attribute name="trigger_source" />'
    '  <attribute name="trigger_source_available" />'
    '  <attribute name="trigger_edge" />'
    '  <attribute name="trigger_edge_available" />'
    '  <attribute name="trigger_mode" />'
    '  <attribute name="trigger_mode_available" />'
    '  <attribute name="trigger_level" />'
    '</device>'
    '<device id="iio:device1" name="mcp4822-DDS-channels">'
    '  <channel id="altvoltage0" type="output">'
    '    <attribute name="frequency" />'
    '    <attribute name="phase" />'
    '    <attribute name="scale" />'
    '    <attribute name="raw" />'
    '    <attribute name="sampling_frequency" />'
    '  </channel>'
    '  <channel id="altvoltage1" type="output">'
    '    <attribute name="frequency" />'
    '    <attribute name="phase" />'
    '    <attribute name="scale" />'
    '    <attribute name="raw" />'
    '    <attribute name="sampling_frequency" />'
    '  </channel>'
    '  <attribute name="offset0" />'
    '  <attribute name="waveform0" />'
    '  <attribute name="waveform0_available" />'
    '  <attribute name="offset1" />'
    '  <attribute name="waveform1" />'
    '  <attribute name="waveform1_available" />'
    '</device>'
    '</context>'
)
Channels_Matrix = [[0],[1, 0],[1, 1],[2, 0, 1],
                   [1, 2],[2, 0, 2],[2, 1, 2],[3, 0, 1, 2],
                   [1, 3],[2, 0, 3],[2, 1, 2],[3, 0, 2, 3],
                   [2, 2, 3],[3, 0, 2, 3],[3, 1, 2, 3],[4]]
#
trigger_source = "voltage0"
trigger_source_available = "none voltage0 voltage1 voltage2 voltage3"
trigger_edge = "rising"
trigger_edge_available = "rising falling"
trigger_mode= "auto_midpoint"
trigger_mode_available ="manual auto_midpoint"
trigger_level = 2048
#
dds0_freq = 500
dds0_phase = 0
dds0_scale = 1.0
dds0_raw = 0
dds0_samp_freq = 250000
dds0_offset = 2048
dds0_waveform = "sine"
dds0_waveform_available = "sine square triangle sawtooth"
dds1_freq = 500
dds1_phase = 0
dds1_scale = 1.0
dds1_raw = 0
dds1_samp_freq = 250000
dds1_offset = 2048
dds1_waveform = "sine"
dds1_waveform_available = "sine square triangle sawtooth"
#
Awg_Size = 2048
TOTAL_INTERLEAVED_SAMPLES_DAC = Awg_Size * 2
MAX_DAC_SAMPLES = 4096
# Isolated buffer to store the interleaved DAC dataset
interleaved_waveform_DAC = array('H', [0] * TOTAL_INTERLEAVED_SAMPLES_DAC)
# --- Register Mapping (RP2040 Hardware Addresses) ---
ADC_BASE = 0x4004C000
ADC_CS   = ADC_BASE + 0x00     # Control and Status
ADC_FCS  = ADC_BASE + 0x08     # FIFO Control and Status
ADC_FIFO = ADC_BASE + 0x0C     # FIFO Data Register
ADC_DIV  = ADC_BASE + 0x10     # Clock Divider Register
RESET_BASE = 0x4000c000

DREQ_ADC = 0x24  # Data request pacing pacing channel for ADC
# ==========================================
# 1. HARDWARE & PIO CONFIGURATION (DAC)
# ==========================================
PIO0_BASE = 0x50200000
PIO0_TXF0_REG_DAC = PIO0_BASE + 0x010 

DMA_BASE = 0x50000000
CH_AL3_READ_ADDR_TRIG_OFFSET_DAC = 0x3C
# Unique pacing timer dedicated entirely to the DAC update rate
Awg_Rate = 500000
# dma_timer_DAC = rp2.DMATimer(freq=Awg_Rate) # Max 1 MSPS interleaved or 500 KSPS per DAC
#
@rp2.asm_pio(
    out_shiftdir=rp2.PIO.SHIFT_LEFT, 
    autopull=False,                  
    pull_thresh=16,
    out_init=rp2.PIO.OUT_LOW,        # Pin 15 (MOSI)
    set_init=rp2.PIO.OUT_HIGH,       # Pin 13 (CS) starts HIGH
    sideset_init=rp2.PIO.OUT_LOW)    # Pin 14 (SCLK)
#
def pio_spi_mcp4822_DAC():
    # Blocks here when the FIFO is empty; CS remains cleanly HIGH between transfers
    pull(block)                      
    # Start Frame: Pull CS low
    set(pins, 0)                     
    # Transmit 16 data bits rapidly at 20MHz 
    set(x, 15)                       
    label("bit_loop")
    out(pins, 1)        .side(0)     
    nop()               .side(1)     
    jmp(x_dec, "bit_loop")
    # End Frame: Drop SCLK and pull CS high to latch the data
    nop()               .side(0)     
    set(pins, 1)                     
#
def define_DAC_DMA():
    global dma_data_DAC, dma_ctrl_DAC, dma_data_trig_reg_DAC
    global CS_PIN, MOSI_PIN, SCK_PIN
    sm_DAC = rp2.StateMachine(
        0, 
        pio_spi_mcp4822_DAC, 
        freq=30_000_000, 
        out_base=Pin(MOSI_PIN), 
        sideset_base=Pin(SCK_PIN),
        set_base=Pin(CS_PIN)
    )
    sm_DAC.active(1)
    # ==========================================
    # 3. DMA CONTROL & DATA ENGINE SETUP (DAC)
    # ==========================================
    # Distinct hardware channels dedicated specifically to the DAC engine
    dma_data_DAC = rp2.DMA()
    dma_ctrl_DAC = rp2.DMA()

    dma_data_trig_reg_DAC = DMA_BASE + (dma_data_DAC.channel * 0x40) + CH_AL3_READ_ADDR_TRIG_OFFSET_DAC
    waveform_addr_DAC = array('I', [uctypes.addressof(interleaved_waveform_DAC)])

def config_DAC_DMA():
    global dma_data_DAC, dma_ctrl_DAC, dma_timer_DAC, dma_data_trig_reg_DAC, Awg_Rate
    # A. Configure Data DMA Channel
    dma_timer_DAC = rp2.DMATimer(freq=Awg_Rate)
    ctrl_data_DAC = dma_data_DAC.pack_ctrl(
        size=1,            # 16-bit half-word transfer
        inc_read=True,     # Step sequentially through the DAC buffer array
        inc_write=False,   
        treq_sel=dma_timer_DAC, 
        chain_to=dma_ctrl_DAC.channel
    )
    dma_data_DAC.config(
        read=interleaved_waveform_DAC, 
        write=PIO0_TXF0_REG_DAC, 
        count=TOTAL_INTERLEAVED_SAMPLES_DAC, 
        ctrl=ctrl_data_DAC, 
        trigger=False
    )
    # B. Configure Control DMA Channel
    ctrl_reload_DAC = dma_ctrl_DAC.pack_ctrl(
        size=2,            # 32-bit pointer transfer
        inc_read=False,    
        inc_write=False,   
        treq_sel=0x3F      # Instant unpaced execution
    )
    dma_ctrl_DAC.config(
        read=waveform_addr_DAC, 
        write=dma_data_trig_reg_DAC, 
        count=1, 
        ctrl=ctrl_reload_DAC, 
        trigger=False
    )
#
def parse_and_execute(raw_command):
    global Sample_Size, Sample_Rate, Awg_Size, Awg_Rate, dma_timer_DAC
    global TOTAL_INTERLEAVED_SAMPLES_DAC
    global Channels_Matrix, waveform_addr_DAC, interleaved_waveform_DAC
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
        # Multi-line string outlining custom parser's entire API vocabulary
        help_text = (
            "HELP\n"
            "PRINT\n"
            "VERSION\n"
            "GETTRIG\n"
            "SCAN\n"
            "OPEN\n"
            "CLOSE\n"
            "SET\n"
            "READBUF\n"
            "WRITEBUF\n"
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
            if debug_mode == 3:
                with open("iio_log.txt", "a") as f:
                    f.write(f"VALUE RECVD: {repr(Sample_Size)} {repr(Scope_Channels)}\n")
            sys.stdout.buffer.write(b"0\n")
            return
        elif "iio:device1" in args:
            Awg_Size = int(args[1])
            awg_mask_str = args[2]
            awg_mask = int(awg_mask_str, 16)
            #dma_data_DAC.active(False)
            #dma_ctrl_DAC.active(False)
            # sm_DAC.active(0)
            if debug_mode == 3:
                with open("iio_log.txt", "a") as f:
                    f.write(f"VALUE RECVD: {repr(Awg_Size)} {repr(awg_mask_str)}\n")
            define_DAC_DMA()
            dma_data_DAC.active(False)
            dma_ctrl_DAC.active(False)
            if awg_mask == 3:
                TOTAL_INTERLEAVED_SAMPLES_DAC = Awg_Size * 2
            else:
                TOTAL_INTERLEAVED_SAMPLES_DAC = Awg_Size
            # Isolated buffer to store the interleaved DAC dataset
            interleaved_waveform_DAC = array('H', [0] * TOTAL_INTERLEAVED_SAMPLES_DAC)
            waveform_addr_DAC = array('I', [uctypes.addressof(interleaved_waveform_DAC)])
            config_DAC_DMA()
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
        global buffer_samples, Scope_Channels, ch_mask_str, debug_mode, trigger_source
        # HOST READS ADC DATA FROM PICO
        Num_Bytes = int(args[1])
        if "iio:device0" in args:
            if debug_mode == 3:
                with open("iio_log.txt", "a") as f:
                    f.write(f"CHANNELS: {repr(Num_Bytes)} {repr(Scope_Channels)}\n")
            gc.collect()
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
                if trigger_source == "voltage3": # trigger on selected channel
                    tchan == 2
                elif trigger_source == "voltage2":
                    if chan1 == 2:
                        tchan = 1
                    else:
                        tchan = 2
                elif trigger_source == "voltage1": # trigger on selected channel
                    if chan1 == 1:
                        tchan = 1
                    else:
                        tchan = 2
                else:
                    tchan = 1
                payload = str(Num_Bytes) + "\n"
                sys.stdout.buffer.write(payload)
                payload = ch_mask_str + "\n"
                sys.stdout.buffer.write(payload)
                Capture_ADC_Two(chan1, chan2, tchan)
            elif Scope_Channels[0] == 3:
                chan1 = Scope_Channels[1]
                chan2 = Scope_Channels[2]
                chan3 = Scope_Channels[3]
                if trigger_source == "voltage3": # trigger on selected channel
                    tchan == 3
                elif trigger_source == "voltage2":
                    tchan = 2
                elif trigger_source == "voltage1":
                    if chan2 == 1:
                        tchan = 2
                    else:
                        tchan = 1
                else:
                    tchan = 1
                payload = str(Num_Bytes) + "\n"
                sys.stdout.buffer.write(payload)
                payload = ch_mask_str + "\n"
                sys.stdout.buffer.write(payload)
                Capture_ADC_Three(chan1, chan2, chan3, tchan)
            elif Scope_Channels[0] == 4:
                if trigger_source == "voltage3": # trigger on selected channel
                    tchan == 4
                elif trigger_source == "voltage2":
                    tchan = 3
                elif trigger_source == "voltage1":
                    tchan = 2
                else:
                    tchan = 1
                payload = str(Num_Bytes) + "\n"
                sys.stdout.buffer.write(payload)
                payload = ch_mask_str + "\n"
                sys.stdout.buffer.write(payload)
                Capture_ADC_Four(tchan)
            # sys.stdout.buffer.write(b"0\n")
            return
        else:
            sys.stdout.buffer.write(b"-22\n")
        
    def handle_writebuf(): # WRITEBUF [dev] [bytes] responds with 0\n, reads byte array responds with num bytes \n
        global waveform_addr_DAC, interleaved_waveform_DAC
        global awg_mask, awg_mask_str, Awg_Size
        global TOTAL_INTERLEAVED_SAMPLES_DAC, MAX_DAC_SAMPLES
        # HOST SENDS DAC DATA TO PICO
        Num_Bytes = int(args[1])
        if "iio:device1" in args:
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

            for i in range(len(DAC_waveform)):
                Temp = int(DAC_waveform[i])
                dac_sample = (Temp & 0x0FFF) # >> 4
                dac_sample = dac_sample
                if awg_mask == 3:
                    if i & 1: # Logic for ODD index (1, 3, 5, ...)
                        interleaved_waveform_DAC[i] = make_mcp4822_cmd_B(dac_sample) # Odd indices in Channel B
                    else: # Logic for EVEN index (0, 2, 4, ...)
                        interleaved_waveform_DAC[i] = make_mcp4822_cmd_A(dac_sample) # Even indices in Channel A
                elif awg_mask == 1:
                    interleaved_waveform_DAC[i] = make_mcp4822_cmd_A(dac_sample) # all samples in Channel A
                else:
                    interleaved_waveform_DAC[i] = make_mcp4822_cmd_B(dac_sample) # all samples in Channel B
#             try:
#                 Dummy_extra = sys.stdin.buffer.read(1)
#             except:
#                 pass

            dma_data_DAC.active(True)
            dma_ctrl_DAC.active(True)
            # sm_DAC.active(1)
        else:
            sys.stdout.buffer.write(b"-22\n")
                
    def handle_read(): # READ [dev] [chan] [attr] Fetches a single on-demand value from a channel.
        global IIO_XML, adc0, adc1, adc2, adc3, led_pin, gpio0
        global ADC_scale, ADC_offset, trigger_source, trigger_edge
        global Sample_Size, Sample_Rate, Awg_Rate, Awg_Size
        global trigger_mode, trigger_source, trigger_edge, trigger_level
        global dds0_offset, dds0_freq, dds0_phase, dds0_scale, dds0_raw, dds0_samp_freq, dds0_waveform
        global dds1_offset, dds1_freq, dds1_phase, dds1_scale, dds1_raw, dds1_samp_freq, dds1_waveform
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
            elif "trigger_source" in args:
                payload_len = str(len(trigger_source)) # + "\n"
                payload = payload_len + "\n" + trigger_source + "\n"
                sys.stdout.buffer.write(payload)
                return
            elif "trigger_source_available" in args:
                payload_len = str(len(trigger_source_available)) # + "\n"
                payload = payload_len + "\n" + trigger_source_available + "\n"
                sys.stdout.buffer.write(payload)
                return
            elif "trigger_edge" in args:
                payload_len = str(len(trigger_edge)) # + "\n"
                payload = payload_len + "\n" + trigger_edge + "\n"
                sys.stdout.buffer.write(payload)
                return
            elif "trigger_edge_available" in args:
                payload_len = str(len(trigger_edge_available)) # + "\n"
                payload = payload_len + "\n" + trigger_edge_available + "\n"
                sys.stdout.buffer.write(payload)
                return
            elif "trigger_mode" in args:
                payload_len = str(len(trigger_mode)) # + "\n"
                payload = payload_len + "\n" + trigger_mode + "\n"
                sys.stdout.buffer.write(payload)
                return
            elif "trigger_mode_available" in args:
                payload_len = str(len(trigger_mode_available)) # + "\n"
                payload = payload_len + "\n" + trigger_mode_available + "\n"
                sys.stdout.buffer.write(payload)
                return
            elif "trigger_level" in args:
                len_val = str(trigger_level)
                payload_len = str(len(len_val)) # + "\n"
                payload = payload_len + "\n" + len_val + "\n"
                sys.stdout.buffer.write(payload)
                return
        elif "iio:device1" in args:
            if "OUTPUT" in args:
                if "altvoltage0" in args:
                    if "frequency" in args:
                        rate_val = str(dds0_freq)
                        payload_len = str(len(rate_val))
                        payload = payload_len + "\n" + rate_val + "\n"
                        sys.stdout.buffer.write(payload)
                        return
                    elif "phase" in args:
                        len_val = str(dds0_phase)
                        payload_len = str(len(len_val))
                        payload = payload_len + "\n" + len_val + "\n"
                        sys.stdout.buffer.write(payload)
                        return
                    elif "scale" in args:
                        len_val = str(dds0_scale)
                        payload_len = str(len(len_val))
                        payload = payload_len + "\n" + len_val + "\n"
                        sys.stdout.buffer.write(payload)
                        return
                    elif "raw" in args:
                        len_val = str(dds0_raw)
                        payload_len = str(len(len_val))
                        payload = payload_len + "\n" + len_val + "\n"
                        sys.stdout.buffer.write(payload)
                        return
                    elif "sampling_frequency" in args:
                        len_val = str(dds0_samp_freq)
                        payload_len = str(len(len_val))
                        payload = payload_len + "\n" + len_val + "\n"
                        sys.stdout.buffer.write(payload)
                        return
                elif "altvoltage1" in args:
                    if "frequency" in args:
                        rate_val = str(dds1_freq)
                        payload_len = str(len(rate_val))
                        payload = payload_len + "\n" + rate_val + "\n"
                        sys.stdout.buffer.write(payload)
                        return
                    elif "phase" in args:
                        len_val = str(dds1_phase)
                        payload_len = str(len(len_val))
                        payload = payload_len + "\n" + len_val + "\n"
                        sys.stdout.buffer.write(payload)
                        return
                    elif "scale" in args:
                        len_val = str(dds1_scale)
                        payload_len = str(len(len_val))
                        payload = payload_len + "\n" + len_val + "\n"
                        sys.stdout.buffer.write(payload)
                        return
                    elif "raw" in args:
                        len_val = str(dds1_raw)
                        payload_len = str(len(len_val))
                        payload = payload_len + "\n" + len_val + "\n"
                        sys.stdout.buffer.write(payload)
                        return
                    elif "sampling_frequency" in args:
                        len_val = str(dds1_samp_freq)
                        payload_len = str(len(len_val))
                        payload = payload_len + "\n" + len_val + "\n"
                        sys.stdout.buffer.write(payload)
                        return
            elif "waveform0" in args:
                payload_len = str(len(dds0_waveform))
                payload = payload_len + "\n" + dds0_waveform + "\n"
                sys.stdout.buffer.write(payload)
                return
            elif "offset0" in args:
                len_val = str(dds0_offset)
                payload_len = str(len(len_val))
                payload = payload_len + "\n" + len_val + "\n"
                sys.stdout.buffer.write(payload)
                return
            elif "waveform0_available" in args:
                payload_len = str(len(dds0_waveform_available))
                payload = payload_len + "\n" + dds0_waveform_available + "\n"
                sys.stdout.buffer.write(payload)
                return
            elif "waveform1" in args:
                payload_len = str(len(dds1_waveform))
                payload = payload_len + "\n" + dds1_waveform + "\n"
                sys.stdout.buffer.write(payload)
                return
            elif "offset1" in args:
                len_val = str(dds1_offset)
                payload_len = str(len(len_val))
                payload = payload_len + "\n" + len_val + "\n"
                sys.stdout.buffer.write(payload)
                return
            elif "waveform1_available" in args:
                payload_len = str(len(dds1_waveform_available))
                payload = payload_len + "\n" + dds1_waveform_available + "\n"
                sys.stdout.buffer.write(payload)
                return
        else:
            sys.stdout.buffer.write(b"-22\n")
            return
                
    def handle_write(): # WRITE [dev] [chan] [attr] [len] Writes a single value to a target channel/attribute.
        global DAC_cs, DAC_spi, unknown_commands_log, debug_mode, sampling_frequency
        global Sample_Rate, Sample_Size, Awg_Rate
        global trigger_mode, trigger_source, trigger_edge, trigger_level
        global dds0_offset, dds0_freq, dds0_phase, dds0_scale, dds0_raw, dds0_samp_freq, dds0_waveform
        global dds1_offset, dds1_freq, dds1_phase, dds1_scale, dds1_raw, dds1_samp_freq, dds1_waveform
        global waveform_addr_DAC, interleaved_waveform_DAC
        global TOTAL_INTERLEAVED_SAMPLES_DAC
        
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
            if "sampling_frequency" in args:
                Sample_Rate = int(clean_text)
            elif "sampling_length" in args:
                Sample_Size = int(clean_text)
            elif "trigger_source" in args:
                trigger_source = clean_text
            elif "trigger_edge" in args:
                trigger_edge = clean_text
            elif "trigger_mode" in args:
                trigger_mode = clean_text
            elif "trigger_level" in args:
                trigger_level = int(clean_text)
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
                if "altvoltage0" in args:
                    if "frequency" in args:
                        dds0_freq = int(clean_text)
                    elif "phase" in args:
                        dds0_phase = float(clean_text) / 1000
                    elif "scale" in args:
                        dds0_scale = float(clean_text)
                    elif "raw" in args:
                        dds0_raw = int(clean_text)
                    elif "sampling_frequency" in args:
                        dds0_samp_freq = int(clean_text)
                elif "altvoltage1" in args:
                    if "frequency" in args:
                        dds1_freq = int(clean_text)
                    elif "phase" in args:
                        dds1_phase = float(clean_text) / 1000
                    elif "scale" in args:
                        dds1_scale = float(clean_text)
                    elif "raw" in args:
                        dds1_raw = int(clean_text)
                    elif "sampling_frequency" in args:
                        dds1_samp_freq = int(clean_text)
            elif "waveform0" in args:
                dds0_waveform = clean_text
            elif "offset0" in args:
                dds0_offset = int(clean_text)
            elif "waveform1" in args:
                dds1_waveform = clean_text
            elif "offset1" in args:
                dds1_offset = int(clean_text)
            sys.stdout.buffer.write(b"0\n")
            #return
            #sys.stdout.buffer.write(b"0\n")
            define_DAC_DMA()
            dma_data_DAC.active(False)
            dma_ctrl_DAC.active(False)
            MakeAWGA()
            MakeAWGB()
            if debug_mode == 9:
                with open("iio_log.txt", "a") as f:
                    f.write(f"Dac buffer size: {repr(len(interleaved_waveform_DAC))}\n")
            #waveform_addr_DAC = array('I', [uctypes.addressof(interleaved_waveform_DAC)])
            config_DAC_DMA()
            dma_data_DAC.active(True)
            dma_ctrl_DAC.active(True)
            return
        else:
            sys.stdout.buffer.write(b"-22\n")
            return
        
    def handle_awg_start():
        dma_ctrl_DAC.active(True)
        sm_DAC.active(1)
        dma_data_DAC.active(True)
        
    def handle_awg_stop():
        dma_data_DAC.active(False)
        dma_ctrl_DAC.active(False)
        sm_DAC.active(0)
        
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
def awg_sample_size(wave_size):
    global Awg_Size, TOTAL_INTERLEAVED_SAMPLES_DAC
    global waveform_addr_DAC, interleaved_waveform_DAC
    
    TOTAL_INTERLEAVED_SAMPLES_DAC = Awg_Size = int(wave_size) * 2
    # Isolated buffer to store the interleaved DAC dataset
    interleaved_waveform_DAC = array('H', [0] * TOTAL_INTERLEAVED_SAMPLES_DAC)
    waveform_addr_DAC = array('I', [uctypes.addressof(interleaved_waveform_DAC)])
    # config_DAC_DMA()
#              
def awg_sample_rate(samp_freq):
    global Awg_Rate, dma_timer_DAC
    Awg_Rate = int(samp_freq * 2)
    if Awg_Rate > 500000: # Max 500 KSPS interleaved or 250 KSPS per DAC
        Awg_Rate = 500000
    if Awg_Rate < 3670: # Min 3670 SPS per DAC
        Awg_Rate = 3670
    # Unique pacing timer dedicated entirely to the DAC update rate
    dma_timer_DAC = rp2.DMATimer(freq=Awg_Rate)
    # config_DAC_DMA()
#
#             if debug_mode == 9:
#                 with open("iio_log.txt", "a") as f:
#                     f.write(f"Write to iio:device1: {repr(args)}\n")
def MakeAWGA():
    global dds0_offset, dds0_freq, dds0_phase, dds0_scale, dds0_raw, dds0_samp_freq, dds0_waveform 
    global interleaved_waveform_DAC
    
    DAC_waveform, dds0_samp_freq = generate_waveform(dds0_freq, dds0_scale, dds0_offset, dds0_waveform)
#
    awg_sample_size(len(DAC_waveform))
    awg_sample_rate(dds0_samp_freq)
#
    for i in range(len(DAC_waveform)):
        dac_sample = DAC_waveform[i]
        interleaved_waveform_DAC[2*i] = make_mcp4822_cmd_A(dac_sample) # Even indices in Channel A
#    dma_data_DAC.active(True)
#    dma_ctrl_DAC.active(True)
#
def MakeAWGB():
    global dds1_offset, dds1_freq, dds1_phase, dds1_scale, dds1_raw, dds1_samp_freq, dds1_waveform
    global interleaved_waveform_DAC
    
    DAC_waveform, dds1_samp_freq = generate_waveform(dds1_freq, dds1_scale, dds1_offset, dds1_waveform)
#
    #awg_sample_size(len(DAC_waveform))
    #awg_sample_rate(dds1_samp_freq)
#
    for i in range(len(DAC_waveform)):
        dac_sample = DAC_waveform[i]
        interleaved_waveform_DAC[(2*i)+1] = make_mcp4822_cmd_B(dac_sample) # Odd indices in Channel B

#    dma_data_DAC.active(True)
#    dma_ctrl_DAC.active(True)
# sm_DAC.active(1)
def generate_waveform(
    freq_hz,
    amplitude_scale=1.0,
    dc_offset=2047.5,
    waveform="sine",
    max_sample_rate=250000,
    min_samples=1000,
    max_samples=2048,
):
    """Generates a 16-bit LSB-justified DAC lookup table for RP2040 with DC offset and clipping.
    Args:
        freq_hz (float): Target signal frequency (10 Hz to 50,000 Hz).
        amplitude_scale (float): Scale factor from -1.0 to +1.0 (negative
          inverts).
        dc_offset (float): Center DAC code (0 to 4095, default 2047.5 for
          mid-scale).
        waveform (str): 'sine', 'square', 'triangle', or 'sawtooth'.
        max_sample_rate (int): Maximum DAC update rate in Hz (default 250,000).
        min_samples (int): Minimum buffer length (default 1000).
        max_samples (int): Maximum buffer length (default 2048).
    Returns:
        tuple: (array('H') of 12-bit values in 16-bit ints, exact sample rate in
        Hz)
    """
    # 1. Clamp inputs to safe operating bounds
    freq_hz = max(10.0, min(50000.0, float(freq_hz)))
    amplitude_scale = max(-1.0, min(1.0, float(amplitude_scale)))
    dc_offset = max(0.0, min(4095.0, float(dc_offset)))
    # 2. Calculate optimal cycles and sample count
    max_spc = max_sample_rate / freq_hz
    cycles = max(1, math.ceil(min_samples / max_spc))
    num_samples = int(round(cycles * max_spc))
    if num_samples > max_samples:
        num_samples = max_samples
    elif num_samples < min_samples:
        num_samples = min_samples
    # 3. Compute the exact DAC sample rate required to play these cycles at freq_hz
    actual_sample_rate = (num_samples * freq_hz) / cycles
    # 4. Pre-allocate 16-bit unsigned integer array (LSB justified 0..4095)
    dac_buffer = array('H', (0 for _ in range(num_samples)))
    # 12-bit DAC peak swing (2047.5 = full-scale half-swing)
    peak_amplitude = 2047.5 * amplitude_scale
    two_pi = 2.0 * math.pi
    # 5. Populate the waveform buffer with hard rail clipping
    for i in range(num_samples):
        phase = ((i * cycles) / num_samples) % 1.0
        if waveform == "sine":
            val = math.sin(two_pi * phase)
        elif waveform == "square":
            val = 1.0 if phase < 0.5 else -1.0
        elif waveform == "triangle":
            val = 4.0 * abs(phase - 0.5) - 1.0
        elif waveform == "sawtooth":
            val = 2.0 * phase - 1.0
        else:
            raise ValueError(
                "Unsupported waveform. Choose 'sine', 'square', 'triangle', or"
                " 'sawtooth'."
            )
        # Apply signed scaling and DC offset
        dac_code = int(round(dc_offset + (val * peak_amplitude)))
        # Hard clip to 12-bit rails [0, 4095] to prevent underflow/overflow wrap-around
        if dac_code < 0:
            dac_code = 0
        elif dac_code > 4095:
            dac_code = 4095
        # Store LSB justified in 16-bit unsigned integer
        dac_buffer[i] = dac_code
    return dac_buffer, actual_sample_rate
#
def set_dac_voltage(channel, voltage_value):
    global DAC_cs, DAC_spi
    """
    Writes a 12-bit value (0-4095) to the MCP4822 DAC.
    channel: 0 for Channel A, 1 for Channel B
    voltage_value: integer from 0 to 4095
    """
    # Clip value to 12-bit max (4095)
    voltage_value = max(0, min(voltage_value, 4095))
    # Example using 1x Gain (0x1000) and Active state (0x1000) -> 0x3000 base
    config_bits = (channel << 15) | 0x3000
    # Combine the configuration bits with the 12-bit data
    spi_data = config_bits | voltage_value
    # Pack the 16-bit integer into 2 bytes (Big-Endian format for MSBFIRST)
    packet = struct.pack(">H", spi_data)
    # Transmit via SPI
    DAC_cs.value(0)       # Select device
    DAC_spi.write(packet) # Write 2 bytes
    DAC_cs.value(1)       # Deselect device

def make_mcp4822_cmd_A(val_12bit):
    return 0x1000 | (int(val_12bit) & 0x0FFF)

def make_mcp4822_cmd_B(val_12bit):
    return 0x9000 | (int(val_12bit) & 0x0FFF)
# Generate DAC DDS waveforms
# Scopy's DAC plugin maps these automatically to its DDS UI controls.
# Expect numeric strings
# "1000" for 1 kHz
# "90000" for 90° phase in millidegrees
# "0.5" for scale
# "1"/"0" for raw enable

@micropython.native
def get_min_max(arr):
    if not arr:
        return None, None
        
    low = arr[0]
    high = arr[0]
    
    for val in arr:
        if val < low:
            low = val
        elif val > high:
            high = val
            
    return low, high
#
## Find the sample where trigger event happened 
# trigger_level = 2048
# trigger_mode= "auto_midpoint"
# trigger_mode_available ="manual auto_midpoint"
@micropython.native
def trigger_and_align(buf, num_channels=1, trigger_ch=1, rising=True):
    n = len(buf)
    if n < num_channels * 2 or trigger_ch < 1 or trigger_ch > num_channels:
        return buf, -1
    # Convert 1-based channel number (1..4) to 0-based array offset (0..3)
    ch_offset = trigger_ch - 1
    # 1. Single-pass Min & Max on the selected channel only
    if trigger_mode == "auto_midpoint":
        low = buf[ch_offset]
        high = low
        for i in range(ch_offset + num_channels, n, num_channels):
            val = buf[i]
            if val < low:
                low = val
            elif val > high:
                high = val
        span = high - low
        # Ignore flat signals where peak-to-peak is smaller than minimum hysteresis
        if span < 20:
            return buf, -1
        # 2. Calculate midpoint trigger and dynamic hysteresis
        hyst = span // 100
        if hyst < 10:
            hyst = 10
        trigger = (low + high) // 2
    else:
        trigger = trigger_level
        hyst = 10
    armed = False
    roll_idx = 0
    # 3. Armed Edge Search (split loops avoid extra branching per sample)
    if rising:
        arm_level = trigger - hyst
        fire_level = trigger + hyst
        for i in range(ch_offset, n, num_channels):
            val = buf[i]
            if not armed:
                if val <= arm_level:
                    armed = True
            else:
                if val >= fire_level:
                    roll_idx = i - ch_offset
                    break
    else:
        # Falling edge: arm above trigger + hyst, fire below trigger - hyst
        arm_level = trigger + hyst
        fire_level = trigger - hyst
        for i in range(ch_offset, n, num_channels):
            val = buf[i]
            if not armed:
                if val >= arm_level:
                    armed = True
            else:
                if val <= fire_level:
                    roll_idx = i - ch_offset
                    break
    # 4. Roll entire buffer left by full frames
    if roll_idx > 0:
        return buf[roll_idx:] + buf[:roll_idx], roll_idx
    return buf, 0
#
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
# trigger_level = 2048
def Capture_ADC_One(chanum):
    global Sample_Size, Sample_Rate, ADC_offset, trigger_source, trigger_edge
    # num_channels=1, trigger_ch=1, rising=True
    dma1, buf1 = setup_dma_adc(channels=[chanum], sample_count=Sample_Size, sampling_rate_hz=Sample_Rate)
    execute_capture(dma1)
    if trigger_source != "none": # always trigger on selected channel
        if trigger_edge == "rising":
            buf1, err = trigger_and_align(buf1, 1, 1, True)
        else:
            buf1, err = trigger_and_align(buf1, 1, 1, False)
        sbuf1 = array('h', (x - ADC_offset for x in buf1))
    else:
        sbuf1 = array('h', (x - ADC_offset for x in buf1))
    # micropython.kbd_intr(-1) # temporarily disable ctrl-C
    payload = memoryview(sbuf1)
    # payload = struct.pack(f'<{data_len}h', *buf1)
    sys.stdout.buffer.write(payload)
    dma1.close()
    # Re-enable keyboard interrupts if you need to drop back to REPL later
    # micropython.kbd_intr(3)
#
def Capture_ADC_Two(Chan1, Chan2, TChan):
    global Sample_Size, Sample_Rate, debug_mode, ADC_offset, trigger_edge, trigger_source
    # 
    dma2, buf1 = setup_dma_adc(channels=[Chan1, Chan2], sample_count=Sample_Size, sampling_rate_hz=Sample_Rate)
    execute_capture(dma2)
    ## trigger_source_available = "none voltage0 voltage1 voltage2 voltage3"
    if trigger_source != "none": # always trigger on selected channel
        if trigger_edge == "rising":
            buf1, err = trigger_and_align(buf1, 2, TChan, True)
        else:
            buf1, err = trigger_and_align(buf1, 2, TChan, False)
        sbuf1 = array('h', (x - ADC_offset for x in buf1))
    else:
        sbuf1 = array('h', (x - ADC_offset for x in buf1))
    # micropython.kbd_intr(-1) # temporarily disable ctrl-C
    payload = memoryview(sbuf1)
    # payload = struct.pack(f'<{data_len}h', *buf2)
    sys.stdout.buffer.write(payload)
    dma2.close()
    # Re-enable keyboard interrupts if you need to drop back to REPL later
    # micropython.kbd_intr(3)
#
def Capture_ADC_Three(Chan1, Chan2, Chan3, TChan):
    global Sample_Size, Sample_Rate, ADC_offset, trigger_source, trigger_edge
    # 
    dma3, buf1 = setup_dma_adc(channels=[Chan1, Chan2, Chan3], sample_count=Sample_Size, sampling_rate_hz=Sample_Rate)
    execute_capture(dma3)
    #
    if trigger_source != "none": # always trigger on selected channel
        if trigger_edge == "rising":
            buf1, err = trigger_and_align(buf1, 3, TChan, True)
        else:
            buf1, err = trigger_and_align(buf1, 3, TChan, False)
        sbuf1 = array('h', (x - ADC_offset for x in buf1))
    else:
        sbuf1 = array('h', (x - ADC_offset for x in buf1))
    #micropython.kbd_intr(-1) # temporarily disable ctrl-C
    payload = memoryview(sbuf1)
    # payload = struct.pack(f'<{data_len}H', *buf3)
    sys.stdout.buffer.write(payload)
    dma3.close()
    # Re-enable keyboard interrupts if you need to drop back to REPL later
    #micropython.kbd_intr(3)
#
def Capture_ADC_Four(TChan):
    global Sample_Size, Sample_Rate, ADC_offset, trigger_source, trigger_edge
    # print("\n--- Execution C: Channel 0, 1 & 2 Interleaved Sampling (166.6ksps/ch) ---")
    dma4, buf1 = setup_dma_adc(channels=[0, 1, 2, 3], sample_count=Sample_Size, sampling_rate_hz=Sample_Rate)
    execute_capture(dma4)
    #
    if trigger_source != "none": # always trigger on selected channel
        if trigger_edge == "rising":
            buf1, err = trigger_and_align(buf1, 4, TChan, True)
        else:
            buf1, err = trigger_and_align(buf1, 4, TChan, False)
        sbuf1 = array('h', (x - ADC_offset for x in buf1))
    else:
        sbuf1 = array('h', (x - ADC_offset for x in buf1))
    #micropython.kbd_intr(-1) # temporarily disable ctrl-C
    payload = memoryview(sbuf1)
    # payload = struct.pack(f'<{data_len}H', *buf4)
    sys.stdout.buffer.write(payload)
    dma4.close()
    # Re-enable keyboard interrupts if you need to drop back to REPL later
    #micropython.kbd_intr(3)
############
# Main loop
# Set up polling object
############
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
        try:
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
        except Exception as e:
            # Open 'error.log' in append mode ('a') so previous logs aren't overwritten
            with open("error.log", "a") as f:
                f.write(f"--- Crash at uptime {time.ticks_ms()} ms ---\n")
                sys.print_exception(e, f)
                f.write("\n")
            sys.exit()