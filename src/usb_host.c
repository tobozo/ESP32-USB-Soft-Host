#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <sys/cdefs.h>
#include <stdio.h>
#include <time.h>
#include <sys/time.h>
#include <string.h>

#include "sdkconfig.h"
#include "soc/soc.h"
#include "soc/soc_caps.h"
#include "soc/rtc.h"

#include "usb_host.h"

#if __has_include("soc/gpio_periph.h")
  #include "soc/gpio_periph.h" // for GPIO_PIN_MUX_REG
#endif

#if __has_include("driver/gpio.h")
  #include "driver/gpio.h"
#endif

#if __has_include("driver/gpio_filter.h") && SOC_GPIO_SUPPORT_PIN_GLITCH_FILTER
  #include "driver/gpio_filter.h"
  #define HAS_GPIO_FILTER
#endif

#if defined USE_DEDIC_GPIO
  #if defined CONFIG_SOC_DEDICATED_GPIO_SUPPORTED && __has_include("driver/dedic_gpio.h") && __has_include("hal/dedic_gpio_cpu_ll.h")
    #include "driver/dedic_gpio.h"
    #include "hal/dedic_gpio_cpu_ll.h"
  #else
    #warning "USE_DEDIC_GPIO is set but not supported on this device, it will be disabled"
    #undef USE_DEDIC_GPIO
  #endif
#endif

#if __has_include("hal/cpu_hal.h")
  #include "hal/cpu_hal.h"
#endif

#if __has_include("hal/gpio_hal.h")
  #include "hal/gpio_hal.h"
#endif

#if __has_include("esp32-hal.h")
  #include "esp32-hal.h"
#endif

#if __has_include("esp32-hal-log.h")
  #include "esp32-hal-log.h"
#endif

#include "math.h"
#include "esp_heap_caps.h"

// Per-SOC pin informations to discriminate unusable (input-only) pins
#include "./ush_pins.h"

/*******************************
*    warning!!!: any copy of this code or his part must include this:
*  "The original was written by Dima Samsonov @ Israel sdima1357@gmail.com on 3/2021" *
*  Copyright (C) 2021  Dmitry Samsonov *
********************************/

/*\
   Changes by tobozo (sept 2021)
     - Backported commits from https://github.com/sdima1357/esp32_usb_soft_host/commit/7c51138ec1ea37d4dd5363d3f25a8e7ab8716871
     - ESP32-C3 can't work with Arduino IDE ( CONFIG_ESP_SYSTEM_MEMPROT_FEATURE=y ), C++ wrapper still valid through platformio/esp-idf though
   Changes by tobozo (may 2021):
     - Backported calibration at init (last changes from from Samsonov's repo)
   Changes by tobozo (march 2021):
     - Arduino IDE compliance (mostly code regression to esp-idf 3.x)
     - Added callbacks (data and device detection)
   Changes by tobozo (aug 2022):
     - Quick & dirty cpuDelay() to enable ESP32-S2/S3/P4 support when CONFIG_ESP_SYSTEM_MEMPROT_FEATURE is enabled (default on Arduino IDE)
     - Some reformatting and refactoring
   Changes by tobozo (nov 2026)
     - *BREAKING CHANGE* Starting at v0.2.0 this library requires esp-idf v5.5 or newer
     - Dropped software/group timers for gptimers
     - Renamed many internal variables and functions
     - Switched more SOCs to templated nop's for cpuDelay (only ESP32 and ESP32C3+memprot_disabled are using MALLOC_CAP_EXEC)
     - Added per-soc lookup matrixes for pin number discrimination at runtime
     - Added logic to handle pins higher than 31
     - Enabled dedic_gpio* support where available
     - Fixed occasional enumeration storms by moving descriptor callbacks outside the state machine
     - Added more IRAM_ATTR and DRAM_ATTR markers
     - Now using ISR logic to queue USB messages
     - Better distinction between plug/unplug, device detection and communication
     - Enable gpio glitch filter when available

\*/


#define USB_SYNC_BYTE     0b00000001
#define USB_PID_ACK       0b01001011
#define USB_PID_NAK       0b01011010
#define USB_PID_SOF       0b10100101
#define USB_PID_SETUP     0b10110100
#define USB_PID_DATA0     0b11000011
#define USB_PID_DATA1     0b11010010
#define USB_PID_DATA2     0b11100001
#define USB_PID_OUT       0b10000111
#define USB_PID_IN        0b10010110

#define T_ERR             0b00111100
#define USB_PID_PRE       0b00111100
#define USB_PID_NYET      0b01101001
#define USB_PID_STALL     0b01111000

// local non std
#define USB_RX_VALID_DATA 0b01111011
#define USB_RX_CRC_ERR    0b01111111

#define USB_LINE_K   0
#define USB_LINE_J   1
#define USB_LINE_SE0 2

//most counters- uint_8t :  so  prevents overflow...

#define DEF_BUFF_SIZE 0x100

// somethins short like ACK
#define USB_HANDSHAKE_MAX_SAMPLES 36
#define USB_HANDSHAKE_MIN_SAMPLES 18 // USB_HANDSHAKE_MAX_SAMPLES/2
#define USB_NOISE_MAX_SAMPLES      9 // USB_HANDSHAKE_MAX_SAMPLES/4

bool hid_device_connected = false;

int rx_clk_delay_factor      = 25;   // received time factor delta clocks* rx_clk_delay_factor/rx_clk_delay_range
int rx_timeout               = 64;   // receive time out no activity on bus
const int rx_clk_delay_range = 1024;


#if defined DEBUG_ALL
  #pragma GCC diagnostic ignored "-Wformat"
#endif

// some syntax sweetener
#define USH_STATIC static inline __attribute__((always_inline))

/**********************************************************************/

#if CONFIG_IDF_TARGET_ESP32 || CONFIG_IDF_TARGET_ESP32S2 || CONFIG_IDF_TARGET_ESP32S3
  // Bank 0 (Pins 0–31): Only the classic Xtensa chips omit `.val` on Bank 0
  #define GPIO_BANK0_READ        GPIO.in
  #define GPIO_BANK0_SET_LOW     GPIO.out_w1tc
  #define GPIO_BANK0_SET_HIGH    GPIO.out_w1ts
  #define GPIO_BANK0_DIR_INPUT   GPIO.enable_w1tc
  #define GPIO_BANK0_DIR_OUTPUT  GPIO.enable_w1ts
#else
  // All RISC-V & newer targets (C2, C3, C5, C6, H2, P4, etc.)
  #define GPIO_BANK0_READ        GPIO.in.val
  #define GPIO_BANK0_SET_LOW     GPIO.out_w1tc.val
  #define GPIO_BANK0_SET_HIGH    GPIO.out_w1ts.val
  #define GPIO_BANK0_DIR_INPUT   GPIO.enable_w1tc.val
  #define GPIO_BANK0_DIR_OUTPUT  GPIO.enable_w1ts.val
#endif

#if SOC_GPIO_PIN_COUNT > 32
  // Bank 1 (Pins 32+): Automatically enabled for any chip with >32 pins (ESP32, S2, S3, P4, etc.)
  #define GPIO_BANK1_READ        GPIO.in1.val
  #define GPIO_BANK1_SET_LOW     GPIO.out1_w1tc.val
  #define GPIO_BANK1_SET_HIGH    GPIO.out1_w1ts.val
  #define GPIO_BANK1_DIR_INPUT   GPIO.enable1_w1tc.val
  #define GPIO_BANK1_DIR_OUTPUT  GPIO.enable1_w1ts.val
#endif


typedef struct
{
  uint8_t token_pid;
  uint8_t dev_addr;
  uint8_t endpoint;

  uint8_t  data_pid;
  uint8_t  bmReqType;
  uint8_t  bmReq;
  uint16_t wVal;
  uint16_t wIdx;
  uint16_t wLen;
} usb_setup_req_t;


// High-Level Protocol State Machine
enum usb_proto_state_t
{
  USH_PROTO_DISCONNECTED,
  USH_PROTO_ATTACHED,
  USH_PROTO_RESETBUS,
  USH_PROTO_POST_RST_DELAY,
  USH_PROTO_REQ_DEV_DESC,
  USH_PROTO_REQ_SET_ADDR,
  USH_PROTO_WAIT_ADDR_SETTLE,
  USH_PROTO_REQ_CFG_HDR,
  USH_PROTO_REQ_CFG_FULL,
  USH_PROTO_STORE_CFG_DESC,
  USH_PROTO_SET_CONFIG,
  USH_PROTO_SET_IDLE,
  USH_PROTO_SET_REPORT,
  USH_PROTO_POLL_EP1,
  USH_PROTO_READEP1_POLLEP2,
  USH_PROTO_READ_EP2,
  USH_PROTO_CHECK_ALIVE,
};


// Low-Level Bus/Packet State Machine
enum usb_phy_cmd_t
{
  USB_PHY_SENSE_LINES,
  USB_PHY_RESET_START,
  USB_PHY_WAIT_SILENT,
  USB_PHY_DRIVE_J_STATE,
  USB_PHY_KEEPALIVE,
  USB_PHY_IN_POLL_DATA,
  USB_PHY_IN_POLL_ACK,
  USB_PHY_CTRL_OUT_SETUP,
  USB_PHY_CTRL_OUT_DATA_STATUS,
  USB_PHY_CTRL_IN_SETUP,
  USB_PHY_CTRL_IN_DATA,
  USB_PHY_CTRL_IN_DATA_ACK,
  USB_PHY_CTRL_IN_STATUS,
  USB_PHY_WAIT_KEEPALIVE
};



typedef struct
{
  volatile int is_enabled;
  int port_index;
  int bundle_index;
  int endpoint_count;

  volatile bool is_connected;
  volatile bool was_connected;

  bool ignore_duplicate_reports;

  volatile uint8_t pending_hid_leds;
  uint8_t active_hid_leds;
  volatile int16_t leds_iface_num;

  gpio_num_t dp_pin;
  gpio_num_t dm_pin;

  #if defined HAS_GPIO_FILTER
    gpio_glitch_filter_handle_t dp_glitch_filter;
    gpio_glitch_filter_handle_t dm_glitch_filter;
  #endif

  volatile uint32_t gpio_bank_offset;

  volatile int base_pin;
  volatile uint32_t in_mask;   // RD_MASK
  volatile uint32_t in_offset; // RD_SHIFT
  #if defined USE_DEDIC_GPIO
    volatile uint32_t bundle_out_mask;
  #else
    volatile uint32_t out_w1ts[4];
    volatile uint32_t out_w1tc[4];
  #endif
  volatile uint32_t dm_mask;
  volatile uint32_t dp_mask;

  volatile uint16_t ls_j_mask;
  volatile uint16_t fs_j_mask;

  volatile enum usb_phy_cmd_t phy_cmd;
  volatile enum usb_proto_state_t proto_state;
  volatile uint16_t line_state;

  tusb_desc_device_t device_desc;
  tusb_desc_configuration_t config_desc;

  usb_setup_req_t setup_req;

  volatile int nack_count;
  volatile int ack_count;

  uint8_t raw_desc_buf[DEF_BUFF_SIZE]; // 256 bytes
  volatile uint8_t raw_desc_len;

  volatile int phy_step_done;
  volatile int data_pid_toggle;

  int wait_ticks;

  volatile uint32_t desc_parse_flags;
  volatile int retries_left;

  uint8_t rx_payload_buf[DEF_BUFF_SIZE];
  volatile uint8_t rx_payload_len;

  volatile int rx_bytes_remaining;
  volatile int tx_payload_len;
  uint8_t tx_payload_buf[DEF_BUFF_SIZE];

} sUsbCont_t;


typedef enum { WRITE_LOW=0, WRITE_HIGH=1 } usb_ops_t;
const usb_ops_t usb_ops[4][2] =
{ // USB line states (J, K, SE0, SE1)
  { WRITE_LOW,  WRITE_HIGH },
  { WRITE_HIGH, WRITE_LOW },
  { WRITE_LOW,  WRITE_LOW },
  { WRITE_LOW,  WRITE_LOW }
};


usb_pins_config_t pins_config;

sUsbCont_t * active_port;
sUsbCont_t usb_ports[NUM_USB];

// temporary used inside lowlevel
volatile uint8_t raw_edge_count; // NRZI buffer
DRAM_ATTR uint16_t raw_edge_buf[DEF_BUFF_SIZE];

volatile uint8_t tx_unencoded_bit_count;
uint8_t* tx_unencoded_bits = (uint8_t*)&raw_edge_buf[0];

volatile uint8_t tx_line_state_count;
DRAM_ATTR uint8_t tx_line_states[DEF_BUFF_SIZE];

volatile uint8_t rx_ring_head;
volatile uint8_t rx_ring_tail;
DRAM_ATTR uint8_t rx_ring_buf[DEF_BUFF_SIZE];
// end temporary used inside lowlevel

uint8_t ack_buf[0x20];
int ack_buf_cnt = 0;

#ifdef DEBUG_ALL
uint16_t nrzi_debug_buff[DEF_BUFF_SIZE];
uint16_t last_nrzi_debug_buff[DEF_BUFF_SIZE];
#endif


// message queue sender
bool IRAM_ATTR nullQueueSendMsg(const ush_q_msg_t*) { return false; }
bool (*xQueueSendMsg)(const ush_q_msg_t* msg) = nullQueueSendMsg;

void ush_set_queue_sender( ush_xqueue_sender_t onUSHMsgCb ) { xQueueSendMsg = onUSHMsgCb ; }

#define HID_RINGBUF_SIZE 16 // per port
static hid_msg_t hid_report_pool[4][HID_RINGBUF_SIZE] = {{{0}}};
static ush_q_msg_t msg_queue_pool[4][HID_RINGBUF_SIZE] = {{{0}}};
static uint8_t report_idx[4] = {0,0,0,0}; // last index for each usb port

static ush_q_msg_t ush_discover_events[4] = {
  { .usb_num=0, .type=USH_DISCOVER },
  { .usb_num=1, .type=USH_DISCOVER },
  { .usb_num=2, .type=USH_DISCOVER },
  { .usb_num=3, .type=USH_DISCOVER },
};

static ush_q_msg_t ush_plug_events[4] = {
  { .usb_num=0, .type=USH_PLUG },
  { .usb_num=1, .type=USH_PLUG },
  { .usb_num=2, .type=USH_PLUG },
  { .usb_num=2, .type=USH_PLUG },
};
static ush_q_msg_t ush_unplug_events[4] = {
  { .usb_num=0, .type=USH_UNPLUG },
  { .usb_num=1, .type=USH_UNPLUG },
  { .usb_num=2, .type=USH_UNPLUG },
  { .usb_num=2, .type=USH_UNPLUG },
};

//bool IRAM_ATTR xQueueSendEvent(const ush_q_msg_t *msg) { return xQueueSendMsg(msg); }
bool IRAM_ATTR xQueueSendDiscoverEvent(uint8_t usb_num)
{
  return xQueueSendMsg( &ush_discover_events[usb_num] );
}

bool IRAM_ATTR xQueueSendPlugEvent(uint8_t usb_num, bool is_plugged)
{
  return xQueueSendMsg( is_plugged ? &ush_plug_events[usb_num] : &ush_unplug_events[usb_num] );
}

bool IRAM_ATTR xQueueSendHIDReport( sUsbCont_t* port, int iface_num, const uint8_t*buf, size_t buf_len )
{
  if(!port)
    return false;

  if( buf_len > 8 ) // TODO: check when a HID message exceeds 8 bytes
    buf_len = 8;

  if( port->ignore_duplicate_reports ) {
    uint8_t last_report_idx = ((int)report_idx[port->port_index] + (int)HID_RINGBUF_SIZE - 1)%HID_RINGBUF_SIZE;
    ush_q_msg_t* lastMsgQ = &msg_queue_pool[port->port_index][last_report_idx];
    hid_msg_t* lastHIDReport = &hid_report_pool[port->port_index][last_report_idx];
    if( lastMsgQ->report && lastHIDReport->len == buf_len && buf_len > 0 && memcmp(lastHIDReport->data, buf, buf_len) == 0) {
      // prevent dupes when message is non empty
      return false;
    }
    // NOTE: still passes through when buf_len==0 repeatedly
  }

  uint8_t idx = report_idx[port->port_index];
  ush_q_msg_t* msgQ = &msg_queue_pool[port->port_index][idx];
  hid_msg_t* HIDReport = &hid_report_pool[port->port_index][idx];

  if( buf_len > 0) {
    memcpy( HIDReport->data, buf, buf_len  );
  }
  HIDReport->len = buf_len;

  // increment ring buffer index
  report_idx[port->port_index] = ((int)report_idx[port->port_index]+1)%HID_RINGBUF_SIZE;

  msgQ->report    = HIDReport;
  msgQ->usb_num   = port->port_index;
  msgQ->type      = USH_HID_MSG;
  msgQ->iface_num = iface_num;
  msgQ->edp_num   = port->endpoint_count;// TODO: fix this

  return xQueueSendMsg(msgQ);
}


// led blinker
void IRAM_ATTR (*onLedBlinkCb)(uint8_t usb_num, int on_off) = NULL;
void ush_set_on_led_blink_cb( ush_onblinkcb cb ) { onLedBlinkCb = cb; }

// nop ticker
void (*cpuDelay)() = NULL;
static uint8_t nopticks = 0;

// select ticking method
#if defined USH_USE_ASM_NOPS
  // Executable memory segment with a suite of nop's created at runtime
  // Beats all other methods but requires memory protection disabled

  #if defined __XTENSA__ // defined CONFIG_IDF_TARGET_ESP32
    // XTENSA opcodes of void test_delay() {__asm__ (" nop"); __asm__ (" nop"); __asm__ (" nop"); ...}
    //36 41 00 3d f0 1d f0 00 // one  nop
    //36 41 00 3d f0 3d f0 3d f0 3d f0 3d f0 1d f0 00  // five  nops
    //36 41 00 3d f0 3d f0 3d f0 3d f0 3d f0 3d f0 1d  f0 00 00 00 //
    const uint16_t delay_asm_opcode_size = 0x280;
    const uint8_t set_delay_asm_header[] = { 0x36, 0x41, 0 };
    const uint8_t set_delay_asm_header_size = 3;
    const uint8_t set_delay_nop[] = { 0x3d, 0xf0 };
    const uint8_t set_delay_nop_size = 2;
    const uint8_t set_delay_asm_footer[] = { 0x1d, 0xf0, 0, 0 };
    const uint8_t set_delay_asm_footer_size = 4;
    #define USE_DELAY_ASM
  #elif defined __riscv // defined CONFIG_IDF_TARGET_ESP32C3
    // RISCV opcodes of void test_delay() {__asm__ (" nop"); __asm__ (" nop"); __asm__ (" nop"); ...}
    //36 41 00 3d f0 1d f0 00 // one  nop
    //36 41 00 3d f0 3d f0 3d f0 3d f0 3d f0 1d f0 00  // five  nops
    //36 41 00 3d f0 3d f0 3d f0 3d f0 3d f0 3d f0 1d  f0 00 00 00 //
    const uint16_t delay_asm_opcode_size = 0x210;
    const uint8_t set_delay_asm_header[1] = { 0 };
    const uint8_t set_delay_asm_header_size = 0;
    const uint8_t set_delay_nop[] = { 0x1, 0x0 };
    const uint8_t set_delay_nop_size = 2;
    const uint8_t set_delay_asm_footer[] = { 0x82, 0x80 };
    const uint8_t set_delay_asm_footer_size = 2;
    #define USE_DELAY_ASM
  #else
    #error "Unknown architecture, only RISCV and Xtensa are supported"
  #endif

  void IRAM_ATTR (*delayASM)() = NULL;

  // load xtensa or riscv nopcodes into executable memory segment
  void setDelayOpcodes(uint8_t ticks)
  {
    uint8_t* refPtr;
    if( ! delayASM ) // first allocation
      refPtr = malloc(delay_asm_opcode_size);
    else
      refPtr = heap_caps_realloc(delayASM, delay_asm_opcode_size, MALLOC_CAP_8BIT);

    uint8_t* opcodes = (uint8_t*)refPtr;
    //put head of delay procedure
    for( uint8_t i = 0; i < set_delay_asm_header_size; i++ )
      *opcodes++ = set_delay_asm_header[i];
    for( int k = 0; k < ticks; k++ ) //put NOPs
      for( uint8_t i = 0; i < set_delay_nop_size; i++ )
        *opcodes++ = set_delay_nop[i];
    //put tail of delay procedure
    for( uint8_t i = 0; i < set_delay_asm_footer_size; i++ )
      *opcodes++ = set_delay_asm_footer[i];
    // realloc it as executable memory segment
    delayASM = heap_caps_realloc( refPtr, delay_asm_opcode_size, MALLOC_CAP_EXEC );

    if( ! delayASM ) {
      log_e("Unable to realloc %d bytes with MALLOC_CAP_EXEC. Is memory protection really disabled? Opcodes address = %p", delay_asm_opcode_size, delayASM);
    }
  }

  void setCPUDelay(uint8_t ticks)
  {
    setDelayOpcodes( ticks );
    cpuDelay = delayASM;
    nopticks = ticks;
  }

#elif defined USH_USE_NOP_PAD

  // Use c++ templated asm("nop") or asm(".rept %0\n\t nop \n\t .endr" :: "i"(N) : "memory"); for cpudelay (see nops.hpp)
  // Gets the job done but eats so much IRAM that compilation fails with ESP32S2
  typedef void (*CpuDelay_t)();
  extern CpuDelay_t nops[256];

  void setCPUDelay(uint8_t ticks)
  {
    cpuDelay = nops[ticks];
    nopticks = ticks;
  }

#elif defined USH_USE_CPU_CYCLES // poor man's fallback cpuDelay, about 1.5% less precision but works everywhere

  // Precomputed cycle counts for 1.5 Mbps USB Low-Speed (1 bit = 666.67 ns)
  static uint32_t cycles_per_bit = 0;
  static uint32_t cycles_half_bit = 0;

  // Call once during soft-host initialization
  void usb_soft_host_init_timing(void) {
    // Returns 400 on ESP32-P4 (400 MHz), 240 on ESP32/S3 (240 MHz)
    uint32_t ticks_per_us = esp_rom_get_cpu_ticks_per_us();
    // 1.5 Mbps = 1 bit every 2/3 us (666.67 ns)
    // Using integer math: (ticks_per_us * 2) / 3
    cycles_per_bit  = (ticks_per_us * 2) / 3; // ~266 cycles on P4, 160 on S3
    cycles_half_bit = ticks_per_us / 3;       // ~133 cycles on P4, 80 on S3
  }

  // Busy-wait until target cycle count is reached (overflow-safe)
  USH_STATIC void IRAM_ATTR delayCycles()
  {
    const uint32_t start_cycle = esp_cpu_get_cycle_count();
    // Unsigned subtraction handles 32-bit mcycle/CCOUNT wrap-around cleanly
    while ((uint32_t)(esp_cpu_get_cycle_count() - start_cycle) <= nopticks) {
      // Empty spin loop; no volatile NOPs needed since esp_cpu_get_cycle_count()
      // emits a volatile assembly read (rdcycle on RISC-V, rsr.ccount on Xtensa)
    }
  }

  void setCPUDelay(uint8_t ticks)
  {
    cpuDelay = &delayCycles;
    nopticks = ticks;
  }

#endif



uint8_t IRAM_ATTR ush_reverse_uint8(uint8_t j)
{
  uint8_t res = 0;
  for( int i = 0; i < 8; i++ ) {
    res <<= 1;
    res |= (j >> i) & 1;
  }
  return res;
}


uint16_t IRAM_ATTR ush_reverse_uint16(uint16_t j)
{
  uint16_t res = 0;
  for( int i = 0; i < 16; i++ ) {
    res <<= 1;
    res |= (j >> i) & 1;
  }
  return res;
}


uint8_t IRAM_ATTR usb_calc_crc5()
{
  const uint8_t crcb = 0b00101;
  uint8_t rem = 0b11111;

  for (int k = 16; k < tx_unencoded_bit_count; k++) {
    // Creates 0xFF if XOR result is 1, or 0x00 if XOR result is 0 (zero branches)
    uint8_t mask = -(((rem >> 4) ^ tx_unencoded_bits[k]) & 1);
    rem = ((rem << 1) ^ (crcb & mask)) & 0b11111;
  }
  return (~rem) & 0b11111;
}

uint32_t IRAM_ATTR usb_calc_crc16()
{
  const uint32_t crcb = 0x8005; // 0b1000000000000101
  uint32_t rem = 0xFFFF;        // 0b1111111111111111

  for (int k = 16; k < tx_unencoded_bit_count; k++) {
    // Creates 0xFFFFFFFF if XOR result is 1, or 0x00000000 if 0 (zero branches)
    uint32_t mask = -(((rem >> 15) ^ tx_unencoded_bits[k]) & 1);
    rem = ((rem << 1) ^ (crcb & mask)) & 0xFFFF;
  }
  return (~rem) & 0xFFFF;
}


uint8_t IRAM_ATTR cpu_get_cycle_count_8d8(void)
{
  uint32_t ccount = esp_cpu_get_cycle_count();
  return ccount>>3;
}


/**********************************************************************/

#if defined USE_DEDIC_GPIO

/*\


  *GPIO: direct writes to GPIO registers
  *dedic: low level writes to dedicated gpio bundle

             ------------------------------
            |   idf v5.x   |    idf v6.x   |
            |--------------+---------------|
            | GPIO | dedic |  GPIO | dedic |
   ---------+------+-------+-------+-------|
  | ESP32   |  ✔   |  n/a  |   ✔   |  n/a  |
  | ESP32C3 |  ✓   |   ✔   |   ✓   |   ✔   |
  | ESP32S3 |  ✓   |   ✔   |   ✓   |   ✔   |
  | ESP32S2 |  ?   |   ?   |   ?   |   ?   |
  | ESP32P4 |  ✗   |   ✔   |   ✗   |   ✔   |
   ----------------------------------------

\*/

  dedic_gpio_bundle_handle_t usb_bundle = NULL;
  uint32_t usb_bundle_out_offset = 0;
  uint32_t usb_bundle_in_offset = 0;
  uint32_t usb_bundle_out_mask = 0;
  uint32_t usb_bundle_in_mask = 0;

  USH_STATIC void initGPIOBundle()
  {
    int bundle_pins[8];
    // estimate pins count based on enabled ports
    size_t pins_count = 0;
    for( int i = 0; i < NUM_USB; i++ ) {
      if( usb_ports[i].is_enabled ) {
        if( usb_ports[i].dm_pin < 0 || usb_ports[i].dp_pin < 0 ) {
          usb_ports[i].is_enabled = false;
          continue;
        }
        bundle_pins[pins_count]   = usb_ports[i].dm_pin;
        bundle_pins[pins_count+1] = usb_ports[i].dp_pin;
        pins_count += 2;
      }
    }
    // validate pins count
    if( pins_count==0 || pins_count>8) {
      log_e("Bad pins count: %lu", pins_count);
      return;
    }
    // feed the bundle
    dedic_gpio_bundle_config_t bundle_config = {
      .gpio_array = bundle_pins,
      .array_size = pins_count,
      .flags = {
        .in_en = 1,
        .out_en = 1,
      },
    };

    ESP_ERROR_CHECK(dedic_gpio_new_bundle(&bundle_config, &usb_bundle));

    dedic_gpio_get_in_offset(usb_bundle, &usb_bundle_in_offset);
    dedic_gpio_get_out_offset(usb_bundle, &usb_bundle_out_offset);
    dedic_gpio_get_in_mask(usb_bundle, &usb_bundle_in_mask);
    dedic_gpio_get_out_mask(usb_bundle, &usb_bundle_out_mask);

    // precompute the bundle_out_mask for each port
    for( int i = 0; i < NUM_USB; i++ ) {
      if( usb_ports[i].is_enabled ) {
        usb_ports[i].bundle_out_mask = usb_ports[i].in_mask << usb_bundle_out_offset;
        // Force OEN to be controlled by GPIO_ENABLE_W1TS/W1TC instead of the dedicated peripheral
        GPIO.func_out_sel_cfg[usb_ports[i].dm_pin].oen_sel = 1;
        GPIO.func_out_sel_cfg[usb_ports[i].dp_pin].oen_sel = 1;
      }
    }

    log_d("Bundle { in_offset: %lu, out_offset: %lu, in_mask: 0x%x, out_mask: 0x%x }", usb_bundle_in_offset, usb_bundle_out_offset, usb_bundle_in_mask, usb_bundle_out_mask);
  }


  // Write both pins
  USH_STATIC IRAM_ATTR void ush_write_ll_dm_dp(sUsbCont_t* usb_port, uint32_t dm_value, uint32_t dp_value)
  {
    uint32_t bundle_sub_val = ( (dm_value==WRITE_HIGH ? usb_port->dm_mask : 0) | (dp_value==WRITE_HIGH ? usb_port->dp_mask : 0) );
    dedic_gpio_cpu_ll_write_mask(usb_port->bundle_out_mask, bundle_sub_val << usb_bundle_out_offset);
  }


  // Assign indexed pins masks for dedic_gpio_*
  USH_STATIC int setDedicGPIOMasks(sUsbCont_t* usb_port)
  {
    static int active_port_idx = 0;
    if( usb_port->dp_pin == -1 || usb_port->dm_pin == -1 ) {
      log_e("Bad pinout on port %d", usb_port->port_index);
      return -1;
    }

    uint32_t dm_pin_index = active_port_idx*2; // DM pin absolute index (in_offset) for this port in the bundle [0...6]
    uint32_t dp_pin_index = dm_pin_index + 1;

    usb_port->gpio_bank_offset = 0;
    usb_port->bundle_index     = active_port_idx;
    usb_port->base_pin         = dm_pin_index; // with dedic_gpio the first pin is always DM
    usb_port->dm_mask          = 1ull << dm_pin_index;
    usb_port->dp_mask          = 1ull << dp_pin_index;
    usb_port->in_mask          = ( usb_port->dm_mask | usb_port->dp_mask );
    usb_port->in_offset        = active_port_idx*2;
    usb_port->ls_j_mask        = 1ull << (dm_pin_index - usb_port->base_pin);
    usb_port->fs_j_mask        = 1ull << (dp_pin_index - usb_port->base_pin);

    return active_port_idx++;
  }

#else

  USH_STATIC int setGPIOMasks(sUsbCont_t* usb_port)
  {
    static int active_port_idx = 0;

    if( usb_port->dp_pin == -1 || usb_port->dm_pin == -1 ) {
      log_e("Bad pinout on port %d", usb_port->port_index);
      return -1;
    }
    usb_port->gpio_bank_offset = usb_port->dp_pin >= 32 ? 32 : 0;
    usb_port->bundle_index     = active_port_idx;
    usb_port->base_pin         = (usb_port->dp_pin < usb_port->dm_pin) ? usb_port->dp_pin : usb_port->dm_pin;
    usb_port->dm_mask          = 1ull << (usb_port->dm_pin - usb_port->gpio_bank_offset);
    usb_port->dp_mask          = 1ull << (usb_port->dp_pin - usb_port->gpio_bank_offset);
    usb_port->in_mask          = ( usb_port->dm_mask | usb_port->dp_mask );
    usb_port->in_offset        = usb_port->base_pin - usb_port->gpio_bank_offset;
    usb_port->ls_j_mask        = 1ull << (usb_port->dm_pin - usb_port->base_pin);
    usb_port->fs_j_mask        = 1ull << (usb_port->dp_pin - usb_port->base_pin);

    // Precompute the 4 USB line states (J, K, SE0, SE1) as w1ts and w1tc bitmasks
    for (int idx = 0; idx < 4; idx++) {
      uint32_t hi = (usb_ops[idx][0] == WRITE_HIGH ? usb_port->dm_mask : 0) |
                    (usb_ops[idx][1] == WRITE_HIGH ? usb_port->dp_mask : 0);
      uint32_t lo = (usb_ops[idx][0] == WRITE_LOW  ? usb_port->dm_mask : 0) |
                    (usb_ops[idx][1] == WRITE_LOW  ? usb_port->dp_mask : 0);
      usb_port->out_w1ts[idx] = hi;
      usb_port->out_w1tc[idx] = lo;
    }

    return active_port_idx++;
  }

#endif // defined USE_DEDIC_GPIO


#if defined HAS_GPIO_FILTER

  esp_err_t setupGlitchFilter(gpio_num_t pin, gpio_glitch_filter_handle_t *filter)
  {
    gpio_pin_glitch_filter_config_t cfg = {
      .clk_src = GLITCH_FILTER_CLK_SRC_DEFAULT,
      .gpio_num = pin,
    };
    esp_err_t err = gpio_new_pin_glitch_filter(&cfg, filter);
    if (err != ESP_OK) return err;
    err = gpio_glitch_filter_enable(*filter);
    return err;
  }

#endif


USH_STATIC IRAM_ATTR void ush_write_ops(sUsbCont_t* usb_port, int opid)
{
  if(opid<0 || opid>3) {
    #if defined DEBUG_ALL
      printf("Bad op id on port %d: %d\n", opid, usb_port);
    #endif
    return;
  }
  #if defined USE_DEDIC_GPIO
    ush_write_ll_dm_dp(usb_port, usb_ops[opid][0], usb_ops[opid][1]);
  #else
    if (usb_port->gpio_bank_offset == 0) {
      GPIO_BANK0_SET_HIGH = usb_port->out_w1ts[opid];
      GPIO_BANK0_SET_LOW  = usb_port->out_w1tc[opid];
    }
    #if SOC_GPIO_PIN_COUNT > 32
    else {
      GPIO_BANK1_SET_HIGH = usb_port->out_w1ts[opid];
      GPIO_BANK1_SET_LOW  = usb_port->out_w1tc[opid];
    }
    #endif
  #endif
}



USH_STATIC IRAM_ATTR void setDMHighDPLow() // when in output mode
{
  #if defined USE_DEDIC_GPIO
    ush_write_ll_dm_dp(active_port, 1, 0);
  #else
    ush_write_ops( active_port, 1 );
  #endif
}


USH_STATIC IRAM_ATTR void setDMLowDPLow() // when in output mode
{
  #if defined USE_DEDIC_GPIO
    ush_write_ll_dm_dp(active_port, 0, 0);
  #else
    ush_write_ops( active_port, 2 );
  #endif
}


USH_STATIC IRAM_ATTR void setGPIOModeInput()
{
  if( active_port->dp_pin < 32 && active_port->dm_pin < 32 )
    GPIO_BANK0_DIR_INPUT = (1ull << active_port->dp_pin) | (1ull << active_port->dm_pin);
  #if SOC_GPIO_PIN_COUNT > 32
  else if( active_port->dp_pin < SOC_GPIO_PIN_COUNT && active_port->dm_pin < SOC_GPIO_PIN_COUNT )
    GPIO_BANK1_DIR_INPUT = (1ull << (active_port->dp_pin - 32)) | (1ull << (active_port->dm_pin - 32));
  #endif
}


USH_STATIC IRAM_ATTR void setGPIOModeOutput()
{
  if( active_port->dp_pin < 32 && active_port->dm_pin <32 )
    GPIO_BANK0_DIR_OUTPUT = (1ull << (active_port->dp_pin)) | (1ull << (active_port->dm_pin));
  #if SOC_GPIO_PIN_COUNT > 32
  else if( active_port->dp_pin < SOC_GPIO_PIN_COUNT && active_port->dm_pin < SOC_GPIO_PIN_COUNT )
    GPIO_BANK1_DIR_OUTPUT = (1ull << (active_port->dp_pin - 32)) | (1ull << (active_port->dm_pin - 32));
  #endif
}


USH_STATIC IRAM_ATTR uint32_t GPIOReadIn()
{
  #if defined USE_DEDIC_GPIO
    uint32_t raw_in = dedic_gpio_cpu_ll_read_in();
    // Shift down to align with the bundle and mask out the other pins
    uint32_t dm_dp_val = (raw_in >> usb_bundle_in_offset) & active_port->in_mask;
    return (( dm_dp_val << 8 ) >> active_port->in_offset);
  #else
    #if SOC_GPIO_PIN_COUNT > 32
    if( active_port->gpio_bank_offset > 0 )
      return ( ((GPIO_BANK1_READ & active_port->in_mask) << 8) >> active_port->in_offset );
    else
    #endif
      return ( ((GPIO_BANK0_READ & active_port->in_mask) << 8) >> active_port->in_offset );
  #endif
}


/**********************************************************************/




void IRAM_ATTR reset_tx_buf_count()
{
  tx_line_state_count = 0;
}


void IRAM_ATTR rx_ring_buf_clear()
{
  rx_ring_tail = rx_ring_head;
}


void IRAM_ATTR rx_ring_buf_put(uint8_t val)
{
  rx_ring_buf[rx_ring_head] = val;
  rx_ring_head++;
}


uint8_t IRAM_ATTR rx_ring_buf_get()
{
  return rx_ring_buf[rx_ring_tail++];
}


uint8_t IRAM_ATTR rx_ring_buf_size()
{
  return (uint8_t )(rx_ring_head-rx_ring_tail);
}


void IRAM_ATTR usb_tx_push_bit(int bit)
{
  tx_unencoded_bits[tx_unencoded_bit_count++] = bit;
}


void IRAM_ATTR usb_tx_push_bits_msb(uint16_t msg, int N)
{
  for( int k=0; k < N; k++ ) {
    usb_tx_push_bit( msg & (1 << (N - 1 - k)) ? 1 : 0 );
  }
}


void IRAM_ATTR usb_tx_push_bits_lsb(uint16_t msg, int N)
{
  for( int k=0; k < N; k++ ) {
    usb_tx_push_bit( msg & (1 << (k)) ? 1 : 0 );
  }
}


void IRAM_ATTR usb_tx_encode_nrzi()
{
  int last = USB_LINE_J;
  int cntOnes = 0;
  tx_line_states[tx_line_state_count++] = USB_LINE_J;
  for( int k=0; k < tx_unencoded_bit_count; k++ ) {
    if( tx_unencoded_bits[k] == 0 ) {
      if( last == USB_LINE_J || last == USB_LINE_SE0 ) {
        last = USB_LINE_K;
      } else {
        last = USB_LINE_J;
      }
      cntOnes = 0;
    } else if( tx_unencoded_bits[k] == 1 ) {
      cntOnes++;
      if( cntOnes == 6 ) {
        tx_line_states[tx_line_state_count] = last;
        tx_line_state_count++;
        if( last == USB_LINE_J ) {
          last = USB_LINE_K;
        } else {
          last = USB_LINE_J;
        }
        cntOnes = 0;
      }
      if( last == USB_LINE_SE0 ) {
        last = USB_LINE_J;
      }
    }
    tx_line_states[tx_line_state_count++] = last;
  }

  tx_line_states[tx_line_state_count++] = USB_LINE_SE0;
  tx_line_states[tx_line_state_count++] = USB_LINE_SE0;

  tx_line_states[tx_line_state_count++] = USB_LINE_J;
  tx_line_states[tx_line_state_count++] = USB_LINE_J;
  tx_line_states[tx_line_state_count++] = USB_LINE_J;
  tx_line_states[tx_line_state_count++] = USB_LINE_J;

  tx_unencoded_bit_count = 0;
}




int IRAM_ATTR usb_rx_decode_nrzi()
{

  if( ! raw_edge_count )
    return 0;

  uint32_t   crcb;
  uint32_t   rem;

  crcb = 0b1000000000000101;
  rem =  0b1111111111111111;

  int  res = 0;
  int  cntOnes = 0;

  int terr  = 0;
  uint8_t  active_port_res = 0xfe;
  uint16_t prev = raw_edge_buf[0];
  int      start = -1;
  uint8_t  prev_smb = active_port->ls_j_mask;
  #ifdef DEBUG_ALL
    nrzi_debug_buff[0] = raw_edge_count;
    uint8_t rcnt = 1;
    nrzi_debug_buff[raw_edge_count] = 0xff;
  #endif
  for( int i = 1; i < raw_edge_count; i++ ) {
    //define 2.5
    uint16_t curr = (prev & 0xff00) + (((raw_edge_buf[i] - prev)) & 0xff);
    prev          = raw_edge_buf[i];

    uint8_t smb = curr>>8;
    int tm = (curr & 0xff);
    //nrzi_debug_buff[i] = tm | (smb<<8);
    if( tm < 2 || smb == 0 ) {
      //terr += tm < 4 ? tm : 4;
      terr += tm;
    } else {
      //terr = 0;
      int delta = ((((curr + terr) & 0xff)) * rx_clk_delay_factor + rx_clk_delay_range / 2) / rx_clk_delay_range;

      for(int k=0;k<delta;k++) {
        int incc = 1;

        if( prev_smb != smb ) {
          if( cntOnes != 6 ) {
            active_port_res = active_port_res * 2 + 0;
          } else {
            incc = 0;
          }
          cntOnes = 0;
        } else {
          active_port_res = active_port_res * 2 + 1;
          cntOnes++;
        }
        if( start >= 0 ) {
          start+=incc;
        }
        if( active_port_res == 0x1 && start < 0 ) {
          start = 0;
        }
        if( (start & 0x7) == 0 && incc) {
          if(start==8) {
            res = active_port_res;
          }
          #ifdef DEBUG_ALL
            nrzi_debug_buff[rcnt++] = active_port_res;
          #endif
          rx_ring_buf_put(active_port_res);
          if( start > 8 ) {
            for( int bt = 0; bt < 8; bt++ ) {
              int rb = (rem >> 15) & 1;
              rem    = (rem << 1)  & 0b1111111111111111;
              if( rb ^ ((active_port_res >> (7 - bt)) & 1)) {
                rem ^= crcb;
              }
            }
          }
        }
        prev_smb = smb;
      }
      terr = 0;
    }
  }
  #ifdef DEBUG_ALL
    nrzi_debug_buff[rcnt++] = 0xff;
  #endif
  rem &= 0b1111111111111111;
  if( rem == 0b1111111111111111 ) {
    return res;
  }
  if( rem == 0x800d ) {
    return  USB_RX_VALID_DATA;
  } else {
    return  USB_RX_CRC_ERR;
  }
}


void IRAM_ATTR tx_buf_send()
{
  uint8_t k;
  setGPIOModeOutput();
  for( k = 0; k < tx_line_state_count; k++ ) {
    cpuDelay();
    ush_write_ops(active_port, tx_line_states[k]);
  }
  reset_tx_buf_count();
  setGPIOModeInput();
}



void IRAM_ATTR tx_rx()
{
  register uint32_t regs[2];
  register uint16_t *rxBufPtr = raw_edge_buf;

  tx_buf_send();

START:
  regs[1] = GPIOReadIn();
  *rxBufPtr = regs[1] | cpu_get_cycle_count_8d8();
  rxBufPtr++;
  regs[0] = regs[1];
  if( regs[0] ) {
    for( int t = 0; t < rx_timeout; t++ ) {
      regs[1] = GPIOReadIn();
      if( regs[1] != regs[0] ) goto START;
    }
  }
  raw_edge_count = rxBufPtr - raw_edge_buf;
}


int IRAM_ATTR tx_rx_parse()
{
  tx_rx();
  return usb_rx_decode_nrzi();
}


void IRAM_ATTR usb_tx_send_keepalive() // SOF
{
  usb_tx_encode_nrzi();
  tx_buf_send();
}


void IRAM_ATTR usb_tx_build_token(uint8_t cmd, uint8_t addr, uint8_t edp)
{
  usb_tx_push_bits_msb(USB_SYNC_BYTE, 8);
  usb_tx_push_bits_msb(cmd, 8);//setup
  usb_tx_push_bits_lsb(addr, 7);
  usb_tx_push_bits_lsb(edp, 4);
  usb_tx_push_bits_msb(usb_calc_crc5(), 5);
  usb_tx_encode_nrzi();
}


void IRAM_ATTR usb_tx_build_zlp(uint8_t cmd)
{
  usb_tx_push_bits_msb(USB_SYNC_BYTE, 8);
  usb_tx_push_bits_msb(cmd, 8);//setup
  usb_tx_push_bits_msb(0, 16);
  usb_tx_encode_nrzi();
}


void IRAM_ATTR usb_tx_build_setup_data(uint8_t cmd, uint8_t bmReqType, uint8_t bmReq, uint16_t wVal, uint16_t wIdx, uint16_t wLen)
{
  usb_tx_push_bits_msb(USB_SYNC_BYTE, 8);
  usb_tx_push_bits_msb(cmd, 8);//setup
  usb_tx_push_bits_lsb(bmReqType, 8);
  usb_tx_push_bits_lsb(bmReq, 8);
  usb_tx_push_bits_lsb(wVal, 16);
  usb_tx_push_bits_lsb(wIdx, 16);
  usb_tx_push_bits_lsb(wLen, 16);
  usb_tx_push_bits_msb(usb_calc_crc16(), 16);
  usb_tx_encode_nrzi();
}



void IRAM_ATTR tx_send_ack()
{
  tx_line_state_count = 0;
  if( ack_buf_cnt == 0 ) {
    usb_tx_push_bits_msb(USB_SYNC_BYTE, 8);
    usb_tx_push_bits_msb(USB_PID_ACK, 8);// ack
    usb_tx_encode_nrzi();
    memcpy(ack_buf, tx_line_states, tx_line_state_count);
    ack_buf_cnt = tx_line_state_count;
  } else {
    memcpy(tx_line_states, ack_buf, ack_buf_cnt);
    tx_line_state_count = ack_buf_cnt;
  }
  tx_buf_send();
}


void IRAM_ATTR usb_phy_bus_fsm()
{
  rx_ring_buf_clear();

  if( active_port->phy_cmd == USB_PHY_SENSE_LINES) {
    setGPIOModeInput();
    active_port->line_state = GPIOReadIn() >> 8;
    if( active_port->line_state == active_port->ls_j_mask) { // low speed
      hid_device_connected = true;
      active_port->is_connected = true;
    } else if( active_port->line_state == active_port->fs_j_mask) { // high speed
      hid_device_connected = true;
      active_port->is_connected = true;
    } else if( active_port->line_state == 0x00) { // not connected
      hid_device_connected = false;
      active_port->is_connected = false;
    } else if( active_port->line_state == (active_port->ls_j_mask + active_port->fs_j_mask) ) {
      // ?
    }
    active_port->phy_step_done = 1;
  } else if( active_port->phy_cmd == USB_PHY_RESET_START ) {
    usb_tx_send_keepalive();
    tx_rx();
    setGPIOModeOutput();
    setDMLowDPLow();
    active_port->wait_ticks = 31;
    active_port->phy_cmd    = USB_PHY_WAIT_SILENT;
  } else if( active_port->phy_cmd == USB_PHY_WAIT_SILENT ) {
    if( active_port->wait_ticks > 0) {
      active_port->wait_ticks--;
    } else {
      //tx_rx();
      active_port->phy_step_done = 1;
    }
  } else if( active_port->phy_cmd == USB_PHY_WAIT_KEEPALIVE ) {
    usb_tx_send_keepalive();
    if( active_port->wait_ticks > 0 ) {
      active_port->wait_ticks--;
    } else {
      tx_rx();
      active_port->line_state = GPIOReadIn() >> 8;
      active_port->phy_step_done = 1;
    }
  } else if( active_port->phy_cmd == USB_PHY_DRIVE_J_STATE ) {
    setGPIOModeOutput();
    setDMHighDPLow();
    setGPIOModeInput();
    active_port->wait_ticks = 2;
    active_port->phy_cmd = USB_PHY_WAIT_KEEPALIVE;
  } else if( active_port->phy_cmd == USB_PHY_KEEPALIVE ) {
    usb_tx_send_keepalive();
    active_port->phy_step_done = 1;
  } else if( active_port->phy_cmd == USB_PHY_CTRL_OUT_SETUP ) {
    usb_tx_send_keepalive();
    usb_tx_build_token( active_port->setup_req.token_pid, active_port->setup_req.dev_addr, active_port->setup_req.endpoint );
    usb_tx_build_setup_data(active_port->setup_req.data_pid, active_port->setup_req.bmReqType, active_port->setup_req.bmReq, active_port->setup_req.wVal, active_port->setup_req.wIdx, active_port->setup_req.wLen);
    int res = tx_rx_parse();
    if( res == USB_PID_ACK ) {
      active_port->phy_cmd=USB_PHY_CTRL_OUT_DATA_STATUS;
      active_port->retries_left = 8;
      return;
    } else {
      active_port->retries_left--;
      if( active_port->retries_left > 0 ) {
        return;
      } else {
        active_port->phy_cmd=USB_PHY_KEEPALIVE;
        active_port->phy_step_done = 1;
      }
    }
  } else if( active_port->phy_cmd == USB_PHY_CTRL_OUT_DATA_STATUS ) {
    usb_tx_send_keepalive();
    usb_tx_build_token(USB_PID_OUT, active_port->setup_req.dev_addr, active_port->setup_req.endpoint);
    usb_tx_push_bits_msb(USB_SYNC_BYTE, 8);
    usb_tx_push_bits_msb(USB_PID_DATA1, 8);//setup
    for( int k = 0; k < active_port->tx_payload_len; k++ ) {
      usb_tx_push_bits_lsb(active_port->tx_payload_buf[k], 8);
    }
    usb_tx_push_bits_msb(usb_calc_crc16(), 16);
    usb_tx_encode_nrzi();
    tx_rx();
    usb_tx_build_token(USB_PID_IN, active_port->setup_req.dev_addr, active_port->setup_req.endpoint);
    //setup
    tx_rx();
    if( raw_edge_count < USB_HANDSHAKE_MAX_SAMPLES &&  raw_edge_count > USB_NOISE_MAX_SAMPLES ) {
      tx_send_ack();
    } else {
      active_port->retries_left--;
      if( active_port->retries_left > 0 ) {
        return;
      } else {

      }
    }
    active_port->phy_cmd = USB_PHY_KEEPALIVE;
    active_port->phy_step_done = 1;
  } else if( active_port->phy_cmd == USB_PHY_CTRL_IN_SETUP ) {
    usb_tx_send_keepalive();
    usb_tx_build_token(active_port->setup_req.token_pid, active_port->setup_req.dev_addr, active_port->setup_req.endpoint);
    usb_tx_build_setup_data(active_port->setup_req.data_pid, active_port->setup_req.bmReqType, active_port->setup_req.bmReq, active_port->setup_req.wVal, active_port->setup_req.wIdx, active_port->setup_req.wLen);
    tx_rx();

    int res = usb_rx_decode_nrzi();
    if( res == USB_PID_ACK ) {
      active_port->phy_cmd = USB_PHY_CTRL_IN_DATA;
      active_port->data_pid_toggle = 1;
      active_port->retries_left = 4;
      active_port->ack_count++;
      return;
    } else {
      //usb_tx_send_keepalive();
      active_port->nack_count ++;
      active_port->retries_left--;
      if( active_port->retries_left > 0 ) {
        // active_port->phy_cmd = USB_PHY_KEEPALIVE;
        active_port->rx_payload_len = 0;
        return;
      } else {
        active_port->phy_cmd = USB_PHY_KEEPALIVE;
        active_port->phy_step_done = 1;
      }
    }
  } else if( active_port->phy_cmd == USB_PHY_CTRL_IN_DATA ) {
    usb_tx_send_keepalive();
    usb_tx_build_token(USB_PID_IN, active_port->setup_req.dev_addr, active_port->setup_req.endpoint);
    //setup
    tx_rx();
    // if receive something ??
    if( active_port->rx_bytes_remaining == 0 && active_port->rx_payload_len == 0 && raw_edge_count < USB_HANDSHAKE_MAX_SAMPLES && raw_edge_count > USB_NOISE_MAX_SAMPLES ) {
      tx_send_ack();
      active_port->phy_cmd = USB_PHY_KEEPALIVE;
      active_port->phy_step_done =  1;
      return;
    }
    int res = usb_rx_decode_nrzi();
    if( res == USB_RX_VALID_DATA ) {
      //usb_tx_send_keepalive();
      if( rx_ring_buf_size() > 2 ) {
        rx_ring_buf_get();
        uint8_t sval = rx_ring_buf_get();
        if( (active_port->data_pid_toggle & 1) == 1 ) {
          if( sval == USB_PID_DATA1 ) {
            // ?
          } else {
            active_port->phy_cmd = USB_PHY_CTRL_IN_DATA_ACK;
            return;
          }
        } else {
          if( sval == USB_PID_DATA0 ) {
            // ?
          } else {
            active_port->phy_cmd = USB_PHY_CTRL_IN_DATA_ACK;
            return;
          }
        }
        active_port->data_pid_toggle++;
        int bytes =rx_ring_buf_size()-2;
        for( int kk = 0; kk < bytes; kk++ ) {
          active_port->rx_payload_buf[active_port->rx_payload_len] = ush_reverse_uint8(rx_ring_buf_get());
          active_port->rx_payload_len++;
          active_port->rx_bytes_remaining--;
        }

        if( bytes <= 0 ) {
          active_port->rx_payload_len = 0;
          active_port->rx_bytes_remaining = 0;
          active_port->phy_cmd = USB_PHY_KEEPALIVE;
          active_port->phy_step_done = 1;
        } else {
          active_port->phy_cmd = USB_PHY_CTRL_IN_DATA_ACK;
          return;
        }
      } else {
        active_port->rx_payload_len = 0;
        active_port->rx_bytes_remaining = 0;
        active_port->phy_cmd = USB_PHY_KEEPALIVE;
        active_port->phy_step_done = 1;
        return;
      }
    } else {
      active_port->retries_left--;
      if( active_port->retries_left > 0 ) {
        return;
      } else {
        active_port->phy_cmd = USB_PHY_KEEPALIVE;
        active_port->phy_step_done = 1;
      }
    }
  } else if( active_port->phy_cmd == USB_PHY_CTRL_IN_DATA_ACK ) {
    usb_tx_send_keepalive();
    usb_tx_build_token(USB_PID_IN, active_port->setup_req.dev_addr, active_port->setup_req.endpoint);
    //setup
    tx_rx();
    tx_send_ack();
    if( active_port->rx_bytes_remaining > 0 ) {
      active_port->phy_cmd = USB_PHY_CTRL_IN_DATA;
      return;
    }
    active_port->phy_cmd = USB_PHY_CTRL_IN_STATUS;
  } else if( active_port->phy_cmd == USB_PHY_CTRL_IN_STATUS ) {
    usb_tx_send_keepalive();
    usb_tx_build_token(USB_PID_OUT, active_port->setup_req.dev_addr, active_port->setup_req.endpoint);
    usb_tx_build_zlp(USB_PID_DATA1);
    tx_buf_send();
    active_port->phy_cmd = USB_PHY_KEEPALIVE;
    active_port->phy_step_done = 1;
  } else if( active_port->phy_cmd == USB_PHY_IN_POLL_ACK ) {
    usb_tx_send_keepalive();
    usb_tx_build_token(USB_PID_IN, active_port->setup_req.dev_addr, active_port->setup_req.endpoint);
    //setup
    tx_rx();
    if( raw_edge_count < USB_HANDSHAKE_MIN_SAMPLES ) {
      // no data , seems NAK or something like this
      active_port->phy_cmd = USB_PHY_KEEPALIVE;
      active_port->phy_step_done = 1;
      return;
     }
    tx_send_ack();
    active_port->phy_cmd = USB_PHY_KEEPALIVE;
    active_port->phy_step_done = 1;
  } else if( active_port->phy_cmd == USB_PHY_IN_POLL_DATA ) {
    usb_tx_send_keepalive();
    usb_tx_build_token(USB_PID_IN, active_port->setup_req.dev_addr, active_port->setup_req.endpoint);
    //setup
    tx_rx();
    if( raw_edge_count < USB_HANDSHAKE_MIN_SAMPLES ) {
      // no data , seems NAK or something like this
      active_port->phy_cmd = USB_PHY_KEEPALIVE;
      active_port->phy_step_done = 1;
      return;
    }
    int res = usb_rx_decode_nrzi();
    if( res == USB_RX_VALID_DATA ) {
      if( rx_ring_buf_size() > 2 ) {
        rx_ring_buf_get();
        rx_ring_buf_get();
        int bytes = rx_ring_buf_size() - 2;
        for( int kk = 0; kk < bytes; kk++ ) {
          active_port->rx_payload_buf[active_port->rx_payload_len] = ush_reverse_uint8(rx_ring_buf_get());
          active_port->rx_payload_len++;
          active_port->rx_bytes_remaining--;
        }
      }
      active_port->rx_bytes_remaining = 0;
      active_port->phy_cmd = USB_PHY_IN_POLL_ACK;
      return;
    } else {
      active_port->retries_left--;
      if( active_port->retries_left > 0 ) {
        return;
      } else {
        active_port->phy_cmd = USB_PHY_KEEPALIVE;
        active_port->phy_step_done = 1;
      }
    }
    active_port->phy_cmd = USB_PHY_KEEPALIVE;
    active_port->phy_step_done = 1;
    active_port->rx_bytes_remaining = 0;
  }
}


void IRAM_ATTR usb_phy_rx( uint8_t cmd, uint8_t addr, uint8_t edp, uint8_t data_pid, uint8_t bmReqType, uint8_t bmReq, uint16_t wVal, uint16_t wIdx, uint16_t wLen, uint16_t waitForBytes)
{
  active_port->setup_req.token_pid = cmd;
  active_port->setup_req.dev_addr  = addr;
  active_port->setup_req.endpoint  = edp;
  active_port->setup_req.data_pid  = data_pid;
  active_port->setup_req.bmReqType = bmReqType;
  active_port->setup_req.bmReq     = bmReq;
  active_port->setup_req.wVal      = wVal;
  active_port->setup_req.wIdx      = wIdx;
  active_port->setup_req.wLen      = wLen;

  active_port->retries_left = 4;
  active_port->rx_bytes_remaining = waitForBytes;
  active_port->rx_payload_len = 0;
  active_port->phy_cmd = USB_PHY_CTRL_IN_SETUP;
}


void IRAM_ATTR usb_phy_tx( uint8_t cmd, uint8_t addr, uint8_t edp, uint8_t data_pid, uint8_t bmReqType, uint8_t bmReq, uint16_t wVal, uint16_t wIdx, uint16_t wLen, uint16_t tx_payload_len, uint8_t* data)
{
  active_port->setup_req.token_pid = cmd;
  active_port->setup_req.dev_addr  = addr;
  active_port->setup_req.endpoint  = edp;
  active_port->setup_req.data_pid  = data_pid;
  active_port->setup_req.bmReqType = bmReqType;
  active_port->setup_req.bmReq     = bmReq;
  active_port->setup_req.wVal      = wVal;
  active_port->setup_req.wIdx      = wIdx;
  active_port->setup_req.wLen      = wLen;
  active_port->tx_payload_len = tx_payload_len;
  for( int k = 0; k < active_port->tx_payload_len; k++ ) {
    active_port->tx_payload_buf[k] = data[k];
  }
  active_port->retries_left        = 4;
  active_port->rx_payload_len      = 0;
  active_port->phy_cmd             = USB_PHY_CTRL_OUT_SETUP;
}


void IRAM_ATTR usb_phy_rx_in(uint8_t token_pid, uint8_t dev_addr, uint8_t edp, uint16_t rx_bytes_remaining)
{
  active_port->setup_req.token_pid = token_pid;
  active_port->setup_req.dev_addr  = dev_addr;
  active_port->setup_req.endpoint  = edp;
  active_port->retries_left        = 4;
  active_port->rx_bytes_remaining  = rx_bytes_remaining;
  active_port->rx_payload_len      = 0;
  active_port->phy_cmd             = USB_PHY_IN_POLL_DATA;
}




bool IRAM_ATTR usb_proto_enum_fsm()
{
  if(!active_port->phy_step_done) return false;
  bool ret = false;
  active_port->phy_step_done = 0;

  if( active_port->proto_state == USH_PROTO_DISCONNECTED/*0*/ ) {
    active_port->endpoint_count = 0;
    active_port->phy_cmd     = USB_PHY_SENSE_LINES;
    active_port->proto_state = USH_PROTO_ATTACHED;
  }
  if( active_port->proto_state == USH_PROTO_ATTACHED/*1*/ ) {
    if( active_port->line_state == active_port->ls_j_mask ) {
      active_port->wait_ticks  = 100 + active_port->port_index * 73;
      active_port->phy_cmd     = USB_PHY_WAIT_SILENT;
      active_port->proto_state = USH_PROTO_RESETBUS;
      return false;
    }
    active_port->proto_state = USH_PROTO_DISCONNECTED;
    active_port->phy_cmd     = USB_PHY_SENSE_LINES;
  } else if( active_port->proto_state == USH_PROTO_RESETBUS/*2*/ ) {
    active_port->phy_cmd     = USB_PHY_RESET_START;
    active_port->proto_state = USH_PROTO_POST_RST_DELAY;
  } else if( active_port->proto_state == USH_PROTO_POST_RST_DELAY/*3*/ ) {
    active_port->phy_cmd     = USB_PHY_DRIVE_J_STATE;
    active_port->proto_state = USH_PROTO_REQ_DEV_DESC;
  } else if( active_port->proto_state == USH_PROTO_REQ_DEV_DESC/*4*/ ) {
    usb_phy_rx(USB_PID_SETUP, ZERO_USB_ADDRESS, 0b0000, USB_PID_DATA0, 0x80, 0x6, 0x0100, 0x0000, 0x0012, 0x0012);
    active_port->proto_state = USH_PROTO_REQ_SET_ADDR;
  } else if( active_port->proto_state == USH_PROTO_REQ_SET_ADDR/*5*/ ) {
    if( active_port->rx_payload_len == 0x12 ) {
      memcpy(&active_port->device_desc, active_port->rx_payload_buf, 0x12);
      active_port->desc_parse_flags |= 1;
    } else {
      if( active_port->retries_left <= 0 ) {
        active_port->proto_state = USH_PROTO_DISCONNECTED;
        return false;
      }
    }
    usb_phy_rx(USB_PID_SETUP, ZERO_USB_ADDRESS, 0b0000, USB_PID_DATA0, 0x00, 0x5, 0x0000+ASSIGNED_USB_ADDRESS, 0x0000, 0x0000, 0x0000);
    active_port->proto_state = USH_PROTO_WAIT_ADDR_SETTLE;
  } else if( active_port->proto_state == USH_PROTO_WAIT_ADDR_SETTLE/*6*/ ) {
    active_port->wait_ticks = 5;
    active_port->phy_cmd     = USB_PHY_WAIT_KEEPALIVE;
    active_port->proto_state = USH_PROTO_REQ_CFG_HDR;
  } else if( active_port->proto_state == USH_PROTO_REQ_CFG_HDR/*7*/ ) {
    usb_phy_rx(USB_PID_SETUP, ASSIGNED_USB_ADDRESS, 0b0000, USB_PID_DATA0, 0x80, 0x6, 0x0200, 0x0000, 0x0009, 0x0009);
    active_port->proto_state = USH_PROTO_REQ_CFG_FULL;
  } else if( active_port->proto_state == USH_PROTO_REQ_CFG_FULL/*8*/ ) {
    if( active_port->rx_payload_len == 0x9 ) {
      memcpy(&active_port->config_desc, active_port->rx_payload_buf, 0x9);
      active_port->desc_parse_flags |= 2;
      usb_phy_rx(USB_PID_SETUP, ASSIGNED_USB_ADDRESS, 0b0000, USB_PID_DATA0, 0x80, 0x6, 0x0200, 0x0000, active_port->config_desc.wTotalLength, active_port->config_desc.wTotalLength);
      active_port->proto_state = USH_PROTO_STORE_CFG_DESC;
    } else {
      active_port->proto_state = USH_PROTO_DISCONNECTED;
      return false;
    }
  } else if( active_port->proto_state == USH_PROTO_STORE_CFG_DESC/*9*/ ) {
    if( active_port->rx_payload_len == active_port->config_desc.wTotalLength ) {
      active_port->desc_parse_flags |= 4;
      active_port->raw_desc_len = active_port->rx_payload_len;
      memcpy(active_port->raw_desc_buf, active_port->rx_payload_buf, active_port->raw_desc_len);
      active_port->proto_state = USH_PROTO_SET_CONFIG;
      return false; // ready to parse descriptor
    }
    active_port->wait_ticks = 5;
    active_port->phy_cmd     = USB_PHY_WAIT_KEEPALIVE;
    active_port->proto_state = USH_PROTO_REQ_CFG_HDR;
  } else if( active_port->proto_state == USH_PROTO_SET_CONFIG/*97*/ ) {
    usb_phy_rx(USB_PID_SETUP, ASSIGNED_USB_ADDRESS, 0b0000, USB_PID_DATA0, 0x00, 0x9, 0x0001, 0x0000, 0x0000, 0x0000);
    active_port->proto_state = USH_PROTO_SET_IDLE;
  } else if( active_port->proto_state == USH_PROTO_SET_IDLE/*98*/ ) {
    // TODO: config interfaces
    usb_phy_rx(USB_PID_SETUP, ASSIGNED_USB_ADDRESS, 0b0000, USB_PID_DATA0, 0x21, 0xa, 0x0000, 0x0000, 0x0000, 0x0000);
    active_port->proto_state = USH_PROTO_SET_REPORT;
  } else if( active_port->proto_state == USH_PROTO_SET_REPORT/*99*/ ) {
    if( active_port->leds_iface_num >= 0 && active_port->pending_hid_leds != active_port->active_hid_leds ) {
      active_port->active_hid_leds = active_port->pending_hid_leds;
      usb_phy_tx(USB_PID_SETUP, ASSIGNED_USB_ADDRESS, 0b0000, USB_PID_DATA0, 0x21, 0x09, 0x0200, active_port->leds_iface_num, 0x0001, 0x0001, &active_port->active_hid_leds);
    }
    active_port->proto_state = USH_PROTO_POLL_EP1;
  } else if( active_port->proto_state == USH_PROTO_POLL_EP1/*100*/ ) {
     if( onLedBlinkCb ) onLedBlinkCb(active_port->port_index, 0);
     usb_phy_rx_in(USB_PID_IN,  ASSIGNED_USB_ADDRESS, 1, 8);
     active_port->proto_state = USH_PROTO_READEP1_POLLEP2;
  } else if( active_port->proto_state == USH_PROTO_READEP1_POLLEP2/*101*/ ) {
    if( active_port->rx_payload_len >= 1 ) {
      ret = xQueueSendHIDReport( active_port, 0, active_port->rx_payload_buf, active_port->rx_payload_len );
      if( onLedBlinkCb ) onLedBlinkCb(active_port->port_index, 1);
    }
    if( active_port->endpoint_count >=2 ) {
      usb_phy_rx_in(USB_PID_IN,  ASSIGNED_USB_ADDRESS, 2, 8);
      active_port->proto_state  = USH_PROTO_READ_EP2;
      return ret;
    }
    active_port->wait_ticks = 3;
    active_port->phy_cmd     = USB_PHY_WAIT_KEEPALIVE;
    active_port->proto_state = USH_PROTO_CHECK_ALIVE;
  } else if( active_port->proto_state == USH_PROTO_READ_EP2/*102*/ ) {
    if( active_port->rx_payload_len >= 1 ) {
      ret = xQueueSendHIDReport( active_port, 1, active_port->rx_payload_buf, active_port->rx_payload_len );
      if( onLedBlinkCb ) onLedBlinkCb(active_port->port_index, 1);
    }
    active_port->wait_ticks = 2;
    active_port->phy_cmd     = USB_PHY_WAIT_KEEPALIVE;
    active_port->proto_state = USH_PROTO_CHECK_ALIVE;
  } else if( active_port->proto_state == USH_PROTO_CHECK_ALIVE/*104*/ ) {
    active_port->wait_ticks = 4;
    active_port->phy_cmd    = USB_PHY_WAIT_KEEPALIVE;
    if( active_port->line_state != active_port->ls_j_mask ) {
      active_port->proto_state = USH_PROTO_DISCONNECTED;
      return false;
    }
    active_port->proto_state = USH_PROTO_SET_REPORT;
  } else {
    active_port->wait_ticks = 2;
    active_port->phy_cmd     = USB_PHY_WAIT_KEEPALIVE;
    active_port->proto_state = USH_PROTO_DISCONNECTED;
  }
  return ret;
}




// see ush_pins.h
const ush_soc_pin_t* ush_get_soc_pin_info(int pin)
{
  size_t pins_count = sizeof(ush_soc_pins)/sizeof(const ush_soc_pin_t);
  for( int i = 0; i < pins_count; i++ ) {
    if( ush_soc_pins[i].pin == pin )
      return &ush_soc_pins[i];
  }
  log_w("pin %d not found in SOC matrix, returning NULL", pin);
  return NULL;
}


// see ush_pins.h
const ush_soc_pin_t* ush_lookup_soc_pin(const char* pinName, int portnum, int pin)
{
  const ush_soc_pin_t* ush_soc_pin = ush_get_soc_pin_info(pin);

  if(!ush_soc_pin)
    return NULL;

  printf("USB#%d %s (pin %d) -> ", portnum, pinName, pin);

  switch( ush_soc_pin->usable )
  {
    case USH_YEP:   printf("OK\n"); return ush_soc_pin; break;
    case USH_NOPE:  printf("NOPE: "); break;
    case USH_MAYBE: printf("Maybe OK ("); default: break;
  }

  for( int i = 0; i < ush_soc_pin->notes_count; i++ ) {
    ush_pin_comment_t note_idx = ush_soc_pin->notes[i];
    const char* note = ush_pin_comments[note_idx];
    printf(" %s%s", note,  (i + 1 < ush_soc_pin->notes_count) ? "," : "");
  }

  printf(" )\n");
  return ush_soc_pin;
}





int checkPins(int portnum, int dp, int dm)
{
  int diff = abs( dp - dm );
  if( dp < 0 || dm < 0 ) return 0;

  // lookup if dp/dm pins can handle both input and output
  const ush_soc_pin_t* dm_info = ush_lookup_soc_pin("DM", portnum, dm);
  const ush_soc_pin_t* dp_info = ush_lookup_soc_pin("DP", portnum, dp);

  // one or both of the pins can't do input+output or pin lookup failed
  if ( !dm_info || !dp_info || dm_info->usable == USH_NOPE || dp_info->usable == USH_NOPE ) {
    gpio_dump_io_configuration(stdout, 1ull << dp | 1ull << dm);
    return 0; // either one or both of the two pins are unusable
  }

  if( diff > 7 || diff == 0 ) { // TODO: verify this, might not apply any more
    printf("ERROR: Diff between DP and DM is not in [1-7] range: %d (%d-%d)\n", diff, dp, dm );
    return 0;
  }

  // ESP32, S2, C3
  // TODO: affine this e.g. check if pin is reserved
  int base_pin = 8; // pins under 8 handle boot control, serial, spi flash

  #if defined CONFIG_IDF_TARGET_ESP32P4 || defined CONFIG_IDF_TARGET_ESP32S3
    base_pin = 0;
  #endif

  if( dp < base_pin || dp >= SOC_GPIO_PIN_COUNT ) {
    printf("WARN: DP (pin %2d) not in [%d-%d] range\n", dp, base_pin, SOC_GPIO_PIN_COUNT );
  }
  if( dm < base_pin || dm >= SOC_GPIO_PIN_COUNT ) {
    printf("WARN: DM (pin %2d) not in [%d-%d] range\n", dm, base_pin, SOC_GPIO_PIN_COUNT );
  }

  #if SOC_GPIO_PIN_COUNT > 32
    // make sure both pins are on the same 32 bits hardware register bank
    if( ( dp > 31 && dm < 32 ) || ( dm > 31 && dp < 32 ) ) {
      printf("ERROR: DP-DM pins should share the same [0-31] or [32-%d] range: %d (%d-%d)\n", dp, dm, SOC_GPIO_PIN_COUNT );
      return 0;
    }
  #endif

  return 1;
}



float IRAM_ATTR usb_measure_6bit_duration_us(int cpu_delay, float freq_MHz)
{
  // 6 bits must take 4.0 uSec
  const float count_bits = 6.0f;
  const int send_bits    = 120;
  const int reps         = 40;
  const uint32_t sbr     = send_bits * reps; // 4800

  tx_line_state_count = 0;

  for( int k = 0; k < send_bits / 2; k++ ) {
    tx_line_states[tx_line_state_count++] = USB_LINE_K;
    tx_line_states[tx_line_state_count++] = USB_LINE_J;
  }

  int64_t start = esp_timer_get_time();

  for( int k = 0; k < reps; k++ ) {
    tx_buf_send();
    tx_line_state_count = send_bits;
  }

  uint32_t elapsed =  esp_timer_get_time() - start;

  float elapsed_6bits_avg = (elapsed * count_bits) / sbr;

  log_d("D#=0x%02x, %lu bits in %04.1f uSec %f MHz  6 USB ticks in %.4f uS", cpu_delay, sbr, elapsed / freq_MHz, sbr * 1.0f / elapsed, elapsed_6bits_avg);

  return elapsed_6bits_avg;
}




void setupGPIO( int pin )
{
  // esp_rom_gpio_pad_select_gpio( pin );
  // gpio_set_direction( pin , GPIO_MODE_OUTPUT);
  // gpio_set_level( pin , 0);
  // gpio_set_direction( pin , GPIO_MODE_INPUT);
  // gpio_pulldown_en( pin );
  // or ...
  esp_rom_gpio_pad_select_gpio( pin );
  gpio_reset_pin( pin );
  gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT);
  gpio_set_pull_mode(pin, GPIO_PULLDOWN_ONLY);
  // or ...
  // gpio_reset_pin( pin );
  // gpio_config_t io_conf = {
  //   .pin_bit_mask = 1ull << pin,
  //   .mode         = GPIO_MODE_INPUUSB_PID_OUTPUT, // GPIO_MODE_INPUUSB_PID_OUTPUT_OD,
  //   .pull_up_en   = GPIO_PULLUP_DISABLE,
  //   .pull_down_en = GPIO_PULLDOWN_ENABLE,
  //   .intr_type    = GPIO_INTR_DISABLE,
  // };
  // gpio_config(&io_conf);
}


int16_t skip_calibration_set_delay = -1;

void usb_set_calibration_delay(uint8_t nops_idx)
{
  skip_calibration_set_delay = nops_idx;
}


int16_t usb_get_calibration_delay()
{
  return skip_calibration_set_delay;
}


void usb_host_set_pins(usb_pins_config_t _pins_config)
{
  pins_config = _pins_config;
}

int usb_host_init()
{
  rx_ring_head = 0;
  rx_ring_tail = 0;
  tx_unencoded_bit_count = 0;

  rtc_cpu_freq_config_t cpucfg;
  rtc_clk_cpu_freq_get_config(&cpucfg);
  rx_timeout = cpucfg.freq_mhz/2;
  // 8  - func divided clock to 8, 1.5 - MHz USB LS
  rx_clk_delay_factor = (int)( rx_clk_delay_range / ( cpucfg.freq_mhz/8/1.5 ) + 0.5 );

  log_d("cpu freq = %lu MHz", cpucfg.freq_mhz);
  log_d("rx_clk_delay_factor = %d", rx_clk_delay_factor);

  #if defined USH_USE_CPU_CYCLES
    usb_soft_host_init_timing(); // Precompute cycle counts for 1.5 Mbps USB Low-Speed (1 bit = 666.67 ns)
    // cycles_per_bit;  // ~266 cycles on P4, 160 on S3
    // cycles_half_bit; // ~133 cycles on P4, 80 on S3
    log_d("USH timing: cycles_per_bit=%lu, cycles_half_bit=%lu", cycles_per_bit, cycles_half_bit);
  #endif

  int enabled_ports_count = 0;

  for( int k = 0; k < NUM_USB; k++ ) {

    active_port = &usb_ports[k];

    active_port->port_index = k;
    active_port->is_enabled = 0;
    active_port->dp_pin     = pins_config.ports[k].dp; // pins_config.pins[k*2];
    active_port->dm_pin     = pins_config.ports[k].dm; // pins_config.pins[k*2+1];

    if( checkPins(k, active_port->dp_pin, active_port->dm_pin)) {

      active_port->is_enabled = 1;

      #if defined USE_DEDIC_GPIO
        setDedicGPIOMasks(active_port);
      #else
        setGPIOMasks(active_port);
      #endif

      setupGPIO( active_port->dp_pin );
      setupGPIO( active_port->dm_pin );

      #if defined HAS_GPIO_FILTER
        setupGlitchFilter( active_port->dp_pin, &active_port->dp_glitch_filter );
        setupGlitchFilter( active_port->dm_pin, &active_port->dm_glitch_filter );
      #endif

      // set preinit state
      active_port->is_connected     = false;
      active_port->was_connected    = false;
      active_port->ignore_duplicate_reports = false;
      active_port->pending_hid_leds = 0x0;
      active_port->active_hid_leds  = 0x0;
      active_port->leds_iface_num   = -1;
      active_port->data_pid_toggle  = 0;
      active_port->phy_step_done    = 1;
      active_port->wait_ticks       = 0;
      active_port->desc_parse_flags = 0;
      active_port->phy_cmd          = USB_PHY_SENSE_LINES;
      active_port->proto_state      = 0;
      active_port->line_state       = 0;
      active_port->nack_count       = 0;
      active_port->ack_count        = 0;
      active_port->endpoint_count   = 0;

      // increment enabled logical ports count
      enabled_ports_count++;
    }
  }

  #if defined USE_DEDIC_GPIO
    initGPIOBundle();
  #endif

  if( usb_get_calibration_delay() >= 0 ) {
    setCPUDelay( skip_calibration_set_delay );
    return enabled_ports_count;
  }

  for( int k = 0; k < NUM_USB; k++ ) {

    active_port = &usb_ports[k];

    if( active_port->is_enabled == 0 ) {
      if( active_port->dp_pin == -1 && active_port->dm_pin == -1 ) {
        log_i( "USB#%d is disabled by user configuration", k );
      } else {
        log_e( "USB#%d (pins %lu %lu) has errors and will be disabled !", k, active_port->dp_pin, active_port->dm_pin );
      }
      continue;
    }

    #if defined DEBUG_ALL
      log_d("Port# PHY:%d LOG:%d => { DM:%d DP:%d in_mask:0x%02x base_pin:0x%02x dm_mask:0x%02x dp_mask:0x%02x ls_j_mask:0x%02x fs_j_mask:0x%02x in_offset:0x%02x }",
        active_port->port_index, active_port->bundle_index,
        active_port->dm_pin,      active_port->dp_pin,
        active_port->in_mask, active_port->base_pin,
        active_port->dm_mask, active_port->dp_mask,
        active_port->ls_j_mask,   active_port->fs_j_mask,
        active_port->in_offset
      );

      gpio_dump_io_configuration(stdout, ((1ull << active_port->dp_pin) | (1ull << active_port->dm_pin)));

      printf("READ_BOTH_PINS {DM:%d, DP:%d} = 0x%04x (initial state)\n", active_port->dm_pin, active_port->dp_pin, GPIOReadIn());
      setGPIOModeOutput();
      printf("READ_BOTH_PINS {DM:%d, DP:%d} = 0x%04x (after setting GPIO in output mode)\n", active_port->dm_pin, active_port->dp_pin, GPIOReadIn());
      setDMLowDPLow();
      setDMHighDPLow();
      setDMLowDPLow();
      setGPIOModeInput();
      printf("READ_BOTH_PINS {DM:%d, DP:%d} = 0x%04x (should be back to initial state or 0 if nothing connected)\n", active_port->dm_pin, active_port->dp_pin, GPIOReadIn());
    #endif

    // calibrate delay
    int  uTime = 254;
    int  dTime = 0;
    int tx_1bit_cpudelay_opt = 1;
    int tx_1bit_cpudelay = 1; // delay each bit transmit
    uint8_t last_nopticks = nopticks;

    // init first cpudelay before testing them all
    setCPUDelay( tx_1bit_cpudelay );
    float best_delay6 = usb_measure_6bit_duration_us( tx_1bit_cpudelay, cpucfg.freq_mhz );

    // we want 6 ticks every 4 microseconds
    const float target_6ticks_delay_us = 4.00f;
    for( int p = 0; p < 15; p++ ) {
      tx_1bit_cpudelay = (uTime+dTime)/2;
      setCPUDelay( tx_1bit_cpudelay );
      float delay6 = usb_measure_6bit_duration_us( tx_1bit_cpudelay, cpucfg.freq_mhz );
      if( fabsf( target_6ticks_delay_us - delay6 ) < fabsf( target_6ticks_delay_us - best_delay6 ) ) {
        best_delay6 = delay6;
        tx_1bit_cpudelay_opt = tx_1bit_cpudelay;
      }
      if( delay6 < target_6ticks_delay_us ) {
        dTime = tx_1bit_cpudelay;
      } else {
        uTime = tx_1bit_cpudelay;
      }
    }
    tx_1bit_cpudelay = tx_1bit_cpudelay_opt;

    float error_margin = (best_delay6 - target_6ticks_delay_us) / target_6ticks_delay_us * 100;

    if( error_margin > 5.0f ) { // not worth the hassle
      log_e("Error margin %f%% > 5%% on port %d, disabling\n", error_margin, k);
      active_port->is_enabled = 0;
      if( last_nopticks > 0 )
        setCPUDelay( last_nopticks ); // restore last known good value
      else
        nopticks = 0; // no good value so far
    } else {
      log_d("USB#%d calibration for {DM:%lu DP:%lu}: 1*cpuDelay=%d*nop, error margin=%f%%",
        k, active_port->dm_pin, active_port->dp_pin,
        tx_1bit_cpudelay,
        error_margin
      );
      setCPUDelay( tx_1bit_cpudelay );
      skip_calibration_set_delay = tx_1bit_cpudelay;
    }

  }

  return enabled_ports_count;
}



// HID LED Control
void usbSetFlags(uint8_t usb_num, uint8_t flags)
{
  usb_num = usb_num%NUM_USB;
  usb_ports[usb_num].pending_hid_leds =  flags;
}

// HID LED Control
uint8_t usbGetFlags(uint8_t usb_num)
{
  usb_num = usb_num%NUM_USB;
  return usb_ports[usb_num].active_hid_leds;
  return  0;
}

void usbNotifyOnChangeOnly( uint8_t usb_num, bool ignore_duplicates )
{
  usb_num = usb_num%NUM_USB;
  usb_ports[usb_num].ignore_duplicate_reports = ignore_duplicates;
}


#ifdef DEBUG_ALL

  #define MAX_CAP_COUNT 512

  bool ush_nrzi_debug_buffer_full = true; // public

  static uint32_t usb_host_loop_count = 0;
  // How many packets will get captured, adjust this if the device is short on memory
  // e.g. capturing complete boot and device detection may require ~256 packets
  static int usb_host_packets_count = 0;
  static int usb_host_max_packets_count = MAX_CAP_COUNT;
  static uint8_t capture_port_mask = 0;

  typedef struct {
    int portnum;
    int phy_cmd;
    int proto_state;
    int ack_count;
    int nack_count;
    uint16_t dbg_buf[20];
  } cmd_state_t;

  cmd_state_t cmd_states[MAX_CAP_COUNT];
  cmd_state_t cmd_states_copy[MAX_CAP_COUNT];

  int cmd_state_equals(cmd_state_t st1, cmd_state_t st2) {
    if(    st1.portnum != st2.portnum
      ||   st1.phy_cmd  != st2.phy_cmd
      || st1.proto_state != st2.proto_state
    ) return -1;
    for(int i=0; i<20; i++ )
      if( st1.dbg_buf[i] != st2.dbg_buf[i] ) return -1;
    return 1;
  }


  const char* deviceStateToString(int deviceState)
  {
    switch(deviceState)
    {
      case USH_PROTO_DISCONNECTED     : return "DISCONNECTED    "; break;
      case USH_PROTO_ATTACHED         : return "ATTACHED        "; break;
      case USH_PROTO_RESETBUS         : return "RESETBUS        "; break;
      case USH_PROTO_POST_RST_DELAY   : return "POST_RST_DELAY  "; break;
      case USH_PROTO_REQ_DEV_DESC     : return "REQ_DEV_DESC    "; break;
      case USH_PROTO_REQ_SET_ADDR     : return "REQ_SET_ADDR    "; break;
      case USH_PROTO_WAIT_ADDR_SETTLE : return "WAIT_ADDR_SETTLE"; break;
      case USH_PROTO_REQ_CFG_HDR      : return "REQ_CFG_HDR     "; break;
      case USH_PROTO_REQ_CFG_FULL     : return "REQ_CFG_FULL    "; break;
      case USH_PROTO_STORE_CFG_DESC   : return "STORE_CFG_DESC  "; break;
      case USH_PROTO_SET_CONFIG       : return "SET_CONFIG      "; break;
      case USH_PROTO_SET_IDLE         : return "SET_IDLE        "; break;
      case USH_PROTO_SET_REPORT       : return "SET_REPORT      "; break;
      case USH_PROTO_POLL_EP1         : return "POLL_EP1        "; break;
      case USH_PROTO_READEP1_POLLEP2  : return "READEP1_POLLEP2 "; break;
      case USH_PROTO_READ_EP2         : return "READ_EP2        "; break;
      case USH_PROTO_CHECK_ALIVE      : return "CHECK_ALIVE     "; break;

    }
    static char default_state[18] = {0};
    snprintf(default_state, 17, "%16d", deviceState);
    return default_state;
  }

  const char* callbackCmdToString(int callbackCmd)
  {
    switch( callbackCmd )
    {
      case USB_PHY_SENSE_LINES         :  return "SENSE_LINES         "; break;
      case USB_PHY_RESET_START         :  return "USB_PHY_RESET_START "; break;
      case USB_PHY_WAIT_SILENT         :  return "WAIT_SILENT         "; break;
      case USB_PHY_DRIVE_J_STATE       :  return "DRIVE_J_STATE       "; break;
      case USB_PHY_KEEPALIVE           :  return "KEEPALIVE           "; break;
      case USB_PHY_IN_POLL_DATA        :  return "IN_POLL_DATA        "; break;
      case USB_PHY_IN_POLL_ACK         :  return "IN_POLL_ACK         "; break;
      case USB_PHY_CTRL_OUT_SETUP      :  return "CTRL_OUT_SETUP      "; break;
      case USB_PHY_CTRL_OUT_DATA_STATUS:  return "CTRL_OUT_DATA_STATUS"; break;

      // case USB_PHY_CTRL_OUT_DATA       :  return "CTRL_OUT_DATA       "; break;
      // case USB_PHY_CTRL_OUT_STATUS     :  return "CTRL_OUT_STATUS     "; break;

      case USB_PHY_CTRL_IN_SETUP       :  return "CTRL_IN_SETUP       "; break;
      case USB_PHY_CTRL_IN_DATA        :  return "CTRL_IN_DATA        "; break;
      case USB_PHY_CTRL_IN_DATA_ACK    :  return "CTRL_IN_DATA_ACK    "; break;
      case USB_PHY_CTRL_IN_STATUS      :  return "CTRL_IN_STATUS      "; break;
      case USB_PHY_WAIT_KEEPALIVE      :  return "WAIT_KEEPALIVE      "; break;
    }
    return "CB_?????";
  }


  void ush_print_debug_state(cmd_state_t state, int packetnum, int repeat)
  {
    printf("USB%d pkt:%3d Ack:%2d Nack:%2d phy_cmd:%s proto_state:%s ",
      state.portnum, packetnum,
      state.ack_count, state.nack_count, callbackCmdToString(state.phy_cmd), deviceStateToString(state.proto_state)
    );

    for( int k = 0; k < 20; k++ ) {
      printf("%04x ", state.dbg_buf[k]);
    }

    if( repeat > 0 ) {
      printf("(repeated %d times)", repeat);
    }

    printf("\n");
  }


  void ush_print_capture()
  {
    log_d("Start debug: %d items after %d host loops", usb_host_packets_count, usb_host_loop_count);

    cmd_state_t cmd_last_state;
    int last_state_repeat = 0;
    for(int i = 0; i < usb_host_packets_count; i++ ) {
      cmd_state_t cmd_state = cmd_states[i];
      if( i > 0 ) {
        if( cmd_state_equals( cmd_state, cmd_last_state ) == 1 ) {
          last_state_repeat++;
          goto _next; // skip printing
        }
      }

      if( last_state_repeat > 0 ) {
        ush_print_debug_state(cmd_last_state, i, last_state_repeat);
        last_state_repeat = 0;
      }

      ush_print_debug_state(cmd_state, i, 0);

      _next:

      cmd_last_state = cmd_state;
    }

    if( last_state_repeat > 0 )
      ush_print_debug_state(cmd_last_state, usb_host_packets_count-1, last_state_repeat);
    log_d("End debug");

    // re-arm capture
    usb_host_packets_count = 0;
    ush_nrzi_debug_buffer_full = false;
  }


  void ush_capture_state(uint8_t usb_num)
  {
    if( ush_nrzi_debug_buffer_full )
      return;
    // only capture masked ports
    if( (( 1ull << active_port->port_index ) & capture_port_mask)!=capture_port_mask )
      return;

    if( usb_host_packets_count >= usb_host_max_packets_count ) {
      ush_nrzi_debug_buffer_full = true;
      return;
    }

    cmd_states[usb_host_packets_count] = (cmd_state_t){
      .portnum     = usb_num,
      .phy_cmd     = active_port->phy_cmd,
      .proto_state = active_port->proto_state,
      .ack_count   = active_port->ack_count,
      .nack_count  = active_port->nack_count,
      .dbg_buf     = {0}
    };
    for( int i = 0; i < 20; i++ ) { // copy some bytes from the debug buffer
      cmd_states[usb_host_packets_count].dbg_buf[i] = nrzi_debug_buff[i];
    }
    usb_host_packets_count++;
  }



  void ush_set_max_cap_count( uint16_t max )
  {
    if( usb_host_max_packets_count > 0 && usb_host_max_packets_count <= MAX_CAP_COUNT )
      usb_host_max_packets_count = max;
  }

  void ush_set_capture_port( uint8_t port_mask )
  {
    capture_port_mask = port_mask;
  }


  void ush_reset_capture()
  {
    usb_host_loop_count = 0;
    ush_nrzi_debug_buffer_full = false;
  }

#endif


portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
// USB Host loop: invoked from a 1MHz/1ms alarm callback
// Returns true when a HID report, descriptor or plug/unplug event was queued
bool IRAM_ATTR usb_host_loop()
{
  bool task_awoken = false;
  bool event_detected = false;
  for( int k = 0; k < NUM_USB; k++ ) {

    if( !usb_ports[k].is_enabled )
      continue;

    active_port = &usb_ports[k];

    portENTER_CRITICAL(&mux);
    usb_phy_bus_fsm(); // USB Device State Machine (Enumeration & Power)
    if( usb_proto_enum_fsm() ) // Physical Layer & Packet State Machine (LS / FS)
      task_awoken = true; // task_awoken = true if a HID report was queued
    portEXIT_CRITICAL(&mux);

    if( active_port->proto_state == USH_PROTO_SET_CONFIG || active_port->is_connected != active_port->was_connected ) {
      event_detected = true;
    }

    #ifdef DEBUG_ALL // capture states/acks/nacks + buff sample (also slows down the loop, so expect glitches)
      ush_capture_state(k);
      usb_host_loop_count++;
    #endif

  }

  if( event_detected ) {
    for( int k = 0; k < NUM_USB; k++ ) {
      if( !usb_ports[k].is_enabled )
        continue;
      if( usb_ports[k].proto_state == USH_PROTO_SET_CONFIG ) { // new descriptors ready to be parsed
        if( xQueueSendDiscoverEvent( k ) )
          task_awoken = true;
      }
      if( usb_ports[k].is_connected != usb_ports[k].was_connected ) { // plug/unplug event
        if( xQueueSendPlugEvent( k, usb_ports[k].is_connected ) )
          task_awoken = true;
        usb_ports[k].was_connected = usb_ports[k].is_connected;
      }
    }
  }

  return task_awoken;
}


// HID loop: called from main task loop.
// Triggers descriptors and device mount/unmount callbacks

void IRAM_ATTR ush_get_descriptors( uint8_t portNum, tusb_desc_device_t** dev, uint8_t** buf, size_t*buf_len )
{
  // port->raw_desc_buf, port->raw_desc_len
  sUsbCont_t* port = &usb_ports[portNum%NUM_USB];

  if(!port->is_enabled)
    return;

  if( port->desc_parse_flags == 0 ) { // no descriptor yet, maybe a connect or disconnect event?
    if( !port->is_connected ) { // shouldn't happen unless enumeration storm occured, better fail fast
      if( port->was_connected ) {
        port->was_connected = false;
      }
      return;
    }
  }

  if( port->desc_parse_flags & 1 ) { // device detected?
    port->desc_parse_flags &= ~1ull;
    *dev = (tusb_desc_device_t *)&port->device_desc;
  }

  if( port->desc_parse_flags & 2 ) { // packet is a descriptor, forward to 4
    port->desc_parse_flags &= ~(uint32_t)2;
  }

  if( port->desc_parse_flags & 4 ) { // packet is a descriptor

    port->desc_parse_flags &= ~(uint32_t)4;

    int cfg_num   = 0;
    int iface_num = 0;
    int hid_num   = 0;
    int pos       = 0;

    port->endpoint_count = 0; // reset count before enumeration

    while( pos < port->raw_desc_len - 2 ) {

      uint8_t len  = port->raw_desc_buf[pos];
      uint8_t type = port->raw_desc_buf[pos+1];

      if( len == 0 ) {
        pos = port->raw_desc_len;
      }

      if( pos + len <= port->raw_desc_len ) {
        if( type == 0x2 ) { // Config Descriptor
          cfg_num++;
        } else if( type == 0x4 ) { // Interface Descriptor
          iface_num++;
          tusb_desc_interface_t* intf_desc = (tusb_desc_interface_t*)&port->raw_desc_buf[pos];
          // store the keyboard interface number for numlock/capslock/etc led toggle
          if( intf_desc->bInterfaceClass == 0x03 && intf_desc->bInterfaceProtocol == 0x01 ) { // interface is HID and protocol is keyboard
            port->leds_iface_num = intf_desc->bInterfaceNumber;
            // TODO: setup user prefs (e.g. set numlock on or restore known state automatically)
          }
        } else if( type == 0x21 ) { // iInterface (HID Device Descriptor)
          hid_num++;
        } else if(type == 0x5) { // EndPoint Descriptor
          port->endpoint_count++;
        }
      }
      pos += len;
    }

    if( cfg_num > 0 ) {
      *buf = (uint8_t*)&port->raw_desc_buf[0];
      *buf_len = port->raw_desc_len;
    }
    // all descriptors parsed, report cfg_num, iface_num, hid_num and port->endpoint_count along with port->raw_desc_buf and port->raw_desc_len
  }
}



