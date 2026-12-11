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
     - Enable `#define USE_DEDIC_GPIO` branch to test experimental dedic_gpio* support (i.e. with any ESP32 model except the classic)
     - Fixed occasional enumeration storms by moving descriptor callbacks outside the state machine
     - Added more IRAM_ATTR and DRAM_ATTR markers
     - Now using ISR logic to queue USB messages
     - Better distinction between plug/unplug, device detection and communication
     - Enable gpio glitch filter when available

\*/


#define T_START      0b00000001
#define T_ACK        0b01001011
#define T_NACK       0b01011010
#define T_SOF        0b10100101
#define T_SETUP      0b10110100
#define T_DATA0      0b11000011
#define T_DATA1      0b11010010
#define T_DATA2      0b11100001
#define T_OUT        0b10000111
#define T_IN         0b10010110

#define T_ERR        0b00111100
#define T_PRE        0b00111100
#define T_NYET       0b01101001
#define T_STALL      0b01111000

// local non std
#define T_NEED_ACK   0b01111011
#define T_CHK_ERR    0b01111111

#define USB_LS_K  0
#define USB_LS_J  1
#define USB_LS_S  2

//most counters- uint_8t :  so  prevents overflow...

#define DEF_BUFF_SIZE 0x100

// somethins short like ACK
#define SHORT_NO_DATA 36
#define SHORT_NO_DATA_HALF 18   // SHORT_NO_DATA/2
#define SHORT_NO_DATA_QUARTER 9 // SHORT_NO_DATA/4

bool hid_device_connected = false;

int tx_1bit_cpudelay         = 110;  // delay each bit transmit
int rx_clk_delay_factor      = 25;   // received time factor delta clocks* rx_clk_delay_factor/rx_clk_delay_range
int rx_timeout               = 64;   // receive time out no activity on bus
const int rx_clk_delay_range = 1024;


#if defined DEBUG_ALL
  #pragma GCC diagnostic ignored "-Wformat"
#endif

// some syntax sweetener
#define USH_STATIC static inline __attribute__((always_inline))


typedef struct
{
  uint8_t cmd;
  uint8_t addr;
  uint8_t eop;

  uint8_t  dataCmd;
  uint8_t  bmReqType;
  uint8_t  bmReq;
  uint16_t wVal;
  uint16_t wIdx;
  uint16_t wLen;
} Req;



enum DeviceState
{
  NOT_ATTACHED,
  ATTACHED,
  POWERED,
  DEFAULT,
  SET_ADDRESS,
  PARSE_CONFIG, // get descriptor (device)
  PARSE_CONFIG1,
  PARSE_CONFIG2,
  PARSE_CONFIG3,
  POST_ATTACHED,

  // RESET_COMPLETE,
  // POWERED_COMPLETE,
  // DEFAULT_COMPL,

  DEV_CONFIG,
  IFACE_CONFIG,
  SET_FLAGS,
  RX_READY,
  MSG_IFACE0,
  MSG_IFACE1,
  GO_SETFLAGS,

};



enum CallbackCmd
{
  CB_CHECK,
  CB_RESET,
  CB_WAIT0,
  CB_POWER,
  CB_TICK,
  CB_2,
  CB_2Ack,
  CB_3,
  CB_4,
  CB_5,
  CB_6,
  CB_7,
  CB_8,
  CB_9,
  CB_WAIT1
};


#ifdef DEBUG_ALL

  const char* deviceStateToString(int deviceState)
  {
    switch(deviceState)
    {
      case NOT_ATTACHED    : return "NOT_ATTACHED    "; break;
      case ATTACHED        : return "ATTACHED        "; break;
      case POWERED         : return "POWERED         "; break;
      case DEFAULT         : return "DEFAULT         "; break;
      case SET_ADDRESS     : return "SET_ADDRESS     "; break;
      case PARSE_CONFIG    : return "PARSE_CONFIG    "; break;
      case PARSE_CONFIG1   : return "PARSE_CONFIG1   "; break;
      case PARSE_CONFIG2   : return "PARSE_CONFIG2   "; break;
      case PARSE_CONFIG3   : return "PARSE_CONFIG3   "; break;
      case POST_ATTACHED   : return "POST_ATTACHED   "; break;

      // case RESET_COMPLETE  : return "RESET_COMPLETE  "; break;
      // case POWERED_COMPLETE: return "POWERED_COMPLETE"; break;
      // case DEFAULT_COMPL   : return "DEFAULT_COMPL   "; break;

      case DEV_CONFIG      : return "DEV_CONFIG      "; break;
      case IFACE_CONFIG    : return "IFACE_CONFIG    "; break;
      case SET_FLAGS       : return "SET_FLAGS       "; break;
      case RX_READY        : return "RX_READY        "; break;
      case MSG_IFACE0      : return "MSG_IFACE0      "; break;
      case MSG_IFACE1      : return "MSG_IFACE1      "; break;
      case GO_SETFLAGS     : return "GO_SETFLAGS     "; break;

    }
    static char default_state[18] = {0};
    snprintf(default_state, 17, "%16d", deviceState);
    return default_state;
  }

  const char* callbackCmdToString(int callbackCmd)
  {
    switch( callbackCmd )
    {
      case CB_CHECK: return "CB_CHECK"; break;
      case CB_RESET: return "CB_RESET"; break;
      case CB_WAIT0: return "CB_WAIT0"; break;
      case CB_POWER: return "CB_POWER"; break;
      case CB_TICK : return "CB_TICK "; break;
      case CB_2    : return "CB_2    "; break;
      case CB_2Ack : return "CB_2Ack "; break;
      case CB_3    : return "CB_3    "; break;
      case CB_4    : return "CB_4    "; break;
      case CB_5    : return "CB_5    "; break;
      case CB_6    : return "CB_6    "; break;
      case CB_7    : return "CB_7    "; break;
      case CB_8    : return "CB_8    "; break;
      case CB_9    : return "CB_9    "; break;
      case CB_WAIT1: return "CB_WAIT1"; break;
    }
    return "CB_?????";
  }

#endif


//Req rq;
typedef struct
{
  int enabled;
  int selfNum;
  int bundleNum;
  int edpCnt;
  int cnt;

  bool is_connected;
  bool was_connected;

  uint8_t flags_new;
  uint8_t flags;

  gpio_num_t DP;
  gpio_num_t DM;

  #if defined HAS_GPIO_FILTER
    gpio_glitch_filter_handle_t dp_filter;
    gpio_glitch_filter_handle_t dm_filter;
  #endif

  uint32_t pinOffset;

  int min_pin;
  uint32_t in_mask;   // RD_MASK
  uint32_t in_offset; // RD_SHIFT
  uint32_t out_ll_mask;
  uint32_t dm_mask;
  uint32_t dp_mask;

  uint16_t m_one;
  uint16_t p_one;


  volatile enum CallbackCmd cb_cmd;
  volatile enum DeviceState fsm_state;
  volatile uint16_t wires_last_state;

  sDevDesc devDesc;
  sCfgDesc configDesc;

  Req rq;

  int nacks;
  int acks;

  uint8_t desc_buf[DEF_BUFF_SIZE]; // 256 bytes
  uint8_t desc_buf_len;

  volatile int bComplete;
  volatile int in_data_flip_flop;

  int cmd_timeout;

  uint32_t ufPrintDesc;
  int max_report_errors;

  uint8_t acc_decoded_resp[DEF_BUFF_SIZE];
  uint8_t acc_decoded_resp_counter;

  int rx_bytes_needed;
  int txL1Bytes;
  uint8_t txL1[DEF_BUFF_SIZE];

} sUsbCont_t;


typedef enum { WRITE_LOW=0, WRITE_HIGH=1 } usb_ops_t;
const usb_ops_t usb_ops[4][2] =
{
  { WRITE_LOW,  WRITE_HIGH },
  { WRITE_HIGH, WRITE_LOW },
  { WRITE_LOW,  WRITE_LOW },
  { WRITE_LOW,  WRITE_LOW }
};


sUsbCont_t * current;
sUsbCont_t usb_ports[NUM_USB];

// temporary used inside lowlevel
volatile uint8_t rx_buf_bytes_cnt; // NRZI buffer
DRAM_ATTR uint16_t rx_buf[DEF_BUFF_SIZE];

volatile uint8_t tx_bits_buf_store_cnt;
//uint8_t tx_bits_buf_store[DEF_BUFF_SIZE];
uint8_t* tx_bits_buf_store = (uint8_t*)&rx_buf[0];

volatile uint8_t tx_buf_cnt;
DRAM_ATTR uint8_t tx_buf[DEF_BUFF_SIZE];

volatile uint8_t decoded_rx_buf_head;
volatile uint8_t decoded_rx_buf_tail;
DRAM_ATTR uint8_t decoded_rx_buf[DEF_BUFF_SIZE];
// end temporary used inside lowlevel


// message queue sender
bool IRAM_ATTR nullQueueSendMsg(const ush_q_msg_t*) { return false; }
bool (*xQueueSendMsg)(const ush_q_msg_t* msg) = nullQueueSendMsg;
bool IRAM_ATTR xQueueSendMsgRef(const ush_q_msg_t msg) { return xQueueSendMsg(&msg); }

void ush_set_queue_sender( ush_xqueue_sender_t onUSHMsgCb ) { xQueueSendMsg = onUSHMsgCb ; }

bool IRAM_ATTR xQueueSendHIDMsg( sUsbCont_t* port, int ifaceCount, int ifaceId )
{
  static ush_q_msg_t msgStore[4] = { {0}, {0}, {0}, {0} };
  static sHIDMsg hidMsgStore[4]  = { {0}, {0}, {0}, {0} };

  ush_q_msg_t *msg = &msgStore[port->selfNum];
  sHIDMsg *hidMsg  = &hidMsgStore[port->selfNum];

  *hidMsg = (sHIDMsg){
    .src  = ifaceId,
    .len  = port->acc_decoded_resp_counter,
    .data = {0}
  };

  memcpy( hidMsg->data, port->acc_decoded_resp, hidMsg->len<64?hidMsg->len:64  );

  *msg = (ush_q_msg_t){
    .port    = port->selfNum,
    .type    = USH_HID_MSG,
    .intfCnt = ifaceCount,
    .epdCnt  = port->edpCnt,
    .hidMsg  = hidMsg
  };

  return xQueueSendMsg(msg);
}


// led blinker
void IRAM_ATTR (*onLedBlinkCb)(int on_off) = NULL;
void ush_set_on_led_blink_cb( onledblinkcb_t cb ) { onLedBlinkCb = cb; }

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
  void setDelay(uint8_t ticks)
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
    setDelay( ticks );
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

  static void IRAM_ATTR (*delayCyclesPtr)() = NULL;

  USH_STATIC void setDelay(uint8_t ticks)
  {
    delayCyclesPtr = delayCycles;
  }

  void setCPUDelay(uint8_t ticks)
  {
    setDelay( ticks );
    cpuDelay = delayCyclesPtr;
    nopticks = ticks;
  }

#endif



uint8_t IRAM_ATTR reverse_uint8(uint8_t j)
{
  uint8_t res = 0;
  for( int i = 0; i < 8; i++ ) {
    res <<= 1;
    res |= (j >> i) & 1;
  }
  return res;
}


uint16_t IRAM_ATTR reverse_uint16(uint16_t j)
{
  uint16_t res = 0;
  for( int i = 0; i < 16; i++ ) {
    res <<= 1;
    res |= (j >> i) & 1;
  }
  return res;
}


void xor_swap_uint32(uint32_t *x, uint32_t *y)
{
  if(x == y) return;
  *x ^= *y;
  *y ^= *x;
  *x ^= *y;
}

void xor_swap_uint16(uint16_t *x, uint16_t *y)
{
  if(x == y) return;
  *x ^= *y;
  *y ^= *x;
  *x ^= *y;
}


/**********************************************************************/

#if CONFIG_IDF_TARGET_ESP32 || CONFIG_IDF_TARGET_ESP32S2 || CONFIG_IDF_TARGET_ESP32S3 // more than 31 pins, same GPIO layout

  #define GPIO_IN  GPIO.in
  #define GPIO_IN1 GPIO.in1.val
  #define GPIO_WRITE_LOW GPIO.out_w1tc
  #define GPIO_WRITE_LOW1 GPIO.out1_w1tc.val
  #define GPIO_WRITE_HIGH  GPIO.out_w1ts
  #define GPIO_WRITE_HIGH1 GPIO.out1_w1ts.val
  #define GPIO_DMODE_INPUT GPIO.enable_w1tc
  #define GPIO_DMODE_INPUT1 GPIO.enable1_w1tc.val
  #define GPIO_DMODE_OUTPUT  GPIO.enable_w1ts
  #define GPIO_DMODE_OUTPUT1 GPIO.enable1_w1ts.val

#elif CONFIG_IDF_TARGET_ESP32P4

  #define GPIO_IN  GPIO.in.val
  #define GPIO_IN1 GPIO.in1.val
  #define GPIO_WRITE_LOW GPIO.out_w1tc.val
  #define GPIO_WRITE_LOW1 GPIO.out1_w1tc.val
  #define GPIO_WRITE_HIGH  GPIO.out_w1ts.val
  #define GPIO_WRITE_HIGH1 GPIO.out1_w1ts.val
  #define GPIO_DMODE_INPUT GPIO.enable_w1tc.val
  #define GPIO_DMODE_INPUT1 GPIO.enable1_w1tc.val
  #define GPIO_DMODE_OUTPUT  GPIO.enable_w1ts.val
  #define GPIO_DMODE_OUTPUT1 GPIO.enable1_w1ts.val

#elif CONFIG_IDF_TARGET_ESP32C3 // only one gpio bank

  #define GPIO_IN  GPIO.in.val
  #define GPIO_WRITE_LOW GPIO.out_w1tc.val
  #define GPIO_WRITE_HIGH  GPIO.out_w1ts.val
  #define GPIO_DMODE_INPUT GPIO.enable_w1tc.val
  #define GPIO_DMODE_OUTPUT  GPIO.enable_w1ts.val

#else

  #error "GPIO Isn't mapped for this device"

#endif


#if defined USE_DEDIC_GPIO

/*\

  NOTE: Dedicated gpio is only being researched because direct GPIO access from this library is broken with esp-idf 6.x except for ESP32 classic.

             ------------------------------
            |   idf v5.x   |    idf v6.x   |
            |--------------+---------------|
            | GPIO | dedic |  GPIO | dedic |
   ---------+------+-------+-------+-------|
  | ESP32   |  ✓   |  n/a  |   ✓   |  n/a  |
  | ESP32S3 |  ✓   |   ✗   |   ✓   |   ✗   |
  | ESP32P4 |  ✗   |   ✗   |   ✗   |   ✗   |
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
      if( usb_ports[i].enabled ) {
        if( usb_ports[i].DM < 0 || usb_ports[i].DP < 0 ) {
          usb_ports[i].enabled = false;
          continue;
        }
        bundle_pins[pins_count]   = usb_ports[i].DM;
        bundle_pins[pins_count+1] = usb_ports[i].DP;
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

    // precompute the out_ll_mask for each port
    for( int i = 0; i < NUM_USB; i++ ) {
      if( usb_ports[i].enabled ) {
        usb_ports[i].out_ll_mask = usb_ports[i].in_mask << usb_bundle_out_offset;
      }
    }

    log_d("Bundle { in_offset: %lu, out_offset: %lu, in_mask: 0x%x, out_mask: 0x%x }", usb_bundle_in_offset, usb_bundle_out_offset, usb_bundle_in_mask, usb_bundle_out_mask);
  }



  USH_STATIC IRAM_ATTR void ush_write_ll_dm_dp(sUsbCont_t* usb_port, uint32_t dm_value, uint32_t dp_value)
  {
    uint32_t bundle_sub_val = ( (dm_value==WRITE_HIGH ? usb_port->dm_mask : 0) | (dp_value==WRITE_HIGH ? usb_port->dp_mask : 0) );
    dedic_gpio_cpu_ll_write_mask(usb_port->out_ll_mask, bundle_sub_val << usb_bundle_out_offset);
  }


  // Assign indexed pins masks for dedic_gpio_*
  // TODO: Fix this?
  USH_STATIC int setDedicGPIOMasks(sUsbCont_t* usb_port)
  {
    static int active_port_idx = 0;
    if( usb_port->DP == -1 || usb_port->DM == -1 ) {
      log_e("Bad pinout on port %d", usb_port->selfNum);
      return -1;
    }

    uint32_t dm_pin_index = active_port_idx*2; // DM pin absolute index (in_offset) for this port in the bundle [0...6]
    uint32_t dp_pin_index = dm_pin_index + 1;

    usb_port->pinOffset = 0;
    usb_port->bundleNum = active_port_idx;
    usb_port->min_pin   = dm_pin_index; // with dedic_gpio the first pin is always DM
    usb_port->dm_mask   = 1ull << dm_pin_index;
    usb_port->dp_mask   = 1ull << dp_pin_index;
    usb_port->in_mask   = ( usb_port->dm_mask | usb_port->dp_mask );
    usb_port->in_offset = active_port_idx*2;
    usb_port->m_one     = 1ull << (dm_pin_index - usb_port->min_pin);
    usb_port->p_one     = 1ull << (dp_pin_index - usb_port->min_pin);

    return active_port_idx++;
  }

#endif // defined USE_DEDIC_GPIO



USH_STATIC int setGPIOMasks(sUsbCont_t* usb_port)
{
  static int active_port_idx = 0;

  if( usb_port->DP == -1 || usb_port->DM == -1 ) {
    log_e("Bad pinout on port %d", usb_port->selfNum);
    return -1;
  }
  usb_port->pinOffset = usb_port->DP >= 32 ? 32 : 0;
  usb_port->bundleNum = active_port_idx;
  usb_port->min_pin   = (usb_port->DP < usb_port->DM) ? usb_port->DP : usb_port->DM;
  usb_port->dm_mask   = 1ull << (usb_port->DM - usb_port->pinOffset);
  usb_port->dp_mask   = 1ull << (usb_port->DP - usb_port->pinOffset);
  usb_port->in_mask   = ( usb_port->dm_mask | usb_port->dp_mask );
  usb_port->in_offset = usb_port->min_pin - usb_port->pinOffset;
  usb_port->m_one     = 1ull << (usb_port->DM - usb_port->min_pin);
  usb_port->p_one     = 1ull << (usb_port->DP - usb_port->min_pin);

  return active_port_idx++;
}


USH_STATIC IRAM_ATTR void ush_write_op(const usb_ops_t op, uint32_t pin, uint32_t shifted_val)
{
  switch(op)
  {
    case WRITE_HIGH:
      if( pin < 32 )
        GPIO_WRITE_HIGH = shifted_val;
      #if SOC_GPIO_PIN_COUNT > 31
      else if( pin < SOC_GPIO_PIN_COUNT )
        GPIO_WRITE_HIGH1 = shifted_val;
      #endif
    break;
    case WRITE_LOW:
      if( pin < 32 )
        GPIO_WRITE_LOW = shifted_val;
      #if SOC_GPIO_PIN_COUNT > 31
      else if( pin < SOC_GPIO_PIN_COUNT )
        GPIO_WRITE_LOW1 = shifted_val;
      #endif
    break;
    default: printf("Bad ops id: %d\n", op);
  }
}


USH_STATIC IRAM_ATTR void ush_write_ops(sUsbCont_t* usb_port, int opid)
{
  if(opid<0 || opid>3) {
    printf("Bad op id: %d\n", opid);
    return;
  }
  #if defined USE_DEDIC_GPIO
    ush_write_ll_dm_dp(usb_port, usb_ops[opid][0], usb_ops[opid][1]);
  #else
    ush_write_op(usb_ops[opid][0], usb_port->DM, 1ull << usb_port->DM/*usb_port->dm_mask*/);
    ush_write_op(usb_ops[opid][1], usb_port->DP, 1ull << usb_port->DP/*usb_port->dp_mask*/);
  #endif
}


USH_STATIC IRAM_ATTR void GPIOWriteLow(uint32_t pin)
{
  if( pin < 32 )
    GPIO_WRITE_LOW = (1ull << pin);
  #if SOC_GPIO_PIN_COUNT > 31
  else if( pin < SOC_GPIO_PIN_COUNT )
    GPIO_WRITE_LOW1 = (1ull << (pin - 32));
  #endif
}


USH_STATIC IRAM_ATTR void GPIOWriteHigh(uint32_t pin)
{
  if( pin < 32 )
    GPIO_WRITE_HIGH = (1ull << pin);
  #if SOC_GPIO_PIN_COUNT > 31
  else if( pin < SOC_GPIO_PIN_COUNT )
    GPIO_WRITE_HIGH1 = (1ull << (pin - 32));
  #endif
}


USH_STATIC IRAM_ATTR void setDMHighDPLow() // when in output mode
{
  #if defined USE_DEDIC_GPIO // TODO: Fix this
    ush_write_ll_dm_dp(current, 1, 0);
  #else
    GPIOWriteHigh(current->DM);
    GPIOWriteLow(current->DP);
  #endif
}


USH_STATIC IRAM_ATTR void setDMLowDPLow() // when in output mode
{
  #if defined USE_DEDIC_GPIO // TODO: Fix this
    ush_write_ll_dm_dp(current, 0, 0);
  #else
    GPIOWriteLow(current->DM);
    GPIOWriteLow(current->DP);
  #endif
}


USH_STATIC IRAM_ATTR void setGPIOModeInput()
{
  // #if defined USE_DEDIC_GPIO
  //   // although 2x slower than the #else branch, this doesn't need "if(pin<32)" logic
  //   gpio_ll_input_enable(&GPIO, current->DP);
  //   gpio_ll_input_enable(&GPIO, current->DM);
  //   gpio_ll_output_disable(&GPIO, current->DP);
  //   gpio_ll_output_disable(&GPIO, current->DM);
  // #else
    PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[current->DP]);
    PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[current->DM]);
    if( current->DP < 32 && current->DM < 32 )
      GPIO_DMODE_INPUT = /*current->in_mask; //*/ (1ull << current->DP) | (1ull << current->DM);
    #if SOC_GPIO_PIN_COUNT > 31
    else if( current->DP < SOC_GPIO_PIN_COUNT && current->DM < SOC_GPIO_PIN_COUNT )
      GPIO_DMODE_INPUT1 = /*current->in_mask;//*/ (1ull << (current->DP - 32)) | (1ull << (current->DM - 32));
    #endif
  // #endif
}


USH_STATIC IRAM_ATTR void setGPIOModeOutput()
{
  // #if defined USE_DEDIC_GPIO
  //   // although 2x slower than the #else branch, this doesn't need "if(pin<32)" logic
  //   gpio_ll_output_enable(&GPIO, current->DP);
  //   gpio_ll_output_enable(&GPIO, current->DM);
  //   gpio_ll_input_disable(&GPIO, current->DP);
  //   gpio_ll_input_disable(&GPIO, current->DM);
  // #else
    if( current->DP < 32 && current->DM <32 )
      GPIO_DMODE_OUTPUT = /*current->in_mask;//*/ (1ull << (current->DP)) | (1ull << (current->DM));
    #if SOC_GPIO_PIN_COUNT > 31
    else if( current->DP < SOC_GPIO_PIN_COUNT && current->DM < SOC_GPIO_PIN_COUNT )
      GPIO_DMODE_OUTPUT1 = /*current->in_mask;//*/ (1ull << (current->DP - 32)) | (1ull << (current->DM - 32));
    #endif
    PIN_INPUT_DISABLE(GPIO_PIN_MUX_REG[current->DP]);
    PIN_INPUT_DISABLE(GPIO_PIN_MUX_REG[current->DM]);
  // #endif
}


USH_STATIC IRAM_ATTR uint32_t GPIOReadIn()
{
  #if defined USE_DEDIC_GPIO // TODO: Fix this
    uint32_t raw_in = dedic_gpio_cpu_ll_read_in();
    // Shift down to align with the bundle and mask out the other pins
    uint32_t dm_dp_val = (raw_in >> usb_bundle_in_offset) & current->in_mask;
    return (( dm_dp_val << 8 ) >> current->in_offset);
  #else
    #if SOC_GPIO_PIN_COUNT > 31
    if( current->pinOffset > 0 )
      return ( ((GPIO_IN1 & current->in_mask) << 8) >> current->in_offset );
    else
    #endif
      return ( ((GPIO_IN & current->in_mask) << 8) >> current->in_offset );
  #endif
}




/**********************************************************************/




void IRAM_ATTR reset_tx_buf_count()
{
  tx_buf_cnt = 0;
}


void IRAM_ATTR decoded_rx_buf_clear()
{
  decoded_rx_buf_tail = decoded_rx_buf_head;
}


void IRAM_ATTR decoded_rx_buf_put(uint8_t val)
{
  decoded_rx_buf[decoded_rx_buf_head] = val;
  decoded_rx_buf_head++;
}


uint8_t IRAM_ATTR decoded_rx_buf_get()
{
  return decoded_rx_buf[decoded_rx_buf_tail++];
}


uint8_t IRAM_ATTR decoded_rx_buf_size()
{
  return (uint8_t )(decoded_rx_buf_head-decoded_rx_buf_tail);
}


uint8_t IRAM_ATTR tx_buf_store_crc5()
{
  const uint8_t crcb = 0b00101;
  uint8_t rem = 0b11111;

  for (int k = 16; k < tx_bits_buf_store_cnt; k++) {
    // Creates 0xFF if XOR result is 1, or 0x00 if XOR result is 0 (zero branches)
    uint8_t mask = -(((rem >> 4) ^ tx_bits_buf_store[k]) & 1);
    rem = ((rem << 1) ^ (crcb & mask)) & 0b11111;
  }
  return (~rem) & 0b11111;
}

uint32_t IRAM_ATTR tx_buf_store_crc16()
{
  const uint32_t crcb = 0x8005; // 0b1000000000000101
  uint32_t rem = 0xFFFF;        // 0b1111111111111111

  for (int k = 16; k < tx_bits_buf_store_cnt; k++) {
    // Creates 0xFFFFFFFF if XOR result is 1, or 0x00000000 if 0 (zero branches)
    uint32_t mask = -(((rem >> 15) ^ tx_bits_buf_store[k]) & 1);
    rem = ((rem << 1) ^ (crcb & mask)) & 0xFFFF;
  }
  return (~rem) & 0xFFFF;
}



void IRAM_ATTR tx_buf_store_push_bit(int bit)
{
  tx_bits_buf_store[tx_bits_buf_store_cnt++] = bit;
}


void IRAM_ATTR tx_buf_store_push_msb(uint16_t msg, int N)
{
  for( int k=0; k < N; k++ ) {
    tx_buf_store_push_bit( msg & (1 << (N - 1 - k)) ? 1 : 0 );
  }
}


void IRAM_ATTR tx_buf_store_push_lsb(uint16_t msg, int N)
{
  for( int k=0; k < N; k++ ) {
    tx_buf_store_push_bit( msg & (1 << (k)) ? 1 : 0 );
  }
}


void IRAM_ATTR tx_buf_repack()
{
  int last = USB_LS_J;
  int cntOnes = 0;
  tx_buf[tx_buf_cnt++] = USB_LS_J;
  for( int k=0; k < tx_bits_buf_store_cnt; k++ ) {
    if( tx_bits_buf_store[k] == 0 ) {
      if( last == USB_LS_J || last == USB_LS_S ) {
        last = USB_LS_K;
      } else {
        last = USB_LS_J;
      }
      cntOnes = 0;
    } else if( tx_bits_buf_store[k] == 1 ) {
      cntOnes++;
      if( cntOnes == 6 ) {
        tx_buf[tx_buf_cnt] = last;
        tx_buf_cnt++;
        if( last == USB_LS_J ) {
          last = USB_LS_K;
        } else {
          last = USB_LS_J;
        }
        cntOnes = 0;
      }
      if( last == USB_LS_S ) {
        last = USB_LS_J;
      }
    }
    tx_buf[tx_buf_cnt++] = last;
  }

  tx_buf[tx_buf_cnt++] = USB_LS_S;
  tx_buf[tx_buf_cnt++] = USB_LS_S;

  tx_buf[tx_buf_cnt++] = USB_LS_J;
  tx_buf[tx_buf_cnt++] = USB_LS_J;
  tx_buf[tx_buf_cnt++] = USB_LS_J;
  tx_buf[tx_buf_cnt++] = USB_LS_J;

  tx_bits_buf_store_cnt = 0;
}



#ifdef DEBUG_ALL
uint16_t debug_buff[DEF_BUFF_SIZE];
uint16_t last_debug_buff[DEF_BUFF_SIZE];
#endif


int IRAM_ATTR parse_rx_buf()
{

  if( ! rx_buf_bytes_cnt )
    return 0;

  uint32_t   crcb;
  uint32_t   rem;

  crcb = 0b1000000000000101;
  rem =  0b1111111111111111;

  int  res = 0;
  int  cntOnes = 0;

  int terr  = 0;
  uint8_t  current_res = 0xfe;
  uint16_t prev = rx_buf[0];
  int      start = -1;
  uint8_t  prev_smb = current->m_one;
  #ifdef DEBUG_ALL
    debug_buff[0] = rx_buf_bytes_cnt;
    uint8_t rcnt = 1;
    debug_buff[rx_buf_bytes_cnt] = 0xff;
  #endif
  for( int i = 1; i < rx_buf_bytes_cnt; i++ ) {
    //define 2.5
    uint16_t curr = (prev & 0xff00) + (((rx_buf[i] - prev)) & 0xff);
    prev          = rx_buf[i];

    uint8_t smb = curr>>8;
    int tm = (curr & 0xff);
    //debug_buff[i] = tm | (smb<<8);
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
            current_res = current_res * 2 + 0;
          } else {
            incc = 0;
          }
          cntOnes = 0;
        } else {
          current_res = current_res * 2 + 1;
          cntOnes++;
        }
        if( start >= 0 ) {
          start+=incc;
        }
        if( current_res == 0x1 && start < 0 ) {
          start = 0;
        }
        if( (start & 0x7) == 0 && incc) {
          if(start==8) {
            res = current_res;
          }
          #ifdef DEBUG_ALL
            debug_buff[rcnt++] = current_res;
          #endif
          decoded_rx_buf_put(current_res);
          if( start > 8 ) {
            for( int bt = 0; bt < 8; bt++ ) {
              int rb = (rem >> 15) & 1;
              rem    = (rem << 1)  & 0b1111111111111111;
              if( rb ^ ((current_res >> (7 - bt)) & 1)) {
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
    debug_buff[rcnt++] = 0xff;
  #endif
  rem &= 0b1111111111111111;
  if( rem == 0b1111111111111111 ) {
    return res;
  }
  if( rem == 0x800d ) {
    return  T_NEED_ACK;
  } else {
    return  T_CHK_ERR;
  }
}


void IRAM_ATTR tx_buf_send()
{
  uint8_t k;
  setGPIOModeOutput();
  for( k = 0; k < tx_buf_cnt; k++ ) {
    cpuDelay();
    ush_write_ops(current, tx_buf[k]);
  }
  reset_tx_buf_count();
  setGPIOModeInput();
}


uint8_t IRAM_ATTR cpu_get_cycle_count_8d8(void)
{
  uint32_t ccount = esp_cpu_get_cycle_count();
  return ccount>>3;
}


void IRAM_ATTR tx_rx()
{
  register uint32_t regs[2];
  register uint16_t *rxBufPtr = rx_buf;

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
  rx_buf_bytes_cnt = rxBufPtr - rx_buf;
}


int IRAM_ATTR tx_rx_parse()
{
  tx_rx();
  return parse_rx_buf();
}


void IRAM_ATTR tx_repack_send() // SOF
{
  tx_buf_repack();
  tx_buf_send();
}


void IRAM_ATTR tx_buf_store_push_addr(uint8_t cmd, uint8_t addr, uint8_t eop)
{
  tx_buf_store_push_msb(T_START, 8);
  tx_buf_store_push_msb(cmd, 8);//setup
  tx_buf_store_push_lsb(addr, 7);
  tx_buf_store_push_lsb(eop, 4);
  tx_buf_store_push_msb(tx_buf_store_crc5(), 5);
  tx_buf_repack();
}


void IRAM_ATTR tx_buf_store_push_short_cmd(uint8_t cmd)
{
  tx_buf_store_push_msb(T_START, 8);
  tx_buf_store_push_msb(cmd, 8);//setup
  tx_buf_store_push_msb(0, 16);
  tx_buf_repack();
}


void IRAM_ATTR tx_buf_store_push_cmd(uint8_t cmd, uint8_t bmReqType, uint8_t bmReq, uint16_t wVal, uint16_t wIdx, uint16_t wLen)
{
  tx_buf_store_push_msb(T_START, 8);
  tx_buf_store_push_msb(cmd, 8);//setup
  tx_buf_store_push_lsb(bmReqType, 8);
  tx_buf_store_push_lsb(bmReq, 8);
  tx_buf_store_push_lsb(wVal, 16);
  tx_buf_store_push_lsb(wIdx, 16);
  tx_buf_store_push_lsb(wLen, 16);
  tx_buf_store_push_msb(tx_buf_store_crc16(), 16);
  tx_buf_repack();
}


uint8_t ack_buf[0x20];
int ack_buf_cnt = 0;


void IRAM_ATTR tx_send_ack()
{
  tx_buf_cnt = 0;
  if( ack_buf_cnt == 0 ) {
    tx_buf_store_push_msb(T_START, 8);
    tx_buf_store_push_msb(T_ACK, 8);// ack
    tx_buf_repack();
    memcpy(ack_buf, tx_buf, tx_buf_cnt);
    ack_buf_cnt = tx_buf_cnt;
  } else {
    memcpy(tx_buf, ack_buf, ack_buf_cnt);
    tx_buf_cnt = ack_buf_cnt;
  }
  tx_buf_send();
}


void IRAM_ATTR usb_dev_state_fsm()
{
  decoded_rx_buf_clear();

  if( current->cb_cmd == CB_CHECK) {
    setGPIOModeInput();
    current->wires_last_state = GPIOReadIn() >> 8;
    if( current->wires_last_state == current->m_one) { // low speed
      hid_device_connected = true;
      current->is_connected = true;
    } else if( current->wires_last_state == current->p_one) { // high speed
      hid_device_connected = true;
      current->is_connected = true;
    } else if( current->wires_last_state == 0x00) { // not connected
      hid_device_connected = false;
      current->is_connected = false;
    } else if( current->wires_last_state == (current->m_one + current->p_one) ) {
      // ?
    }
    current->bComplete = 1;
  } else if( current->cb_cmd == CB_RESET ) {
    tx_repack_send();
    tx_rx();
    setGPIOModeOutput();
    setDMLowDPLow();
    current->cmd_timeout = 31;
    current->cb_cmd     = CB_WAIT0;
  } else if( current->cb_cmd == CB_WAIT0 ) {
    if( current->cmd_timeout > 0) {
      current->cmd_timeout--;
    } else {
      //tx_rx();
      current->bComplete = 1;
    }
  } else if( current->cb_cmd == CB_WAIT1 ) {
    tx_repack_send();
    if( current->cmd_timeout > 0 ) {
      current->cmd_timeout--;
    } else {
      tx_rx();
      current->wires_last_state = GPIOReadIn() >> 8;
      current->bComplete = 1;
    }
  } else if( current->cb_cmd == CB_POWER ) {
    #ifdef TEST // for TEST
      tx_repack_send();
      tx_rx_parse();
      tx_repack_send();
      tx_repack_send();
    #else
      setGPIOModeOutput();
      setDMHighDPLow();
      setGPIOModeInput();
      current->cmd_timeout = 2;
      current->cb_cmd = CB_WAIT1;
    #endif
  } else if( current->cb_cmd == CB_TICK ) {
    tx_repack_send();
    current->bComplete = 1;
  } else if( current->cb_cmd == CB_3 ) {
    tx_repack_send();
    tx_buf_store_push_addr( current->rq.cmd, current->rq.addr, current->rq.eop );
    tx_buf_store_push_cmd(current->rq.dataCmd, current->rq.bmReqType, current->rq.bmReq, current->rq.wVal, current->rq.wIdx, current->rq.wLen);
    int res = tx_rx_parse();
    if( res == T_ACK ) {
      current->cb_cmd=CB_4;
      current->max_report_errors = 8;
      return;
    } else {
      current->max_report_errors--;
      if( current->max_report_errors > 0 ) {
        return;
      } else {
        current->cb_cmd=CB_TICK;
        current->bComplete = 1;
      }
    }
  } else if( current->cb_cmd == CB_4 ) {
    tx_repack_send();
    tx_buf_store_push_addr(T_OUT, current->rq.addr, current->rq.eop);
    tx_buf_store_push_msb(T_START, 8);
    tx_buf_store_push_msb(T_DATA1, 8);//setup
    for( int k = 0; k < current->txL1Bytes; k++ ) {
      tx_buf_store_push_lsb(current->txL1[k], 8);
    }
    tx_buf_store_push_msb(tx_buf_store_crc16(), 16);
    tx_buf_repack();
    tx_rx();
    tx_buf_store_push_addr(T_IN, current->rq.addr, current->rq.eop);
    //setup
    tx_rx();
    if( rx_buf_bytes_cnt < SHORT_NO_DATA &&  rx_buf_bytes_cnt > SHORT_NO_DATA_QUARTER ) {
      tx_send_ack();
    } else {
      current->max_report_errors--;
      if( current->max_report_errors > 0 ) {
        return;
      } else {

      }
    }
    current->cb_cmd = CB_TICK;
    current->bComplete = 1;
  } else if( current->cb_cmd == CB_5 ) {
    tx_repack_send();
    tx_buf_store_push_addr(current->rq.cmd, current->rq.addr, current->rq.eop);
    tx_buf_store_push_cmd(current->rq.dataCmd, current->rq.bmReqType, current->rq.bmReq, current->rq.wVal, current->rq.wIdx, current->rq.wLen);
    tx_rx();

    int res = parse_rx_buf();
    if( res == T_ACK ) {
      current->cb_cmd = CB_6;
      current->in_data_flip_flop = 1;
      current->max_report_errors = 4;
      current->acks++;
      return;
    } else {
      //tx_repack_send();
      current->nacks ++;
      current->max_report_errors--;
      if( current->max_report_errors > 0 ) {
        // current->cb_cmd = CB_TICK;
        current->acc_decoded_resp_counter = 0;
        return;
      } else {
        current->cb_cmd = CB_TICK;
        current->bComplete = 1;
      }
    }
  } else if( current->cb_cmd == CB_6 ) {
    tx_repack_send();
    tx_buf_store_push_addr(T_IN, current->rq.addr, current->rq.eop);
    //setup
    tx_rx();
    // if receive something ??
    if( current->rx_bytes_needed == 0 && current->acc_decoded_resp_counter == 0 && rx_buf_bytes_cnt < SHORT_NO_DATA && rx_buf_bytes_cnt > SHORT_NO_DATA_QUARTER ) {
      tx_send_ack();
      current->cb_cmd = CB_TICK;
      current->bComplete =  1;
      return;
    }
    int res = parse_rx_buf();
    if( res == T_NEED_ACK ) {
      //tx_repack_send();
      if( decoded_rx_buf_size() > 2 ) {
        decoded_rx_buf_get();
        uint8_t sval = decoded_rx_buf_get();
        if( (current->in_data_flip_flop & 1) == 1 ) {
          if( sval == T_DATA1 ) {
            // ?
          } else {
            current->cb_cmd = CB_7;
            return;
          }
        } else {
          if( sval == T_DATA0 ) {
            // ?
          } else {
            current->cb_cmd = CB_7;
            return;
          }
        }
        current->in_data_flip_flop++;
        int bytes =decoded_rx_buf_size()-2;
        for( int kk = 0; kk < bytes; kk++ ) {
          current->acc_decoded_resp[current->acc_decoded_resp_counter] = reverse_uint8(decoded_rx_buf_get());
          current->acc_decoded_resp_counter++;
          current->rx_bytes_needed--;
        }

        if( bytes <= 0 ) {
          current->acc_decoded_resp_counter = 0;
          current->rx_bytes_needed = 0;
          current->cb_cmd = CB_TICK;
          current->bComplete = 1;
        } else {
          current->cb_cmd = CB_7;
          return;
        }
      } else {
        current->acc_decoded_resp_counter = 0;
        current->rx_bytes_needed = 0;
        current->cb_cmd = CB_TICK;
        current->bComplete = 1;
        return;
      }
    } else {
      current->max_report_errors--;
      if( current->max_report_errors > 0 ) {
        return;
      } else {
        current->cb_cmd = CB_TICK;
        current->bComplete = 1;
      }
    }
  } else if( current->cb_cmd == CB_7 ) {
    tx_repack_send();
    tx_buf_store_push_addr(T_IN, current->rq.addr, current->rq.eop);
    //setup
    tx_rx();
    tx_send_ack();
    if( current->rx_bytes_needed > 0 ) {
      current->cb_cmd = CB_6;
      return;
    }
    current->cb_cmd = CB_8;
  } else if( current->cb_cmd == CB_8 ) {
    tx_repack_send();
    tx_buf_store_push_addr(T_OUT, current->rq.addr, current->rq.eop);
    tx_buf_store_push_short_cmd(T_DATA1);
    tx_buf_send();
    current->cb_cmd = CB_TICK;
    current->bComplete = 1;
  } else if( current->cb_cmd == CB_2Ack ) {
    tx_repack_send();
    tx_buf_store_push_addr(T_IN, current->rq.addr, current->rq.eop);
    //setup
    tx_rx();
    if( rx_buf_bytes_cnt < SHORT_NO_DATA_HALF ) {
      // no data , seems NAK or something like this
      current->cb_cmd = CB_TICK;
      current->bComplete = 1;
      return;
     }
    tx_send_ack();
    current->cb_cmd = CB_TICK;
    current->bComplete = 1;
  } else if( current->cb_cmd == CB_2 ) {
    tx_repack_send();
    tx_buf_store_push_addr(T_IN, current->rq.addr, current->rq.eop);
    //setup
    tx_rx();
    if( rx_buf_bytes_cnt < SHORT_NO_DATA_HALF ) {
      // no data , seems NAK or something like this
      current->cb_cmd = CB_TICK;
      current->bComplete = 1;
      return;
    }
    int res = parse_rx_buf();
    if( res == T_NEED_ACK ) {
      if( decoded_rx_buf_size() > 2 ) {
        decoded_rx_buf_get();
        decoded_rx_buf_get();
        int bytes = decoded_rx_buf_size() - 2;
        for( int kk = 0; kk < bytes; kk++ ) {
          current->acc_decoded_resp[current->acc_decoded_resp_counter] = reverse_uint8(decoded_rx_buf_get());
          current->acc_decoded_resp_counter++;
          current->rx_bytes_needed--;
        }
      }
      current->rx_bytes_needed = 0;
      current->cb_cmd = CB_2Ack;
      return;
    } else {
      current->max_report_errors--;
      if( current->max_report_errors > 0 ) {
        return;
      } else {
        current->cb_cmd = CB_TICK;
        current->bComplete = 1;
      }
    }
    current->cb_cmd = CB_TICK;
    current->bComplete = 1;
    current->rx_bytes_needed = 0;
  }
}


void IRAM_ATTR usb_phy_rx( uint8_t cmd, uint8_t addr, uint8_t eop, uint8_t dataCmd, uint8_t bmReqType, uint8_t bmReq, uint16_t wVal, uint16_t wIdx, uint16_t wLen, uint16_t waitForBytes)
{
  current->rq.cmd       = cmd;
  current->rq.addr      = addr;
  current->rq.eop       = eop;
  current->rq.dataCmd   = dataCmd;
  current->rq.bmReqType = bmReqType;
  current->rq.bmReq     = bmReq;
  current->rq.wVal      = wVal;
  current->rq.wIdx      = wIdx;
  current->rq.wLen      = wLen;

  current->max_report_errors = 4;
  current->rx_bytes_needed = waitForBytes;
  current->acc_decoded_resp_counter = 0;
  current->cb_cmd = CB_5;
}


void IRAM_ATTR usb_phy_tx( uint8_t cmd, uint8_t addr, uint8_t eop, uint8_t dataCmd, uint8_t bmReqType, uint8_t bmReq, uint16_t wVal, uint16_t wIdx, uint16_t wLen, uint16_t txL1Bytes, uint8_t* data)
{
  current->rq.cmd       = cmd;
  current->rq.addr      = addr;
  current->rq.eop       = eop;
  current->rq.dataCmd   = dataCmd;
  current->rq.bmReqType = bmReqType;
  current->rq.bmReq     = bmReq;
  current->rq.wVal      = wVal;
  current->rq.wIdx      = wIdx;
  current->rq.wLen      = wLen;
  current->txL1Bytes = txL1Bytes;
  for( int k = 0; k < current->txL1Bytes; k++ ) {
    current->txL1[k] = data[k];
  }
  current->max_report_errors = 4;
  current->acc_decoded_resp_counter = 0;
  current->cb_cmd = CB_3;
}


void IRAM_ATTR usb_phy_rx_in(uint8_t cmd, uint8_t addr, uint8_t eop, uint16_t waitForBytes)
{
  current->rq.cmd  = cmd;
  current->rq.addr = addr;
  current->rq.eop  = eop;
  current->max_report_errors = 4;
  current->rx_bytes_needed = waitForBytes;
  current->acc_decoded_resp_counter    = 0;
  current->cb_cmd = CB_2;
}




bool IRAM_ATTR usb_phy_pkt_fsm()
{
  if(!current->bComplete) return false;
  bool ret = false;
  current->bComplete = 0;

  if( current->fsm_state == NOT_ATTACHED/*0*/ ) {
    current->edpCnt = 0;
    current->cb_cmd    = CB_CHECK;
    current->fsm_state = ATTACHED;
  }
  if( current->fsm_state == ATTACHED/*1*/ ) {
    if( current->wires_last_state == current->m_one ) {
      current->cmd_timeout = 100 + current->selfNum * 73;
      current->cb_cmd    = CB_WAIT0;
      current->fsm_state = POWERED;
      return false;
    }
    current->fsm_state = NOT_ATTACHED;
    current->cb_cmd    = CB_CHECK;
  } else if( current->fsm_state == POWERED/*2*/ ) {
    current->cb_cmd    = CB_RESET;
    current->fsm_state = DEFAULT;
  } else if( current->fsm_state == DEFAULT/*3*/ ) {
    current->cb_cmd    = CB_POWER;
    current->fsm_state = SET_ADDRESS;
  } else if( current->fsm_state == SET_ADDRESS/*4*/ ) {
    usb_phy_rx(T_SETUP, ZERO_USB_ADDRESS, 0b0000, T_DATA0, 0x80, 0x6, 0x0100, 0x0000, 0x0012, 0x0012);
    current->fsm_state = PARSE_CONFIG;
  } else if( current->fsm_state == PARSE_CONFIG/*5*/ ) {
    if( current->acc_decoded_resp_counter == 0x12 ) {
      memcpy(&current->devDesc, current->acc_decoded_resp, 0x12);
      current->ufPrintDesc |= 1;
    } else {
      if( current->max_report_errors <= 0 ) {
        current->fsm_state = NOT_ATTACHED;
        return false;
      }
    }
    usb_phy_rx(T_SETUP, ZERO_USB_ADDRESS, 0b0000, T_DATA0, 0x00, 0x5, 0x0000+ASSIGNED_USB_ADDRESS, 0x0000, 0x0000, 0x0000);
    current->fsm_state = PARSE_CONFIG1;
  } else if( current->fsm_state == PARSE_CONFIG1/*6*/ ) {
    current->cmd_timeout = 5;
    current->cb_cmd      = CB_WAIT1;
    current->fsm_state   = PARSE_CONFIG2;
  } else if( current->fsm_state == PARSE_CONFIG2/*7*/ ) {
    usb_phy_rx(T_SETUP, ASSIGNED_USB_ADDRESS, 0b0000, T_DATA0, 0x80, 0x6, 0x0200, 0x0000, 0x0009, 0x0009);
    current->fsm_state = PARSE_CONFIG3;
  } else if( current->fsm_state == PARSE_CONFIG3/*8*/ ) {
    if( current->acc_decoded_resp_counter == 0x9 ) {
      memcpy(&current->configDesc, current->acc_decoded_resp, 0x9);
      current->ufPrintDesc |= 2;
      usb_phy_rx(T_SETUP, ASSIGNED_USB_ADDRESS, 0b0000, T_DATA0, 0x80, 0x6, 0x0200, 0x0000, current->configDesc.wLength, current->configDesc.wLength);
      current->fsm_state = POST_ATTACHED;
    } else {
      current->fsm_state = NOT_ATTACHED;
      return false;
    }
  } else if( current->fsm_state == POST_ATTACHED/*9*/ ) {
    if( current->acc_decoded_resp_counter == current->configDesc.wLength ) {
      current->ufPrintDesc |= 4;
      current->desc_buf_len = current->acc_decoded_resp_counter;
      memcpy(current->desc_buf, current->acc_decoded_resp, current->desc_buf_len);
      current->fsm_state = DEV_CONFIG;
      return false; // ready to parse descriptor
    }
    current->cmd_timeout = 5;
    current->cb_cmd      = CB_WAIT1;
    current->fsm_state   = PARSE_CONFIG2;
  } else if( current->fsm_state == DEV_CONFIG/*97*/ ) { // DEV_CONFIG
    usb_phy_rx(T_SETUP, ASSIGNED_USB_ADDRESS, 0b0000, T_DATA0, 0x00, 0x9, 0x0001, 0x0000, 0x0000, 0x0000);
    current->fsm_state = IFACE_CONFIG;
  } else if( current->fsm_state == IFACE_CONFIG/*98*/ ) { // IFACE_CONFIG
    // config interfaces??
    usb_phy_rx(T_SETUP, ASSIGNED_USB_ADDRESS, 0b0000, T_DATA0, 0x21, 0xa, 0x0000, 0x0000, 0x0000, 0x0000);
    current->fsm_state = SET_FLAGS;
  } else if( current->fsm_state == SET_FLAGS/*99*/ ) { // SET_FLAGS
    if( current->flags_new != current->flags ) {
      current->flags = current->flags_new;
      usb_phy_tx(T_SETUP, ASSIGNED_USB_ADDRESS, 0b0000, T_DATA0, 0x21, 0x9, 0x0200, 0x0000, 0x0001, 0x0001, &current->flags);
    }
    current->fsm_state = RX_READY;
  } else if( current->fsm_state == RX_READY/*100*/ ) { // RX_READY
     if( onLedBlinkCb ) onLedBlinkCb(0);
     usb_phy_rx_in(T_IN,  ASSIGNED_USB_ADDRESS, 1, 8);
     current->fsm_state = MSG_IFACE0;
  } else if( current->fsm_state == MSG_IFACE0/*101*/ ) { // MSG_IFACE0
    if( current->acc_decoded_resp_counter >= 1 ) {
      ret = xQueueSendHIDMsg( current, 1, current->selfNum * 4 + 0 );
      if( onLedBlinkCb ) onLedBlinkCb(1);
    }
    if( current->edpCnt >=2 ) {
      usb_phy_rx_in(T_IN,  ASSIGNED_USB_ADDRESS, 2, 8);
      current->fsm_state  = MSG_IFACE1;
      return ret;
    }
    current->cmd_timeout = 3;
    current->cb_cmd     = CB_WAIT1;
    current->fsm_state  = GO_SETFLAGS;
  } else if( current->fsm_state == MSG_IFACE1/*102*/ ) { // MSG_IFACE1
    if( current->acc_decoded_resp_counter >= 1 ) {
      ret = xQueueSendHIDMsg( current, 2, current->selfNum * 4 + 1 );
      if( onLedBlinkCb ) onLedBlinkCb(1);
    }
    current->cmd_timeout = 2;
    current->cb_cmd     = CB_WAIT1;
    current->fsm_state  = GO_SETFLAGS;
  } else if( current->fsm_state == GO_SETFLAGS/*104*/ ) { // GO_SETFLAGS
    current->cmd_timeout = 4;
    current->cb_cmd      = CB_WAIT1;
    if( current->wires_last_state != current->m_one ) {
      current->fsm_state = NOT_ATTACHED;
      return false;
    }
    current->fsm_state   = SET_FLAGS;
  } else {
    current->cmd_timeout = 2;
    current->cb_cmd      = CB_WAIT1;
    current->fsm_state   = NOT_ATTACHED;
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
  int min_pin = 8; // pins under 8 handle boot control, serial, spi flash

  #if defined CONFIG_IDF_TARGET_ESP32P4 || defined CONFIG_IDF_TARGET_ESP32S3
    min_pin = 0;
  #endif

  if( dp < min_pin || dp >= SOC_GPIO_PIN_COUNT ) {
    printf("WARN: DP (pin %2d) not in [%d-%d] range\n", dp, min_pin, SOC_GPIO_PIN_COUNT );
  }
  if( dm < min_pin || dm >= SOC_GPIO_PIN_COUNT ) {
    printf("WARN: DM (pin %2d) not in [%d-%d] range\n", dm, min_pin, SOC_GPIO_PIN_COUNT );
  }

  #if SOC_GPIO_PIN_COUNT > 31
    // make sure both pins are on the same 32 bits hardware register bank
    if( ( dp > 31 && dm < 32 ) || ( dm > 31 && dp < 32 ) ) {
      printf("ERROR: DP-DM pins should share the same [0-31] or [32-%d] range: %d (%d-%d)\n", dp, dm, SOC_GPIO_PIN_COUNT );
      return 0;
    }
  #endif

  return 1;
}



float IRAM_ATTR testDelay6(int cpu_delay, float freq_MHz)
{
  // 6 bits must take 4.0 uSec
  const float count_bits = 6.0f;
  const int send_bits    = 120;
  const int reps         = 40;
  const uint32_t sbr     = send_bits * reps; // 4800

  tx_buf_cnt = 0;

  for( int k = 0; k < send_bits / 2; k++ ) {
    tx_buf[tx_buf_cnt++] = USB_LS_K;
    tx_buf[tx_buf_cnt++] = USB_LS_J;
  }

  int64_t start = esp_timer_get_time();

  for( int k = 0; k < reps; k++ ) {
    tx_buf_send();
    tx_buf_cnt = send_bits;
  }

  uint32_t elapsed =  esp_timer_get_time() - start;

  float elapsed_6bits_avg = (elapsed * count_bits) / sbr;

  //if( elapsed_6bits_avg > 3.5f && elapsed_6bits_avg < 4.5f  ) {
    log_d("D#=%d, %lu bits in %04.1f uSec %f MHz  6 USB ticks in %.4f uS", cpu_delay, sbr, elapsed / freq_MHz, sbr * 1.0f / elapsed, elapsed_6bits_avg);
  //}

  return elapsed_6bits_avg;
}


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
  //   .mode         = GPIO_MODE_INPUT_OUTPUT, // GPIO_MODE_INPUT_OUTPUT_OD,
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


int usb_host_setup_pins(usb_pins_config_t pins_config)
{
  decoded_rx_buf_head = 0;
  decoded_rx_buf_tail = 0;
  tx_bits_buf_store_cnt = 0;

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

    current = &usb_ports[k];

    current->selfNum = k;
    current->enabled = 0;
    current->DP      = pins_config.ports[k].dp; // pins_config.pins[k*2];
    current->DM      = pins_config.ports[k].dm; // pins_config.pins[k*2+1];

    if( checkPins(k, current->DP, current->DM)) {

      current->enabled = 1;

      #if defined USE_DEDIC_GPIO
        setDedicGPIOMasks(current);
      #else
        setGPIOMasks(current);
      #endif

      setupGPIO( current->DP );
      setupGPIO( current->DM );

      #if defined HAS_GPIO_FILTER
        setupGlitchFilter( current->DP, &current->dp_filter );
        setupGlitchFilter( current->DM, &current->dm_filter );
      #endif

      // set preinit state
      current->is_connected      = false;
      current->was_connected     = false;
      current->flags_new         = 0x0;
      current->flags             = 0x0;
      current->in_data_flip_flop = 0;
      current->bComplete         = 1;
      current->cmd_timeout       = 0;
      current->ufPrintDesc       = 0;
      current->cb_cmd            = CB_CHECK;
      current->fsm_state         = 0;
      current->wires_last_state  = 0;
      current->nacks             = 0;
      current->acks              = 0;
      current->edpCnt     = 0;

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

    current = &usb_ports[k];

    if( current->enabled == 0 ) {
      if( current->DP == -1 && current->DM == -1 ) {
        log_i( "USB#%d is disabled by user configuration", k );
      } else {
        log_e( "USB#%d (pins %lu %lu) has errors and will be disabled !", k, current->DP, current->DM );
      }
      continue;
    }


    #if defined USE_DEDIC_GPIO
    if( (usb_bundle_in_mask & current->in_mask) != current->in_mask) {
      // uh-oh, the generated mask doesn't fit in bundle mask
      log_w("The generated mask 0x%x doesn't fit in bundle mask 0x%x", current->in_mask, usb_bundle_in_mask);
    }
    #endif


    #if defined DEBUG_ALL

      log_d("Port# PHY:%d LOG:%d => { DM:%d DP:%d in_mask:0x%02x out_ll_mask:0x%x min_pin:0x%02x dm_mask:0x%02x dp_mask:0x%02x m_one:0x%02x p_one:0x%02x in_offset:0x%02x }",
        current->selfNum, current->bundleNum,
        current->DM,      current->DP,
        current->in_mask, current->out_ll_mask,
        current->min_pin,
        current->dm_mask, current->dp_mask,
        current->m_one,   current->p_one,
        current->in_offset
      );

      gpio_dump_io_configuration(stdout, ((1ull << current->DP) | (1ull << current->DM)));

      printf("READ_BOTH_PINS {DM:%d, DP:%d} = 0x%04x (initial state)\n", current->DM, current->DP, GPIOReadIn());
      setGPIOModeOutput();
      printf("READ_BOTH_PINS {DM:%d, DP:%d} = 0x%04x (after setting GPIO in output mode)\n", current->DM, current->DP, GPIOReadIn());
      setDMLowDPLow();
      setDMHighDPLow();
      setDMLowDPLow();
      setGPIOModeInput();
      printf("READ_BOTH_PINS {DM:%d, DP:%d} = 0x%04x (should be back to initial state or 0 if nothing connected)\n", current->DM, current->DP, GPIOReadIn());
    #endif

    // calibrate delay
    int  uTime = 254;
    int  dTime = 0;
    int tx_1bit_cpudelay_opt = tx_1bit_cpudelay = 1;
    uint8_t last_nopticks = nopticks;

    // init first cpudelay before testing them all
    setCPUDelay( tx_1bit_cpudelay );
    float best_delay6 = testDelay6( tx_1bit_cpudelay, cpucfg.freq_mhz );

    // we want 6 ticks every 4 microseconds
    const float target_6ticks_delay_us = 4.00f;
    for( int p = 0; p < 15; p++ ) {
      tx_1bit_cpudelay = (uTime+dTime)/2;
      setCPUDelay( tx_1bit_cpudelay );
      float delay6 = testDelay6( tx_1bit_cpudelay, cpucfg.freq_mhz );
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
      // current->enabled = 0;
      // if( last_nopticks > 0 )
      //   setCPUDelay( last_nopticks ); // restore last known good value
      // else
      //   nopticks = 0; // no good value so far
    } else {
      log_d("USB#%d calibration for {DM:%lu DP:%lu}: 1*cpuDelay=%d*nop, error margin=%f%%",
        k, current->DM, current->DP,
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
void usbSetFlags(int _usb_num, uint8_t flags)
{
  if( _usb_num < NUM_USB && _usb_num >= 0 ) {
    usb_ports[_usb_num].flags_new =  flags;
  }
}

// HID LED Control
uint8_t usbGetFlags(int _usb_num)
{
  if( _usb_num < NUM_USB && _usb_num >= 0 ) {
    return usb_ports[_usb_num].flags;
  }
  return  0;
}




#ifdef DEBUG_ALL

  int debug_buffer_full = -1; // public

  static uint32_t usb_host_loop_count = 0;
  static int usb_host_packets_count = 0;
  // How many packets will get captured, adjust this if the device is short on memory
  // e.g. capturing complete boot and device detection may require ~256 packets
  #define MAX_CAP_COUNT 512


  typedef struct {
    int portnum;
    int cb_cmd;
    int fsm_state;
    int acks;
    int nacks;
    uint16_t dbg_buf[20];
  } cmd_state_t;

  cmd_state_t cmd_states[MAX_CAP_COUNT];
  cmd_state_t cmd_states_copy[MAX_CAP_COUNT];

  int cmd_state_equals(cmd_state_t st1, cmd_state_t st2) {
    if(    st1.portnum != st2.portnum
      ||   st1.cb_cmd  != st2.cb_cmd
      || st1.fsm_state != st2.fsm_state
    ) return -1;
    for(int i=0; i<20; i++ )
      if( st1.dbg_buf[i] != st2.dbg_buf[i] ) return -1;
    return 1;
  }


  void print_debug_state(cmd_state_t state, int packetnum, int repeat)
  {
    printf("USB%d pkt:%3d Ack:%2d Nack:%2d cb_cmd:%s fsm_state:%s ",
      state.portnum, packetnum,
      state.acks, state.nacks, callbackCmdToString(state.cb_cmd), deviceStateToString(state.fsm_state)
    );

    for( int k = 0; k < 20; k++ ) {
      printf("%04x ", state.dbg_buf[k]);
    }

    if( repeat > 0 ) {
      printf("(repeated %d times)", repeat);
    }

    printf("\n");
  }


  void print_debug_states()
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
        print_debug_state(cmd_last_state, i, last_state_repeat);
        last_state_repeat = 0;
      }

      print_debug_state(cmd_state, i, 0);

      _next:

      cmd_last_state = cmd_state;
    }

    if( last_state_repeat > 0 )
      print_debug_state(cmd_last_state, usb_host_packets_count-1, last_state_repeat);
    log_d("End debug");

    // re-arm capture
    usb_host_packets_count = 0;
    debug_buffer_full = -1;


  }

#endif


portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
// USB Host loop: invoked from a 1MHz/1ms gptimer alarm callback
bool IRAM_ATTR usb_host_loop()
{
  //bool parse_desc[4] = {false,false,false,false};
  bool task_awoken = false;
  bool event_detected = false;
  for( int k = 0; k < NUM_USB; k++ ) {
    current = &usb_ports[k];
    if( current->enabled ) {

      portENTER_CRITICAL(&mux);
      usb_dev_state_fsm(); // USB Device State Machine (Enumeration & Power)
      //usb_phy_pkt_fsm(); // Physical Layer & Packet State Machine (LS / FS)
      if( usb_phy_pkt_fsm() )
        task_awoken = true;
      portEXIT_CRITICAL(&mux);

      if( current->fsm_state == DEV_CONFIG || current->is_connected != current->was_connected ) {
        //parse_desc[k] = true;
        event_detected = true;
      }

      #ifdef DEBUG_ALL // capture states/acks/nacks + buff sample
        if( current->selfNum != 0 || debug_buffer_full > 0 ) // only capture port 0
          goto _next;

        if( usb_host_packets_count >= MAX_CAP_COUNT ) {
          debug_buffer_full = 1;
          goto _next;
        }

        cmd_states[usb_host_packets_count] = (cmd_state_t){
          .portnum   = k,
          .cb_cmd    = current->cb_cmd,
          .fsm_state = current->fsm_state,
          .acks      = current->acks,
          .nacks     = current->nacks,
          .dbg_buf   = {0}
        };
        for( int i = 0; i < 20; i++ ) {
          cmd_states[usb_host_packets_count].dbg_buf[i] = debug_buff[i];
        }
        usb_host_packets_count++;

        _next:
      #endif

      usb_host_loop_count++;
    }
  }

  if( event_detected ) {
    for( int k = 0; k < NUM_USB; k++ ) {
      if( !usb_ports[k].enabled )
        continue;
      if( usb_ports[k].fsm_state == DEV_CONFIG ) { // new descriptors
        if( xQueueSendMsgRef((ush_q_msg_t){ .port=k, .type=USH_DISCOVER }) )
          task_awoken = true;
      }
      if( usb_ports[k].is_connected != usb_ports[k].was_connected ) { // plug/unplug event
        if( xQueueSendMsgRef((ush_q_msg_t){ .port=k, .type=USH_PLUG_UNPLUG, .len = usb_ports[k].is_connected ? 1 : 0 }) )
          task_awoken = true;
        usb_ports[k].was_connected = usb_ports[k].is_connected;
      }
    }
  }

  return task_awoken;
}


// HID loop: called from main task loop.
// Handles descriptors callbacks and device mount/unmount.

void IRAM_ATTR usb_dev_parse_descriptors(uint8_t portNum, ush_callbacks_t* cb)
{
  if( !cb )
    return;

  sUsbCont_t* port = &usb_ports[portNum];

  if(!port->enabled)
    return;

  int ref = port->selfNum;

  if( port->ufPrintDesc == 0 ) { // no descriptor yet, maybe a connect or disconnect event?
    if( !port->is_connected ) { // shouldn't happen unless enumeration storm occured, better fail fast
      if( port->was_connected ) {
        port->was_connected = false;
        if( cb->onDisconnect ) cb->onDisconnect( ref );
      }
      return;
    }
  }

  if( port->ufPrintDesc & 1 ) { // device detected?
    port->ufPrintDesc &= ~1ull;
    if( cb->onDeviceDetect ) cb->onDeviceDetect( ref, &port->devDesc );
  }

  if( port->ufPrintDesc & 2 ) { // packet is a descriptor, forward to 4
    port->ufPrintDesc &= ~(uint32_t)2;
  }

  if( port->ufPrintDesc & 4 ) { // packet is a descriptor

    port->ufPrintDesc &= ~(uint32_t)4;
    int cfgCount   = 0;
    int sIntfCount = 0;
    int hidCount   = 0;
    int pos        = 0;

    port->edpCnt = 0; // reset count before enumeration

    while( pos < port->desc_buf_len - 2 ) {

      uint8_t len  = port->desc_buf[pos];
      uint8_t type = port->desc_buf[pos+1];

      if( len == 0 ) {
        pos = port->desc_buf_len;
      }

      if( pos + len <= port->desc_buf_len ) {
        if( type == 0x2 ) { // Config Descriptor
          cfgCount++;
          if( cb->onConfigDescriptor ) cb->onConfigDescriptor( ref, cfgCount, &port->desc_buf[pos], len );
        } else if( type == 0x4 ) { // Interface Descriptor
          sIntfCount++;
          if( cb->onInterfaceDescriptor ) cb->onInterfaceDescriptor(ref, cfgCount, sIntfCount, &port->desc_buf[pos], len);
        } else if( type == 0x21 ) { // iInterface (HID Device Descriptor)
          hidCount++;
          if( cb->onDeviceDescriptor ) cb->onDeviceDescriptor(ref, cfgCount, sIntfCount, hidCount, &port->desc_buf[pos], len);
        } else if(type == 0x5) { // EndPoint Descriptor
          port->edpCnt++;
          if( cb->onEndpointDescriptor )  cb->onEndpointDescriptor(ref, cfgCount, port->edpCnt, &port->desc_buf[pos], len);
        }
        #ifdef DEBUG_ALL
        else {
          printf("Ignoring unknown descriptor type '0x%02x' (len=%d) at offset %d ", len, pos);
          if( len > 0 ) {
            printf(" -- ");
            if( len > 64 ) {
              len = 64;
              printf(" (truncated) ");
            }
            uint8_t* data = (uint8_t*)&port->desc_buf[pos];
            for(int k=0;k<len;k++) {
              printf("%02x ", data[k]);
            }
          }
          printf("\n");
        }
        #endif
      }
      pos += len;
    }
  }
}

