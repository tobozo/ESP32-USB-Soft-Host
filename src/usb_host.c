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
#include "soc/rtc.h"
#include "math.h"
#include "esp_heap_caps.h"

// #ifdef PLATFORMIO
//   #include "esp32-hal.h"
// #else
//   #include "hal/cpu_hal.h"
//   #include "hal/gpio_hal.h"
// #endif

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
     - Switched all SOCs to templated nop's for cpuDelay (only ESP32 was using MALLOC_CAP_EXEC)
     - Added per-soc lookup matrixes for pin number discrimination at runtime
     - Added logic to handle pins higher than 31
     - Enable `#define USE_DEDIC_GPIO` branch to test experimental dedic_gpio* support (i.e. with ESP32P4)

\*/


#include "usb_host.h"


#define T_START      0b00000001
#define T_ACK        0b01001011
#define T_NACK       0b01011010
#define T_tx_repack_send        0b10100101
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

int tx_1bit_cpudelay         = 110;  //delay each bit transmit
int rx_clk_delay_factor      = 25;    //received time factor delta clocks* rx_clk_delay_factor/rx_clk_delay_range
int rx_timeout               = 64;    //receive time out no activity on bus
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
  ADDRESS,
  PARSE_CONFIG,
  PARSE_CONFIG1,
  PARSE_CONFIG2,
  PARSE_CONFIG3,
  POST_ATTACHED,
  RESET_COMPLETE,
  POWERED_COMPLETE,
  DEFAULT_COMPL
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



//Req rq;
typedef struct
{
  int enabled;
  int selfNum;
  int endPointCount;
  int cnt;

  uint8_t flags_new;
  uint8_t flags;

  uint32_t DP;
  uint32_t DM;

  uint32_t pinOffset;

  #if defined USE_DEDIC_GPIO
      dedic_gpio_bundle_handle_t usb_bundle;
  #endif

  uint32_t in_mask;   // RD_MASK  // e.g., 0x03 for first bundle, 0x0C for second bundle
  uint32_t out_mask;  // e.g., 0x03 for first bundle, 0x0C for second bundle
  uint32_t in_offset; // RD_SHIFT // Starting bit (0, 2, 4, or 6)
  uint32_t out_offset;
  uint32_t dm_mask;
  uint32_t dp_mask;
  uint16_t m_one;
  uint16_t p_one;


  volatile enum CallbackCmd cb_cmd;
  volatile enum DeviceState fsm_state;
  volatile uint16_t wires_last_state;

  sDevDesc desc;
  sCfgDesc cfg;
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
  uint8_t transmitL1[DEF_BUFF_SIZE];

} sUsbCont_t;


typedef enum { WRITE_LOW, WRITE_HIGH } usb_ops_t;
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
uint16_t rx_buf[DEF_BUFF_SIZE];

volatile uint8_t tx_bits_buf_store_cnt;
//uint8_t tx_bits_buf_store[DEF_BUFF_SIZE];
uint8_t* tx_bits_buf_store = (uint8_t*)&rx_buf[0];

volatile uint8_t tx_buf_cnt;
uint8_t tx_buf[DEF_BUFF_SIZE];

volatile uint8_t decoded_rx_buf_head;
volatile uint8_t decoded_rx_buf_tail;
uint8_t decoded_rx_buf[DEF_BUFF_SIZE];
// end temporary used inside lowlevel


// forward declarations
static uint32_t GPIOReadBothPins();
static void setDMHighDPLow();
static void setDMLowDPLow();
static void setGPIOModeInput();
static void setGPIOModeOutput();


// callbacks invoked by state machines
void (*xQueueSendUSBMsg)(uint8_t src, uint8_t len, uint8_t *data) = NULL;
void (*onConfigDescCb)(uint8_t ref, int cfgCount, void *lcfg, size_t len);
void (*onIfaceDescCb)(uint8_t ref, int cfgCount, int sIntfCount, void* sIntf, size_t len);
void (*onHIDDevDescCb)(uint8_t ref, int cfgCount, int sIntfCount, int hidCount, void*hid, size_t len);
void (*onEPDescCb)(uint8_t ref, int cfgCount, int epdCount, void*epd, size_t len);
void (*onDetectCB)(uint8_t usbNum, void *device) = NULL;
void (*onDisconnectCB)( uint8_t usbNum ) = NULL;
void (*onLedBlinkCB)(int on_off) = NULL;
// callback setters
void ush_set_usb_mess_cb( onusbmesscb_t onUSBMessCb ) { xQueueSendUSBMsg = onUSBMessCb; }
void ush_set_on_configdesc_cb( onconfigdesccb_t cb ) { onConfigDescCb = cb; }
void ush_set_on_ifacedesc_cb( onifacedesccb_t cb ) { onIfaceDescCb = cb; }
void ush_set_on_hiddevdesc_cb( onhiddevdesccb_t cb ) { onHIDDevDescCb = cb; }
void ush_set_on_epdesc_cb( onepdesccb_t cb ) { onEPDescCb = cb; }
void ush_set_on_detect_cb( ondetectcb_t cb ) { onDetectCB = cb; }
void ush_set_on_disconnect_cb( ondisconnectcb_t cb ) { onDisconnectCB = cb; }
void ush_set_on_led_blink_cb( onledblinkcb_t cb ) { onLedBlinkCB = cb; }


void (*cpuDelay)() = NULL;
// use c++ templated nop() for cpudelay (see nops.hpp)
typedef void (*CpuDelay_t)();
extern CpuDelay_t nops[256];
void setCPUDelay(uint8_t ticks)
{
  cpuDelay = nops[ticks];
}


uint8_t reverse_uint8(uint8_t j)
{
  uint8_t res = 0;
  for( int i = 0; i < 8; i++ ) {
    res <<= 1;
    res |= (j >> i) & 1;
  }
  return res;
}


uint16_t reverse_uint16(uint16_t j)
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



// ----------------------------------------------------
// | Model     | SOC_GPIO_PIN_COUNT | Pin Index Range |
// |-----------|--------------------|-----------------|
// | ESP32     |                 40 |          0 – 39 |
// | ESP32-S2  |                 47 |          0 – 46 |
// | ESP32-S3  |                 49 |          0 – 48 |
// | ESP32-S31 |                 62 |          0 – 61 |
// | ESP32-C2  |                 21 |          0 – 20 |
// | ESP32-C3  |                 22 |          0 – 21 |
// | ESP32-C5  |                 29 |          0 – 28 |
// | ESP32-C6  |                 31 |          0 – 30 |
// | ESP32-C61 |                 30 |          0 – 29 |
// | ESP32-H2  |                 28 |          0 – 27 |
// | ESP32-H21 |                 26 |          0 – 25 |
// | ESP32-H4  |                 40 |          0 – 39 |
// | ESP32-P4  |                 55 |          0 – 54 |
// ----------------------------------------------------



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


#if defined USE_DEDIC_GPIO // __has_include("driver/dedic_gpio.h")

  dedic_gpio_bundle_handle_t usb_bundle = NULL;


  USH_STATIC void init_fast_usb_pins(const int* bundle_pins, const size_t pins_count)
  {
    if( pins_count==0 || pins_count>8 || pins_count%2 != 0)
      return;

    uint64_t pin_bit_mask = 0;
    for( size_t i=0;i<pins_count;i++) {
      pin_bit_mask |= 1ULL << bundle_pins[i];
    }

    // print default config
    // gpio_dump_io_configuration(stdout, pin_bit_mask);

    gpio_config_t io_conf = {
      .pin_bit_mask = pin_bit_mask,
      .mode         = GPIO_MODE_INPUT_OUTPUT, // GPIO_MODE_INPUT_OUTPUT,
      .pull_up_en   = GPIO_PULLUP_DISABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);

    dedic_gpio_bundle_config_t bundle_config = {
      .gpio_array = bundle_pins,
      .array_size = pins_count,
      .flags = {
        .in_en = 1,
        .out_en = 1,
      },
    };

    ESP_ERROR_CHECK(dedic_gpio_new_bundle(&bundle_config, &usb_bundle));

    gpio_dump_io_configuration(stdout, pin_bit_mask);
  }


  USH_STATIC void ush_write_op_dedic(sUsbCont_t* usb_port, const usb_ops_t op, uint32_t pin_mask)
  {
    switch(op)
    {
      case WRITE_HIGH: dedic_gpio_cpu_ll_write_mask(pin_mask, pin_mask); break;
      case WRITE_LOW:  dedic_gpio_cpu_ll_write_mask(pin_mask, 0);  break;
      default: printf("Bad ops id: %d\n", op);
    }
  }


  // Assign indexed pins masks for dedic_gpio_*
  // TODO: Fix this
  USH_STATIC uint32_t setPinMasks(sUsbCont_t* usb_port)
  {
    static uint32_t active_port_idx = 0;
    if( usb_port->DP == -1 || usb_port->DM == -1 )
      return 0;
    usb_port->pinOffset = current->DP >= 32 ? 32 : 0;
    uint32_t dm_pin_index = active_port_idx*2; // DM absolute pin index (in_offset) for this port in the bundle [0...6]
    uint32_t dp_pin_index = dm_pin_index + 1;
    usb_port->in_offset = dm_pin_index;
    usb_port->dm_mask = 1ULL << dm_pin_index;
    usb_port->dp_mask = 1ULL << dp_pin_index;
    usb_port->in_mask = ( usb_port->dm_mask | usb_port->dp_mask );
    usb_port->m_one = 1ULL << dm_pin_index;
    usb_port->p_one = 1ULL << dp_pin_index;
    // swap mask/pins in the bundle so DM is first (i.e. has a lower index value) and readings won't need bit swapping
    if( usb_port->DM > usb_port->DP ) {
      xor_swap_uint32(&usb_port->dm_mask, &usb_port->dp_mask);
      xor_swap_uint16(&usb_port->m_one, &usb_port->p_one);
    }

    assert( usb_port->in_mask == usb_port->dm_mask + usb_port->dp_mask );

    // log_d("Port#%d-%d => { DM: %d, DP: %d, in_mask: 0x%02x, out_mask: 0x%02x, dm_mask: 0x%02x, dp_mask: 0x%02x, m_one: 0x%02x, p_one: 0x%02x, in_offset: 0x%02x, out_offset: 0x%02x }",
    //   usb_port->selfNum, active_port_idx,
    //   usb_port->DM, usb_port->DP,
    //   usb_port->in_mask, usb_port->out_mask,
    //   usb_port->dm_mask, usb_port->dp_mask,
    //   usb_port->m_one, usb_port->p_one,
    //   usb_port->in_offset, usb_port->out_offset
    // );

    return active_port_idx++;
  }

#endif // defined USE_DEDIC_GPIO



USH_STATIC void ush_write_op(const usb_ops_t op, uint32_t pin, uint32_t shifted_val)
{
  switch(op)
  {
    case WRITE_HIGH:
      if( pin < 32 )
        GPIO_WRITE_HIGH = shifted_val;
      #if SOC_GPIO_PIN_COUNT > 31
      else if( pin < SOC_GPIO_PIN_COUNT )
        GPIO_WRITE_HIGH1 = shifted_val; // +32?
      #endif
    break;
    case WRITE_LOW:
      if( pin < 32 )
        GPIO_WRITE_LOW = shifted_val;
      #if SOC_GPIO_PIN_COUNT > 31
      else if( pin < SOC_GPIO_PIN_COUNT )
        GPIO_WRITE_LOW1 = shifted_val; // +32?
      #endif
    break;
    default: printf("Bad ops id: %d\n", op);
  }
}


USH_STATIC void ush_write_ops(sUsbCont_t* usb_port, int opid)
{
  if(opid<0 || opid>3) {
    printf("Bad op id: %d\n", opid);
    return;
  }
  #if defined USE_DEDIC_GPIO
    ush_write_op_dedic(usb_port, usb_ops[opid][0], usb_port->dm_mask);
    ush_write_op_dedic(usb_port, usb_ops[opid][1], usb_port->dp_mask);
  #else
    ush_write_op(usb_ops[opid][0], usb_port->DM, usb_port->dm_mask);
    ush_write_op(usb_ops[opid][1], usb_port->DP, usb_port->dp_mask);
  #endif
}


USH_STATIC void GPIOWriteLow(uint32_t pin)
{
  if( pin < 32 )
    GPIO_WRITE_LOW = (1ULL << pin);
  #if SOC_GPIO_PIN_COUNT > 31
  else if( pin < SOC_GPIO_PIN_COUNT )
    GPIO_WRITE_LOW1 = (1ULL << (pin - 32));
  #endif
}


USH_STATIC void GPIOWriteHigh(uint32_t pin)
{
  if( pin < 32 )
    GPIO_WRITE_HIGH = (1ULL << pin);
  #if SOC_GPIO_PIN_COUNT > 31
  else if( pin < SOC_GPIO_PIN_COUNT )
    GPIO_WRITE_HIGH1 = (1ULL << (pin - 32));
  #endif
}


USH_STATIC void setDMHighDPLow() // when in output mode
{
  #if defined USE_DEDIC_GPIO // TODO: Fix this
    dedic_gpio_cpu_ll_write_mask(current->dm_mask, current->dm_mask);
    dedic_gpio_cpu_ll_write_mask(current->dp_mask, 0);
  #else
    GPIOWriteHigh(current->DM);
    GPIOWriteLow(current->DP);
  #endif
}


USH_STATIC void setDMLowDPLow() // when in output mode
{
  #if defined USE_DEDIC_GPIO // TODO: Fix this
    dedic_gpio_cpu_ll_write_mask(current->dm_mask, 0);
    dedic_gpio_cpu_ll_write_mask(current->dp_mask, 0);
  #else
    GPIOWriteLow(current->DM);
    GPIOWriteLow(current->DP);
  #endif
}


USH_STATIC void setGPIOModeInput()
{
  #if defined USE_DEDIC_GPIO
    // although 2x slower than the #else branch, this doesn't need "if(pin<32)" logic
    gpio_ll_input_enable(&GPIO,current->DP);
    gpio_ll_input_enable(&GPIO,current->DM);
    gpio_ll_output_disable(&GPIO,current->DP);
    gpio_ll_output_disable(&GPIO,current->DM);
  #else
    PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[current->DP]);
    PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[current->DM]);
    if( current->DP < 32 && current->DM < 32 )
      GPIO_DMODE_INPUT = current->in_mask; // (1ULL << current->DP) | (1ULL << current->DM);
    #if SOC_GPIO_PIN_COUNT > 31
    else if( current->DP < SOC_GPIO_PIN_COUNT && current->DM < SOC_GPIO_PIN_COUNT )
      GPIO_DMODE_INPUT1  = current->in_mask;// (1ULL << (current->DP - 32)) | (1ULL << (current->DM - 32));
    #endif
  #endif
}


USH_STATIC void setGPIOModeOutput()
{
  #if defined USE_DEDIC_GPIO
    // although 2x slower than the #else branch, this doesn't need "if(pin<32)" logic
    gpio_ll_output_enable(&GPIO,current->DP);
    gpio_ll_output_enable(&GPIO,current->DM);
    gpio_ll_input_disable(&GPIO,current->DP);
    gpio_ll_input_disable(&GPIO,current->DM);
  #else
    if( current->DP < 32 && current->DM <32 )
      GPIO_DMODE_OUTPUT = current->in_mask;//(1ULL << (current->DP)) | (1ULL << (current->DM));
    #if SOC_GPIO_PIN_COUNT > 31
    else if( current->DP < SOC_GPIO_PIN_COUNT && current->DM < SOC_GPIO_PIN_COUNT )
      GPIO_DMODE_OUTPUT1  = current->in_mask;// (1ULL << (current->DP - 32)) | (1ULL << (current->DM - 32));
    #endif
    PIN_INPUT_DISABLE(GPIO_PIN_MUX_REG[current->DP]);
    PIN_INPUT_DISABLE(GPIO_PIN_MUX_REG[current->DM]);
  #endif
}


USH_STATIC uint32_t GPIOReadBothPins()
{
  #if defined USE_DEDIC_GPIO // TODO: Fix this
    return dedic_gpio_cpu_ll_read_in() << 8;
    // return (dedic_gpio_bundle_read_in(usb_bundle) << 8);
    // return ( ((dedic_gpio_bundle_read_in(usb_bundle) & current->in_mask) << 8 ) >> current->in_offset );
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




void reset_tx_buf_count()
{
  tx_buf_cnt = 0;
}


void decoded_rx_buf_clear()
{
  decoded_rx_buf_tail = decoded_rx_buf_head;
}


void decoded_rx_buf_put(uint8_t val)
{
  decoded_rx_buf[decoded_rx_buf_head] = val;
  decoded_rx_buf_head++;
}


uint8_t decoded_rx_buf_get()
{
  return decoded_rx_buf[decoded_rx_buf_tail++];
}


uint8_t decoded_rx_buf_size()
{
  return (uint8_t )(decoded_rx_buf_head-decoded_rx_buf_tail);
}


uint8_t tx_buf_store_crc5()
{
  uint8_t   crcb;
  uint8_t   rem;

  crcb = 0b00101;
  rem =  0b11111;

  for( int k=16; k < tx_bits_buf_store_cnt; k++ ) {
    int rb = (rem>>4)&1;
    rem   =  (rem<<1)&0b11111;

    if( rb ^ ( tx_bits_buf_store[k] & 1 ) ) {
      rem ^= crcb;
    }
  }
  return (~rem)&0b11111;
}


uint32_t tx_buf_store_crc16()
{
  uint32_t   crcb;
  uint32_t   rem;

  crcb = 0b1000000000000101;
  rem =  0b1111111111111111;

  for( int k=16; k < tx_bits_buf_store_cnt; k++ ) {
    int rb = (rem >> 15) & 1;
    rem    = (rem << 1)  & 0b1111111111111111;

    if( rb ^ ( tx_bits_buf_store[k] & 1 ) ) {
      rem ^= crcb;
    }
  }
  return (~rem) & 0b1111111111111111;
}


void tx_buf_store_push_bit(int bit)
{
  tx_bits_buf_store[tx_bits_buf_store_cnt++] = bit;
}


void tx_buf_store_push_msb(uint16_t msg, int N)
{
  for( int k=0; k < N; k++ ) {
    tx_buf_store_push_bit( msg & (1 << (N - 1 - k)) ? 1 : 0 );
  }
}


void tx_buf_store_push_lsb(uint16_t msg, int N)
{
  for( int k=0; k < N; k++ ) {
    tx_buf_store_push_bit( msg & (1 << (k)) ? 1 : 0 );
  }
}


void tx_buf_repack()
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
uint16_t debug_buff[0x100];
#endif


int parse_rx_buf()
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


void tx_buf_send()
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


uint8_t cpu_get_cycle_count_8d8(void)
{
  uint32_t ccount = esp_cpu_get_cycle_count();
  return ccount>>3;
}


void tx_rx()
{
  register uint32_t regs[2];
  register uint16_t *rxBufPtr = rx_buf;

  tx_buf_send();

START:
  regs[1] = GPIOReadBothPins();
  *rxBufPtr = regs[1] | cpu_get_cycle_count_8d8();
  rxBufPtr++;
  regs[0] = regs[1];
  if( regs[0] ) {
    for( int t = 0; t < rx_timeout; t++ ) {
      regs[1] = GPIOReadBothPins();
      if( regs[1] != regs[0] ) goto START;
    }
  }
  rx_buf_bytes_cnt = rxBufPtr - rx_buf;
}


int tx_rx_parse()
{
  tx_rx();
  return parse_rx_buf();
}


void tx_repack_send()
{
  tx_buf_repack();
  tx_buf_send();
}


void tx_buf_store_push_addr(uint8_t cmd, uint8_t addr, uint8_t eop)
{
  tx_buf_store_push_msb(T_START, 8);
  tx_buf_store_push_msb(cmd, 8);//setup
  tx_buf_store_push_lsb(addr, 7);
  tx_buf_store_push_lsb(eop, 4);
  tx_buf_store_push_msb(tx_buf_store_crc5(), 5);
  tx_buf_repack();
}


void tx_buf_store_push_short_cmd(uint8_t cmd)
{
  tx_buf_store_push_msb(T_START, 8);
  tx_buf_store_push_msb(cmd, 8);//setup
  tx_buf_store_push_msb(0, 16);
  tx_buf_repack();
}


void tx_buf_store_push_cmd(uint8_t cmd, uint8_t bmReqType, uint8_t bmReq, uint16_t wVal, uint16_t wIdx, uint16_t wLen)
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


uint8_t ACK_BUFF[0x20];
int ACK_BUFF_CNT = 0;


void ACK()
{
  tx_buf_cnt = 0;
  if( ACK_BUFF_CNT == 0 ) {
    tx_buf_store_push_msb(T_START, 8);
    tx_buf_store_push_msb(T_ACK, 8);// ack
    tx_buf_repack();
    memcpy(ACK_BUFF, tx_buf, tx_buf_cnt);
    ACK_BUFF_CNT = tx_buf_cnt;
  } else {
    memcpy(tx_buf, ACK_BUFF, ACK_BUFF_CNT);
    tx_buf_cnt = ACK_BUFF_CNT;
  }
  tx_buf_send();
}


void usb_dev_state_fsm()
{
  decoded_rx_buf_clear();

  if( current->cb_cmd == CB_CHECK) {
    setGPIOModeInput();
    current->wires_last_state = GPIOReadBothPins() >> 8;
    if( current->wires_last_state == current->m_one) { // low speed
      hid_device_connected = true;
    } else if( current->wires_last_state == current->p_one) { // high speed
      hid_device_connected = true;
    } else if( current->wires_last_state == 0x00) { // not connected
      hid_device_connected = false;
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
      current->wires_last_state = GPIOReadBothPins() >> 8;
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
      tx_buf_store_push_lsb(current->transmitL1[k], 8);
    }
    tx_buf_store_push_msb(tx_buf_store_crc16(), 16);
    tx_buf_repack();
    tx_rx();
    tx_buf_store_push_addr(T_IN, current->rq.addr, current->rq.eop);
    //setup
    tx_rx();
    if( rx_buf_bytes_cnt < SHORT_NO_DATA &&  rx_buf_bytes_cnt > SHORT_NO_DATA_QUARTER ) {
      ACK();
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
      current->acks ++;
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
      ACK();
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
    ACK();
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
    ACK();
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


void usb_phy_rx( uint8_t cmd, uint8_t addr, uint8_t eop, uint8_t dataCmd, uint8_t bmReqType, uint8_t bmReq, uint16_t wVal, uint16_t wIdx, uint16_t wLen, uint16_t waitForBytes)
{
  current->rq.cmd  = cmd;
  current->rq.addr = addr;
  current->rq.eop  = eop;
  current->rq.dataCmd = dataCmd;
  current->rq.bmReqType = bmReqType;
  current->rq.bmReq = bmReq;
  current->rq.wVal = wVal;
  current->rq.wIdx = wIdx;
  current->rq.wLen = wLen;

  current->max_report_errors = 4;
  current->rx_bytes_needed = waitForBytes;
  current->acc_decoded_resp_counter = 0;
  current->cb_cmd = CB_5;
}


void usb_phy_tx( uint8_t cmd, uint8_t addr, uint8_t eop, uint8_t dataCmd, uint8_t bmReqType, uint8_t bmReq, uint16_t wVal, uint16_t wIdx, uint16_t wLen, uint16_t txL1Bytes, uint8_t* data)
{
  current->rq.cmd  = cmd;
  current->rq.addr = addr;
  current->rq.eop  = eop;
  current->rq.dataCmd = dataCmd;
  current->rq.bmReqType = bmReqType;
  current->rq.bmReq = bmReq;
  current->rq.wVal = wVal;
  current->rq.wIdx = wIdx;
  current->rq.wLen = wLen;
  current->txL1Bytes = txL1Bytes;
  for( int k = 0; k < current->txL1Bytes; k++ ) {
    current->transmitL1[k] = data[k];
  }
  current->max_report_errors = 4;
  current->acc_decoded_resp_counter = 0;
  current->cb_cmd = CB_3;
}


void usb_phy_rx_in(uint8_t cmd, uint8_t addr, uint8_t eop, uint16_t waitForBytes)
{
  current->rq.cmd  = cmd;
  current->rq.addr = addr;
  current->rq.eop  = eop;
  current->max_report_errors = 4;
  current->rx_bytes_needed = waitForBytes;
  current->acc_decoded_resp_counter    = 0;
  current->cb_cmd = CB_2;
}


void usb_phy_pkt_fsm()
{
  if(!current->bComplete) return;
  current->bComplete = 0;

  if( current->fsm_state == 0 ) {
    current->endPointCount = 0;
    current->cb_cmd    = CB_CHECK;
    current->fsm_state = 1;
  }
  if( current->fsm_state == 1 ) {
    if( current->wires_last_state == current->m_one ) {
      current->cmd_timeout = 100 + current->selfNum * 73;
      current->cb_cmd     = CB_WAIT0;
      current->fsm_state = 2;
    } else {
      current->fsm_state = 0;
      current->cb_cmd     = CB_CHECK;
    }
  } else if( current->fsm_state == 2 ) {
    current->cb_cmd       = CB_RESET;
    current->fsm_state = 3;
  } else if( current->fsm_state == 3 ) {
    current->cb_cmd       = CB_POWER;
    #ifdef TEST
      current->fsm_state =  3;
    #else
      current->fsm_state =  4;
    #endif
  } else if( current->fsm_state == 4 ) {
    usb_phy_rx(T_SETUP, ZERO_USB_ADDRESS, 0b0000, T_DATA0, 0x80, 0x6, 0x0100, 0x0000, 0x0012, 0x0012);
    current->fsm_state = 5;
  } else if( current->fsm_state == 5 ) {
    if( current->acc_decoded_resp_counter == 0x12 ) {
      memcpy(&current->desc, current->acc_decoded_resp, 0x12);
      current->ufPrintDesc |= 1;
    } else {
      if( current->max_report_errors <= 0 ) {
        current->fsm_state = 0;
        return;
      }
    }
    usb_phy_rx(T_SETUP, ZERO_USB_ADDRESS, 0b0000, T_DATA0, 0x00, 0x5, 0x0000+ASSIGNED_USB_ADDRESS, 0x0000, 0x0000, 0x0000);
    current->fsm_state =  6;
  } else if( current->fsm_state == 6 ) {
    current->cmd_timeout = 5;
    current->cb_cmd     = CB_WAIT1;
    current->fsm_state  = 7;
  } else if( current->fsm_state == 7 ) {
    usb_phy_rx(T_SETUP, ASSIGNED_USB_ADDRESS, 0b0000, T_DATA0, 0x80, 0x6, 0x0200, 0x0000, 0x0009, 0x0009);
    current->fsm_state = 8;
  } else if( current->fsm_state == 8 ) {
    if( current->acc_decoded_resp_counter == 0x9 ) {
      memcpy(&current->cfg, current->acc_decoded_resp, 0x9);
      current->ufPrintDesc |= 2;
      usb_phy_rx(T_SETUP, ASSIGNED_USB_ADDRESS, 0b0000, T_DATA0, 0x80, 0x6, 0x0200, 0x0000, current->cfg.wLength, current->cfg.wLength);
      current->fsm_state = 9;
    } else {
      current->fsm_state = 0;
      return;
    }
  } else if( current->fsm_state == 9 ) {
    if( current->acc_decoded_resp_counter == current->cfg.wLength ) {
      current->ufPrintDesc |= 4;
      current->desc_buf_len = current->acc_decoded_resp_counter;
      memcpy(current->desc_buf, current->acc_decoded_resp, current->desc_buf_len);
      current->fsm_state = 97;
    } else {
      current->cmd_timeout = 5;
      current->cb_cmd     = CB_WAIT1;
      current->fsm_state  = 7;
    }
  } else if( current->fsm_state == 97 ) {
    usb_phy_rx(T_SETUP, ASSIGNED_USB_ADDRESS, 0b0000, T_DATA0, 0x00, 0x9, 0x0001, 0x0000, 0x0000, 0x0000);
    current->fsm_state = 98;
  } else if( current->fsm_state == 98 ) {
    // config interfaces??
    usb_phy_rx(T_SETUP, ASSIGNED_USB_ADDRESS, 0b0000, T_DATA0, 0x21, 0xa, 0x0000, 0x0000, 0x0000, 0x0000);
    current->fsm_state = 99;
  } else if( current->fsm_state == 99 ) {
    if( current->flags_new != current->flags ) {
      current->flags = current->flags_new;
      usb_phy_tx(T_SETUP, ASSIGNED_USB_ADDRESS, 0b0000, T_DATA0, 0x21, 0x9, 0x0200, 0x0000, 0x0001, 0x0001, &current->flags);
    }
    current->fsm_state = 100;
  } else if( current->fsm_state == 100 ) {
     if( onLedBlinkCB ) onLedBlinkCB(0);
     usb_phy_rx_in(T_IN,  ASSIGNED_USB_ADDRESS, 1, 8);
     current->fsm_state = 101;
  } else if( current->fsm_state == 101 ) {
    if( current->acc_decoded_resp_counter >= 1 ) {
      xQueueSendUSBMsg( current->selfNum * 4 + 0, current->acc_decoded_resp_counter, current->acc_decoded_resp );
      if( onLedBlinkCB ) onLedBlinkCB(1);
    }
    if( current->endPointCount >=2 ) {
      usb_phy_rx_in(T_IN,  ASSIGNED_USB_ADDRESS, 2, 8);
      current->fsm_state  = 102;
    } else {
      current->cmd_timeout = 3;
      current->cb_cmd     = CB_WAIT1;
      current->fsm_state  = 104;
    }
  } else if( current->fsm_state == 102 ) {
    if( current->acc_decoded_resp_counter >= 1 ) {
      xQueueSendUSBMsg( current->selfNum * 4 + 1, current->acc_decoded_resp_counter, current->acc_decoded_resp );
      if( onLedBlinkCB ) onLedBlinkCB(1);
    }
    current->cmd_timeout = 2;
    current->cb_cmd     = CB_WAIT1;
    current->fsm_state  = 104;
  } else if( current->fsm_state == 104 ) {
    current->cmd_timeout = 4;
    current->cb_cmd     = CB_WAIT1;
  #ifdef  DEBUG_REPEAT
    static int rcnt =0;
    rcnt++;  //
    if( (rcnt & 0xff)==0 || (current->wires_last_state != current->m_one) )
  #else
    if( current->wires_last_state != current->m_one )
  #endif
    {
      current->fsm_state  = 0;
      return;
    }
    current->fsm_state  = 99;
  } else {
    current->cmd_timeout = 2;
    current->cb_cmd     = CB_WAIT1;
    current->fsm_state  = 0;
  }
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

  if( diff > 7 || diff == 0 ) {
    printf("ERROR: Diff between DP and DM is not in [1-7] range: %d (%d-%d)\n", diff, dp, dm );
    return 0;
  }

  // ESP32, S2, S3, C3
  // TODO: affine this e.g. check if pin is reserved
  int min_pin = 8; // pins under 8 handle boot control, serial, spi flash

  // https://tanakamasayuki.github.io/ESP-IDF-SoC-Check/pins.html


  #if defined CONFIG_IDF_TARGET_ESP32P4
    min_pin = 0;
  #endif

  if( dp < min_pin || dp >= SOC_GPIO_PIN_COUNT ) {
    printf("WARN: DP not in [8-%d] range: [%d]\n", SOC_GPIO_PIN_COUNT, dp );
    return 0;
  }
  if( dm < min_pin || dm >= SOC_GPIO_PIN_COUNT ) {
    printf("WARN: DM not in [8-%d] range: [%d]\n", SOC_GPIO_PIN_COUNT, dm );
    return 0;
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


int64_t get_system_time_us()
{
  struct timeval tv;
  gettimeofday(&tv, NULL);
  return (tv.tv_sec * 1000000LL + (tv.tv_usec ));
}


float testDelay6(float freq_MHz)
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

  int64_t start = get_system_time_us();

  for( int k = 0; k < reps; k++ ) {
    tx_buf_send();
    tx_buf_cnt = send_bits;
  }

  uint32_t elapsed =  get_system_time_us() - start;

  float elapsed_6bits_avg = elapsed * count_bits / sbr;

  if( elapsed_6bits_avg > 3.5f && elapsed_6bits_avg < 4.5f  ) {
    log_v("%lu bits in %04.1f uSec %f MHz  6 ticks in %.4f uS\n", sbr, elapsed / freq_MHz, sbr * 1.0f / elapsed, elapsed_6bits_avg);
  }

  return elapsed_6bits_avg;
}

uint8_t arr[0x200];



void setupGPIO( int pin )
{
  //gpio_reset_pin( pin );
  esp_rom_gpio_pad_select_gpio( pin );
  gpio_set_direction( pin , GPIO_MODE_OUTPUT);
  gpio_set_level( pin , 0);
  gpio_set_direction( pin , GPIO_MODE_INPUT);
  gpio_pulldown_en( pin );
  // or ...
  //gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT);
  //gpio_set_pull_mode(pin, GPIO_PULLDOWN_ONLY);
}




int usb_host_setup_pins(usb_pins_config_t pins_config)
//void initStates(int DP0, int DM0, int DP1, int DM1, int DP2, int DM2, int DP3, int DM3)
{
  #ifdef DEBUG_ALL
    if(!onConfigDescCb) onConfigDescCb = Default_USB_ConfigDescCB;
    if(!onIfaceDescCb)  onIfaceDescCb  = Default_USB_IfaceDescCb;
    if(!onHIDDevDescCb) onHIDDevDescCb = Default_USB_HIDDevDescCb;
    if(!onEPDescCb)     onEPDescCb     = Default_USB_EPDescCb;
  #endif

  decoded_rx_buf_head = 0;
  decoded_rx_buf_tail = 0;
  tx_bits_buf_store_cnt = 0;

  rtc_cpu_freq_config_t  out_config;
  rtc_clk_cpu_freq_get_config(&out_config);
  rx_timeout = out_config.freq_mhz/2;
  // 8  - func divided clock to 8, 1.5 - MHz USB LS
  rx_clk_delay_factor = (int)( rx_clk_delay_range / ( out_config.freq_mhz/8/1.5 ) + 0.5 );

  log_d("cpu freq = %lu MHz", out_config.freq_mhz);
  log_d("rx_clk_delay_factor = %d", rx_clk_delay_factor);

  #if defined USE_DEDIC_GPIO
    int bundle_pins[8];
  #endif

  int pairs_count = 0;

  for( int k = 0; k < NUM_USB; k++ ) {

    current = &usb_ports[k];

    current->selfNum = k;
    current->enabled = 0;
    current->DP      = pins_config.pins[k*2];
    current->DM      = pins_config.pins[k*2+1];

    if( checkPins(k, current->DP, current->DM)) {

      setupGPIO( current->DP );
      setupGPIO( current->DM );

      current->enabled = 1;

      #if defined USE_DEDIC_GPIO
        int bundle_idx = setPinMasks(current);
        bundle_pins[pairs_count*2]   = current->DM;
        bundle_pins[pairs_count*2+1] = current->DP;
      #else
        int MIN_PIN = (current->DP < current->DM) ? current->DP : current->DM;
        current->pinOffset = current->DP >= 32 ? 32 : 0;
        current->dm_mask   = 1ULL << (current->DM - current->pinOffset);
        current->dp_mask   = 1ULL << (current->DP - current->pinOffset);
        current->in_mask   = current->dm_mask | current->dp_mask;
        current->in_offset = MIN_PIN - current->pinOffset;
        current->m_one     = 1ULL << (current->DM - MIN_PIN); // 0
        current->p_one     = 1ULL << (current->DP - MIN_PIN); // 2
      #endif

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
      current->endPointCount     = 0;

      pairs_count++;
    }
  }

  #if defined USE_DEDIC_GPIO
    init_fast_usb_pins(bundle_pins, pairs_count*2);
    // if( pairs_count > 0 ) {
    //   uint64_t pins_mask = 0;
    //   for( int i = 0; i < pairs_count*2; i++ ) {
    //     uint64_t pin_mask = 1ull << bundle_pins[i];
    //     pins_mask |= pin_mask;
    //     gpio_dump_io_configuration(stdout, pin_mask);
    //   }
    // }
  #endif

  for( int k = 0; k < NUM_USB; k++ ) {

    current = &usb_ports[k];

    if( current->enabled == 0 ) {
      if( current->DP == -1 && current->DM == -1 ) {
        printf( "USB#%d is disabled by user configuration\n", k );
      } else {
        printf( "USB#%d (pins %lu %lu) has errors and will be disabled !\n", k, current->DP, current->DM );
      }
      continue;
    }

    #if defined DEBUG_ALL
      // printf("USB Port#%d => { DM: %d, DP: %d, in_mask: 0x%02x, out_mask: 0x%02x, dm_mask: 0x%02x, dp_mask: 0x%02x, m_one: 0x%02x, p_one: 0x%02x, in_offset: 0x%02x, out_offset: 0x%02x }\n",
      //   current->selfNum,
      //   current->DM, current->DP,
      //   current->in_mask, current->out_mask,
      //   current->dm_mask, current->dp_mask,
      //   current->m_one, current->p_one,
      //   current->in_offset, current->out_offset
      // );
      //
      // printf("PINS RD_MASK/RD_SHIFT = 0x%lx / 0x%lx\n", current->in_mask, current->in_offset);
      // printf("READ_BOTH_PINS = %x (current state)\n", GPIOReadBothPins());
      setGPIOModeOutput();
      // printf("READ_BOTH_PINS = %x (after setting GPIO in output mode)\n", GPIOReadBothPins());
      setDMLowDPLow();
      setDMHighDPLow();
      setDMLowDPLow();
      setGPIOModeInput();
      // printf("READ_BOTH_PINS = %x (back in input mode)\n", GPIOReadBothPins());
    #endif

    // calibrate delay
    int  uTime = 256;
    int  dTime = 0;
    int tx_1bit_cpudelay_opt = tx_1bit_cpudelay = 1;

    // init first cpudelay before testing them all
    setCPUDelay( tx_1bit_cpudelay );
    float best_delay6 = testDelay6( out_config.freq_mhz );

    // we want 6 ticks every 4 microseconds
    const float target_6ticks_delay_us = 4.00f;
    for( int p = 0; p < 15; p++ ) {
      tx_1bit_cpudelay = (uTime+dTime)/2;
      setCPUDelay( tx_1bit_cpudelay );
      float delay6 = testDelay6( out_config.freq_mhz );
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

    printf("USB#%d will use pins {DP:%lu DM:%lu} cpudelay=%d*nop, error margin=%f%%\n",
      k, current->DP, current->DM,
      tx_1bit_cpudelay,
      (best_delay6 - target_6ticks_delay_us) / target_6ticks_delay_us * 100
    );

    setCPUDelay( tx_1bit_cpudelay );

  }

  return pairs_count;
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



// USB Host loop: invoked from a 1MHz/1ms gptimer alarm callback
void usb_host_loop()
{
  for( int k = 0; k < NUM_USB; k++ ) {
    current = &usb_ports[k];
    if( current->enabled ) {
      usb_dev_state_fsm(); // USB Device State Machine (Enumeration & Power)
      usb_phy_pkt_fsm();   // Physical Layer & Packet State Machine (LS / FS)
    }
  }
}


// HID loop: called from main task loop.
// Handles descriptors callbacks and device mount/unmount.
void ush_hid_loop()
{
  static int cntl = 0;
  cntl++;
  int ref = cntl%NUM_USB;
  sUsbCont_t * port = &usb_ports[ref];
  if(!port->enabled) return;

  #ifdef DEBUG_ALL // print a random packet, with ack/nack counter
    if( cntl < 200 )
    //if( cntl%800 < NUM_USB )
    {
      if( port->nacks > 0 ) {
        printf("USB%d: Ack: %d Nack: %d 0x%02x port->cb_cmd: %02d state: %03d %d endpoint(s) --",
          cntl%NUM_USB, port->acks,
          port->nacks,
          port->wires_last_state,
          port->cb_cmd,
          port->fsm_state,
          port->endPointCount
        );
        for( int k = 0; k < 20; k++ ) {
          printf("%04x ", debug_buff[k]);
        }
        printf("\n");
        // if(port->nacks>0)
        //   port->nacks--;
      }
    }
  #endif

  if( port->ufPrintDesc == 0 ) { // not a descriptor, maybe a connect or disconnect event?
    static bool connected[4] = { false, false, false, false };
    if( hid_device_connected != connected[ref] ) { // state change
      connected[ref] = hid_device_connected;
      if( ! hid_device_connected ) { // track disconnect (connect is already tracked by onDetectCB)
        if( onDisconnectCB ) onDisconnectCB( ref );
        #ifdef DEBUG_ALL
        else {
          printf("USB#%d disconnected\n", ref);
          port->nacks = port->acks = 0;
        }
        #endif
      }
    }
  }

  if( port->ufPrintDesc & 1 ) { // device detected?
    port->ufPrintDesc &= ~1ULL;
    if( onDetectCB ) onDetectCB( ref, (void*)&port->desc );
    #ifdef DEBUG_ALL
    else Default_USB_DetectCB(ref, (void*)&port->desc);
    #endif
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

    port->endPointCount = 0; // reset count before enumeration

    while( pos < port->desc_buf_len - 2 ) {

      uint8_t len  = port->desc_buf[pos];
      uint8_t type = port->desc_buf[pos+1];

      if( len == 0 ) {
        pos = port->desc_buf_len;
      }

      if( pos + len <= port->desc_buf_len ) {

        if( type == 0x2 ) { // Config Descriptor
          cfgCount++;
          if(onConfigDescCb) onConfigDescCb(ref, cfgCount, &port->desc_buf[pos], len);
        } else if( type == 0x4 ) { // Interface Descriptor
          sIntfCount++;
          if(onIfaceDescCb) onIfaceDescCb(ref, cfgCount, sIntfCount, &port->desc_buf[pos], len);
        } else if( type == 0x21 ) { // iInterface (HID Device Descriptor)
          hidCount++;
          if(onHIDDevDescCb) onHIDDevDescCb(ref, cfgCount, sIntfCount, hidCount, &port->desc_buf[pos], len);
        } else if(type == 0x5) { // EndPoint Descriptor
          port->endPointCount++;
          if(onEPDescCb) onEPDescCb(ref, cfgCount, port->endPointCount, &port->desc_buf[pos], len);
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



void Default_USB_DetectCB( uint8_t usbNum, void * dev )
{
  sDevDesc *device = (sDevDesc*)dev;
  printf("New device detected on USB#%d\n", usbNum);
  printf("desc.bcdUSB             = 0x%04x\n", device->bcdUSB);
  printf("desc.bDeviceClass       = 0x%02x\n", device->bDeviceClass);
  printf("desc.bDeviceSubClass    = 0x%02x\n", device->bDeviceSubClass);
  printf("desc.bDeviceProtocol    = 0x%02x\n", device->bDeviceProtocol);
  printf("desc.bMaxPacketSize0    = 0x%02x\n", device->bMaxPacketSize0);
  printf("desc.idVendor           = 0x%04x\n", device->idVendor);
  printf("desc.idProduct          = 0x%04x\n", device->idProduct);
  printf("desc.bcdDevice          = 0x%04x\n", device->bcdDevice);
  printf("desc.iManufacturer      = 0x%02x\n", device->iManufacturer);
  printf("desc.iSerialNumber      = 0x%02x\n", device->iSerialNumber);
  printf("desc.bNumConfigurations = 0x%02x\n", device->bNumConfigurations);
  // if( device->idProduct == mySupportedIdProduct && device->idVendor == mySupportedVendor ) {
  //   myListenUSBPort = usbNum;
  // }
}


void Default_USB_DisconnectCB( uint8_t usbNum )
{
  printf("USB#%d disconnected\n", usbNum);
}


void Default_USB_DataCB(uint8_t usbNum, uint8_t byte_depth, uint8_t* data, uint8_t data_len)
{
  // if( myListenUSBPort != usbNum ) return;
  printf("in: ");
  for( int k = 0; k < data_len; k++ ) {
    printf("0x%02x ", data[k] );
  }
  printf("\n");
}



void Default_USB_ConfigDescCB( uint8_t ref, int cfgCount, void *cfg, size_t len )
{
  sCfgDesc *lcfg = (sCfgDesc*)cfg;
  printf("Config Descriptor #%d\n", cfgCount);
  printf("  cfg.wLength         = 0x%02x\n", lcfg->wLength);
  printf("  cfg.bNumIntf        = 0x%02x\n", lcfg->bNumIntf);
  printf("  cfg.bCV             = 0x%02x\n", lcfg->bCV);
  printf("  cfg.bMaxPower       = %d\n",     lcfg->bMaxPower);
}


void Default_USB_IfaceDescCb(uint8_t ref, int cfgCount, int sIntfCount, void* Intf, size_t len)
{
  sIntfDesc *sIntf = (sIntfDesc*)Intf;
  printf("    Interface Descriptor #%d\n", sIntfCount);
  printf("      sIntf.bLength     = 0x%02x\n", sIntf->bLength);
  printf("      sIntf.bType       = 0x%02x\n", sIntf->bType);
  printf("      sIntf.iNum        = 0x%02x\n", sIntf->iNum);
  printf("      sIntf.iAltString  = 0x%02x\n", sIntf->iAltString);
  printf("      sIntf.bEndPoints  = 0x%02x\n", sIntf->bEndPoints);
  printf("      sIntf.iClass      = 0x%02x\n", sIntf->iClass);
  printf("      sIntf.iSub        = 0x%02x\n", sIntf->iSub);
  printf("      sIntf.iProto      = 0x%02x\n", sIntf->iProto);
  printf("      sIntf.iIndex      = 0x%02x\n", sIntf->iIndex);
}


void Default_USB_HIDDevDescCb(uint8_t ref, int cfgCount, int sIntfCount, int hidCount, void*vhid, size_t len)
{
  HIDDescriptor *hid = (HIDDescriptor*)vhid;
  printf("      HID Device Descriptor #%d\n", hidCount);
  printf("        hid.bLength               = 0x%02x\n", hid->bLength               );
  printf("        hid.bDescriptorType       = 0x%02x\n", hid->bDescriptorType       );
  printf("        hid.bcdHID                = 0x%02x\n", hid->bcdHID                );
  printf("        hid.bCountryCode          = 0x%02x\n", hid->bCountryCode          );
  printf("        hid.bNumDescriptors       = 0x%02x\n", hid->bNumDescriptors       );
  printf("        hid.bReportDescriptorType = 0x%02x\n", hid->bReportDescriptorType );
  printf("        hid.wItemLengthL          = 0x%02x\n", hid->wItemLengthL          );
  printf("        hid.wItemLengthH          = 0x%02x\n", hid->wItemLengthH          );
}


void Default_USB_EPDescCb(uint8_t ref, int cfgCount, int epdCount, void*vepd, size_t len)
{
  sEPDesc *epd = (sEPDesc*)vepd;
  printf("      EndPoint Descriptor #%d\n", epdCount);
  printf("        epd.bLength       = 0x%02x\n", epd->bLength);
  printf("        epd.bType         = 0x%02x\n", epd->bType);
  printf("        epd.bEPAdd        = 0x%02x\n", epd->bEPAdd);
  printf("        epd.bAttr         = 0x%02x\n", epd->bAttr);
  printf("        epd.wPayLoad      = 0x%02x\n", epd->wPayLoad);
  printf("        epd.bInterval     = 0x%02x\n", epd->bInterval);
}



