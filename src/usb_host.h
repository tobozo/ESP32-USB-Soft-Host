#ifndef  USB_HOST_H
#define USB_HOST_H

#include <sdkconfig.h>
#include "esp_idf_version.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#if !defined ESP_IDF_VERSION_MAJOR || (defined ESP_IDF_VERSION_MAJOR && (ESP_IDF_VERSION_MAJOR < 5 || (ESP_IDF_VERSION_MAJOR == 5 && ESP_IDF_VERSION_MINOR < 5)))
  #error "ESP32-USB-Soft-Host requires esp-idf 5.5.x or newer"
#endif

#if ESP_IDF_VERSION_MINOR > 5
  #warning "ESP32-USB-Soft-Host is broken with esp-idf 6.x"
#endif

#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_DEBUG
  #define DEBUG_ALL
#endif

// Figure out what kind of 'nop' provider will be used in our cpuDelay().
// ESP32 classic has memory protection disabled and MALLOC_CAP_EXEC available, but other models don't.
// With MALLOC_CAP_EXEC, a single block of N*asm nop's is pushed in an executable memory segment.
// Without MALLOC_CAP_EXEC, 256*nop_pad functions are put in IRAM, and only one of them will be used after calibration.
// Opcodes for both Xtensa and RISCV are provided so that this library can be used with a custom arduino core where
// memory protection is explicitely disabled.
#if (!defined CONFIG_IDF_TARGET_ESP32 && ! defined CONFIG_IDF_TARGET_ESP32C3) || defined CONFIG_ESP_SYSTEM_MEMPROT_FEATURE
  // memprot is enabled, MALLOC_CAP_EXEC isn't available :(
  // Use the array of asm nop's from nops.hpp
  #define USH_USE_NOP_PAD
#endif


#include "driver/gptimer.h" // general purpose timer

#if __has_include("soc/gpio_periph.h")
  #include "soc/gpio_periph.h" // for GPIO_PIN_MUX_REG
#endif

#if __has_include("driver/gpio.h")
  #include "driver/gpio.h"
#endif

#include "esp32-hal-log.h"

// Uncomment this to test dedic_gpio
// #define USE_DEDIC_GPIO


#if defined DEBUG_ALL
  void print_debug_states();
  extern int debug_buffer_full;
#endif

// Per-SOC pin informations to discriminate unusable (input-only) pins
#include "./ush_pins.h"

#define TIMER_INTERVAL0_SEC   (0.001) // sample test interval for the first timer
// non configured device -  must be zero
#define  ZERO_USB_ADDRESS     0
// any number less 127, but no zero
#define  ASSIGNED_USB_ADDRESS 3
// usb ports in this hub
#define  NUM_USB              4

// hid and host loops, for the timer an task
//void IRAM_ATTR ush_hid_loop();


void setCPUDelay(uint8_t ticks);
extern void (*cpuDelay)();

// hid keyboard led controls
uint8_t usbGetFlags(int _usb_num);
void usbSetFlags( int _usb_num, uint8_t flags );

// experimental for fast boot: bypass calibration by injecting cpudelay known good value
void usb_set_calibration_delay(uint8_t nops_idx);
int16_t usb_get_calibration_delay();

// esp32 builtin led activity blinker
typedef void(*onledblinkcb_t)( int on_off );
void ush_set_on_led_blink_cb( onledblinkcb_t cb );
extern void (*onLedBlinkCb)(int on_off);

// pin config for one USB port
typedef struct {
  union {
    struct {
      int dp;
      int dm;
    };
    int pins[2];
  };
} usb_port_pins_config_t;


// pins config for the USB Host
typedef struct {
  union {
    struct {
      usb_port_pins_config_t port0;
      usb_port_pins_config_t port1;
      usb_port_pins_config_t port2;
      usb_port_pins_config_t port3;
    };
    int pins[8];
    usb_port_pins_config_t ports[4];
  };
} usb_pins_config_t;


int usb_host_setup_pins(usb_pins_config_t pins_config);


// Device Descriptor
typedef struct
{
  uint8_t bLength;
  uint8_t bDescriptorType;
  uint16_t bcdUSB;
  uint8_t bDeviceClass;
  uint8_t bDeviceSubClass;
  uint8_t bDeviceProtocol;
  uint8_t bMaxPacketSize0;
  uint16_t idVendor;
  uint16_t idProduct;
  uint16_t bcdDevice;
  uint8_t iManufacturer;
  uint8_t iProduct;
  uint8_t iSerialNumber;
  uint8_t bNumConfigurations;
} sDevDesc;

// Configuration Descriptor
typedef struct
{
  uint8_t bLength;
  uint8_t bType;
  uint16_t wLength;
  uint8_t bNumIntf;
  uint8_t bCV;
  uint8_t bIndex;
  uint8_t bAttr;
  uint8_t bMaxPower;
} sCfgDesc;

// Interface Descriptor
typedef struct
{
  uint8_t bLength;
  uint8_t bType;
  uint8_t iNum;
  uint8_t iAltString;
  uint8_t bEndPoints;
  uint8_t iClass;
  uint8_t iSub;
  uint8_t iProto;
  uint8_t iIndex;
} sIntfDesc;

// HID Device Descriptor
typedef struct
{
  uint8_t   bLength;
  uint8_t   bDescriptorType;
  uint16_t  bcdHID;
  uint8_t   bCountryCode;
  uint8_t   bNumDescriptors;
  uint8_t   bReportDescriptorType;
  uint8_t   wItemLengthL;
  uint8_t   wItemLengthH;
} sHIDDesc;

// EndPoint Descriptor
typedef struct
{
  uint8_t bLength;
  uint8_t bType;
  uint8_t bEPAdd;
  uint8_t bAttr;
  uint16_t wPayLoad;  /* low-speed this must be 0x08 */
  uint8_t bInterval;
} sEPDesc;

// HID message
typedef struct
{
  uint8_t src;
  uint8_t len;
  uint8_t data[64];
} sHIDMsg;


// queue message types between usb_host and cpp app layer
typedef enum {
  USH_PLUG_UNPLUG, // plug event
  USH_DISCOVER,    // descriptors
  USH_HID_MSG,     // HID message
} ush_msg_type_t;


// queue message
typedef struct {
  uint8_t port;
  ush_msg_type_t type;
  uint8_t cfgCnt;
  uint8_t intfCnt;
  uint8_t hidCnt;
  uint8_t epdCnt;
  size_t len;
  union {
    sDevDesc  *devDesc;
    sCfgDesc  *cfgDesc;
    sIntfDesc *ifaceDesc;
    sHIDDesc  *hidDesc;
    sEPDesc   *edpDesc;
    sHIDMsg   *hidMsg;
    void      *ptr;
  };
} ush_q_msg_t;


typedef bool (*ush_xqueue_sender_t)(const ush_q_msg_t *msg); // queue sender callback
void ush_set_queue_sender( ush_xqueue_sender_t xQueueSender ); // queue sender callback setter

// callback signatures shared with upper layer
typedef void(*ush_onplug)( uint8_t usbNum );
typedef void(*ush_onunplug)( uint8_t usbNum );
typedef void(*ush_ondetect)( uint8_t usbNum, sDevDesc* device );
typedef void(*ush_onifacedata)(uint8_t usbNum, int ifaceCount, int edpCount, sHIDMsg* hidMsg);
typedef void(*ush_ondisconnect)( uint8_t usbNum );
typedef void(*ush_onconfigdesc)( uint8_t ref, int cfgCount, void *lcfg, size_t len );
typedef void(*ush_onifacedesc)(uint8_t ref, int cfgCount, int sIntfCount, void* sIntf, size_t len);
typedef void(*ush_onhiddevdesc)(uint8_t ref, int cfgCount, int sIntfCount, int hidCount, void*hid, size_t len);
typedef void(*ush_onepdesc)(uint8_t ref, int cfgCount, int epdCount, void*epd, size_t len);
typedef void(*ush_print)( uint8_t usbNum, uint8_t byte_depth, uint8_t* data, uint8_t data_len ); // kept for debug

// callbacks holder
typedef struct
{
  ush_onplug       onPlug                ;
  ush_onunplug     onUnplug              ;
  ush_onifacedata  onInterfaceData       ;
  ush_ondetect     onDeviceDetect        ;
  ush_onconfigdesc onConfigDescriptor    ;
  ush_onifacedesc  onInterfaceDescriptor ;
  ush_onhiddevdesc onDeviceDescriptor    ;
  ush_onepdesc     onEndpointDescriptor  ;
  ush_ondisconnect onDisconnect          ;
  ush_print        onData                ;
} ush_callbacks_t;

bool usb_host_loop();
void usb_dev_parse_descriptors(uint8_t portNum, ush_callbacks_t* callbacks);

#endif
