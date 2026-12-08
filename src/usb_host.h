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

#if defined USE_DEDIC_GPIO
  #if defined CONFIG_SOC_DEDICATED_GPIO_SUPPORTED && __has_include("driver/dedic_gpio.h") && __has_include("hal/dedic_gpio_cpu_ll.h")
    #include "driver/dedic_gpio.h"
    #include "hal/dedic_gpio_cpu_ll.h"
  #else
    #warning "USE_DEDIC_GPIO is set but not supported on this device, it will be disabled"
    #undef USE_DEDIC_GPIO
  #endif
#endif

#ifdef PLATFORMIO
  #include "esp32-hal.h"
#else
  #include "hal/cpu_hal.h"
  #include "hal/gpio_hal.h"
#endif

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
void IRAM_ATTR ush_hid_loop();
void IRAM_ATTR usb_host_loop();

// hid keyboard led controls
uint8_t usbGetFlags(int _usb_num);
void usbSetFlags( int _usb_num, uint8_t flags );

// experimental for fast boot: bypass calibration by injecting cpudelay known good value
void usb_set_calibration_delay(uint8_t nops_idx);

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
  uint8_t data[0x100];
} sHIDMsg;


// queue message types between usb_host and cpp app layer
typedef enum {
  USH_DEV_DESC,
  USH_CFG_DESC,
  USH_IFACE_DESC,
  USH_HIDDEV_DESC,
  USH_EDP_DESC,
  USH_HID_MSG,
  USH_DISCONNECT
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
    uint8_t buf[272]; // 256 + 16
    sDevDesc devDesc;
    sCfgDesc cfgDesc;
    sIntfDesc ifaceDesc;
    sHIDDesc hidDesc;
    sEPDesc edpDesc;
    sHIDMsg hidMsg;
  };
} ush_q_msg_t;


typedef void (*ush_xqueue_sender_t)(ush_q_msg_t msg); // queue sender callback
void ush_set_queue_sender( ush_xqueue_sender_t xQueueSender ); // queue sender callback setter


#endif
