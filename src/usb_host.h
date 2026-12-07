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

// callback setters
typedef void (*onusbmesscb_t)( uint8_t src,uint8_t len,uint8_t *data );
void ush_set_usb_mess_cb( onusbmesscb_t onUSBMessCb );
typedef void (*printcb_t)( uint8_t usbNum, uint8_t byte_depth, uint8_t* data, uint8_t data_len );
void ush_set_print_cb( printcb_t onDataCB );
typedef void (*ondetectcb_t)( uint8_t usbNum, void *device );
void ush_set_on_detect_cb( ondetectcb_t onDetectCB );
typedef void (*ondisconnectcb_t)( uint8_t usbNum );
void ush_set_on_disconnect_cb( ondisconnectcb_t onDisconnectCB );
typedef void(*onledblinkcb_t)( int on_off );
void ush_set_on_led_blink_cb( onledblinkcb_t cb );
typedef void(*onconfigdesccb_t)( uint8_t ref, int cfgCount, void *lcfg, size_t len );
void ush_set_on_configdesc_cb( onconfigdesccb_t cb );
typedef void(*onifacedesccb_t)(uint8_t ref, int cfgCount, int sIntfCount, void* sIntf, size_t len);
void ush_set_on_ifacedesc_cb( onifacedesccb_t cb );
typedef void(*onhiddevdesccb_t)(uint8_t ref, int cfgCount, int sIntfCount, int hidCount, void*hid, size_t len);
void ush_set_on_hiddevdesc_cb( onhiddevdesccb_t cb );
typedef void(*onepdesccb_t)(uint8_t ref, int cfgCount, int epdCount, void*epd, size_t len);
void ush_set_on_epdesc_cb( onepdesccb_t cb );

// default callbacks on enumeration events
void Default_USB_DetectCB( uint8_t usbNum, void * dev );
void Default_USB_DisconnectCB( uint8_t usbNum );
void Default_USB_DataCB(uint8_t usbNum, uint8_t byte_depth, uint8_t* data, uint8_t data_len);
void Default_USB_ConfigDescCB( uint8_t ref, int cfgCount, void *lcfg, size_t len );
void Default_USB_IfaceDescCb(uint8_t ref, int cfgCount, int sIntfCount, void* sIntf, size_t len);
void Default_USB_HIDDevDescCb(uint8_t ref, int cfgCount, int sIntfCount, int hidCount, void*hid, size_t len);
void Default_USB_EPDescCb(uint8_t ref, int cfgCount, int epdCount, void*epd, size_t len);

// keyboard led controls
uint8_t usbGetFlags(int _usb_num);
void usbSetFlags( int _usb_num, uint8_t flags );

// void setCPUDelay( uint8_t ticks );
// int64_t get_system_time_us();

typedef struct {
  union {
    struct {
      int dp;
      int dm;
    };
    int pins[2];
  };
} usb_port_pins_config_t;


// pins configuration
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
void usb_set_calibration_delay(uint8_t nops_idx);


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
} HIDDescriptor;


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


//// whatever that was
// typedef struct
// {
//   uint8_t bLength;
//   uint8_t bType;
//   uint16_t wLang;
// } sStrDesc;


#endif
