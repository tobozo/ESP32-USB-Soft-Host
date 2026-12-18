#ifndef  USB_HOST_H
#define USB_HOST_H

#include <sdkconfig.h>
#include "esp_idf_version.h"

// Load TinyUSB host and hid headers, especially the tusb_desc_* structs
#if __has_include("tusb.h")
  #include "tusb.h"
#else
  #include "./tusb/tusb_types.h"
#endif

#if !defined ESP_IDF_VERSION_MAJOR || (defined ESP_IDF_VERSION_MAJOR && (ESP_IDF_VERSION_MAJOR < 5 || (ESP_IDF_VERSION_MAJOR == 5 && ESP_IDF_VERSION_MINOR < 5)))
  #error "ESP32-USB-Soft-Host requires esp-idf 5.5.x or newer"
#endif

#if ARDUHAL_LOG_LEVEL >= ARDUHAL_LOG_LEVEL_DEBUG
  #define DEBUG_ALL
#endif

// Figure out what kind of 'nop' provider will be used in our cpuDelay().
// ESP32 classic has memory protection disabled and MALLOC_CAP_EXEC available, but other models don't.
// With MALLOC_CAP_EXEC, a single block of N*asm nop's is pushed in an executable memory segment.
// Without MALLOC_CAP_EXEC, one of these is picked:
//  - 256*nop_pad functions are put in IRAM, only one of them will be used after calibration. Adds ~10 ticks overhead.
//  - plain esp_cpu_get_cycle_count() loop, for compatibility (e.g. ESP32P4) but smaller resolution.
// Opcodes for both Xtensa and RISCV are provided so that this library can be used with a custom arduino esp32 core when
// memory protection is explicitely disabled.
#if defined CONFIG_IDF_TARGET_ESP32 || (defined CONFIG_IDF_TARGET_ESP32C3 && !defined CONFIG_ESP_SYSTEM_MEMPROT_FEATURE)
  // Memprot is disabled, MALLOC_CAP_EXEC is available.
  #define USH_USE_ASM_NOPS
#elif defined CONFIG_IDF_TARGET_ESP32S3
  // Use the nops[256] array from nops.hpp.
  #define USH_USE_NOP_PAD
#else
  // Use an esp_cpu_get_cycle_count() loop -> ~1.5% precision loss but compatible with every ESP32.
  #define USH_USE_CPU_CYCLES
#endif

#if defined CONFIG_SOC_DEDICATED_GPIO_SUPPORTED
  #define USE_DEDIC_GPIO
#endif

#if defined DEBUG_ALL
  void ush_set_capture_port( uint8_t port_mask );
  void ush_set_max_cap_count( uint16_t max );
  void ush_reset_capture();
  void ush_print_capture();
  extern bool ush_debug_buffer_full;
#endif


#define TIMER_INTERVAL0_SEC   (0.001) // sample test interval for the first timer
// non configured device -  must be zero
#define  ZERO_USB_ADDRESS     0
// any number less 127, but no zero
#define  ASSIGNED_USB_ADDRESS 3
// usb ports in this hub
#define  NUM_USB              4


  void setCPUDelay(uint8_t ticks);
extern void (*cpuDelay)();

// TODO: suspend/resume

// hid keyboard led controls
uint8_t usbGetFlags(uint8_t usb_num);
void usbSetFlags(uint8_t usb_num, uint8_t flags );
void usbSetIfaceFlag( uint8_t usb_num, uint8_t ifaceNum );

void usbNotifyOnChangeOnly( uint8_t usb_num, bool ignore_duplicates );

// experimental for fast boot: bypass calibration by injecting cpudelay known good value
void usb_set_calibration_delay(uint8_t nops_idx);
int16_t usb_get_calibration_delay();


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


int usb_host_init();
void usb_host_set_pins(usb_pins_config_t pins_config);


// HID message
typedef struct
{
  uint8_t len;
  uint8_t data[8];
} sHIDMsg;



// Alias TinyUSB types with old C driver types for legacy
typedef tusb_desc_device_t sDevDesc;        // Device Descriptor
typedef tusb_desc_configuration_t sCfgDesc; // Configuration Descriptor
typedef tusb_desc_interface_t sIntfDesc;    // Interface Descriptor
typedef tusb_hid_descriptor_hid_t sHIDDesc; // HID Device Descriptor
typedef tusb_desc_endpoint_t sEPDesc;       // EndPoint Descriptor

// More aliases for cpp layer legacy
typedef sDevDesc  usb_dev_descriptor_t;      // A.K.A. tusb_desc_device_t
typedef sCfgDesc  hid_config_descriptor_t;   // A.K.A. tusb_desc_configuration_t
typedef sIntfDesc hid_iface_descriptor_t;    // A.K.A. tusb_desc_interface_t
typedef sHIDDesc  hid_dev_descriptor_t;      // A.K.A. tusb_hid_descriptor_hid_t
typedef sEPDesc   hid_endpoint_descriptor_t; // A.K.A. tusb_desc_endpoint_t
typedef sHIDMsg   hid_msg_t;

// queue message types between usb_host and cpp app layer
typedef enum : uint8_t {
  USH_PLUG,
  USH_UNPLUG,
  USH_DISCOVER,    // descriptors
  USH_HID_MSG,     // HID message
} ush_msg_type_t;



// queue message
typedef struct {
  hid_msg_t *hidMsg;   // 4 bytes (aligned at offset 0)
  uint8_t usb_num;     // 1 byte
  uint8_t type;        // 1 byte (if using uint8_t enum)
  uint8_t iface_num;   // 1 byte
  uint8_t edp_num;     // 1 byte
} ush_q_msg_t;

typedef bool (*ush_xqueue_sender_t)(const ush_q_msg_t *msg); // queue sender callback
void ush_set_queue_sender( ush_xqueue_sender_t xQueueSender ); // queue sender callback setter

// user callback signatures shared with upper layer
typedef void(*ush_onplug)( uint8_t usb_num );
typedef void(*ush_onunplug)( uint8_t usb_num );
typedef void(*ush_ondetect)( uint8_t usb_num, sDevDesc* device );
typedef void(*ush_onhidreport)(uint8_t usb_num, int ifaceCount, int edp_num, hid_msg_t* hidMsg);
typedef void(*ush_ondisconnect)( uint8_t usb_num );
typedef void(*ush_onconfigdesc)( uint8_t ref, int cfg_num, sCfgDesc *lcfg, size_t len );
typedef void(*ush_onifacedesc)( uint8_t ref, int cfg_num, int iface_num, sIntfDesc* sIntf, size_t len);
typedef void(*ush_onhiddevdesc)( uint8_t ref, int cfg_num, int iface_num, int hid_dev_num, sHIDDesc*hid, size_t len);
typedef void(*ush_onepdesc)( uint8_t ref, int cfg_num, int iface_num, int edp_num, sEPDesc*epd, size_t len);
typedef void(*ush_print)( uint8_t usb_num, uint8_t byte_depth, const uint8_t* data, uint8_t data_len ); // kept for debug
typedef void(*ush_onblinkcb)( uint8_t usb_num, int on_off );
typedef void(*ush_ontick)();


// esp32 builtin led activity blinker
//typedef void(*onledblinkcb_t)( int on_off );
void ush_set_on_led_blink_cb( ush_onblinkcb cb );
extern void (*onLedBlinkCb)( uint8_t usb_num, int on_off);

// user callbacks holder
typedef struct
{
  ush_onplug        onPlug                ;
  ush_onunplug      onUnplug              ;
  ush_onhidreport   onHIDReport           ;
  ush_ondetect      onDeviceDetect        ;
  ush_onconfigdesc  onConfigDescriptor    ;
  ush_onifacedesc   onInterfaceDescriptor ;
  ush_onhiddevdesc  onDeviceDescriptor    ;
  ush_onepdesc      onEndpointDescriptor  ;
  ush_ondisconnect  onDisconnect          ;
  ush_onblinkcb     onActivity            ;
  ush_print         onData                ;
  ush_ontick        onTaskTick            ;
} ush_callbacks_t;

// hid and host loop for the timer an task
bool usb_host_loop();
void ush_get_descriptors( uint8_t portNum, tusb_desc_device_t** dev, uint8_t** buf, size_t*len );

#endif
