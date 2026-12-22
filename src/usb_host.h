#ifndef  USB_HOST_H
#define USB_HOST_H

#include <sdkconfig.h>
#include "esp_idf_version.h"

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


// non configured device -  must be zero
#define  ZERO_USB_ADDRESS     0
// any number less 127, but no zero
#define  ASSIGNED_USB_ADDRESS 3
// usb ports in this hub (min 1 max 4)
#define  NUM_USB              4


#include "./ush_types.h"

void ush_set_queue_sender( ush_xqueue_sender_t xQueueSender ); // queue sender callback setter

uint8_t usbGetFlags(uint8_t usb_num); // hid keyboard led controls
void usbSetFlags(uint8_t usb_num, uint8_t flags ); // hid keyboard led controls
void usbNotifyOnChangeOnly( uint8_t usb_num, bool ignore_duplicates ); // hid report spam control

// esp32 led activity blinker

extern ush_onblinkcb onLedBlinkCb;
void ush_set_on_led_blink_cb(ush_onblinkcb cb );

// hid and host loop for the timer an task
bool usb_host_loop();
void ush_get_descriptors( uint8_t portNum, tusb_desc_device_t** dev, uint8_t** buf, size_t*len );

// experimental for fast boot: bypass calibration by injecting cpudelay known good value
void usb_set_calibration_delay(uint8_t nops_idx);
int16_t usb_get_calibration_delay();

int usb_host_init();
void usb_host_set_pins(usb_pins_config_t pins_config);

void setCPUDelay(uint8_t ticks);
extern void (*cpuDelay)();


#if defined DEBUG_ALL
  void ush_set_capture_port( uint8_t port_mask );
  void ush_set_max_cap_count( uint16_t max );
  void ush_reset_capture();
  void ush_print_capture();
  extern bool ush_debug_buffer_full;
#endif


#endif
