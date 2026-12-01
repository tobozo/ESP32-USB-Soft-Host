#pragma once

#include <Arduino.h>
#include <sdkconfig.h>
#include "esp_idf_version.h"

#define __USB_SOFT_HOST_HPP_

#if !defined ESP_IDF_VERSION_MAJOR || (defined ESP_IDF_VERSION_MAJOR && (ESP_IDF_VERSION_MAJOR < 5 || (ESP_IDF_VERSION_MAJOR == 5 && ESP_IDF_VERSION_MINOR < 5)))
  #error "This espressif core is too old, minimum 5.5 required, use an earlier version of this library for older core versions"
#endif


extern "C"
{
  #include "usb_host.h"
}

// alias some types from usb_host.h
typedef sDevDesc      usb_dev_descriptor_t;
typedef sCfgDesc      hid_config_descriptor_t;
typedef sIntfDesc     hid_iface_descriptor_t;
typedef HIDDescriptor hid_dev_descriptor_t;


struct USBMessage
{
  uint8_t src;
  uint8_t len;
  uint8_t data[0x8];
};

// cpp task ticker
typedef void (*ontick_t)();


class USB_SOFT_HOST
{
  public:
    bool init( usb_pins_config_t pconf, ondetectcb_t detectCB = Default_USB_DetectCB, printcb_t onDataCB = Default_USB_DataCB, ontick_t onTickCB = nullptr, ondisconnectcb_t onDisconnectCB = nullptr );
    void setOnDataCb( printcb_t onDataCB );
    [[deprecated("Renamed setOnDataCb()")]] void setPrintCb( printcb_t onPrintCb ) { setOnDataCb(onPrintCb); };
    void setOndetectCb( ondetectcb_t onDetectCB );
    void setOndisconnectCb( ondisconnectcb_t onDisconnectCB );
    void setOnConfigDescCb( onconfigdesccb_t cb );
    [[deprecated("Renamed setOnConfigDescCb()")]] void setOnConfigDescCB( onconfigdesccb_t cb ) { setOnConfigDescCb(cb); };

    void setOnIfaceDescCb( onifacedesccb_t cb );
    void setOnHIDDevDescCb( onhiddevdesccb_t cb );
    void setOnEPDescCb( onepdesccb_t cb );

    void setTaskTicker( ontick_t onTickCB );
    void setActivityBlinker( onledblinkcb_t onActivityCB );
    void setTaskPriority( uint8_t p ) { priority = p; };
    void setTaskCore( uint8_t c ) { core = c; }
    void setBlinkPin( gpio_num_t pin_number );
    void setISRAllocFlag( int alloc_flags ); // ESP_INTR_FLAG_IRAM, ESP_INTR_FLAG_LEVEL2 or ESP_INTR_FLAG_LEVEL3``
    // use those to avoid the pesky "Guru Meditation Error: Core 1 panic'ed (Cache disabled but cached memory region accessed)" error
    // may happen when using SPIFFS, SD or other IRAM driven libraries
    void TimerPause();
    void TimerResume();

  private:
    usb_pins_config_t usb_pins_config;
    gptimer_handle_t gptimer = NULL;

    bool timer_init_done = false;
    bool inited = false;
    bool paused = false;

    uint8_t priority = 5; // TODO: default task priority configMAX_PRIORITIES
    uint8_t core = 0; // TODO: default core

    int intr_alloc_flags = ESP_INTR_FLAG_IRAM;

    gpio_num_t blink_gpio = GPIO_NUM_NC;

    int timerInit();
    bool preInit();

    static void HIDTask(void *arg);

    static void onUSBMessageDecode(uint8_t src, uint8_t len, uint8_t *data);

    static void (*onData)(uint8_t usbNum, uint8_t byte_depth, uint8_t* data, uint8_t data_len);
    static void (*onTick)();
};


extern USB_SOFT_HOST USH;
