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
typedef sDevDesc  usb_dev_descriptor_t;
typedef sCfgDesc  hid_config_descriptor_t;
typedef sIntfDesc hid_iface_descriptor_t;
typedef sHIDDesc  hid_dev_descriptor_t;
typedef sEPDesc   hid_endpoint_descriptor_t;
typedef sHIDMsg   hid_msg_t;

// default callbacks on enumeration and data events
void Default_USB_DetectCB( uint8_t usbNum, usb_dev_descriptor_t* dev_descriptor);
void Default_USB_DisconnectCB( uint8_t usbNum );
void Default_DataCb(uint8_t usbNum, int ifaceNum, int edpCount, hid_msg_t* hidMsg);
void Default_USB_ConfigDescCB( uint8_t ref, int cfgCount, void *lcfg, size_t len );
void Default_USB_IfaceDescCb(uint8_t ref, int cfgCount, int sIntfCount, void* sIntf, size_t len);
void Default_USB_HIDDevDescCb(uint8_t ref, int cfgCount, int sIntfCount, int hidCount, void*hid, size_t len);
void Default_USB_EPDescCb(uint8_t ref, int cfgCount, int epdCount, void*epd, size_t len);
void Default_USB_DataCB(uint8_t ifaceNum, uint8_t byte_depth, uint8_t* data, uint8_t data_len); // kept for debugging, use onInterfaceData(Default_DataCb) instead

// callback signatures
typedef void(*ush_ondetect)( uint8_t usbNum, sDevDesc* device );
typedef void(*ush_onifacedata)(uint8_t usbNum, int ifaceCount, int edpCount, sHIDMsg* hidMsg);
typedef void(*ush_ondisconnect)( uint8_t usbNum );
typedef void(*ush_onconfigdesc)( uint8_t ref, int cfgCount, void *lcfg, size_t len );
typedef void(*ush_onifacedesc)(uint8_t ref, int cfgCount, int sIntfCount, void* sIntf, size_t len);
typedef void(*ush_onhiddevdesc)(uint8_t ref, int cfgCount, int sIntfCount, int hidCount, void*hid, size_t len);
typedef void(*ush_onepdesc)(uint8_t ref, int cfgCount, int epdCount, void*epd, size_t len);
typedef void(*ush_print)( uint8_t usbNum, uint8_t byte_depth, uint8_t* data, uint8_t data_len ); // kept for debug
// cpp task ticker
typedef void(*ush_ontick)();

// callbacks holder
struct ush_callbacks_t
{
  ush_onifacedata  onInterfaceData       {Default_DataCb}; // on keypress/release/push/click/move
  ush_ondetect     onDeviceDetect        {Default_USB_DetectCB};
  ush_onconfigdesc onConfigDescriptor    {Default_USB_ConfigDescCB};
  ush_onifacedesc  onInterfaceDescriptor {Default_USB_IfaceDescCb};
  ush_onhiddevdesc onDeviceDescriptor    {Default_USB_HIDDevDescCb};
  ush_onepdesc     onEndpointDescriptor  {Default_USB_EPDescCb};
  ush_ondisconnect onDisconnect          {Default_USB_DisconnectCB};
  ush_print        onData                {nullptr}; // kept for DEBUG
};


class USB_SOFT_HOST
{
  public:
    bool init( usb_pins_config_t pconf );
    bool init( usb_pins_config_t pconf, ush_callbacks_t callbacks );
    bool init( usb_pins_config_t pconf, ush_ondetect detectCB, ush_print onDataCB = Default_USB_DataCB, ush_ontick onTickCB = nullptr, ush_ondisconnect onDisconnectCB = nullptr );

    void setOnDataCb( ush_onifacedata cb ); // keypress/mouse move, etc coming from a connected hid device
    void setOndetectCb( ush_ondetect onDetectCB ); // device detected (idVendor, idProduct)
    void setOnDisconnectCb( ush_ondisconnect onDisconnectCB ); // device disconnected
    void setOnConfigDescCb( ush_onconfigdesc cb ); // device configuration descriptor (maxPower)
    void setOnIfaceDescCb( ush_onifacedesc cb ); // device interface descriptor (class, subclass and endpoints count)
    void setOnHIDDevDescCb( ush_onhiddevdesc cb ); // hid device descriptor (e.g. country code, report type)
    void setOnEPDescCb( ush_onepdesc cb ); // endpoint descriptor (type, packet payload size, interval)

    void setTaskTicker( ush_ontick onTickCB );
    void setActivityBlinker( onledblinkcb_t onActivityCB );
    void setTaskPriority( uint8_t p ) { priority = p; };
    void setTaskCore( uint8_t c ) { core = c; }
    void setBlinkPin( gpio_num_t pin_number );

    [[deprecated("Renamed setOnConfigDescCb()")]] void setOnConfigDescCB( ush_onconfigdesc cb ) { setOnConfigDescCb(cb); };
    [[deprecated("Renamed setOnDisconnectCb()")]] void setOndisconnectCb( ush_ondisconnect cb ) { setOnDisconnectCb(cb); };
    [[deprecated("Renamed setOnDataCb()")]] void setPrintCb( ush_print onPrintCb ) { setOnDataCb(onPrintCb); };
    [[deprecated("Kept for legacy but does nothing to gptimer, may be removed in future versions")]]
    void setISRAllocFlag( int alloc_flags ); // ESP_INTR_FLAG_IRAM, ESP_INTR_FLAG_LEVEL2 or ESP_INTR_FLAG_LEVEL3``

    // those probably aren't needed any more, kept for legacy but untested
    void TimerPause();
    void TimerResume();

    // kept for debug
    void setOnDataCb( ush_print onDataCB );

  private:
    usb_pins_config_t usb_pins_config;
    gptimer_handle_t gptimer = NULL;

    bool timer_init_done = false;
    bool inited = false;
    bool paused = false;

    uint8_t priority = 5; // TODO: default task priority configMAX_PRIORITIES
    uint8_t core = 0; // TODO: default core

    int intr_alloc_flags = ESP_INTR_FLAG_IRAM;

    static gpio_num_t blink_gpio;
    static void onLedBlinkDefault(int on_off);

    int timerInit();
    bool preInit();

    static void xQueueSender(ush_q_msg_t _msg); // usb_host message xQueue sender
    static ush_callbacks_t callbacks; // callbacks triggered by xQueue receiver
    static void HIDTask(void *arg); // hid task loop to receive queued messages

    static void (*onTick)();
};


extern USB_SOFT_HOST USH;
