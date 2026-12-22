#pragma once

#include <Arduino.h>
#include <sdkconfig.h>
#include "esp_idf_version.h"
#include "driver/gptimer.h" // general purpose timer

#define __USB_SOFT_HOST_HPP_

#if !defined ESP_IDF_VERSION_MAJOR || (defined ESP_IDF_VERSION_MAJOR && (ESP_IDF_VERSION_MAJOR < 5 || (ESP_IDF_VERSION_MAJOR == 5 && ESP_IDF_VERSION_MINOR < 5)))
  #error "This espressif core is too old, minimum 5.5 required, use an earlier version of this library for older core versions"
#endif


extern "C"
{
  #include "usb_host.h"
}

// default callbacks on enumeration and data events
void defaultOnPlugCb( uint8_t usb_num );
void defaultOnUnplugCb( uint8_t usb_num );
void defaultOnDetectCB( uint8_t usb_num, usb_dev_descriptor_t* dev_descriptor);
void defaultOnDisconnectCB( uint8_t usb_num );
void defaultOnDataCb(uint8_t usb_num, int ifaceNum, int edp_num, hid_msg_t* hidMsg);
void defaultOnConfigDescCB( uint8_t usb_num, int cfg_num, hid_config_descriptor_t *lcfg, size_t len );
void defaultOnIfaceDescCb(uint8_t usb_num, int cfg_num, int iface_num, hid_iface_descriptor_t* sIntf, size_t len);
void defaultOnHIDDevDescCb(uint8_t usb_num, int cfg_num, int iface_num, int hid_num, hid_dev_descriptor_t*hid, size_t len);
void defaultOnEPDescCb(uint8_t usb_num, int cfg_num, int intfCount, int edp_num, hid_endpoint_descriptor_t*epd, size_t len);
void defaultOnDataCB(uint8_t ifaceNum, uint8_t byte_depth, const uint8_t* data, uint8_t data_len); // kept for debugging, use onInterfaceData(Default_DataCb) instead

// user callback signatures shared with upper layer
typedef void(*ush_onplug)( uint8_t usb_num );
typedef void(*ush_onunplug)( uint8_t usb_num );
typedef void(*ush_ondetect)( uint8_t usb_num, usb_dev_descriptor_t* device );
typedef void(*ush_onhidreport)(uint8_t usb_num, int ifaceCount, int edp_num, hid_msg_t* hidMsg);
typedef void(*ush_ondisconnect)( uint8_t usb_num );
typedef void(*ush_onconfigdesc)( uint8_t ref, int cfg_num, hid_config_descriptor_t *lcfg, size_t len );
typedef void(*ush_onifacedesc)( uint8_t ref, int cfg_num, int iface_num, hid_iface_descriptor_t* sIntf, size_t len);
typedef void(*ush_onhiddevdesc)( uint8_t ref, int cfg_num, int iface_num, int hid_dev_num, hid_dev_descriptor_t*hid, size_t len);
typedef void(*ush_onepdesc)( uint8_t ref, int cfg_num, int iface_num, int edp_num, hid_endpoint_descriptor_t*epd, size_t len);
typedef void(*ush_print)( uint8_t usb_num, uint8_t byte_depth, const uint8_t* data, uint8_t data_len ); // kept for debug
//typedef void(*ush_onblinkcb)( uint8_t usb_num, int on_off );
typedef void(*ush_ontick)();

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


// Descriptors storage for active devices.
// This is ugly, don't rely on this as it'll hopefully be replaced soon.
struct ush_hid_full_device_t
{
  // cfg1 -> iface1 -> dev desc1
  //      |         \> edp desc1
  //      |> iface2 -> dev desc2
  //                \> edp desc2
  // cfg2 ...
  // // Deliberately limited to avoid
  #define NUM_CFG_DESC   2
  #define NUM_IFACE_DESC 2
  #define NUM_HID_DESC   2
  #define NUM_EDP_DESC   2

  usb_dev_descriptor_t dev_desc = usb_dev_descriptor_t();
  hid_config_descriptor_t cfg_desc[NUM_CFG_DESC];
  hid_iface_descriptor_t iface_desc[NUM_CFG_DESC][NUM_IFACE_DESC];
  hid_dev_descriptor_t hid_dev_desc[NUM_IFACE_DESC][NUM_HID_DESC];
  hid_endpoint_descriptor_t hid_edp_desc[NUM_IFACE_DESC][NUM_EDP_DESC];

  bool plugged{false};
  bool ready{false};
};


class USB_SOFT_HOST
{
  public:
    bool init( usb_pins_config_t pconf );
    bool init( usb_pins_config_t pconf, ush_callbacks_t callbacks );
    bool init( usb_pins_config_t pconf, ush_ondetect detectCB, ush_print onDataCB = defaultOnDataCB, ush_ontick onTaskTickCB = nullptr, ush_ondisconnect onDisconnectCB = nullptr );

    void setOnHIDReport( ush_onhidreport cb ); // keypress/mouse move, etc coming from a connected hid device
    void setOndetectCb( ush_ondetect onDetectCB ); // device detected (idVendor, idProduct)
    void setOnConfigDescCb( ush_onconfigdesc cb ); // device configuration descriptor (maxPower)
    void setOnIfaceDescCb( ush_onifacedesc cb ); // device interface descriptor (class, subclass and endpoints count)
    void setOnHIDDevDescCb( ush_onhiddevdesc cb ); // hid device descriptor (e.g. country code, report type)
    void setOnEPDescCb( ush_onepdesc cb ); // endpoint descriptor (type, packet payload size, interval)
    void setOnDisconnectCb( ush_ondisconnect onDisconnectCB ); // device disconnected

    void setActivityBlinker( ush_onblinkcb onActivityCB ); // calls user blink func( usb_num, on_off ) on HID activity
    void setTaskPriority( uint8_t p ) { task_priority = p; };
    void setTimerPriority( uint8_t p ) { timer_int_priority = p; };
    void setTaskCore( uint8_t c ) { core = c; }
    void setBlinkPin( gpio_num_t pin_number );
    void setTaskTicker( ush_ontick onTaskTickCB ); // to debug HID task
    void setCalibration(uint8_t cycles);
    int16_t getCalibration();

    [[deprecated("Renamed setOnHIDReport()")]]    void setOnDataCb( ush_onhidreport cb )        { setOnHIDReport(cb); }
    [[deprecated("Renamed setOnConfigDescCb()")]] void setOnConfigDescCB( ush_onconfigdesc cb ) { setOnConfigDescCb(cb); }
    [[deprecated("Renamed setOnDisconnectCb()")]] void setOndisconnectCb( ush_ondisconnect cb ) { setOnDisconnectCb(cb); }
    [[deprecated("Renamed setOnDataCb()")]]       void setPrintCb( ush_print onPrintCb )        { setOnDataCb(onPrintCb); }
    [[deprecated("Kept for legacy but does nothing to gptimer, may be removed in future versions")]]
    void setISRAllocFlag( int alloc_flags ); // ESP_INTR_FLAG_IRAM, ESP_INTR_FLAG_LEVEL2 or ESP_INTR_FLAG_LEVEL3``

    // those probably aren't needed any more, kept for legacy but untested
    void TimerPause();
    void TimerResume();

    // kept for debug
    void setOnDataCb( ush_print onDataCB );

    static void setNotifyOnChangeOnly( uint8_t usb_num, bool ignore_duplicates );

    static ush_hid_full_device_t hid_devices[4]; // ~512 bytes

  private:
    usb_pins_config_t usb_pins_config;
    gptimer_handle_t gptimer = NULL;

    bool timer_init_done = false;
    bool inited = false;
    bool paused = false;

    uint8_t task_priority = 5; // TODO: default task priority configMAX_PRIORITIES e.g. ESP32P4 wants 16 while ESP32 is okay with the defaults
    uint8_t timer_int_priority = 3; // timer interrupt priority, setting this to 3 improved the loop with ESP32
    uint8_t core = ARDUINO_RUNNING_CORE; //xPortGetCoreID();

    int intr_alloc_flags = ESP_INTR_FLAG_IRAM;

    bool preInit();
    int timerInit();

    static gpio_num_t blink_gpio;
    static void onLedBlinkDefault(uint8_t usb_num, int on_off);

    // TODO: move these to separate classes
    static void onPlug( uint8_t usb_num );
    static void onUnplug(  uint8_t usb_num );
    static void onHIDReport( uint8_t usb_num, int iface_num, int edp_num, hid_msg_t* hid_report );
    static void onDeviceDetect( uint8_t usb_num, usb_dev_descriptor_t* device, const uint8_t*desc_buf, size_t buf_size );
    static int onDescriptors( uint8_t usb_num, const uint8_t*descr_buf, size_t buf_size); // must return endpoints count!
    static void onConfigDescriptor( uint8_t ref, int cfg_num, hid_config_descriptor_t*cfg, size_t len );
    static void onInterfaceDescriptor( uint8_t ref, int cfg_num, int iface_num, hid_iface_descriptor_t* desc_iface, size_t len );
    static void onDeviceDescriptor( uint8_t ref, int cfg_num, int iface_num, int hid_num, hid_dev_descriptor_t*hid, size_t len );
    static void onEndpointDescriptor( uint8_t ref, int cfg_num, int iface_num, int edp_num, hid_endpoint_descriptor_t*desc_epd, size_t len );
    static void onDisconnect( uint8_t usb_num );
    static void onActivity( uint8_t usb_num, int on_off );
    static void onData( uint8_t usb_num, uint8_t byte_depth, const uint8_t* data, uint8_t data_len ); // kept for debug

    // host activity
    static volatile bool ush_led_updated[NUM_USB];
    static volatile bool ush_led_update_processed[NUM_USB];
    static volatile int ush_led_update_count[NUM_USB];
    static volatile int ush_led_value[NUM_USB];

    static bool xQueueSender(const ush_q_msg_t *msg); // usb_host message xQueue sender
    static ush_callbacks_t callbacks; // user callbacks triggered by xQueue receiver
    static void HIDTask(void *arg); // hid task loop to receive queued messages
};


extern USB_SOFT_HOST USH;
