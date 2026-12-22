#if !defined USH_TYPES_H
#define USH_TYPES_H

// Load TinyUSB host and hid headers, especially the tusb_desc_* structs
#if __has_include("tusb.h")
  #include "tusb.h"
#else
  #include "./tusb/tusb_types.h"
#endif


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


// HID message
typedef struct
{
  uint8_t len;
  uint8_t data[8];
} hid_msg_t;


// Alias TinyUSB types with old C driver types for legacy
typedef tusb_desc_device_t        usb_dev_descriptor_t     ; // Device Descriptor
typedef tusb_desc_configuration_t hid_config_descriptor_t  ; // Configuration Descriptor
typedef tusb_desc_interface_t     hid_iface_descriptor_t   ; // Interface Descriptor
typedef tusb_hid_descriptor_hid_t hid_dev_descriptor_t     ; // HID Device Descriptor
typedef tusb_desc_endpoint_t      hid_endpoint_descriptor_t; // EndPoint Descriptor

// Old aliases for v0.x legacy
[[deprecated("Renamed usb_dev_descriptor_t")]]      typedef usb_dev_descriptor_t      sDevDesc ; // A.K.A. tusb_desc_device_t
[[deprecated("Renamed hid_config_descriptor_t")]]   typedef hid_config_descriptor_t   sCfgDesc ; // A.K.A. tusb_desc_configuration_t
[[deprecated("Renamed hid_iface_descriptor_t")]]    typedef hid_iface_descriptor_t    sIntfDesc; // A.K.A. tusb_desc_interface_t
[[deprecated("Renamed hid_dev_descriptor_t")]]      typedef hid_dev_descriptor_t      sHIDDesc ; // A.K.A. tusb_hid_descriptor_hid_t
[[deprecated("Renamed hid_endpoint_descriptor_t")]] typedef hid_endpoint_descriptor_t sEPDesc  ; // A.K.A. tusb_desc_endpoint_t
[[deprecated("Renamed hid_msg_t")]]                 typedef hid_msg_t                 sHIDMsg  ;

// Queue message types between usb_host and cpp app layer
typedef enum : uint8_t {
  USH_NONE,
  USH_PLUG,
  USH_UNPLUG,
  USH_DISCOVER,   // Descriptors ready to be parsed
  USH_HID_MSG,    // HID report
} ush_msg_type_t;

// Queue messages
typedef struct {
  hid_msg_t *report;   // HID report
  ush_msg_type_t type; // Queue message type
  uint8_t usb_num;
  uint8_t iface_num;
  uint8_t edp_num;
} ush_q_msg_t;

typedef void(*ush_onblinkcb)( uint8_t usb_num, int on_off );
typedef bool (*ush_xqueue_sender_t)(const ush_q_msg_t *msg); // queue sender callback

#endif
