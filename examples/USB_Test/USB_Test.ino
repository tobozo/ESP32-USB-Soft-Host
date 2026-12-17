
#include <ESP32-USB-Soft-Host.h>

#if defined ARDUINO_LOLIN_S3 || defined ARDUINO_LOLIN_S3_PRO
  // NOTE: if USB-CDC is enabled (runs on core 1) pin USB-Soft-Host to core 0
  #define PROFILE_NAME "LOLIN S3 Pro"
  #define DP_P0  15
  #define DM_P0  16
  #define DP_P1  17
  #define DM_P1  18
  #define DP_P2   4
  #define DM_P2   5
  #define DP_P3   6
  #define DM_P3   7
  #define RGB_PIN 38
#elif defined ARDUINO_LOLIN_D32_PRO
  // [KO] 15/13 : unassigned pins seem unresponsive
  // [OK] 22/23 : pins for MOSI/SCK work just fine
  #define PROFILE_NAME "LOLIN D32 Pro"
  #define DP_P0  22  // always enabled
  #define DM_P0  21  // always enabled
  #define DP_P1  -1
  #define DM_P1  -1
  #define DP_P2  -1
  #define DM_P2  -1
  #define DP_P3  -1
  #define DM_P3  -1
#elif defined ARDUINO_M5STACK_Core2
  // [OK] 33/32 are the GROVE port pins for I2C, but there are other devices interferring on the bus
  #define PROFILE_NAME "M5Stack Core2"
  #define DP_P0  33  // always enabled NOTE: pin >= 32
  #define DM_P0  32  // always enabled NOTE: pin >= 32
  #define DP_P1  -1
  #define DM_P1  -1
  #define DP_P2  -1
  #define DM_P2  -1
  #define DP_P3  -1
  #define DM_P3  -1
#elif defined ARDUINO_M5STACK_FIRE
  // [KO] 16/17 : GROVE port pins for RX2/TX2 but seem unresponsive
  // [KO] 21/22 : GROVE port pins for SDA/SCL, but there are other devices interferring on the bus
  // [KO] 26/36 : GROVE port pins for I/O but seem unresponsive
  #define PROFILE_NAME "M5Stack Fire"
  #define DP_P0  16  // always enabled
  #define DM_P0  17  // always enabled
  #define DP_P1  -1
  #define DM_P1  -1
  #define DP_P2  -1
  #define DM_P2  -1
  #define DP_P3  -1
  #define DM_P3  -1
#elif defined ARDUINO_M5Stack_Core_ESP32
  // [OK] 16/17 : M5Bottom pins for RX2/TX2 work just fine
  #define PROFILE_NAME "M5Stack Gray"
  #define DP_P0  16  // always enabled
  #define DM_P0  17  // always enabled
  #define DP_P1  -1
  #define DM_P1  -1
  #define DP_P2  -1
  #define DM_P2  -1
  #define DP_P3  -1
  #define DM_P3  -1
#elif defined CONFIG_IDF_TARGET_ESP32C3
  #define PROFILE_NAME "ESP32 C3 Dev module"
  #define DP_P0   6
  #define DM_P0   8
  #define DP_P1  -1
  #define DM_P1  -1
  #define DP_P2  -1
  #define DM_P2  -1
  #define DP_P3  -1
  #define DM_P3  -1
#elif defined CONFIG_IDF_TARGET_ESP32S2
  #define LOAD_TINYUSB
  #define PROFILE_NAME "ESP32 S2 Dev module"
  // [/!\] 20/19 = (USB RS/TS), might be unresponsive
  #define DP_P0  20 // ok ESP32-S2-Kaluga
  #define DM_P0  19 // ok ESP32-S2-Kaluga
  #define DP_P1  9  // ok ESP32-S2-Kaluga
  #define DM_P1  8  // ok ESP32-S2-Kaluga
  #define DP_P2  11 // ok ESP32-S2-Kaluga
  #define DM_P2  10 // ok ESP32-S2-Kaluga
  #define DP_P3  13 // ok ESP32-S2-Kaluga
  #define DM_P3  12 // ok ESP32-S2-Kaluga
#elif defined ARDUINO_M5STACK_TAB5 // WARNING: Tab5 not working yet, needs dedic_gpio* to be fixed
  #include <M5Unified.h> // Tab5 need some registers poked to power the PortA
  #define PROFILE_NAME "M5Tab5 / ESP32 P4" // Currently broken
  #define DP_P0   53 // PortA NOTE: pin >= 32
  #define DM_P0   54 // PortB NOTE: pin >= 32
  #define DP_P1   -1// 4//-1//47 // M-Bus (free) NOTE: pin >= 32
  #define DM_P1   -1// 2//-1//48 // M-Bus (free) NOTE: pin >= 32
  #define DP_P2   -1//17 // M-Bus (free)
  #define DM_P2   -1//16 // M-Bus (PC_IN)
  #define DP_P3   -1//19 // M-Bus (MOSI)
  #define DM_P3   -1//18 // M-Bus (MISO)
#elif defined ARDUINO_M5STACK_CORES3
  // NOTE: if USB-CDC is enabled (runs on core 1) pin USB-Soft-Host to core 0
  #include <M5Unified.h> // CoreS3 need some registers poked to power the PortA while charging
  #define PROFILE_NAME "M5Stack CoreS3"
  #define DP_P0   9 // PortB
  #define DM_P0   8 // PortB
  #define DP_P1   1 // PortA
  #define DM_P1   2 // PortA
  #define DP_P2   18 // PortC
  #define DM_P2   17 // PortC
  #define DP_P3  -1
  #define DM_P3  -1
#else // defined CONFIG_IDF_TARGET_ESP32
  // default pins tested on ESP32-Wroom
  #define PROFILE_NAME "Default Wroom"
  #define DP_P0  16  // always enabled
  #define DM_P0  17  // always enabled
  #define DP_P1  22 // -1 to disable
  #define DM_P1  23 // -1 to disable
  #define DP_P2  18 // -1 to disable
  #define DM_P2  19 // -1 to disable
  #define DP_P3  13 // -1 to disable
  #define DM_P3  15 // -1 to disable
  // #define DP_P3  33 // NOTE: pin >= 32
  // #define DM_P3  32 // NOTE: pin >= 32
#endif

// used to save calibration value and provide faster boot
#include <Preferences.h>
Preferences prefs;

// Optional: load lsusb utils for class/proto/id text labels
#include <usb.org/lsusb_info.h>

#if defined RGB_PIN
static void onRBGLedBlink( uint8_t usb_num, int on_off )
{
  static uint8_t r=0,g=0,b=0;
  switch( usb_num ) {
    case 1: g = on_off ? 10 : 0; break;
    case 2: b = on_off ? 10 : 0; break;
    default:
    case 3: r = on_off ? 10 : 0; break;
  }
  rgbLedWrite(RGB_PIN, r, g, b);    // Off
}
#endif



static void onDeviceDetect( uint8_t usb_num, tusb_desc_device_t* device )
{
  if(!device) return;
  // get some labels
  auto vid_pid = get_vid_pid( device->idVendor, device->idProduct );
  auto vendor  = vid_pid.vendor;
  auto product = vid_pid.product;
  auto class_sub_proto = get_class_sub_proto(device->bDeviceClass, device->bDeviceSubClass, device->bDeviceProtocol );

  printf("*Device Descriptor on USB port #%d:\n", usb_num);
  printf("  bLength             %u\n"        , device->bLength);
  printf("  bDescriptorType     %u\n"        , device->bDescriptorType);
  printf("  bcdUSB              %04x\n"      , device->bcdUSB);
  printf("  bDeviceClass        %u %s\n"     , device->bDeviceClass, class_sub_proto.dev_class->name );
  printf("  bDeviceSubClass     %u %s\n"     , device->bDeviceSubClass, class_sub_proto.dev_subclass->name );
  printf("  bDeviceProtocol     %u %s\n"     , device->bDeviceProtocol, class_sub_proto.dev_proto->name);
  printf("  bMaxPacketSize0     %u\n"        , device->bMaxPacketSize0);
  printf("  idVendor            0x%04x %s\n" , device->idVendor, vendor->name );
  printf("  idProduct           0x%04x %s\n" , device->idProduct, product->name);
  printf("  bcdDevice           %04x\n"      , device->bcdDevice);
  printf("  iManufacturer       %u\n"        , device->iManufacturer);
  printf("  iProduct            %u\n"        , device->iProduct);
  printf("  iSerialNumber       %u\n"        , device->iSerialNumber);
  printf("  bNumConfigurations  %u\n", device->bNumConfigurations);
}


static void onConfigDescriptor( uint8_t usb_num, int cfg_num, tusb_desc_configuration_t *desc_cfg, size_t len )
{
  if(!desc_cfg) return;
  printf("  *Configuration Descriptor #%d:\n", cfg_num);
  printf("    bLength             %8d\n",        desc_cfg->bLength );            // Total size of the device descriptor
  printf("    bDescriptorType     %8d\n",        desc_cfg->bDescriptorType );    // Dev
  printf("    wTotalLength          0x%04x\n",   desc_cfg->wTotalLength );
  printf("    bNumInterfaces      %8d\n",        desc_cfg->bNumInterfaces );
  printf("    bConfigurationValue %8d\n",        desc_cfg->bConfigurationValue );
  printf("    iConfiguration      %8d\n",        desc_cfg->iConfiguration );
  printf("    bmAttributes            0x%02x\n", desc_cfg->bmAttributes );
  if( desc_cfg->bmAttributes & 0b01000000 ) {
    printf ("      Self Powered\n");// bit 6: Self-powered
    printf("    bMaxPower               %dmA\n",   desc_cfg->bMaxPower );
  }
  if( desc_cfg->bmAttributes & 0b00100000 )
    printf ("      Remote Wakeup\n");// bit 5: Remote Wakeup
}



tusb_desc_interface_t interface_descriptors[NUM_USB][2];

static void onInterfaceDescritor(uint8_t usb_num, int cfg_num, int iface_num, tusb_desc_interface_t* desc_itf, size_t len)
{
  if( !desc_itf ) return;
  auto class_sub_proto = get_class_sub_proto(desc_itf->bInterfaceClass, desc_itf->bInterfaceSubClass, desc_itf->bInterfaceProtocol );
  printf("    *Interface Descriptor #%d:\n",   iface_num );
  printf("      bLength            %8d\n",    desc_itf->bLength );           // Total size of the interface descriptor
  printf("      bDescriptorType    %8d\n",    desc_itf->bDescriptorType );   // Constant name specifying type of interface descriptor.
  printf("      bInterfaceNumber   %8d\n",    desc_itf->bInterfaceNumber );  // Interface number (index)
  printf("      bAlternateSetting  %8d\n",    desc_itf->bAlternateSetting ); // Ignored with this library (would select high speed or fw update)
  printf("      bNumEndpoints      %8d\n",    desc_itf->bNumEndpoints );     // Amount of endpoints in this interface
  printf("      bInterfaceClass    %8d %s\n", desc_itf->bInterfaceClass, class_sub_proto.dev_class->name );
  printf("      bInterfaceSubClass %8d %s\n", desc_itf->bInterfaceSubClass, class_sub_proto.dev_subclass->name  );
  printf("      bInterfaceProtocol %8d %s\n", desc_itf->bInterfaceProtocol, class_sub_proto.dev_proto->name );
  printf("      iInterface         %8d\n",    desc_itf->iInterface );  // Index of string descriptor describing this interface
  if( desc_itf->bInterfaceClass == 0x03 ) { // interface is HID and protocol is keyboard
    switch( desc_itf->bInterfaceProtocol )
    {
      case 0x00:
        if( desc_itf->bInterfaceSubClass == 0 ) { // is gamepad
          interface_descriptors[usb_num%NUM_USB][iface_num] = *desc_itf;
          USH.setNotifyOnChangeOnly( usb_num, true ); // some gamepads send continuous reports every 10ms
        }
      break;
      case 0x01: interface_descriptors[usb_num%NUM_USB][iface_num] = *desc_itf; break; // is keyboard
      case 0x02: interface_descriptors[usb_num%NUM_USB][iface_num] = *desc_itf; break; // is mouse
    }
  }
}


static void onHIDDevDescriptor(uint8_t usb_num, int cfg_num, int iface_num, int hid_dev_count, tusb_hid_descriptor_hid_t*desc_hid, size_t len)
{
  if( ! desc_hid ) return;
  printf("        *HID Device Descriptor #%d:\n", hid_dev_count);
  printf("          bLength         %2d\n", desc_hid->bLength);         // Total size of the HID descriptor
  printf("          bDescriptorType %2d\n", desc_hid->bDescriptorType); // Constant name specifying type of HID descriptor.
  printf("          bcdHID         %3d\n",  desc_hid->bcdHID);          // Numeric expression identifying the HID Class Specification release
  printf("          bCountryCode    %2d\n", desc_hid->bCountryCode);    // Numeric expression identifying country code of the localized hardware.
  printf("          bNumDescriptors %2d\n", desc_hid->bNumDescriptors); // Numeric expression specifying the number of class descriptors
  printf("          bReportType     %2d\n", desc_hid->bReportType);     // Type of HID class report.
  printf("          wReportLength   %2d\n", desc_hid->wReportLength);   // the total size of the Report descriptor.

}


static void onEndpointDescriptor(uint8_t usb_num, int cfg_num, int iface_num, int edp_num, tusb_desc_endpoint_t*edp_desc, size_t len)
{
  if( ! edp_desc ) return;
  int XferIdx  = edp_desc->bmAttributes.xfer  < 4 ? edp_desc->bmAttributes.xfer  : 0;
  int SyncIdx  = edp_desc->bmAttributes.sync  < 4 ? edp_desc->bmAttributes.sync  : 0;
  int UsageIdx = edp_desc->bmAttributes.usage < 4 ? edp_desc->bmAttributes.usage : 0;

  printf("      *Endpoint Descriptor #%d:\n", edp_num);
  printf("        bLength         %2d\n",                  edp_desc->bLength);         // Total size of the endpoint descriptor
  printf("        bDescriptorType %2d\n",                  edp_desc->bDescriptorType); // Constant name specifying type of the endpoint descriptor.
  printf("        bEndpointAddress 0x%02x %s\n",           edp_desc->bEndpointAddress, bEndpointAddress_to_string(edp_desc->bEndpointAddress) );
  printf("        bmAttributes:    0x%02x\n",              *(uint8_t*)&edp_desc->bmAttributes );
  printf("          Transfer Type:   %s\n",                bmAttrXfer[XferIdx]   );
  printf("          Synch Type:      %s\n",                bmAttrSync[SyncIdx]   );
  printf("          Usage Type:      %s\n",                bmAttrUsage[UsageIdx] );
  printf("        wMaxPacketSize   0x%04x  1x %d bytes\n", edp_desc->wMaxPacketSize, edp_desc->wMaxPacketSize );
  printf("        bInterval       %8d\n",                  edp_desc->bInterval );
}




static void onHIDReport(uint8_t usb_num, int iface_num, int edp_num, hid_msg_t* hidMsg)
{
  if ( ! hidMsg ) return;

  auto iface = &interface_descriptors[usb_num%NUM_USB][iface_num];

  if( iface->bLength )
  {
    switch( iface->bInterfaceProtocol )
    {
      case 0x0: // gamepad ?
        if( iface->bInterfaceSubClass != 0 )
          goto _default;
        printf("Gamepad report#%d ", usb_num);
      break;
      case 0x01: // keyboard
      {
        // Keyboard.sendReport( (KeyReport*)hidMsg->data );
        printf("Keyboard report#%d, ", usb_num);

        static uint8_t led_mask = 0;
        static uint8_t last_led_mask = 0;

        if (hidMsg->data[2] == 0x39) { // Caps Lock key pressed
          led_mask ^= 0x02; // Toggle Bit 1 (Caps Lock LED)
        } else if (hidMsg->data[2] == 0x53) { // Num Lock key pressed
          led_mask ^= 0x01; // Toggle Bit 0 (Num Lock LED)
        } else if (hidMsg->data[2] == 0x47) { // Scroll Lock key pressed
          led_mask ^= 0x04; // Toggle Bit 2 (Scroll Lock LED)
        } else if( hidMsg->data[2] == 0 && led_mask != last_led_mask ) { // Last key released, whatever it was
          last_led_mask = led_mask; // new led mask ready to be applied
          usbSetFlags(usb_num, led_mask);//
        }
      }
      break;
      case 0x02: // mouse
        // Mouse.buttons(hidMsg->data[0]);
        // Mouse.move( static_cast<int8_t>(hidMsg->data[1]), static_cast<int8_t>(hidMsg->data[2]), static_cast<int8_t>(hidMsg->data[3]), 0 );
        if( hidMsg->data[0] == 0x04 ) // middle click
        {
          // Save or reset calibration and restart
          int16_t calibration_value = USH.getCalibration();
          if( calibration_value >= 0 ) {
            prefs.begin("USH", false);
            int16_t new_calibration_value = prefs.getShort("calibration", -1) != calibration_value ? calibration_value : -1;
            prefs.putShort("calibration", new_calibration_value );
            prefs.end();
            if( new_calibration_value >= 0 )
              printf("Frozen Calibration value: 0x%02x\n",  calibration_value);
            else
              printf("Reset Calibration value\n");
            ESP.restart();
          }
        }
        printf("Mouse report#%d, ", usb_num);
      break;
      _default:
      default: // Either hybrid HID device or iface assignation error
        // HID.sendReport( hidMsg->data, hidMsg->len );
        printf("Unknown report#%d (0x%02x), ", usb_num, iface->bInterfaceProtocol);
      break;
    }
  } else {
    printf("Generic report#%d, ", usb_num);
  }

  printf("iface: %d endpoint: %d ", iface_num, edp_num);
  for( int k = 0; k < hidMsg->len; k++ ) {
    printf("0x%02x ", hidMsg->data[k] );
  }
  printf("\n");

}


static void onDisconnectCb( uint8_t portnum )
{
  printf("***************USB#%d disconnected\n", portnum);
}


usb_pins_config_t USH_Pins_Config =
{
  DP_P0, DM_P0,
  DP_P1, DM_P1,
  DP_P2, DM_P2,
  DP_P3, DM_P3
};


void setup()
{
  Serial.begin(115200);

  #if __has_include(<M5Unified.h>)
    M5.begin();
    // Explicitly enable 5V on M5-Bus
    M5.Power.setExtOutput(true, m5::ext_port_mask_t::ext_PA);
  #endif

  #if defined DEBUG_ALL
    while( Serial.available() ) Serial.read(); // clear serial buffer from any residual garbage
    delay(1000);
  #endif

  printf("USB Soft Host Test for %s (sizeof any_hid_device_t=%d)\n", PROFILE_NAME, sizeof(ush_hid_full_device_t) );

  // USH.setBlinkPin( (gpio_num_t) 2 );

  #if defined RGB_PIN
    USH.setActivityBlinker( onRBGLedBlink );
  #endif

  USH.setOnConfigDescCb( onConfigDescriptor );
  USH.setOnIfaceDescCb( onInterfaceDescritor );
  USH.setOnHIDDevDescCb( onHIDDevDescriptor );
  USH.setOnEPDescCb( onEndpointDescriptor );

  USH.setOnDisconnectCb( onDisconnectCb );
  USH.setOnHIDReport( onHIDReport );
  USH.setOndetectCb( onDeviceDetect );


  #if !defined DEBUG_ALL // ⚠️ Calibration values may slightly differ after flashing, so this is disabled when debug is on
  {
    // load previously saved calibration value (triggered in this sketch when using mouse middle click)
    prefs.begin("USH", false);
    int16_t calibration_value = prefs.getShort("calibration", -1);
    if( calibration_value >= 0 ) {
      log_d("Thawed calibration value: %d", calibration_value);
      USH.setCalibration( calibration_value ); // Once set, USH.init() will skip calibration and start much faster!
    }
    prefs.end();
  }
  #endif

  // USH.setTaskCore( xPortGetCoreID() ); // Default=ARDUINO_RUNNING_CORE, core 1 recommended on models with builtin USB unless USB-CDC is enabled
  // USH.setTaskPriority( 16 ); // Default=5. Set higher if detection stutters (enumeration storm), or lower if detection lags.

  if( ! USH.init( USH_Pins_Config ) ) {
    printf("USB Soft Host init Failed :(\n");
    while(1) vTaskDelay(1);
  }

  #if defined DEBUG_ALL
    // ush_set_capture_port( 1ull << 2 ); // set capture on USB port 2
    // ush_set_max_cap_count( 256 ); // only capture 256 states
    // ush_reset_capture(); // start capture
    // // Test the broken state of numlock/capslock led support :)
    // usbSetIfaceFlag(2, 0 );
    // usbSetFlags( 2, 0x07 );
    // vTaskDelay(1000); // let the capture buffer fill
    // ush_print_capture();
  #endif

  // { // Enable this when in production mode
  //   Collect calibration after init successful
  //   prefs.begin("USH", false);
  //   int16_t last_calibration_value = prefs.getShort("calibration", -1);
  //   int16_t calibration_value = USH.getCalibration();
  //   if( calibration_value >= 0 && maybe_calibration_value != last_calibration_value) {
  //     prefs.setShort("calibration", calibration_value); // Save the value, and on next boot the calibration will be skipped.
  //     printf("Frozen calibration value: 0x%02x\n", (uint8_t)calibration_value);
  //   }
  //   prefs.end();
  // }

}

void loop()
{
  // if( Serial.available() ) {
  //   if( Serial.read() )
  //     print_debug_states();
  //   while(Serial.read());
  //
  // }
  vTaskDelete(NULL);
}


