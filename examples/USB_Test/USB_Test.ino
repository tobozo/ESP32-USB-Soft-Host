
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
  #define DP_P0   53 // porta NOTE: pin >= 32
  #define DM_P0   54 // porta NOTE: pin 54 has no IO_MUX_GPIO on ESP32P4, dedic_gpio* may be the only way
  #define DP_P1    4//-1//47 // M-Bus (free) NOTE: pin >= 32
  #define DM_P1    2//-1//48 // M-Bus (free) NOTE: pin >= 32
  #define DP_P2   -1//17 // M-Bus (free)
  #define DM_P2   -1//16 // M-Bus (PC_IN)
  #define DP_P3   -1//19 // M-Bus (MOSI)
  #define DM_P3   -1//18 // M-Bus (MISO)
#elif defined ARDUINO_M5STACK_CORES3
  // NOTE: if USB-CDC is enabled (runs on core 1) pin USB-Soft-Host to core 0
  #include <M5Unified.h> // CoreS3 need some registers poked to power the PortA while charging
  #define PROFILE_NAME "M5Stack CoreS3"
  #define DP_P0   9 // portb
  #define DM_P0   8 // portb
  #define DP_P1   1 // porta
  #define DM_P1   2 // porta
  #define DP_P2   18 // portc
  #define DM_P2   17 // portc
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


static bool device_detected = false;

static void onDeviceDetect( uint8_t usbNum, usb_dev_descriptor_t* dev )
{
  auto device = (usb_dev_descriptor_t*)dev;
  printf("**************New device detected on USB#%d\n", usbNum);
  printf("desc.bcdUSB             = 0x%04x\n", device->bcdUSB);
  printf("desc.bDeviceClass       = 0x%02x\n", device->bDeviceClass);
  printf("desc.bDeviceSubClass    = 0x%02x\n", device->bDeviceSubClass);
  printf("desc.bDeviceProtocol    = 0x%02x\n", device->bDeviceProtocol);
  printf("desc.bMaxPacketSize0    = 0x%02x\n", device->bMaxPacketSize0);
  printf("desc.idVendor           = 0x%04x\n", device->idVendor);
  printf("desc.idProduct          = 0x%04x\n", device->idProduct);
  printf("desc.bcdDevice          = 0x%04x\n", device->bcdDevice);
  printf("desc.iManufacturer      = 0x%02x\n", device->iManufacturer);
  printf("desc.iProduct           = 0x%02x\n", device->iProduct);
  printf("desc.iSerialNumber      = 0x%02x\n", device->iSerialNumber);
  printf("desc.bNumConfigurations = 0x%02x\n", device->bNumConfigurations);
  device_detected = true;
}


static void onInterfaceData(uint8_t usbNum, int ifaceNum, int edpCount, hid_msg_t* hidMsg)
{
  printf("Port: %d, iface: %d/%d ", usbNum, ifaceNum, edpCount);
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
    while( Serial.available() ) Serial.read(); // clear serial buffer from any garbage
    delay(1000);
  #endif

  printf("USB Soft Host Test for %s\n", PROFILE_NAME );

  // USH.setBlinkPin( (gpio_num_t) 2 );
  // USH.setOnConfigDescCb( Default_USB_ConfigDescCB );
  // USH.setOnIfaceDescCb( Default_USB_IfaceDescCb );
  // USH.setOnHIDDevDescCb( Default_USB_HIDDevDescCb );
  // USH.setOnEPDescCb( Default_USB_EPDescCb );

  USH.setOnDisconnectCb( onDisconnectCb );
  USH.setOnDataCb( onInterfaceData );
  USH.setOndetectCb( onDeviceDetect );

  // Hardcoded here, but the value could be read from a persistent storage like NVS
  // Also see USH.getCalibration() block after USH.init()
  // uint8_t my_saved_calibration_value = 13; // e.g. int16_t maybe_calibration_value = Preferences.getShort("ush.calibration", -1);
  // USH.setCalibration( my_saved_calibration_value );

  // USH.setTaskCore( xPortGetCoreID() ); // Default=ARDUINO_RUNNING_CORE, core 1 recommended unless USB-CDC is enabled
  //USH.setTaskPriority( 16 ); // Default=5. Set higher if detection stutters (enumeration storm), or lower if detection lags.
  //USH.setTimerPriority( 3 ); // Default=3. Lower = less precision. Don't go higher or it gets crashy.

  if( ! USH.init( USH_Pins_Config ) ) {
    printf("USB Soft Host init Failed :(\n");
    while(1) vTaskDelay(1);
  }

  // int16_t maybe_calibration_value = USH.getCalibration();
  // if( maybe_calibration_value >= 0 ) {
  //   uint8_t calibration_value = maybe_calibration_value & 0xff;
  //   printf("Calibration value: 0x%02x\n",  calibration_value);
  //   // Save the value to some persistent storage like NVS, and on next boot the calibration will be skipped.
  //   // e.g. Preferences.setShort("ush.calibration", calibration_value);
  // }


}

void loop()
{
  vTaskDelete(NULL);
}


