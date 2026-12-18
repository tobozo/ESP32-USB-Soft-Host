#if !defined CONFIG_IDF_TARGET_ESP32S3 && !defined CONFIG_IDF_TARGET_ESP32S2
  #error "This sketch will only run on ESP32-S2 or S3"
#endif

#if ARDUINO_USB_MODE
  #error "This sketch should be used when USB is in OTG mode"
#endif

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
#else
  // // USB Host Part (handles detection and input from the physical keyboard)
  #define DP_P0  15  // USB Host Data+ Pin (must be an analog pin)
  #define DM_P0  16  // USB Host Data- Pin (must be an analog pin)
  #define DP_P1  -1
  #define DM_P1  -1
  #define DP_P2  -1
  #define DM_P2  -1
  #define DP_P3  -1
  #define DM_P3  -1
#endif



#include <ESP32-USB-Soft-Host.h>

// Device Part (handles HID device emulation)
#include "USB.h"
#include "USBHIDKeyboard.h"
#include "USBHIDMouse.h"
//#include "USBHIDGamepad.h"

USBHIDKeyboard Keyboard;
USBHIDMouse Mouse;
//USBHIDGamepad Gamepad;

#if !ARDUINO_USB_CDC_ON_BOOT
USBCDC USBSerial;
#endif

tusb_desc_interface_t interface_descriptors[NUM_USB][2]; // increase this if one of the devices has more than 2 interfaces

static void onInterfaceDescritor(uint8_t usb_num, int cfg_num, int iface_num, tusb_desc_interface_t* desc_itf, size_t len)
{
  if( !desc_itf ) return;
  if( desc_itf->bInterfaceClass == 0x03 ) { // interface is HID
    switch( desc_itf->bInterfaceProtocol )
    {
      case 0x00:
        if( desc_itf->bInterfaceSubClass == 0 ) { // is gamepad
          interface_descriptors[usb_num%NUM_USB][iface_num] = *desc_itf;
          // Some gamepads send continuous reports every 10ms, it can't be turned off but duplicate reports can be ignored.
          //USH.setNotifyOnChangeOnly( usb_num, true );
        }
      break;
      case 0x01: interface_descriptors[usb_num%NUM_USB][iface_num] = *desc_itf; break; // is keyboard
      case 0x02: interface_descriptors[usb_num%NUM_USB][iface_num] = *desc_itf; break; // is mouse
    }
  }
}

static void onHIDReport(uint8_t usb_num, int iface_num, int edp_num, hid_msg_t* hidMsg)
{
  if ( ! hidMsg ) return;
  auto iface = &interface_descriptors[usb_num%NUM_USB][iface_num];

  if( iface )
  {
    switch( iface->bInterfaceProtocol )
    {
      // case 0x0:
      //   if( iface->bInterfaceSubClass == 0 )
      //   {
      //     // implement gamepad logic here
      //   }
      // break;
      case 0x01: // forward keyboard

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
          usbSetFlags(usb_num, led_mask);
        }

        // implement keylogger here, before forwarding
        // USBSerial.printf("Keyboard data - ");
        // for( int k = 0; k < hidMsg->len; k++ ) {
        //   USBSerial.printf("0x%02x ", hidMsg->data[k] );
        // }
        // USBSerial.printf("\n");
        Keyboard.sendReport( (KeyReport*)hidMsg->data );
      break;
      case 0x02: // forward mouse
        Mouse.buttons(hidMsg->data[0]);
        Mouse.move( static_cast<int8_t>(hidMsg->data[1]), static_cast<int8_t>(hidMsg->data[2]), static_cast<int8_t>(hidMsg->data[3]), 0 );
      break;
      default: //
        // HID.sendReport( (KeyReport*)hidMsg->data );
        USBSerial.printf("Ignored HID report on port #%d (bInterfaceProtocol=0x%02x, bInterfaceSubClass=0x%02x, report length=%d)\n",
               usb_num, iface->bInterfaceProtocol, iface->bInterfaceSubClass, hidMsg->len);
      break;
    }
  }
}


usb_pins_config_t USB_Pins_Config =
{
  DP_P0, DM_P0,
  DP_P1, DM_P1,
  DP_P2, DM_P2,
  DP_P3, DM_P3,
};


void setup()
{
  USBSerial.begin();

  #if defined DEBUG_ALL
    delay(5000);
  #endif

  printf("ESP32-S3 Keylogger\n" );

  // USH.setBlinkPin( (gpio_num_t) 2 );
  // USH.setTaskCore( 0 );
  // USH.setTaskPriority( 16 );
  // USH.setCalibration( 94 );

  USH.setOnIfaceDescCb( onInterfaceDescritor );
  USH.setOnHIDReport( onHIDReport );

  USH.init( USB_Pins_Config );

  Keyboard.begin();
  Mouse.begin();
  //Gamepad.begin();
  USB.begin();
}

void loop()
{
  vTaskDelete(NULL);
}
