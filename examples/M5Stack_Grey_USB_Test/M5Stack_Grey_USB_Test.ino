
#include <M5Unified.h> // http://librarymanager#M5Unified
#include <ESP32-USBSoftHost.hpp> // https://github.com/tobozo/ESP32-USB-Soft-Host
#include "usbkbd.h" // KeyboardReportParser factory class from USB_Host_Shield_2.0
#include "C64_UI.h" // fancy keyboard demo
#include "kbdparser.h" // ESP32-USB-Soft-Host implementation of KeyboardReportParser factory

// Tested Pins configuration for this example:
//   [OK] 16/17 : M5Bottom pins for RX2/TX2 on M5Stack Grey
//   [OK]  9/8  : PORT-C pins on M5CoreS3
//   [OK] 53/54 : PORT-A pins on M5Tab5

#if defined ARDUINO_M5STACK_FIRE || defined ARDUINO_M5Stack_Core_ESP32
  #define DP_P0  16
  #define DM_P0  17
  #define DP_P1  -1
  #define DM_P1  -1
  #define DP_P2  -1
  #define DM_P2  -1
  #define DP_P3  -1
  #define DM_P3  -1
#elif defined ARDUINO_M5STACK_CORES3
  #define DP_P0   9 // PortB
  #define DM_P0   8 // PortB
  #define DP_P1   1 // PortA
  #define DM_P1   2 // PortA
  #define DP_P2   18 // PortC
  #define DM_P2   17 // PortC
  #define DP_P3  -1
  #define DM_P3  -1
#elif defined ARDUINO_M5STACK_TAB5
  #define DP_P0  53
  #define DM_P0  54
  #define DP_P1  -1
  #define DM_P1  -1
  #define DP_P2  -1
  #define DM_P2  -1
  #define DP_P3  -1
  #define DM_P3  -1
#else
  #warning "No valid pins profile detexted, please edit and comment this out"
  #define DP_P0  -1
  #define DM_P0  -1
  #define DP_P1  -1
  #define DM_P1  -1
  #define DP_P2  -1
  #define DM_P2  -1
  #define DP_P3  -1
  #define DM_P3  -1
#endif

KbdRptParser Prs;

static void onHIDReport(uint8_t usb_num, int iface_num, int edp_num, hid_msg_t* hid_report)
{
  // forward to kbdparser, to draw keys
  Prs.Parse( usb_num, hid_report->len, hid_report->data );
}


static void onInterfaceDescritor(uint8_t usb_num, int cfg_num, int iface_num, tusb_desc_interface_t* desc_itf, size_t len)
{
  if( !desc_itf ) return;
  if( desc_itf->bInterfaceClass == 0x03 ) { // interface is HID and protocol is keyboard
    switch( desc_itf->bInterfaceProtocol ) {
      case 0x01: // is keyboard
        // enable caps lock to match C64 default case
        Prs.toggleCapsLock(usb_num);
      break;
      case 0x00:// is gamepad
      case 0x02:// is mouse
      break;
    }
  }
}

// USB detection callback
static void onDeviceDetect( uint8_t usb_num, tusb_desc_device_t* device )
{
  if(!device) return;
  // get some labels
  printf("*Device Descriptor on USB port #%d:\n", usb_num);
  printf("  bLength             %u\n"        , device->bLength);
  printf("  bDescriptorType     %u\n"        , device->bDescriptorType);
  printf("  bcdUSB              %04x\n"      , device->bcdUSB);
  printf("  bDeviceClass        %u\n"     , device->bDeviceClass );
  printf("  bDeviceSubClass     %u\n"     , device->bDeviceSubClass );
  printf("  bDeviceProtocol     %u\n"     , device->bDeviceProtocol );
  printf("  bMaxPacketSize0     %u\n"        , device->bMaxPacketSize0);
  printf("  idVendor            0x%04x\n" , device->idVendor );
  printf("  idProduct           0x%04x\n" , device->idProduct );
  printf("  bcdDevice           %04x\n"      , device->bcdDevice);
  printf("  iManufacturer       %u\n"        , device->iManufacturer);
  printf("  iProduct            %u\n"        , device->iProduct);
  printf("  iSerialNumber       %u\n"        , device->iSerialNumber);
  printf("  bNumConfigurations  %u\n", device->bNumConfigurations);
}



void setup()
{
  M5.begin();
  delay(200);
  Serial.println("USB Test");
  delay(1000);

  // Explicitly enable 5V on M5-Bus where available
  M5.Power.setExtOutput(true, m5::ext_port_mask_t::ext_PA);

  tft.fillScreen( bgcolor );
  tft.setTextSize(2);
  tft.setFont( &Font8x8C64 );
  tft.setTextColor( fgcolor, bgcolor );
  tft.setTextDatum( TL_DATUM );

  #if defined ARDUINO_M5STACK_TAB5
    tft.setRotation(1);        // ... or 3 if you need the power cable on the other side
    USH.setTaskCore( 0 );      // disable CDC if you need this to run on core 1
    USH.setTaskPriority( 16 ); // higher is better, avoid going lower than 5
    tft.setTextSize(4);        // use a bigger font size (screen is 1280*720)
  #endif

  // fortunately this is a monotype font :-)
  fontWidth  = tft.fontHeight(&Font8x8C64);
  fontHeight = tft.fontHeight(&Font8x8C64);
  // guess screenBuffer width/height from display mode
  screenColumns = tft.width() / fontWidth;
  screenRows    = tft.height() / fontHeight;
  screenBufSize = screenColumns*screenRows;
  screenBuffer = (char*)calloc( screenBufSize+1, sizeof(char) );
  if( screenBuffer == NULL ) {
    // NOTE: A 320x240 text buffer using a 8x8 font tft.setTextSize(1) can hold 40x30 characters (=1200 bytes)
    Serial.println("Can't allocate text buffer, aborting");
    tft.print("OOM Error");
    while(1);
  }

  const char* l1 = " **M5Stack USBHID**";
  const char* l2 = "READY.";

  // store in screen buffer the text we're going to print
  memcpy( &screenBuffer[screenColumns*1], l1, strlen(l1) );
  memcpy( &screenBuffer[screenColumns*3], l2, strlen(l2) );
  // draw the decoration text
  tft.drawString(l1, 0, fontHeight );
  tft.drawString(l2, 0, fontHeight*3 );
  // set the cursor to the next line
  cursorX = 0;
  cursorY = fontHeight*4;
  tft.setCursor(cursorX, cursorY );
  // init blinky
  blinkCursor();

  USH.setOnHIDReport( onHIDReport );
  USH.setOnIfaceDescCb( onInterfaceDescritor );
  USH.setTaskTicker( blinkCursor );
  USH.setOndetectCb( onDeviceDetect ); // optional

  // init the USB Host
  USH.init(
    (usb_pins_config_t){
      DP_P0, DM_P0,
      DP_P1, DM_P1,
      DP_P2, DM_P2,
      DP_P3, DM_P3
    }
  );
}



void loop()
{
  vTaskDelete(NULL);
}
