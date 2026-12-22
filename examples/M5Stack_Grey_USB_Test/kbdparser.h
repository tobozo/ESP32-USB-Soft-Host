#pragma once

// #define DEBUG_KBD_REPORT_PARSER

class KbdRptParser : public KeyboardReportParser
{
public:
  KbdRptParser()
  {
    KeyboardReportParser();
    TaskHandle_t handle = nullptr;
    xTaskCreatePinnedToCore(keyboard_repeat_task, "repeat", 2048, this, 2, &handle, 1-xPortGetCoreID());
  }
  void PrintKey(uint8_t mod, uint8_t key);
  void toggleCapsLock(uint8_t usb_num);
  char lastkey[2] = {0,0};
  protected:
    void OnControlKeysChanged(uint8_t before, uint8_t after);
    void OnKeyDown(uint8_t mod, uint8_t key);
    void OnKeyUp(uint8_t mod, uint8_t key);
    void OnKeyPressed(uint8_t key);


    uint8_t HandleLockingKeys(uint8_t usbNum, uint8_t key)
    {
      uint8_t old_keys = kbdLockingKeys.bLeds;
      switch(key) {
        case UHS_HID_BOOT_KEY_NUM_LOCK:
          kbdLockingKeys.kbdLeds.bmNumLock = ~kbdLockingKeys.kbdLeds.bmNumLock;
        break;
        case UHS_HID_BOOT_KEY_CAPS_LOCK:
          kbdLockingKeys.kbdLeds.bmCapsLock = ~kbdLockingKeys.kbdLeds.bmCapsLock;
        break;
        case UHS_HID_BOOT_KEY_SCROLL_LOCK:
          kbdLockingKeys.kbdLeds.bmScrollLock = ~kbdLockingKeys.kbdLeds.bmScrollLock;
        break;
      }
      if(old_keys != kbdLockingKeys.bLeds) {
        // send report with modified led statuses
        usbSetFlags(usbNum, kbdLockingKeys.bLeds );
      }
      return 0;
    };


    //static void OnKeyRepeat(KbdRptParser* parser);
  private:
    static inline uint8_t keyRepeat = 0;
    static inline uint32_t modRepeat = 0;
    static inline uint32_t repeatStart = millis();
    static inline uint32_t lastKeyRepeat = millis();
    // Repeat interval (651 / $028B): Defaults to 4 jiffies ($04) → 66.7 ms between repeats at 60 Hz (15 keys/sec) or 80 ms at 50 Hz (12.5 keys/sec).
    static inline uint32_t repeatInterval = 70;
    // Initial delay (652 / $028C): Defaults to 16 jiffies ($10) → 266.7 ms at 60 Hz (NTSC/standard KERNAL CIA timer) or 320 ms at 50 Hz (PAL-synced IRQ).
    static inline uint32_t repeatAfter = 300; // ms
    // Task handling key repeat, while keyRepeat is set -> waits `repeatAfter` ms before firing OnKeyDown every `repeatInterval` ms
    static void keyboard_repeat_task(void* args);

};


void KbdRptParser::PrintKey(uint8_t m, uint8_t key)
{
  MODIFIERKEYS mod;
  *((uint8_t*)&mod) = m;
  printf((mod.bmLeftCtrl   == 1) ? "C" : " ");
  printf((mod.bmLeftShift  == 1) ? "S" : " ");
  printf((mod.bmLeftAlt    == 1) ? "A" : " ");
  printf((mod.bmLeftGUI    == 1) ? "G" : " ");

  printf(" >");
  printf("0x%02x", key );
  printf("< ");

  printf((mod.bmRightCtrl   == 1) ? "C" : " ");
  printf((mod.bmRightShift  == 1) ? "S" : " ");
  printf((mod.bmRightAlt    == 1) ? "A" : " ");
  printf((mod.bmRightGUI    == 1) ? "G" : " ");
  printf("\n");
};


void KbdRptParser::toggleCapsLock(uint8_t usb_num)
{
  HandleLockingKeys(usb_num, UHS_HID_BOOT_KEY_CAPS_LOCK);
}

void KbdRptParser::keyboard_repeat_task(void* args)
{
  KbdRptParser* parser = (KbdRptParser*)args;

  uint32_t now = millis();

  while(true) {
    if( parser->keyRepeat == 0 ) {
      goto _wait;
    }
    now = millis();
    if( now - parser->lastKeyRepeat < parser->repeatInterval || now - parser->repeatStart < parser->repeatAfter ) {
      goto _wait;
    }

    parser->OnKeyDown( parser->modRepeat, parser->keyRepeat );
    parser->lastKeyRepeat = millis();

    _wait:
    vTaskDelay(1);
  }
}


void KbdRptParser::OnKeyDown(uint8_t mod, uint8_t key)
{
  // poor man's mutex
  static bool is_keying = false;
  while( is_keying )
    vTaskDelay(1);
  is_keying = true;

  #if defined DEBUG_KBD_REPORT_PARSER
    printf("DN ");
    PrintKey(mod, key);
  #endif
  uint8_t c = OemToAscii(mod, key);

  if( keyRepeat == 0 ) {
    // set key repeat on (will be turned off by OnKeyUp)
    keyRepeat = key;
    modRepeat = mod;
    repeatStart = millis();
    lastKeyRepeat = millis();
  }

  if (c)
    OnKeyPressed(c);

  cursorX = tft.getCursorX();
  cursorY = tft.getCursorY();

  drawCursor( false );

  int currendIdx = getBufferIdx( cursorX, cursorY );

  switch(key) {
    case 0x4f: // ARROW_RIGHT
      currendIdx = (currendIdx + 1) % screenBufSize;
      if( getScreenCoords( currendIdx, cursorX, cursorY ) )
        tft.setCursor(cursorX, cursorY);
    break;
    case 0x50: // ARROW_LEFT
      currendIdx = (currendIdx + screenBufSize - 1) % screenBufSize;
      if( getScreenCoords( currendIdx, cursorX, cursorY ) )
        tft.setCursor(cursorX, cursorY);
    break;
    case 0x51: // ARROW_DOWN
      currendIdx = (currendIdx + screenColumns) % screenBufSize;
      if( getScreenCoords( currendIdx, cursorX, cursorY ) )
        tft.setCursor(cursorX, cursorY);
    break;
    case 0x52: // ARROW_UP
      currendIdx = (currendIdx + screenBufSize - screenColumns) % screenBufSize;
      if( getScreenCoords( currendIdx, cursorX, cursorY ) )
        tft.setCursor(cursorX, cursorY);
    break;
    case 0x2a: // BACKSPACE
      if( lastkey[0] == 0 ) return;
      while( currendIdx > 0 ) {
        currendIdx--;
        if( screenBuffer[currendIdx] != 0 && screenBuffer[currendIdx] != 0x20 ) break; // space or empty cell
        if( (currendIdx)%screenColumns == 0 ) break;
      }
      if( getScreenCoords( currendIdx, cursorX, cursorY ) ) {
        tft.setCursor(cursorX, cursorY);
        screenBuffer[currendIdx] = 0;
      }
    break;
  }

  drawCursor( true );
  is_keying = false;
}

void KbdRptParser::OnControlKeysChanged(uint8_t before, uint8_t after) {

  MODIFIERKEYS beforeMod;
  *((uint8_t*)&beforeMod) = before;

  MODIFIERKEYS afterMod;
  *((uint8_t*)&afterMod) = after;

  if (beforeMod.bmLeftCtrl != afterMod.bmLeftCtrl) {
    log_v("LeftCtrl changed");
  }
  if (beforeMod.bmLeftShift != afterMod.bmLeftShift) {
    log_v("LeftShift changed");
  }
  if (beforeMod.bmLeftAlt != afterMod.bmLeftAlt) {
    log_v("LeftAlt changed");
  }
  if (beforeMod.bmLeftGUI != afterMod.bmLeftGUI) {
    log_v("LeftGUI changed");
  }

  if (beforeMod.bmRightCtrl != afterMod.bmRightCtrl) {
    log_v("RightCtrl changed");
  }
  if (beforeMod.bmRightShift != afterMod.bmRightShift) {
    log_v("RightShift changed");
  }
  if (beforeMod.bmRightAlt != afterMod.bmRightAlt) {
    log_v("RightAlt changed");
  }
  if (beforeMod.bmRightGUI != afterMod.bmRightGUI) {
    log_v("RightGUI changed");
  }

}

void KbdRptParser::OnKeyUp(uint8_t mod, uint8_t key)
{
  #if defined DEBUG_KBD_REPORT_PARSER
    printf("UP ");
    PrintKey(mod, key);
  #endif
  keyRepeat = 0; // set key repeat off
}

void KbdRptParser::OnKeyPressed(uint8_t key)
{
  #if defined DEBUG_KBD_REPORT_PARSER
    printf("ASCII(0x%02x): ", key);
    char str[2] = {key,0};
    printf("%s\n", str);
  #endif

  lastkey[0] = (char)key;
  drawCursor( false ); // clear cursor

  updateBuffer( key );

  switch(key) {

    case 0x0d: // ENTER
      if( cursorY+fontHeight <= tft.height() - ( fontHeight + tft.height()%fontHeight ) ) {
        cursorY += fontHeight;
        cursorX = 0;
      } else {
        cursorY = 0;
        cursorX = 0;
      }
    break;
    default:
      tft.drawString(lastkey, cursorX, cursorY );
      if( cursorX+fontWidth <= tft.width() - ( fontWidth + tft.width()%fontWidth ) ) {
        cursorX += fontWidth;
      } else {
        cursorY += fontHeight;
        cursorX  = 0;
      }

  }
  tft.setCursor(cursorX, cursorY);
};
