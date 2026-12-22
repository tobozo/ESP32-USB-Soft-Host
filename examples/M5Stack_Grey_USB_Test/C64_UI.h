#define tft M5.Lcd

#define C64_DARKBLUE      0x4338ccU
#define C64_LIGHTBLUE     0xC9BEFFU

#define bgcolor C64_DARKBLUE
#define fgcolor C64_LIGHTBLUE

static int cursorX, cursorY, fontWidth, fontHeight, screenColumns, screenRows, screenBufSize;
static char* screenBuffer; // text only buffer


int getBufferIdx( int x, int y )
{
  return x/fontWidth + (y/fontHeight)*screenColumns;
}

bool getScreenCoords( int buf_idx, int &x, int &y )
{
  if( buf_idx < 0 || buf_idx >= screenBufSize )
    return false;
  x = (buf_idx%screenColumns)*fontWidth;
  y = (buf_idx/screenColumns)*fontWidth;
  return true;
}

void updateBuffer( uint16_t idx, char c )
{
  screenBuffer[idx] = c;
}

void updateBuffer( int x, int y, char c ) // pixel coords
{
  updateBuffer( getBufferIdx(x, y), c );
}

void updateBuffer( char c )
{
  updateBuffer( cursorX, cursorY, c );
}

static void drawCursor( bool state )
{
  uint32_t colorf, colorg;
  if( state ) {
    colorf = fgcolor;
    colorg = bgcolor;
  } else  {
    colorf = bgcolor;
    colorg = fgcolor;
  }

  int idx = getBufferIdx(cursorX, cursorY);
  if( screenBuffer[idx] != 0 ) {
    tft.setTextColor( colorg, colorf ); // apply whatever state
    char str[2] = {screenBuffer[idx],0};
    tft.drawString(str, cursorX, cursorY );
    tft.setTextColor( fgcolor, bgcolor ); // restore default colors
  }
  else
    tft.fillRect( cursorX, cursorY, fontWidth, fontHeight, colorf );
}


static unsigned long lastBlink = millis();
static bool cursorState = true;

static void justBlinked(bool force_state, bool update_state)
{
  if( !force_state )
    cursorState = ! cursorState;
  else
    cursorState = update_state;
  lastBlink = millis();
}


static void blinkCursor()
{

  if( millis() - lastBlink > 500 ) {
    drawCursor( cursorState );
    justBlinked(false, false);
  }
}
