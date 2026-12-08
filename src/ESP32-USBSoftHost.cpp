
#include "./ESP32-USBSoftHost.hpp"

#include "nops.hpp"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_check.h" // Required for ESP_GOTO_ON_ERROR

#include "esp_clk_tree.h"
#include "soc/clk_tree_defs.h"


//static xQueueHandle hid_msg_queue = NULL;
static xQueueHandle ush_msg_queue = NULL;



volatile uint32_t isr_ticks = 0; // alarm debug: this should be updated a ~1KHz = +1000 every second

static bool ush_timer_on_alarm_cb(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *ushptr)
{
  //// stop the timer when the alarm occurs
  // gptimer_stop(timer);

  usb_host_loop();

  isr_ticks = isr_ticks + 1;

  //// set counter & re-arm alarm
  // gptimer_set_raw_count(timer, edata->alarm_value);
  // gptimer_alarm_config_t alarm_config = {
  //     .alarm_count = edata->alarm_value + ALARM_INTERVAL, // Next alarm in 1000000us (1s) from the current alarm
  //     //.reload_count = 0,
  //     .flags = { .auto_reload_on_alarm = false },
  // };
  //// Update the alarm value
  // gptimer_set_alarm_action(timer, &alarm_config);
  //// resume the timer
  // gptimer_start(timer);

  // Return whether a high-priority task was awakened during the above operations to notify the scheduler to switch tasks
  return true;
}


gpio_num_t USB_SOFT_HOST::blink_gpio = GPIO_NUM_NC;

void (*USB_SOFT_HOST::onTick)() = nullptr;
void USB_SOFT_HOST::setTaskTicker( ush_ontick cb ) { onTick = cb; }

ush_callbacks_t USB_SOFT_HOST::callbacks = ush_callbacks_t();

void USB_SOFT_HOST::setOnDataCb( ush_print cb ) { callbacks.onData = cb; callbacks.onInterfaceData = nullptr; }
void USB_SOFT_HOST::setOnDataCb( ush_onifacedata cb ) { callbacks.onInterfaceData = cb; callbacks.onData = nullptr; }
void USB_SOFT_HOST::setOndetectCb( ush_ondetect cb ) { callbacks.onDeviceDetect = cb; }
void USB_SOFT_HOST::setOnDisconnectCb( ush_ondisconnect cb ) { callbacks.onDisconnect = cb; }
void USB_SOFT_HOST::setOnConfigDescCb( ush_onconfigdesc cb ) { callbacks.onConfigDescriptor = cb; }
void USB_SOFT_HOST::setOnIfaceDescCb( ush_onifacedesc cb ) { callbacks.onInterfaceDescriptor = cb; }
void USB_SOFT_HOST::setOnHIDDevDescCb( ush_onhiddevdesc cb ) { callbacks.onDeviceDescriptor = cb; }
void USB_SOFT_HOST::setOnEPDescCb( ush_onepdesc cb ) { callbacks.onEndpointDescriptor = cb; }

void USB_SOFT_HOST::setBlinkPin( gpio_num_t pin_number ) { blink_gpio = pin_number; }
void USB_SOFT_HOST::setActivityBlinker( onledblinkcb_t onActivityCB ) { ush_set_on_led_blink_cb( onActivityCB ); }

void USB_SOFT_HOST::onLedBlinkDefault(int on_off) { digitalWrite(blink_gpio, on_off); }

bool USB_SOFT_HOST::init( usb_pins_config_t pconf )
{
  usb_pins_config = pconf;

  if( preInit() ) {
    log_d("Attaching Timer Task");
    xTaskCreatePinnedToCore(USB_SOFT_HOST::HIDTask, "USB Soft Host Timer Task", 8192, this, priority, NULL, core);

    while(!timer_init_done)
      vTaskDelay(1);

    return inited;
  }
  return false;
}


bool USB_SOFT_HOST::init( usb_pins_config_t pconf, ush_callbacks_t cbs )
{
  callbacks = cbs;
  return init(pconf);
}


bool USB_SOFT_HOST::init( usb_pins_config_t pconf, ush_ondetect onDetectCB, ush_print onDataCB, ush_ontick onTickCB, ush_ondisconnect onDisconnectCB )
{
  setOndetectCb( onDetectCB );
  setOnDisconnectCb( onDisconnectCB );
  setOnDataCb( onDataCB );
  setTaskTicker( onTickCB );
  return init(pconf);
}



int USB_SOFT_HOST::timerInit()
{
  log_d("Creating timer config");

  #if defined CONFIG_IDF_TARGET_ESP32P4
    #define GPTIMER_CLK_SRC GPTIMER_CLK_SRC_XTAL // GPTIMER_CLK_SRC_DEFAULT // GPTIMER_CLK_SRC_PLL_F80M
  #else
    #define GPTIMER_CLK_SRC GPTIMER_CLK_SRC_DEFAULT
  #endif

  uint32_t resolution_hz;
  uint32_t timer_resolution_hz = 1000000; // 1MHz
  uint64_t alarm_interval = 1000; // 1ms
  uint32_t timer_ticks = 0;

  log_d("Timer resolution  = %lu Hz", timer_resolution_hz);
  log_d("Timer alarm count = %llu ticks = 1ms", alarm_interval);

  gptimer_config_t timer_config = gptimer_config_t();
  {
    timer_config.clk_src       = GPTIMER_CLK_SRC;
    timer_config.direction     = GPTIMER_COUNT_UP ;
    timer_config.resolution_hz = timer_resolution_hz ; // Note: 1MHz here but the usual resolution for oversampling USB-LS is 48 MHz
    // timer_config.intr_priority = 16 ; // GPTimer interrupt priority, if set to 0, the driver will try to allocate an interrupt with a relative low priority (1,2,3)
    // timer_config.intr_shared = 1, // Set true, the timer interrupt number can be shared with other peripherals
    // timer_config.flags = {.allow_pd }
  };

  gptimer_event_callbacks_t cbs = {
    .on_alarm = ush_timer_on_alarm_cb, // Call the user callback function when the alarm event occurs
  };

  gptimer_alarm_config_t alarm_config = gptimer_alarm_config_t();
  {
    // TODO: figure out the right value for alarm_count
    alarm_config.reload_count = 0; // When the alarm event occurs, the timer will automatically reload to 0
    alarm_config.alarm_count = alarm_interval ; // Set the actual alarm period, since the resolution is 1us, 1000000 represents 1s
    alarm_config.flags.auto_reload_on_alarm = true ; // enable auto-reload function
  };

  // ESP_GOTO_ON_ERROR wants those declarations, but then the compiler whines about unused variable when debug is off 🤡
  [[maybe_unused]] constexpr const char* TAG = "USH Init";
  [[maybe_unused]] esp_err_t ret = ESP_OK;
  // Create a timer instance
  ESP_GOTO_ON_ERROR(gptimer_new_timer(&timer_config, &gptimer), err, TAG, "Failed to create new timer");
  // Set the timer's alarm action
  ESP_GOTO_ON_ERROR(gptimer_set_alarm_action(gptimer, &alarm_config), err, TAG, "Failed to set timer alarm action");
  // Register timer event callback functions, allowing user context to be carried
  ESP_GOTO_ON_ERROR(gptimer_register_event_callbacks(gptimer, &cbs, this), err, TAG, "Failed to register timer callback");
  // Enable the timer
  ESP_GOTO_ON_ERROR(gptimer_enable(gptimer), err, TAG, "Failed to enable the timer");
  // reset timer ticks counter for auto-test after timer starts
  isr_ticks = 0;
  // Start the timer
  ESP_GOTO_ON_ERROR(gptimer_start(gptimer), err, TAG, "Failed to start the timer");
  esp_rom_delay_us(100000u); // delaying 100ms should fire the timer a hundred times
  timer_ticks = isr_ticks; // expected value = 100
  if( timer_ticks != 100 ) {
    log_w("Timer fired %lu ticks in 100ms (expected: exactly 100 ticks)", timer_ticks);
    // Check the timer's resolution
    gptimer_get_resolution(gptimer, &resolution_hz);
    if( resolution_hz != timer_resolution_hz ) {
      log_e("Timer setup screwed up: wanted=%lu Hz but got %lu Hz\n", timer_resolution_hz, resolution_hz);
    }
  }

  return ESP_OK;

  err:
  return ret;
}



bool USB_SOFT_HOST::preInit()
{
  if( inited ) return false;

  #if defined DEBUG_ALL
    log_d("Checking available USB Delays");
    static portMUX_TYPE my_spinlock = portMUX_INITIALIZER_UNLOCKED;
    for(uint8_t i=0;i<0xff;i++)
    {
      auto cpuDelay = nops[i];
      // using asm "memory" trick + lock to prevent the compiler from optimizing the benchmark
      portENTER_CRITICAL(&my_spinlock);
      asm volatile("" ::: "memory");
      auto start = esp_cpu_get_cycle_count();
      cpuDelay();
      auto end = esp_cpu_get_cycle_count();
      asm volatile("" ::: "memory");
      portEXIT_CRITICAL(&my_spinlock);
      uint64_t elapsed = (end-start);
      log_d("Nop[%02x] ~= %llu cycles", i, elapsed);
    }
  #endif

  #if defined USE_DEDIC_GPIO
    log_d("Dedicated GPIO: this SOC has %d PINS", SOC_GPIO_PIN_COUNT);
  #else
    log_d("GPIO: this SOC has %d PINS", SOC_GPIO_PIN_COUNT);
  #endif


  if( blink_gpio != GPIO_NUM_NC ) { // a led pin was provided
    // TODO: also check that it isn't listed in dm*/dp* pins
    log_d("Seleting SCL (blink) Pin #%d", blink_gpio );
    esp_rom_gpio_pad_select_gpio( blink_gpio );
    gpio_set_direction( blink_gpio, GPIO_MODE_OUTPUT);
    if( onLedBlinkCb == NULL ) { // attach a default digitalWrite() blinker if nothing else was set
      log_d("Attaching default led blinker to pin #%d", blink_gpio);
      ush_set_on_led_blink_cb( onLedBlinkDefault );
    }
  }

  return true;
}


// usb_host C internals will use a queue sender to prevent clogging the USB loop
void USB_SOFT_HOST::xQueueSender(ush_q_msg_t _msg)
{
  ush_q_msg_t msg;
  msg = _msg;
  xQueueSend( ush_msg_queue, ( void * ) &msg,(TickType_t)0 );
}



void USB_SOFT_HOST::HIDTask(void *arg)
{
  auto u = (USB_SOFT_HOST*)arg;
  auto cb = u->callbacks;

  log_d("Creating message queue");
  ush_set_queue_sender( xQueueSender ); // Attach our cpp xQueueSender to the C layer
  ush_msg_queue = xQueueCreate( 10, sizeof(ush_q_msg_t)+1 ); // Create queue

  log_d("Setting up pins and calibration");
  int enabled_ports_count = usb_host_setup_pins( u->usb_pins_config );
  if( enabled_ports_count <= 0 ) {
    log_e("None of the provided pins are valid, leaving task");
    goto _exit_task;
  }

  u->inited = ( u->timerInit() == ESP_OK ); // init the 1MHz timer for the usb_host_loop()
  u->timer_init_done = true; // signal the main task that u->inited value is available to read

  if( ! u->inited ) { // abandon ship if timer init failed
    log_e("Timer init failed, leaving task");
    goto _exit_task;
  }

  log_d("USB Soft Host Timer task is now running on core #%d with priority %d\n", u->core, u->priority);

  while (1) {
    ush_q_msg_t msg;

    if( xQueueReceive(ush_msg_queue, &msg, 0) ) {
      switch( msg.type ) {
        case USH_DEV_DESC:    if( cb.onDeviceDetect )        cb.onDeviceDetect( msg.port, &msg.devDesc ); break;
        case USH_CFG_DESC:    if( cb.onConfigDescriptor )    cb.onConfigDescriptor( msg.port, msg.cfgCnt, &msg.cfgDesc, msg.len ); break;
        case USH_IFACE_DESC:  if( cb.onInterfaceDescriptor ) cb.onInterfaceDescriptor(msg.port, msg.cfgCnt, msg.intfCnt, &msg.ifaceDesc, msg.len); break;
        case USH_HIDDEV_DESC: if( cb.onDeviceDescriptor )    cb.onDeviceDescriptor(msg.port, msg.cfgCnt, msg.intfCnt, msg.hidCnt, &msg.hidDesc, msg.len); break;
        case USH_EDP_DESC:    if( cb.onEndpointDescriptor )  cb.onEndpointDescriptor(msg.port, msg.cfgCnt, msg.epdCnt, &msg.edpDesc, msg.len); break;
        case USH_HID_MSG:     if( cb.onInterfaceData) cb.onInterfaceData(msg.port, msg.intfCnt, msg.epdCnt, &msg.hidMsg);
                         else if( cb.onData ) cb.onData( msg.hidMsg.src/4, 32, msg.hidMsg.data, msg.hidMsg.len ); // for debug
        break;
        case USH_DISCONNECT:  if( cb.onDisconnect )          cb.onDisconnect( msg.port ); break;
        default: break;
      }
    }

    // USB Host: handle callbacks
    ush_hid_loop();
    if( onTick ) onTick();
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }

  _exit_task:
  // if( gptimer ) stop timer && gptimer_delete()
  // if( hid_msg_queue ) purge queue && xQueueDelete()
  vTaskDelete(NULL);
}



void USB_SOFT_HOST::setISRAllocFlag( int alloc_flags )
{
  // ESP_INTR_FLAG_LEVEL1        < Accept a Level 1 interrupt vector (lowest priority)
  // ESP_INTR_FLAG_LEVEL2        < Accept a Level 2 interrupt vector
  // ESP_INTR_FLAG_LEVEL3        < Accept a Level 3 interrupt vector
  // ESP_INTR_FLAG_LEVEL4        < Accept a Level 4 interrupt vector
  // ESP_INTR_FLAG_LEVEL5        < Accept a Level 5 interrupt vector
  // ESP_INTR_FLAG_LEVEL6        < Accept a Level 6 interrupt vector
  // ESP_INTR_FLAG_NMI           < Accept a Level 7 interrupt vector (highest priority)
  // ESP_INTR_FLAG_SHARED        < Interrupt can be shared between ISRs
  // ESP_INTR_FLAG_EDGE          < Edge-triggered interrupt
  // ESP_INTR_FLAG_IRAM          < ISR can be called if cache is disabled
  // ESP_INTR_FLAG_INTRDISABLED  < Return with this interrupt disabled
  intr_alloc_flags = alloc_flags;
}



void USB_SOFT_HOST::TimerPause()
{
  if( !paused ) {
    log_d("Pausing timer");
    gptimer_stop(gptimer);
    paused = true;
    vTaskDelay(1);
  } else {
    log_e("Timer already paused!");
  }
}


void USB_SOFT_HOST::TimerResume()
{
  if( paused ) {
    log_d("Resuming timer");
    gptimer_start(gptimer);
    paused = false;
    vTaskDelay(1);
  } else {
    log_e("Timer already running!");
  }
}




void Default_USB_DetectCB( uint8_t usbNum, usb_dev_descriptor_t * device )
{
  printf("New device detected on USB#%d\n", usbNum);
  printf("desc.bcdUSB             = 0x%04x\n", device->bcdUSB);
  printf("desc.bDeviceClass       = 0x%02x\n", device->bDeviceClass);
  printf("desc.bDeviceSubClass    = 0x%02x\n", device->bDeviceSubClass);
  printf("desc.bDeviceProtocol    = 0x%02x\n", device->bDeviceProtocol);
  printf("desc.bMaxPacketSize0    = 0x%02x\n", device->bMaxPacketSize0);
  printf("desc.idVendor           = 0x%04x\n", device->idVendor);
  printf("desc.idProduct          = 0x%04x\n", device->idProduct);
  printf("desc.bcdDevice          = 0x%04x\n", device->bcdDevice);
  printf("desc.iManufacturer      = 0x%02x\n", device->iManufacturer);
  printf("desc.iSerialNumber      = 0x%02x\n", device->iSerialNumber);
  printf("desc.bNumConfigurations = 0x%02x\n", device->bNumConfigurations);
}


void Default_USB_DisconnectCB( uint8_t usbNum )
{
  printf("USB#%d disconnected\n", usbNum);
}


void Default_USB_DataCB(uint8_t ifaceNum, uint8_t byte_depth, uint8_t* data, uint8_t data_len)
{
  printf("in: ");
  for( int k = 0; k < data_len; k++ ) {
    printf("0x%02x ", data[k] );
  }
  printf("\n");
}


void Default_DataCb(uint8_t usbNum, int ifaceNum, int edpCount, hid_msg_t* hidMsg)
{
  printf("Port: %d, iface: %d/%d ", usbNum, ifaceNum, edpCount);
  for( int k = 0; k < hidMsg->len; k++ ) {
    printf("0x%02x ", hidMsg->data[k] );
  }
  printf("\n");
}


void Default_USB_ConfigDescCB( uint8_t ref, int cfgCount, void *cfg, size_t len )
{
  sCfgDesc *lcfg = (sCfgDesc*)cfg;
  printf("Config Descriptor #%d\n", cfgCount);
  printf("  cfg.wLength         = 0x%02x\n", lcfg->wLength);
  printf("  cfg.bNumIntf        = 0x%02x\n", lcfg->bNumIntf);
  printf("  cfg.bCV             = 0x%02x\n", lcfg->bCV);
  printf("  cfg.bMaxPower       = %d\n",     lcfg->bMaxPower);
}


void Default_USB_IfaceDescCb(uint8_t ref, int cfgCount, int sIntfCount, void* Intf, size_t len)
{
  sIntfDesc *sIntf = (sIntfDesc*)Intf;
  printf("    Interface Descriptor #%d\n", sIntfCount);
  printf("      sIntf.bLength     = 0x%02x\n", sIntf->bLength);
  printf("      sIntf.bType       = 0x%02x\n", sIntf->bType);
  printf("      sIntf.iNum        = 0x%02x\n", sIntf->iNum);
  printf("      sIntf.iAltString  = 0x%02x\n", sIntf->iAltString);
  printf("      sIntf.bEndPoints  = 0x%02x\n", sIntf->bEndPoints);
  printf("      sIntf.iClass      = 0x%02x\n", sIntf->iClass);
  printf("      sIntf.iSub        = 0x%02x\n", sIntf->iSub);
  printf("      sIntf.iProto      = 0x%02x\n", sIntf->iProto);
  printf("      sIntf.iIndex      = 0x%02x\n", sIntf->iIndex);
}


void Default_USB_HIDDevDescCb(uint8_t ref, int cfgCount, int sIntfCount, int hidCount, void*vhid, size_t len)
{
  sHIDDesc *hid = (sHIDDesc*)vhid;
  printf("      HID Device Descriptor #%d\n", hidCount);
  printf("        hid.bLength               = 0x%02x\n", hid->bLength               );
  printf("        hid.bDescriptorType       = 0x%02x\n", hid->bDescriptorType       );
  printf("        hid.bcdHID                = 0x%02x\n", hid->bcdHID                );
  printf("        hid.bCountryCode          = 0x%02x\n", hid->bCountryCode          );
  printf("        hid.bNumDescriptors       = 0x%02x\n", hid->bNumDescriptors       );
  printf("        hid.bReportDescriptorType = 0x%02x\n", hid->bReportDescriptorType );
  printf("        hid.wItemLengthL          = 0x%02x\n", hid->wItemLengthL          );
  printf("        hid.wItemLengthH          = 0x%02x\n", hid->wItemLengthH          );
}


void Default_USB_EPDescCb(uint8_t ref, int cfgCount, int epdCount, void*vepd, size_t len)
{
  sEPDesc *epd = (sEPDesc*)vepd;
  printf("      EndPoint Descriptor #%d\n", epdCount);
  printf("        epd.bLength       = 0x%02x\n", epd->bLength);
  printf("        epd.bType         = 0x%02x\n", epd->bType);
  printf("        epd.bEPAdd        = 0x%02x\n", epd->bEPAdd);
  printf("        epd.bAttr         = 0x%02x\n", epd->bAttr);
  printf("        epd.wPayLoad      = 0x%02x\n", epd->wPayLoad);
  printf("        epd.bInterval     = 0x%02x\n", epd->bInterval);
}



USB_SOFT_HOST USH;
