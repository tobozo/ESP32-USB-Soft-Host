
#include "./ESP32-USBSoftHost.hpp"

#if defined USH_USE_NOP_PAD // (!defined CONFIG_IDF_TARGET_ESP32 && !defined CONFIG_IDF_TARGET_ESP32C3 && !defined CONFIG_IDF_TARGET_ESP32P4) || defined CONFIG_ESP_SYSTEM_MEMPROT_FEATURE
  // this uses a lot of IRAM
  #include "nops.hpp"
#endif


#include "esp_err.h"
#include "esp_log.h"
#include "esp_check.h" // Required for ESP_GOTO_ON_ERROR

#include "esp_clk_tree.h"
#include "soc/clk_tree_defs.h"


static xQueueHandle ush_msg_queue = NULL;

//void (*USB_SOFT_HOST::onTaskTick)() = nullptr;

// Calibrating the port is only necessary once per device.
// Port calibration value is stored in RTC mem.
RTC_DATA_ATTR int16_t ush_rtc_cal_delay = -1;

void USB_SOFT_HOST::setCalibration(uint8_t cycles)
{
  ush_rtc_cal_delay = cycles;
}

int16_t USB_SOFT_HOST::getCalibration()
{
  return ush_rtc_cal_delay;
}


volatile uint32_t isr_ticks = 0; // alarm debug: this should be updated a ~1KHz = +1000 every second

static bool IRAM_ATTR ush_timer_on_alarm_cb(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void*)
{
  bool ret = usb_host_loop();
  isr_ticks = isr_ticks + 1;
  return ret;
}


// **************** LED STUFF ***************************
gpio_num_t USB_SOFT_HOST::blink_gpio = GPIO_NUM_NC;
void USB_SOFT_HOST::onLedBlinkDefault(uint8_t, int on_off)
{
  gpio_set_level(blink_gpio, on_off);
}

void USB_SOFT_HOST::setBlinkPin( gpio_num_t pin_number )
{
  blink_gpio = pin_number;
}

volatile bool USB_SOFT_HOST::ush_led_updated[NUM_USB] = {false,false,false,false};
volatile bool USB_SOFT_HOST::ush_led_update_processed[NUM_USB] = {true,true,true,true};
volatile int USB_SOFT_HOST::ush_led_value[NUM_USB] = {0,0,0,0};
volatile int USB_SOFT_HOST::ush_led_update_count[NUM_USB] = {0,0,0,0};

// Called from ISR on HID activity from host FSM, only updates volatile variables, see HIDTask for payload
void IRAM_ATTR USB_SOFT_HOST::onActivity( uint8_t usb_num, int on_off )
{
  usb_num = usb_num%NUM_USB;
  ush_led_value[usb_num] = on_off;
  ush_led_updated[usb_num] = true;
}


// *******************************************************



// callback wrappers

void USB_SOFT_HOST::onPlug( uint8_t usb_num )
{
  hid_devices[usb_num%NUM_USB].plugged = true;

  if( callbacks.onPlug )
    callbacks.onPlug( usb_num );
}


void USB_SOFT_HOST::onUnplug( uint8_t usb_num )
{
  if( callbacks.onUnplug )
    callbacks.onUnplug( usb_num );

  hid_devices[usb_num%NUM_USB].plugged = false;
}


bool USB_SOFT_HOST::_ignore_duplicates[4] = {false, false, false, false};

void USB_SOFT_HOST::setNotifyOnChangeOnly( uint8_t usb_num, bool ignore_duplicates )
{
  usb_num = usb_num%NUM_USB;
  _ignore_duplicates[usb_num] = ignore_duplicates;
}


void USB_SOFT_HOST::onHIDReport( uint8_t usb_num, int iface_num, int edp_num, hid_msg_t* hid_report)
{
  usb_num = usb_num%NUM_USB;
  static hid_msg_t last_report[4] = {0,0,0,0};

  if(_ignore_duplicates[usb_num] && last_report[usb_num].len == hid_report->len && hid_report->len > 0 && memcmp(last_report[usb_num].data, hid_report->data, hid_report->len) == 0) {
    return;
  }

  if(_ignore_duplicates[usb_num] && hid_report->len > 0) {
    memcpy(last_report[usb_num].data, hid_report->data, hid_report->len);
  }

  if( callbacks.onHIDReport )
    callbacks.onHIDReport( usb_num, iface_num, edp_num, hid_report );
}


void USB_SOFT_HOST::onDeviceDetect( uint8_t usb_num, usb_dev_descriptor_t* dev_descriptor, const uint8_t*desc_buf, size_t desc_size)
{
  if ( ! dev_descriptor ) return;

  hid_devices[usb_num%NUM_USB].dev_desc = *dev_descriptor;

  if( callbacks.onDeviceDetect )
    callbacks.onDeviceDetect( usb_num, dev_descriptor );

  if( desc_buf && desc_size > 0 ) {
    onDescriptors( usb_num, desc_buf, desc_size );
  }

}


int USB_SOFT_HOST::onDescriptors( uint8_t usb_num, const uint8_t*desc_buf, size_t buf_size )
{
  if( !desc_buf || buf_size == 0 )
    return 0;

  int edp_num = 0; // reset count before enumeration

  int cfg_num   = 0;
  int iface_num = 0;
  int hid_num   = 0;
  int pos        = 0;

  // NOTE: this should be recursive instead of flattened

  while( pos < buf_size - 2 ) {

    uint8_t len  = desc_buf[pos];
    uint8_t type = desc_buf[pos+1];

    if( len == 0 ) {
      pos = buf_size;
    }

    if( pos + len <= buf_size ) {
      if( type == 0x2 ) { // Config Descriptor
        hid_config_descriptor_t* cfg_desc = (hid_config_descriptor_t*)&desc_buf[pos];
        onConfigDescriptor( usb_num, cfg_num, cfg_desc, len );
        cfg_num++;
      } else if( type == 0x4 ) { // Interface Descriptor
        hid_iface_descriptor_t* intf_desc = (hid_iface_descriptor_t*)&desc_buf[pos];
        onInterfaceDescriptor( usb_num, cfg_num-1, iface_num, intf_desc, len);
        iface_num++;
      } else if( type == 0x21 ) { // iInterface (HID Device Descriptor)
        hid_dev_descriptor_t* hid_desc = (hid_dev_descriptor_t*)&desc_buf[pos];
        onDeviceDescriptor( usb_num, cfg_num-1, iface_num-1, hid_num, hid_desc, len);
        hid_num++;
      } else if(type == 0x5) { // EndPoint Descriptor
        hid_endpoint_descriptor_t* edp_desc = (hid_endpoint_descriptor_t*)&desc_buf[pos];
        onEndpointDescriptor( usb_num, cfg_num-1, iface_num-1, edp_num, edp_desc, len);
        edp_num++;
      }
    }
    pos += len;
  }

  if( edp_num > 0 )
    hid_devices[usb_num%NUM_USB].ready = true;
  return edp_num;
}


void USB_SOFT_HOST::onConfigDescriptor( uint8_t usb_num, int cfg_num, hid_config_descriptor_t *desc_cfg, size_t len )
{
  if( ! desc_cfg ) return;
  hid_devices[usb_num%NUM_USB].cfg_desc[cfg_num%NUM_CFG_DESC] = *desc_cfg;
  if( callbacks.onConfigDescriptor )
    callbacks.onConfigDescriptor( usb_num, cfg_num, desc_cfg, len );
}


void USB_SOFT_HOST::onInterfaceDescriptor( uint8_t usb_num, int cfg_num, int iface_num, hid_iface_descriptor_t* desc_itf, size_t len)
{
  if( ! desc_itf ) return;
  hid_devices[usb_num%NUM_USB].iface_desc[cfg_num%NUM_CFG_DESC][iface_num%NUM_IFACE_DESC] = *desc_itf;

  if( desc_itf->bInterfaceClass == 0x03 ) { // HID
    if( desc_itf->bInterfaceProtocol == 0x01 ) {

    } else if( desc_itf->bInterfaceProtocol == 0x02 ) {

    }
  }

  if( callbacks.onInterfaceDescriptor )
    callbacks.onInterfaceDescriptor( usb_num, cfg_num, iface_num, desc_itf, len );
}


void USB_SOFT_HOST::onDeviceDescriptor( uint8_t usb_num, int cfg_num, int iface_num, int hid_dev_num, hid_dev_descriptor_t*desc_hid, size_t len)
{
  if( ! desc_hid ) return;
  hid_devices[usb_num%NUM_USB].hid_dev_desc[iface_num%NUM_IFACE_DESC][hid_dev_num%NUM_HID_DESC] = *desc_hid;

  // TODO: Parse the HID Report Descriptor (Definitive Identification)
  //
  // Because generic controllers often lack proper product strings or reuse random VID/PIDs, read the device's HID Report
  // Descriptor (bDescriptorType = 0x22) and look for the Usage Page and Usage tags at the top of the descriptor:
  // • Usage Page (0x05, 0x01): Generic Desktop Controls.
  // • Usage (0x09, 0x05): Gamepad (specifically what the 0810:e501 reports).
  // • Usage (0x09, 0x04): Joystick (some generic controllers report as a joystick instead of a gamepad).

  if( callbacks.onDeviceDescriptor )
    callbacks.onDeviceDescriptor( usb_num, cfg_num, iface_num, hid_dev_num, desc_hid, len );
}


void USB_SOFT_HOST::onEndpointDescriptor( uint8_t usb_num, int cfg_num, int iface_num, int edp_num, hid_endpoint_descriptor_t*edp_desc, size_t len)
{
  if( ! edp_desc ) return;
  hid_devices[usb_num%NUM_USB].hid_edp_desc[iface_num%NUM_IFACE_DESC][edp_num%NUM_EDP_DESC] = *edp_desc;

  if( callbacks.onEndpointDescriptor )
    callbacks.onEndpointDescriptor( usb_num, cfg_num, iface_num, edp_num, edp_desc, len );
}


void USB_SOFT_HOST::onDisconnect( uint8_t usb_num )
{
  auto devices = (ush_hid_full_device_t*)&hid_devices;
  devices[usb_num%NUM_USB] = ush_hid_full_device_t();
  if( callbacks.onDisconnect )
    callbacks.onDisconnect( usb_num );
}


void USB_SOFT_HOST::onData( uint8_t usb_num, uint8_t byte_depth, const uint8_t* data, uint8_t data_len )
{
  if( callbacks.onData )
    callbacks.onData( usb_num, byte_depth, data, data_len );
}


ush_hid_full_device_t USB_SOFT_HOST::hid_devices[4] = {0,0,0,0};


// user callbacks
ush_callbacks_t USB_SOFT_HOST::callbacks = (ush_callbacks_t){
  .onPlug                = defaultOnPlugCb,
  .onUnplug              = defaultOnUnplugCb,
  .onHIDReport           = defaultOnDataCb, // on keypress/release/push/click/move
  .onDeviceDetect        = defaultOnDetectCB,
  .onConfigDescriptor    = defaultOnConfigDescCB,
  .onInterfaceDescriptor = defaultOnIfaceDescCb,
  .onDeviceDescriptor    = defaultOnHIDDevDescCb,
  .onEndpointDescriptor  = defaultOnEPDescCb,
  .onDisconnect          = defaultOnDisconnectCB,
  .onActivity            = nullptr, // led blinker
  .onData                = nullptr, // kept for DEBUG
  .onTaskTick            = nullptr, // kept for DEBUG
};


// callback setters
void USB_SOFT_HOST::setOnHIDReport( ush_onhidreport cb ) { callbacks.onHIDReport = cb; callbacks.onData = nullptr; }
void USB_SOFT_HOST::setOnDataCb( ush_print cb ) { callbacks.onData = cb; callbacks.onHIDReport = nullptr; } // for debug only
void USB_SOFT_HOST::setOndetectCb( ush_ondetect cb ) { callbacks.onDeviceDetect = cb; }
void USB_SOFT_HOST::setOnDisconnectCb( ush_ondisconnect cb ) { callbacks.onDisconnect = cb; }
void USB_SOFT_HOST::setOnConfigDescCb( ush_onconfigdesc cb ) { callbacks.onConfigDescriptor = cb; }
void USB_SOFT_HOST::setOnIfaceDescCb( ush_onifacedesc cb ) { callbacks.onInterfaceDescriptor = cb; }
void USB_SOFT_HOST::setOnHIDDevDescCb( ush_onhiddevdesc cb ) { callbacks.onDeviceDescriptor = cb; }
void USB_SOFT_HOST::setOnEPDescCb( ush_onepdesc cb ) { callbacks.onEndpointDescriptor = cb; }
void USB_SOFT_HOST::setActivityBlinker( ush_onblinkcb onActivityCB ) { callbacks.onActivity = onActivityCB; ush_set_on_led_blink_cb( onActivity ); }
void USB_SOFT_HOST::setTaskTicker( ush_ontick cb ) { callbacks.onTaskTick = cb; }



bool USB_SOFT_HOST::init( usb_pins_config_t pconf )
{
  usb_pins_config = pconf;

  if( preInit() ) {
    log_d("Attaching Timer Task");
    xTaskCreatePinnedToCore(USB_SOFT_HOST::HIDTask, "USB Soft Host Timer Task", 8192, this, task_priority, NULL, core);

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


bool USB_SOFT_HOST::init( usb_pins_config_t pconf, ush_ondetect onDetectCB, ush_print onDataCB, ush_ontick onTaskTickCB, ush_ondisconnect onDisconnectCB )
{
  setOndetectCb( onDetectCB );
  setOnDisconnectCb( onDisconnectCB );
  setOnDataCb( onDataCB );
  setTaskTicker( onTaskTickCB );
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
    timer_config.intr_priority = timer_int_priority; // GPTimer interrupt priority is usually 0, but we need strict timing so 3 is a minimum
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
  ESP_GOTO_ON_ERROR(gptimer_new_timer(&timer_config, &gptimer), err, TAG, "Failed to create new timer, priority too high?");
  // Set the timer's alarm action
  ESP_GOTO_ON_ERROR(gptimer_set_alarm_action(gptimer, &alarm_config), err, TAG, "Failed to set timer alarm action");
  // Register timer event callback functions, allowing user context to be carried
  ESP_GOTO_ON_ERROR(gptimer_register_event_callbacks(gptimer, &cbs, (void *)ush_msg_queue), err, TAG, "Failed to register timer callback");
  // Enable the timer
  ESP_GOTO_ON_ERROR(gptimer_enable(gptimer), err, TAG, "Failed to enable the timer");
  vTaskDelay(10); // don't start the timer immediately after enabling
  // reset timer ticks counter for auto-test after timer starts
  isr_ticks = 0;
  // Start the timer
  ESP_GOTO_ON_ERROR(gptimer_start(gptimer), err, TAG, "Failed to start the timer");
  vTaskDelay(pdMS_TO_TICKS(100)); // delaying 100ms should fire the timer a hundred times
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

  if( ush_rtc_cal_delay > -1 ) { // last calibration delay found
    // use last known good cpuDelay value, skip calibration
    usb_set_calibration_delay(ush_rtc_cal_delay);
  }
  #if defined DEBUG_ALL
  else {
    log_d("Checking available USB Delays");

    #if defined USH_USE_ASM_NOPS
      log_d("USH_USE_ASM_NOPS: cpuDelay() will use MALLOC_CAP_EXEC.");
    #elif defined USH_USE_NOP_PAD
      log_d("USH_USE_NOP_PAD: cpuDelay() will use the nops[256] array.");
    #elif defined USH_USE_CPU_CYCLES
      log_d("USH_USE_CPU_CYCLES: cpuDelay() will use esp_cpu_get_cycle_count() and suffer ~1.5%% precision loss.");
    #endif

    static portMUX_TYPE spinlock = portMUX_INITIALIZER_UNLOCKED;

    // pre-arm cache for nops[0]
    setCPUDelay(0);
    cpuDelay();

    for( uint8_t i = 0; i < 0xff; i++ )
    {
      setCPUDelay(i);
      // using asm "memory" trick + lock to prevent the compiler from optimizing the benchmark
      portENTER_CRITICAL(&spinlock);
      asm volatile("" ::: "memory");
      auto start = esp_cpu_get_cycle_count();
      cpuDelay();
      auto end = esp_cpu_get_cycle_count();
      asm volatile("" ::: "memory");
      portEXIT_CRITICAL(&spinlock);
      uint64_t elapsed = (end-start);
      log_d("Nop[%02x] ~= %llu cycles", i, elapsed);
    }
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
      setActivityBlinker( onLedBlinkDefault );
    }
  }

  return true;
}


// usb_host C internals will use a queue sender to prevent clogging the USB loop
bool IRAM_ATTR USB_SOFT_HOST::xQueueSender(const ush_q_msg_t *msg)
{
  BaseType_t high_task_awoken = pdFALSE;
  xQueueSendFromISR(ush_msg_queue, (void*)msg, &high_task_awoken);
  return (high_task_awoken == pdTRUE);
}


// main HID task loop
void USB_SOFT_HOST::HIDTask(void *arg)
{
  auto u = (USB_SOFT_HOST*)arg;
  auto cbs = u->callbacks;

  uint8_t* desc_buf = nullptr;
  size_t desc_len = 0;
  tusb_desc_device_t *dev_desc = nullptr;

  log_d("Creating message queue (10x %d bytes)", sizeof(ush_q_msg_t));
  ush_set_queue_sender( u->xQueueSender ); // Attach our cpp xQueueSender to the C layer
  ush_msg_queue = xQueueCreate( 100, sizeof(ush_q_msg_t) ); // Create queue

  log_d("Setting up pins and calibration");
  usb_host_set_pins( u->usb_pins_config );
  int enabled_ports_count = usb_host_init(); // NOTE: host init should return usb_device_t*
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

  if( ush_rtc_cal_delay < 0 ) { // was first calibration
    ush_rtc_cal_delay = usb_get_calibration_delay();
    log_d("Stored new cpuDelay calibration value '%d' in RTC memory\n", ush_rtc_cal_delay);
  }

  log_d("USB Soft Host is now running on core #%d with timer/task priorities %d/%d\n", u->core, u->timer_int_priority, u->task_priority);

  while(1) {

    ush_q_msg_t msg;

    if( xQueueReceive(ush_msg_queue, &msg, pdMS_TO_TICKS(10)) == pdTRUE ) {

      switch( msg.type ) {

        case USH_PLUG_UNPLUG:
          if( msg.port_enabled == false ) { // unplug event
            u->onDisconnect( msg.usb_num );
            u->onUnplug( msg.usb_num );
          } else // plug event
            u->onPlug( msg.usb_num );
        break;
        case USH_DISCOVER: // device detected
          ush_get_descriptors( msg.usb_num, &dev_desc, &desc_buf, &desc_len );
          if( dev_desc )
            u->onDeviceDetect( msg.usb_num, dev_desc, desc_buf, desc_len );
        break;
        case USH_HID_MSG: // keypress, release, mouse move, etc, max 64 bytes of data
          u->onHIDReport( msg.usb_num, msg.iface_num, msg.edp_num-1, msg.hidMsg );
          u->onData( msg.iface_num, 32, msg.hidMsg->data, msg.hidMsg->len ); // for debug
        break;
        default: break;

      }

    }

    if( cbs.onActivity ) {
      for( int p = 0; p < NUM_USB; p++ ) {
        if( u->ush_led_updated[p] ) {
          cbs.onActivity( p, u->ush_led_value[p] );
          u->ush_led_updated[p] = false;
        }
      }
    }

    if( cbs.onTaskTick ) cbs.onTaskTick();
  }

  _exit_task:
  // TODO: stop gptimer    - if( gptimer ) gptimer_stop(gptimer) && gptimer_delete(gptimer)
  // TODO: clean msg queue - if( hid_msg_queue ) purge queue && xQueueDelete()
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



void defaultOnPlugCb( uint8_t usb_num )
{
  printf("USB#%d: a device was plugged\n", usb_num);
}

void defaultOnUnplugCb( uint8_t usb_num )
{
  printf("USB#%d: a device was unplugged\n", usb_num);
}


void defaultOnDetectCB( uint8_t usb_num, usb_dev_descriptor_t * device )
{
  printf("New device detected on USB#%d\n", usb_num);
  printf("bcdUSB             = 0x%04x\n", device->bcdUSB);
  printf("bDeviceClass       = 0x%02x\n", device->bDeviceClass);
  printf("bDeviceSubClass    = 0x%02x\n", device->bDeviceSubClass);
  printf("bDeviceProtocol    = 0x%02x\n", device->bDeviceProtocol);
  printf("bMaxPacketSize0    = 0x%02x\n", device->bMaxPacketSize0);
  printf("idVendor           = 0x%04x\n", device->idVendor);
  printf("idProduct          = 0x%04x\n", device->idProduct);
  printf("bcdDevice          = 0x%04x\n", device->bcdDevice);
  printf("iManufacturer      = 0x%02x\n", device->iManufacturer);
  printf("iSerialNumber      = 0x%02x\n", device->iSerialNumber);
  printf("bNumConfigurations = 0x%02x\n", device->bNumConfigurations);
}


void defaultOnDisconnectCB( uint8_t usb_num )
{
  printf("USB#%d disconnected\n", usb_num);
}


// void defaultOnDataCB(uint8_t ifaceNum, uint8_t byte_depth, uint8_t* data, uint8_t data_len)
// {
//   printf("in: ");
//   for( int k = 0; k < data_len; k++ ) {
//     printf("0x%02x ", data[k] );
//   }
//   printf("\n");
// }


void defaultOnDataCb(uint8_t usb_num, int ifaceNum, int edp_num, hid_msg_t* hidMsg)
{
  printf("Port: %d, iface: %d/%d ", usb_num, ifaceNum, edp_num);
  for( int k = 0; k < hidMsg->len; k++ ) {
    printf("0x%02x ", hidMsg->data[k] );
  }
  printf("\n");
}




void defaultOnConfigDescCB( uint8_t usb_num, int cfg_num, hid_config_descriptor_t *desc_cfg, size_t len )
{
  printf("  Configuration Descriptor:\n");
  printf("    bLength             %8d\n",        desc_cfg->bLength );
  printf("    bDescriptorType     %8d\n",        desc_cfg->bDescriptorType );
  printf("    wTotalLength          0x%04x\n",   desc_cfg->wTotalLength );
  printf("    bNumInterfaces      %8d\n",        desc_cfg->bNumInterfaces );
  printf("    bConfigurationValue %8d\n",        desc_cfg->bConfigurationValue );
  printf("    iConfiguration      %8d\n",        desc_cfg->iConfiguration );
  printf("    bmAttributes            0x%02x\n", desc_cfg->bmAttributes );

  // bmAttributes: a device configuration that uses power from the bus and a local source reports a non-zero value
  // in bMaxPower to indicate the amount of bus power required and sets bit 6.
  // The actual power source at runtime can be determined using the GetStatus(DEVICE) request. If a device
  // configuration supports remote wakeup, bit 5 is set to 1.
  // Configuration characteristics:
  //     bit 7: Reserved (must be set to one for historical reasons)
  //     bit 6: Self-powered
  //     bit 5: Remote Wakeup
  //     bit 4...0: Reserved (reset to zero)
  if( desc_cfg->bmAttributes & 0b01000000 ) {
    printf ("      Self Powered\n");// bit 6: Self-powered
    printf("    bMaxPower               %dmA\n",   desc_cfg->bMaxPower );
  }

  if( desc_cfg->bmAttributes & 0b00100000 )
    printf ("      Remote Wakeup\n");// bit 5: Remote Wakeup
}


void defaultOnIfaceDescCb(uint8_t usb_num, int cfg_num, int iface_num, hid_iface_descriptor_t* desc_itf, size_t len)
{
  printf("    Interface Descriptor #%d:\n", iface_num );
  printf("      bLength            %8d\n",  desc_itf->bLength );
  printf("      bDescriptorType    %8d\n",  desc_itf->bDescriptorType );
  printf("      bInterfaceNumber   %8d\n",  desc_itf->bInterfaceNumber );
  printf("      bAlternateSetting  %8d\n",  desc_itf->bAlternateSetting );
  printf("      bNumEndpoints      %8d\n",  desc_itf->bNumEndpoints );
  printf("      bInterfaceClass    %8d\n",  desc_itf->bInterfaceClass );
  printf("      bInterfaceSubClass %8d\n",  desc_itf->bInterfaceSubClass  );
  printf("      bInterfaceProtocol %8d\n",  desc_itf->bInterfaceProtocol );
  printf("      iInterface         %8d\n",  desc_itf->iInterface );  ///< Index of string descriptor describing this interface
}


void defaultOnHIDDevDescCb(uint8_t usb_num, int cfg_num, int iface_num, int hid_num, hid_dev_descriptor_t*desc_hid, size_t len)
{
  printf("        HID Device Descriptor:\n");
  printf("          bLength         %2d\n", desc_hid->bLength);         /**< Numeric expression that is the total size of the HID descriptor */
  printf("          bDescriptorType %2d\n", desc_hid->bDescriptorType); /**< Constant name specifying type of HID descriptor. */
  printf("          bcdHID         %3d\n",  desc_hid->bcdHID);          /**< Numeric expression identifying the HID Class Specification release */
  printf("          bCountryCode    %2d\n", desc_hid->bCountryCode);    /**< Numeric expression identifying country code of the localized hardware.  */
  printf("          bNumDescriptors %2d\n", desc_hid->bNumDescriptors); /**< Numeric expression specifying the number of class descriptors */
  printf("          bReportType     %2d\n", desc_hid->bReportType);     /**< Type of HID class report. */
  printf("          wReportLength   %2d\n", desc_hid->wReportLength);   /**< the total size of the Report descriptor. */
}


void defaultOnEPDescCb(uint8_t usb_num, int cfg_num, int intfCount, int epdCount, hid_endpoint_descriptor_t*edp, size_t len)
{
  printf("      HID Endpoint Descriptor:\n");
  printf("        bLength         %2d\n",                  edp->bLength);         /**< Numeric expression that is the total size of the HID descriptor */
  printf("        bDescriptorType %2d\n",                  edp->bDescriptorType); /**< Constant name specifying type of HID descriptor. */
  printf("        bEndpointAddress 0x%02x\n",              edp->bEndpointAddress );
  printf("        bmAttributes:    0x%02x\n",              *(uint8_t*)&edp->bmAttributes);
  printf("        wMaxPacketSize   0x%04x  1x %d bytes\n", edp->wMaxPacketSize, edp->wMaxPacketSize );
  printf("        bInterval       %8d\n",                  edp->bInterval );
}



USB_SOFT_HOST USH;
