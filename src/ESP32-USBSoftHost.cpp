
#include "./ESP32-USBSoftHost.hpp"

#include "nops.hpp"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_check.h" // Required for ESP_GOTO_ON_ERROR

#include "esp_clk_tree.h"
#include "soc/clk_tree_defs.h"


static xQueueHandle hid_msg_queue = NULL;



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



void (*USB_SOFT_HOST::onTick)() = nullptr;
void (*USB_SOFT_HOST::onData)(uint8_t usbNum, uint8_t byte_depth, uint8_t* data, uint8_t data_len) = nullptr;



bool USB_SOFT_HOST::init( usb_pins_config_t pconf, ondetectcb_t onDetectCB, printcb_t onDataCB, ontick_t onTickCB, ondisconnectcb_t onDisconnectCB )
{
  log_d("Attaching onDetectCB");
  setOndetectCb( onDetectCB );

  if( onDisconnectCB ) {
    log_d("Attaching onDisconnectCB");
    setOndisconnectCb( onDisconnectCB );
  }


  log_d("Attaching onDataCB");
  // Attach our
  setOnDataCb( onDataCB );

  if( onTickCB ) {
    log_d("Attaching onTickCB");
    USB_SOFT_HOST::setTaskTicker( onTickCB );
  }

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

  //inited = true;
  return ESP_OK;

  err:
  return ret;
}



bool USB_SOFT_HOST::preInit()
{
  if( inited ) return false;

  #if defined DEBUG_ALL
    log_d("Checking USB Delay");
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
      //if(i%8==0)
        printf("Nop[%02x] ~= %llu cycles\n", i, elapsed);
    }
  #endif

  #if defined USE_DEDIC_GPIO
    log_d("Dedicated GPIO: this SOC has %d PINS", SOC_GPIO_PIN_COUNT);
  #else
    log_d("GPIO: this SOC has %d PINS", SOC_GPIO_PIN_COUNT);
  #endif

  if( blink_gpio != GPIO_NUM_NC ) { // TODO: also check that it isn't listed in dm*/dp* pins
    printf("Seleting SCL (blink) Pin #%d\n", blink_gpio );
    esp_rom_gpio_pad_select_gpio( blink_gpio );
    gpio_set_direction( blink_gpio, GPIO_MODE_OUTPUT);
  }

  return true;
}


// called from underlaying C when a message is dedoded, sent to queue to prevent clogging the USB loop
void USB_SOFT_HOST::onUSBMessageDecode(uint8_t src, uint8_t len, uint8_t *data)
{
  struct  USBMessage msg;
  msg.src = src;
  msg.len = len<0x8?len:0x8;
  for(int k=0;k<msg.len;k++) {
    msg.data[k] = data[k];
  }
  xQueueSend( hid_msg_queue, ( void * ) &msg,(TickType_t)0 );
}



void USB_SOFT_HOST::HIDTask(void *arg)
{
  auto USHPtr = (USB_SOFT_HOST*)arg;

  log_d("Creating message queue");
  // Attach our cpp xQueueSender to the C layer, will be fired when an USB message is decoded
  ush_set_usb_mess_cb( onUSBMessageDecode );
  // create queue
  hid_msg_queue = xQueueCreate( 10, sizeof(struct USBMessage) );

  log_d("Setting up pins and calibration");
  int enabled_ports_count = usb_host_setup_pins( USHPtr->usb_pins_config );
  if( enabled_ports_count <= 0 ) {
    log_e("None of the provided pins are valid, leaving task");
    goto _exit_task;
  }

  // init the 1MHz timer for the usb_host_loop()
  USHPtr->inited = ( USHPtr->timerInit() == ESP_OK );
  // signal the main task that USHPtr->inited value is available to read
  USHPtr->timer_init_done = true;
  // abandon ship if timer init failed
  if( ! USHPtr->inited ) {
    log_e("Timer init failed, leaving task");
    goto _exit_task;
  }

  log_d("USB Soft Host Timer task is now running on core #%d with priority %d\n", USHPtr->core, USHPtr->priority);

  while (1) {
    struct USBMessage msg;

    // USB Device: get HID data
    if( xQueueReceive(hid_msg_queue, &msg, 0) ) {
      if( USHPtr->onData ) {
        USHPtr->onData( msg.src/4, 32, msg.data, msg.len );
      }
    }

    // USB Host: handle callbacks
    ush_hid_loop();
    if( onTick ) onTick();
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }

  _exit_task:
  // if( hid_msg_queue ) xQueueDelete()
  // if( gptimer ) gptimer_delete()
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


void USB_SOFT_HOST::setBlinkPin( gpio_num_t pin_number )
{
  blink_gpio = pin_number;
}


// fired by cpp layer when a message is received from the queue
void USB_SOFT_HOST::setOnDataCb( printcb_t cb )
{
  onData = cb;
}


void USB_SOFT_HOST::setTaskTicker( ontick_t onTickCB )
{
  USB_SOFT_HOST::onTick = onTickCB;
}


void USB_SOFT_HOST::setOndetectCb( ondetectcb_t onDetectCB )
{
  ush_set_on_detect_cb( onDetectCB );
}


void USB_SOFT_HOST::setOndisconnectCb( ondisconnectcb_t onDisconnectCB )
{
  ush_set_on_disconnect_cb( onDisconnectCB );
}


void USB_SOFT_HOST::setOnConfigDescCb( onconfigdesccb_t cb )
{
  ush_set_on_configdesc_cb(cb);
}


void USB_SOFT_HOST::setOnIfaceDescCb( onifacedesccb_t cb )
{
  ush_set_on_ifacedesc_cb(cb);
}


void USB_SOFT_HOST::setOnHIDDevDescCb( onhiddevdesccb_t cb )
{
  ush_set_on_hiddevdesc_cb(cb);
}


void USB_SOFT_HOST::setOnEPDescCb( onepdesccb_t cb )
{
  ush_set_on_epdesc_cb(cb);
}


void USB_SOFT_HOST::setActivityBlinker( onledblinkcb_t onActivityCB )
{
  ush_set_on_led_blink_cb( onActivityCB );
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




USB_SOFT_HOST USH;
