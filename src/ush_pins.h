#ifndef USH_PINS_H
#define USH_PINS_H

 /*\

  ----------------------------------------------------
  | Model     | SOC_GPIO_PIN_COUNT | Pin Index Range |
  |-----------|--------------------|-----------------|
  | ESP32     |                 40 |          0 – 39 |
  | ESP32-S2  |                 47 |          0 – 46 |
  | ESP32-S3  |                 49 |          0 – 48 |
  | ESP32-S31 |                 62 |          0 – 61 |
  | ESP32-C2  |                 21 |          0 – 20 |
  | ESP32-C3  |                 22 |          0 – 21 |
  | ESP32-C5  |                 29 |          0 – 28 |
  | ESP32-C6  |                 31 |          0 – 30 |
  | ESP32-C61 |                 30 |          0 – 29 |
  | ESP32-H2  |                 28 |          0 – 27 |
  | ESP32-H21 |                 26 |          0 – 25 |
  | ESP32-H4  |                 40 |          0 – 39 |
  | ESP32-P4  |                 55 |          0 – 54 |
  ----------------------------------------------------

 \*/


// The C source of that document was generated using php script 'pins2c.php' found in the extra folder of this project.

// whether the pin is usable
typedef enum { USH_YEP, USH_MAYBE, USH_NOPE } ush_pin_avail_t;
// comments as strings
const char* const ush_pin_comments[7] = { "Input only pin", "Flash/PSRAM pin", "Strapping pin", "JTAG pin", "UART0 Pin", "Internal USB Pin", "ADC Pin" };
// comments as idx
typedef enum { USH_PIN_INPUTONLY, USH_PIN_FLASHPSRAM, USH_PIN_STRAP, USH_PIN_JTAG, USH_PIN_UART, USH_PIN_USB, USH_PIN_ADC } ush_pin_comment_t;

typedef struct {
  gpio_num_t pin;
  ush_pin_avail_t usable; // yep, maybe, nope
  const ush_pin_comment_t* notes; // array of comments
  size_t notes_count;
} ush_soc_pin_t;


const ush_pin_comment_t USH_MSGS_INPUTONLY_STRAP[2] = { USH_PIN_INPUTONLY, USH_PIN_STRAP };
const ush_pin_comment_t USH_MSGS_STRAP_JTAG_ADC[3] = { USH_PIN_STRAP, USH_PIN_JTAG, USH_PIN_ADC };
const ush_pin_comment_t USH_MSGS_INPUTONLY_ADC[2] = { USH_PIN_INPUTONLY, USH_PIN_ADC };
const ush_pin_comment_t USH_MSGS_JTAG_USB_ADC[3] = { USH_PIN_JTAG, USH_PIN_USB, USH_PIN_ADC };
const ush_pin_comment_t USH_MSGS_FLASHPSRAM[1] = { USH_PIN_FLASHPSRAM };
const ush_pin_comment_t USH_MSGS_STRAP_UART[2] = { USH_PIN_STRAP, USH_PIN_UART };
const ush_pin_comment_t USH_MSGS_STRAP_ADC[2] = { USH_PIN_STRAP, USH_PIN_ADC };
const ush_pin_comment_t USH_MSGS_JTAG_ADC[2] = { USH_PIN_JTAG, USH_PIN_ADC };
const ush_pin_comment_t USH_MSGS_JTAG_USB[2] = { USH_PIN_JTAG, USH_PIN_USB };
const ush_pin_comment_t USH_MSGS_USB_ADC[2] = { USH_PIN_USB, USH_PIN_ADC };
const ush_pin_comment_t USH_MSGS_STRAP[1] = { USH_PIN_STRAP };
const ush_pin_comment_t USH_MSGS_JTAG[1] = { USH_PIN_JTAG };
const ush_pin_comment_t USH_MSGS_UART[1] = { USH_PIN_UART };
const ush_pin_comment_t USH_MSGS_ADC[1] = { USH_PIN_ADC };
const ush_pin_comment_t USH_MSGS_USB[1] = { USH_PIN_USB };


#if defined CONFIG_IDF_TARGET_ESP32

  const ush_soc_pin_t ush_soc_pins[] = {
    { GPIO_NUM_0, USH_MAYBE, USH_MSGS_STRAP_ADC, 2 },
    { GPIO_NUM_1, USH_MAYBE, USH_MSGS_UART, 1 },
    { GPIO_NUM_2, USH_MAYBE, USH_MSGS_STRAP_ADC, 2 },
    { GPIO_NUM_3, USH_MAYBE, USH_MSGS_UART, 1 },
    { GPIO_NUM_4, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_5, USH_MAYBE, USH_MSGS_STRAP, 1 },
    { GPIO_NUM_6, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_7, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_8, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_9, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_10, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_11, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_12, USH_MAYBE, USH_MSGS_STRAP_JTAG_ADC, 3 },
    { GPIO_NUM_13, USH_MAYBE, USH_MSGS_JTAG_ADC, 2 },
    { GPIO_NUM_14, USH_MAYBE, USH_MSGS_JTAG_ADC, 2 },
    { GPIO_NUM_15, USH_MAYBE, USH_MSGS_STRAP_JTAG_ADC, 3 },
    { GPIO_NUM_16, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_17, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_18, USH_YEP, NULL, 0 },
    { GPIO_NUM_19, USH_YEP, NULL, 0 },
    { GPIO_NUM_21, USH_YEP, NULL, 0 },
    { GPIO_NUM_22, USH_YEP, NULL, 0 },
    { GPIO_NUM_23, USH_YEP, NULL, 0 },
    { GPIO_NUM_25, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_26, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_27, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_32, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_33, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_34, USH_NOPE, USH_MSGS_INPUTONLY_ADC, 2 },
    { GPIO_NUM_35, USH_NOPE, USH_MSGS_INPUTONLY_ADC, 2 },
    { GPIO_NUM_36, USH_NOPE, USH_MSGS_INPUTONLY_ADC, 2 },
    { GPIO_NUM_37, USH_NOPE, USH_MSGS_INPUTONLY_ADC, 2 },
    { GPIO_NUM_38, USH_NOPE, USH_MSGS_INPUTONLY_ADC, 2 },
    { GPIO_NUM_39, USH_NOPE, USH_MSGS_INPUTONLY_ADC, 2 }
  };

#endif


#if defined CONFIG_IDF_TARGET_ESP32S2

  const ush_soc_pin_t ush_soc_pins[] = {
    { GPIO_NUM_0, USH_MAYBE, USH_MSGS_STRAP, 1 },
    { GPIO_NUM_1, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_2, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_3, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_4, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_5, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_6, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_7, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_8, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_9, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_10, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_11, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_12, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_13, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_14, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_15, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_16, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_17, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_18, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_19, USH_MAYBE, USH_MSGS_USB_ADC, 2 },
    { GPIO_NUM_20, USH_MAYBE, USH_MSGS_USB_ADC, 2 },
    { GPIO_NUM_21, USH_YEP, NULL, 0 },
    { GPIO_NUM_26, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_27, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_28, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_29, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_30, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_31, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_32, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_33, USH_YEP, NULL, 0 },
    { GPIO_NUM_34, USH_YEP, NULL, 0 },
    { GPIO_NUM_35, USH_YEP, NULL, 0 },
    { GPIO_NUM_36, USH_YEP, NULL, 0 },
    { GPIO_NUM_37, USH_YEP, NULL, 0 },
    { GPIO_NUM_38, USH_YEP, NULL, 0 },
    { GPIO_NUM_39, USH_MAYBE, USH_MSGS_JTAG, 1 },
    { GPIO_NUM_40, USH_MAYBE, USH_MSGS_JTAG, 1 },
    { GPIO_NUM_41, USH_MAYBE, USH_MSGS_JTAG, 1 },
    { GPIO_NUM_42, USH_MAYBE, USH_MSGS_JTAG, 1 },
    { GPIO_NUM_43, USH_MAYBE, USH_MSGS_UART, 1 },
    { GPIO_NUM_44, USH_MAYBE, USH_MSGS_UART, 1 },
    { GPIO_NUM_45, USH_MAYBE, USH_MSGS_STRAP, 1 },
    { GPIO_NUM_46, USH_NOPE, USH_MSGS_INPUTONLY_STRAP, 2 }
  };

#endif


#if defined CONFIG_IDF_TARGET_ESP32S3

  const ush_soc_pin_t ush_soc_pins[] = {
    { GPIO_NUM_0, USH_MAYBE, USH_MSGS_STRAP, 1 },
    { GPIO_NUM_1, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_2, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_3, USH_MAYBE, USH_MSGS_STRAP_ADC, 2 },
    { GPIO_NUM_4, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_5, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_6, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_7, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_8, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_9, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_10, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_11, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_12, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_13, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_14, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_15, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_16, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_17, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_18, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_19, USH_MAYBE, USH_MSGS_JTAG_USB_ADC, 3 },
    { GPIO_NUM_20, USH_MAYBE, USH_MSGS_JTAG_USB_ADC, 3 },
    { GPIO_NUM_21, USH_YEP, NULL, 0 },
    { GPIO_NUM_26, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_27, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_28, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_29, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_30, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_31, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_32, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_33, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_34, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_35, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_36, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_37, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_38, USH_YEP, NULL, 0 },
    { GPIO_NUM_39, USH_YEP, NULL, 0 },
    { GPIO_NUM_40, USH_YEP, NULL, 0 },
    { GPIO_NUM_41, USH_YEP, NULL, 0 },
    { GPIO_NUM_42, USH_YEP, NULL, 0 },
    { GPIO_NUM_43, USH_MAYBE, USH_MSGS_UART, 1 },
    { GPIO_NUM_44, USH_MAYBE, USH_MSGS_UART, 1 },
    { GPIO_NUM_45, USH_MAYBE, USH_MSGS_STRAP, 1 },
    { GPIO_NUM_46, USH_MAYBE, USH_MSGS_STRAP, 1 },
    { GPIO_NUM_47, USH_YEP, NULL, 0 },
    { GPIO_NUM_48, USH_YEP, NULL, 0 }
  };

#endif


#if defined CONFIG_IDF_TARGET_ESP32C3

  const ush_soc_pin_t ush_soc_pins[] = {
    { GPIO_NUM_0, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_1, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_2, USH_MAYBE, USH_MSGS_STRAP_ADC, 2 },
    { GPIO_NUM_3, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_4, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_5, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_6, USH_YEP, NULL, 0 },
    { GPIO_NUM_7, USH_YEP, NULL, 0 },
    { GPIO_NUM_8, USH_MAYBE, USH_MSGS_STRAP, 1 },
    { GPIO_NUM_9, USH_MAYBE, USH_MSGS_STRAP, 1 },
    { GPIO_NUM_10, USH_YEP, NULL, 0 },
    { GPIO_NUM_11, USH_YEP, NULL, 0 },
    { GPIO_NUM_12, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_13, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_14, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_15, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_16, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_17, USH_MAYBE, USH_MSGS_FLASHPSRAM, 1 },
    { GPIO_NUM_18, USH_MAYBE, USH_MSGS_JTAG_USB, 2 },
    { GPIO_NUM_19, USH_MAYBE, USH_MSGS_JTAG_USB, 2 },
    { GPIO_NUM_20, USH_MAYBE, USH_MSGS_UART, 1 },
    { GPIO_NUM_21, USH_MAYBE, USH_MSGS_UART, 1 }
  };

#endif


#if defined CONFIG_IDF_TARGET_ESP32P4

  const ush_soc_pin_t ush_soc_pins[] = {
    { GPIO_NUM_0, USH_YEP, NULL, 0 },
    { GPIO_NUM_1, USH_YEP, NULL, 0 },
    { GPIO_NUM_2, USH_YEP, NULL, 0 },
    { GPIO_NUM_3, USH_YEP, NULL, 0 },
    { GPIO_NUM_4, USH_YEP, NULL, 0 },
    { GPIO_NUM_5, USH_YEP, NULL, 0 },
    { GPIO_NUM_6, USH_YEP, NULL, 0 },
    { GPIO_NUM_7, USH_YEP, NULL, 0 },
    { GPIO_NUM_8, USH_YEP, NULL, 0 },
    { GPIO_NUM_9, USH_YEP, NULL, 0 },
    { GPIO_NUM_10, USH_YEP, NULL, 0 },
    { GPIO_NUM_11, USH_YEP, NULL, 0 },
    { GPIO_NUM_12, USH_YEP, NULL, 0 },
    { GPIO_NUM_13, USH_YEP, NULL, 0 },
    { GPIO_NUM_14, USH_YEP, NULL, 0 },
    { GPIO_NUM_15, USH_YEP, NULL, 0 },
    { GPIO_NUM_16, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_17, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_18, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_19, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_20, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_21, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_22, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_23, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_24, USH_MAYBE, USH_MSGS_JTAG_USB, 2 },
    { GPIO_NUM_25, USH_MAYBE, USH_MSGS_JTAG_USB, 2 },
    { GPIO_NUM_26, USH_MAYBE, USH_MSGS_USB, 1 },
    { GPIO_NUM_27, USH_MAYBE, USH_MSGS_USB, 1 },
    { GPIO_NUM_28, USH_YEP, NULL, 0 },
    { GPIO_NUM_29, USH_YEP, NULL, 0 },
    { GPIO_NUM_30, USH_YEP, NULL, 0 },
    { GPIO_NUM_31, USH_YEP, NULL, 0 },
    { GPIO_NUM_32, USH_YEP, NULL, 0 },
    { GPIO_NUM_33, USH_YEP, NULL, 0 },
    { GPIO_NUM_34, USH_MAYBE, USH_MSGS_STRAP, 1 },
    { GPIO_NUM_35, USH_MAYBE, USH_MSGS_STRAP, 1 },
    { GPIO_NUM_36, USH_MAYBE, USH_MSGS_STRAP, 1 },
    { GPIO_NUM_37, USH_MAYBE, USH_MSGS_STRAP_UART, 2 },
    { GPIO_NUM_38, USH_MAYBE, USH_MSGS_STRAP_UART, 2 },
    { GPIO_NUM_39, USH_YEP, NULL, 0 },
    { GPIO_NUM_40, USH_YEP, NULL, 0 },
    { GPIO_NUM_41, USH_YEP, NULL, 0 },
    { GPIO_NUM_42, USH_YEP, NULL, 0 },
    { GPIO_NUM_43, USH_YEP, NULL, 0 },
    { GPIO_NUM_44, USH_YEP, NULL, 0 },
    { GPIO_NUM_45, USH_YEP, NULL, 0 },
    { GPIO_NUM_46, USH_YEP, NULL, 0 },
    { GPIO_NUM_47, USH_YEP, NULL, 0 },
    { GPIO_NUM_48, USH_YEP, NULL, 0 },
    { GPIO_NUM_49, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_50, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_51, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_52, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_53, USH_MAYBE, USH_MSGS_ADC, 1 },
    { GPIO_NUM_54, USH_MAYBE, USH_MSGS_ADC, 1 }
  };

#endif




#endif // defined USH_PINS_H
  
