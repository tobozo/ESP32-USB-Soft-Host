# ESP32-USB-Soft-Host (`USH`) API Reference

The `USH` global object from `ESP32-USB-Soft-Host.h` provides a software-based USB host interface for ESP32 microcontrollers, supporting up to four simultaneous USB ports via GPIO bit-banging.

---

## Table of Contents
- [Initialization & FreeRTOS Task Configuration](#initialization--freertos-task-configuration)
- [Timing Calibration](#timing-calibration)
- [Event & Descriptor Callbacks](#event--descriptor-callbacks)
- [Device Behavior & Activity Indicators](#device-behavior--activity-indicators)
- [Global Helper Functions & Data Types](#global-helper-functions--data-types)
- [Bus State Capture & Diagnostic Functions (`DEBUG_ALL`)](#bus-state-capture--diagnostic-functions-debug_all)

---

## Initialization & FreeRTOS Task Configuration

### `bool USH.init(usb_pins_config_t config)`
Initializes the USB Soft Host driver with the specified `D+` and `D-` GPIO pin mappings.
* **Parameters:** `config` — Struct containing `D+`/`D-` pin pairs for ports `0` through `3` (use `-1` to disable unused ports).
* **Returns:** `true` on success; `false` if initialization fails.

### `void USH.setTaskCore(BaseType_t core_id)`
Assigns the background FreeRTOS USB polling task to a specific CPU core.
* **Parameters:** `core_id` — Target core (`0` or `1`). Defaults to `ARDUINO_RUNNING_CORE`.
* **Note:** On boards with native USB-CDC enabled on Core 1 (e.g., ESP32-S3), pin this task to Core `0`.

### `void USH.setTaskPriority(UBaseType_t priority)`
Sets the FreeRTOS task priority for the USB host driver.
* **Parameters:** `priority` — Task priority level (defaults to `5`). Increase if device detection stutters (enumeration storm), or decrease if detection causes lag.

---

## Timing Calibration

Software USB bit-banging requires timing calibration. You can persist this value to NVS (`Preferences`) to bypass calibration on subsequent boots.

### `int16_t USH.getCalibration()`
Retrieves the active timing calibration value computed during or after `USH.init()`.
* **Returns:** Non-negative calibration value if valid, or `-1` if uncalibrated.

### `void USH.setCalibration(int16_t calibration_value)`
Applies a previously saved calibration value. Calling this **before** `USH.init()` skips the startup calibration routine for faster boot times.
* **Parameters:** `calibration_value` — Valid calibration value retrieved from `USH.getCalibration()`.

---

## Event & Descriptor Callbacks

Register callbacks **before** calling `USH.init()`.

### Connection & HID Data Callbacks

| Method | Callback Signature | Trigger Condition |
| :--- | :--- | :--- |
| `USH.setOndetectCb(cb)` | `void (*)(uint8_t usb_num, tusb_desc_device_t* device)` | Fired when a device connects and its Device Descriptor is read. |
| `USH.setOnDisconnectCb(cb)` | `void (*)(uint8_t portnum)` | Fired when a device is disconnected from a port. |
| `USH.setOnHIDReport(cb)` | `void (*)(uint8_t usb_num, int iface_num, int edp_num, hid_msg_t* hidMsg)` | Fired when an HID data packet (keyboard, mouse, gamepad, etc.) arrives. |

### Descriptor Inspection Callbacks

| Method | Callback Signature | Trigger Condition |
| :--- | :--- | :--- |
| `USH.setOnConfigDescCb(cb)` | `void (*)(uint8_t usb_num, int cfg_num, tusb_desc_configuration_t* desc_cfg, size_t len)` | Fired when a Configuration Descriptor is parsed. |
| `USH.setOnIfaceDescCb(cb)` | `void (*)(uint8_t usb_num, int cfg_num, int iface_num, tusb_desc_interface_t* desc_itf, size_t len)` | Fired when an Interface Descriptor is parsed. |
| `USH.setOnHIDDevDescCb(cb)` | `void (*)(uint8_t usb_num, int cfg_num, int iface_num, int hid_dev_count, tusb_hid_descriptor_hid_t* desc_hid, size_t len)` | Fired when an HID Class Descriptor is parsed. |
| `USH.setOnEPDescCb(cb)` | `void (*)(uint8_t usb_num, int cfg_num, int iface_num, int edp_num, tusb_desc_endpoint_t* edp_desc, size_t len)` | Fired when an Endpoint Descriptor is parsed. |

---

## Device Behavior & Activity Indicators

### `void USH.setNotifyOnChangeOnly(uint8_t usb_num, bool enable)`
Filters out identical consecutive HID reports for a specific port.
* **Parameters:**
  * `usb_num` — Target USB port index (`0`–`3`).
  * `enable` — Set to `true` to suppress duplicate reports (recommended for gamepads that continuously poll every 10ms).

### `void USH.setBlinkPin(gpio_num_t pin)`
Configures a standard GPIO pin to blink a single color led on USB bus activity.
* **Parameters:** `pin` — GPIO pin number.

### `void USH.setActivityBlinker(cb)`
Registers a custom callback (e.g., for driving an addressable RGB LED) to indicate USB bus activity.
* **Callback Signature:** `void (*)(uint8_t usb_num, int on_off)`

---

## Global Helper Functions & Data Types

### `usb_pins_config_t`
Configuration struct defining `D+` and `D-` GPIO pins for up to 4 ports:
```cpp
usb_pins_config_t USH_Pins_Config = {
  DP_P0, DM_P0,
  DP_P1, DM_P1,
  DP_P2, DM_P2,
  DP_P3, DM_P3
};
```

### `hid_msg_t`
Struct passed into the `onHIDReport` callback containing raw payload data:
* `uint8_t* data` — Pointer to the raw HID report bytes.
* `uint8_t len` — Length of the report in bytes.

### `void usbSetFlags(uint8_t usb_num, uint8_t flags)`
Sends HID output reports/flags to a connected device (such as toggling keyboard Lock LEDs).
* **Parameters:**
  * `usb_num` — Target USB port index.
  * `flags` — Bitmask (`0x01` = Num Lock, `0x02` = Caps Lock, `0x04` = Scroll Lock).

---

## Bus State Capture & Diagnostic Functions (`DEBUG_ALL`)

Low-level C-style functions used for capturing raw bus state transitions and inspecting internal driver states during debugging.

### `void ush_set_capture_port(uint64_t port_mask)`
Selects which USB port(s) to monitor using a bitmask.
* **Parameters:** `port_mask` — Bitmask identifying the target port(s) (e.g., `1ull << 2` for port `2`).

### `void ush_set_max_cap_count(size_t max_count)`
Sets the maximum number of USB bus state transitions to store in the capture buffer before stopping.
* **Parameters:** `max_count` — Maximum buffer capacity (e.g., `256` states).

### `void ush_reset_capture()`
Clears any previously recorded data and begins capturing bus state transitions.

### `void ush_print_capture()`
Dumps the recorded USB bus state transitions from the capture buffer to the serial console.


### Example: Capturing a USB Transaction
```cpp
ush_set_capture_port( 1ull << 2 ); // Target USB port 2
ush_set_max_cap_count( 256 );      // Limit buffer to 256 state transitions
ush_reset_capture();               // Clear buffer and begin capturing
vTaskDelay( 1000 );                // Allow capture buffer to populate
ush_print_capture();               // Output captured transitions to Serial
```
