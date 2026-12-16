# ESP32 USB Soft Host library for Arduino IDE


What is it?
-----------

Most ESP32 chips with USB-OTG support (ESP32-S2, S3, S31 and P4) can act as a USB host to drive peripherals like keyboards, mice, flash drives, USB cameras, audio devices, serial adapters, and 4G modems.

However classic ESP32 and chips without native USB-OTG lack built-in USB host hardware.

ESP32-USB-Soft-Host doesn't fill this gap, but will be able to use one cpu core to emulate a USB-LS host with up to 4 HID devices.

This brings a USB Host to classic ESP32 chips, but also to ESP32 chips with USB-OTG, which can then act simultaneously as USB Host and USB Device (keylogger, wink, wink), see the [compatibility matrix](#Hardware-support).

ESP32-USB-Soft-Host library is based on [Dmitry Samsonov (@sdima1357)](https://github.com/sdima1357)'s [esp32_usb_soft_host](https://github.com/sdima1357/esp32_usb_soft_host).
It has been heavily modify to fit the library's needs, but the physical and host state machines remain unchanged.


Compatibility
-------------

This library has been successfully tested with the following Espressif [esp32](https://github.com/espressif/arduino-esp32) core versions:
- ESP32 Arduino Core `v3.x` 
- ESP32 Arduino Core `v4.0.0`: tested successfully but needs some additional tweaks (either disable USB-CDC, or pick a different core).


⚠️ Latest release of this library will _not_ work with earlier ESP32 Arduino Core (`v2.x` and `v1.x`). See [limitations](#Limitations).


USB Low Speed is slow
---------------------

ESP32 USB-LS Soft host (:warning: LS=low speed) is a pure software implementation of USB host through general IO pins.

Although this has been tested on single core MCUs, it is strongly recommended to pick an ESP32 model with two cores.


Features
--------

The library supports up to 4 HID *low speed* devices simultaneously.
Setters are provided for callbacks (plug/detect/descriptor/report), task core, priority and calibration.


Roadmap
-------

- get those damn keyboard leds to work
- C layer: get closer to TinyUSB architecture
- cpp layer: get closer to arduino-ESP32's USBHost and USBHostHID* classes



Hardware support
----------------

| Microcontroller | Compatibility   | idf v5   | idf v6   | Comments
|-----------------|-----------------|----------|----------|----------
| **ESP32**       | Works           |   ok     |   ok     | Tested on ESP32-Wroom/Wrover and works fine as long as the pins aren't shared (beware of the psram pins!). |
| **ESP32-S3**    | Works           |   ok     | needs USB-CDC disabled or core 0 | Tested on [M5CoreS3](https://docs.m5stack.com/en/core/CoreS3) (PortB), [LOLIN S3 Pro](https://www.wemos.cc/en/latest/s3/s3_pro.html) and [Adafruit ESP32-S3 TFT Feather](https://learn.adafruit.com/adafruit-esp32-s3-tft-feather). |
| **ESP32-C3**    | Works           |   ok     |   ok     | Single core. |
| **ESP32-P4**    | Works           |   ok     |   ok     |  |
| **ESP32-S2**    | Partial support |   ok     | Untested | Single core. |


Limitations
-----------

As of v0.2.0, only gptimers are used, and the library will error if the esp-idf version (5.5+) doesn't support it.

Use ESP32-UBS-Soft-Host [v0.1.5](https://github.com/tobozo/ESP32-USB-Soft-Host/releases/tag/v0.1.5) if your esp-idf version is < 5.5.


Troubleshooting
---------------

- Plug/Unplug event detected, but device detection fails: disable USB-CDC, or pick a different core with `USH.setTaskCore();`, using `USH.setTaskPriority(16);` may also help.
- Host init fails: set the Core Debug Level to `debug`, flash again, and look at the verbose output in the serial console to see what went wrong.



Known working HID devices:
--------------------------

- USB Keyboards: any, but consider powering externally it has backlights and/or other gadgets
- USB Joypads:
  - Quimat SNES PC Retro Gaming Controller
<img width="256" height="247" alt="image" src="https://github.com/user-attachments/assets/c04952e9-ec8c-466a-a8e5-e07649768a0b" />

  - Retrolink USB Classic Super NES Style Controller
<img width="256" alt="image" src="https://github.com/user-attachments/assets/e1699de8-600a-47b3-b408-72d63501a4b2" />

  - USB Game Controller (NES Style, unknown brand)
<img width="256" alt="image" src="https://github.com/user-attachments/assets/90966df3-74a1-43a4-a817-ac9c154dc762" />

 
    
- USB Mice:

| Status    | Brand         | Model Name       |  idVendor  |   idProduct | Init  | Events |              Comments                  |
|:--------- | :------------ | :--------------- | :--------- |  :--------- | :-----| :----- | :------------------------------------- |
|:smile:    | LogiLink      | ID0062           | **0x1a2c** | **0x0042**  | 10/10 | 10/10  | Low cost 3 buttons mouse               |
|:smile:    | Microsoft     | Intellimouse 1.1 | **0x045e** | **0x0039**  | 10/10 | 10/10  |                                        |
|:smile:    | A4Tech        | SWOP-48          | **0x093a** | **0x2510**  | 10/10 | 10/10  |                                        |
|:smile:    | Genius        | Netscroll 110X   | **0x0458** | **0x003a**  | 10/10 | 10/10  |                                        |
|:no_mouth: | Logitech      | M-UV55A          | **0x046d** | **0xc016**  | 10/10 | 7/10   | Brand is advertised as ASUS/Logitech   |
|:no_mouth: | Microsoft     | Wheel Mouse      | **0x045e** | **0x0040**  | 6/10  | 6/10   |                                        |
|:no_mouth: | A4Tech        | OP-720           | **0x093a** | **0x2510**  | 10/10 | 5/10   |                                        |
|:cold_face:| Logitech      | M-BT83           | **0x046d** | **0xc03e**  | 5/10  | 5/10   |                                        |
|:cold_face:| Logitech      | B100             | **0x046d** | **0xc077**  | 10/10 | 3/10   |                                        |
|:skull:    | Oklick        | 305m             | n/a        | n/a         | 10/10 | 0/10   |                                        |
|:skull:    | Exegate       | SH-9018          | n/a        | n/a         | 10/10 | 0/10   | Device reaction looks like Oklick-305m |
|:skull:    | A4Tech        | X-7???           | **0x09da** | **0x8090**  | 0/10  | 0/10   | Gaming mouse w/o label                 |


Proof of concept:
-----------------

![](extras/ESP32-USB-host.png)
![](extras/m5stack-pins_16_17.jpeg)

Credits:
--------
- [Dmitry Samsonov ](https://github.com/sdima1357)
- [Grigory Prigodin](https://github.com/zbx-sadman)
- [@ivo1981](https://github.com/ivo1981)
