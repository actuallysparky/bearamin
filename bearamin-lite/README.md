# Bearamin Lite

For VCV Rack, use **Bearamin Lite, powered by Bearamin Virtual**, in the [Bearamin VCV collection](https://github.com/actuallysparky/Bearamin-VCV). It uses the USB Bearamin Virtual sensor controller to provide the Lite-style controls and CV/gate outputs in Rack.

A small optical controller for your Eurorack patch, with USB MIDI and Bluetooth MIDI for the rest of your studio.

Move above the VL53L7CX sensor to control X/Y/Z CV in unipolar and bipolar ranges, Presence and Spank gates. The ESP32-S3 Matrix supplies the depth display; Range and Slew keep the gesture response close at hand. CV is serviced at 250 Hz, with the display on its own 30 Hz schedule; depth sensing remains at 15 Hz. Lite uses two MCP4728 DACs and has no DPT dependency.

## MIDI and settings

Connect USB, or connect Bluetooth MIDI in your computer's MIDI settings, then open the [Bearamin Field Guide](https://actuallysparky.github.io/bearamin/). The guide discovers your device and lets you change MIDI mapping, gesture response, orientation and LED brightness.

Defaults: channel 1, CC 20/21/22 for X/Y/Z, CC 23 for Presence, and note 60 for Spank. New Bluetooth pairings are accepted for two minutes after startup; already paired hosts can reconnect later. Resetting pairings opens another two-minute window. The optional “MIDI follows Range” setting is off by default. Turn it on to narrow MIDI X/Y/Z around 64 with the Range knob; fully down holds 64. Presence and Spank are unaffected. Lite has no Wi-Fi interface.

## Sources

`firmware/BearaminLiteMidi/` contains the MIDI firmware; its production CV behavior shares `firmware/BearCV/`, `firmware/common/`, `firmware/targets/` and Bearfield processing. `hw/bearcv-10hp/` contains the current Bourns Rev C main board, schematic and matching faceplate.

These are beta releases. Rev C retains its recorded potentiometer-cutout clearance issue; review that geometry before ordering a board.

The MIDI build requires Arduino ESP32 3.3.12, ArduinoJson 7.4.3, NimBLE-Arduino 2.5.0, Adafruit VL53L7CX 1.0.0 and NeoPixel 1.15.5. First installation replaces internal settings and Bluetooth pairings.

[Family, credits and licensing](<../README.md>)

## Build

With Arduino CLI installed, run `./setup.sh`, `./test.sh`, then `./build.sh` from this folder. The setup installs the pinned dependencies; images and build metadata stay in `_local/latest-roms/bearamin-lite-midi/`.
