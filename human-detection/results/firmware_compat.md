# AI-deck firmware compatibility

Run 2026-11-03 13:16 with `python tools/verify_firmware_compat.py`.

## Our AI-deck receiver on emulated streams

| check | result | details |
|---|---|---|
| classic raw 324x244 | PASS | 324x244, protocol 'classic' |
| classic JPEG 324x244 | PASS | 324x244, protocol 'classic', JPEG within tolerance |
| NanoCockpit 160x160 | PASS | 160x160, protocol 'nanocockpit' |
| NanoCockpit 320x320 | PASS | 320x320, protocol 'nanocockpit' |

## Official clients from aideck-gap8-examples 2026.10.2

| check | result | details |
|---|---|---|
| Bitcraze opencv-viewer.py (classic) | PASS | decoded 3 frames, identical pixels |
| NanoCockpit metadata version | PASS | client 10, ours 10 |
| offboard inference reply vs StreamerClient.send_reply | PASS | 41 bytes, identical |
| StreamerMetadata v10 (state + onboard inference) parsing | PASS | 148 bytes, state/inference fields match |
| NanoCockpit StreamerClient (160x160) | PASS | decoded 3 frames, identical pixels |
| NanoCockpit StreamerClient (320x320) | PASS | decoded 3 frames, identical pixels |

## Release packages

| check | result | details |
|---|---|---|
| bitcraze/aideck-gap8-examples release | PASS | latest 2026.10.2 (verified with 2026.10.2) |
| bitcraze/aideck-esp-firmware-v2 release | PASS | latest 2026.10 (verified with 2026.10) |
| bitcraze/crazyflie-release release | PASS | latest 2026.10 (verified with 2026.10) |
| crazyflie-release 2026.10 AI-deck ESP32 firmware | PASS | installs aideck_esp_nanocockpit.bin (NanoCockpit, needs a NanoCockpit GAP8 app) |

## Crazyflie tracking packet

| check | result | details |
|---|---|---|
| tracking_packet_t vs Python | PASS | header <BBBbhhHBBIHhh (22 B), python <BBBbhhHBBIHhh (22 B) |
| gnc_target_packet_t vs Python | PASS | header <BBBBIHhhhhhhhBBBB (28 B), python <BBBBIHhhhhhhhBBBB (28 B) |

Firmware build not run (add `--build`; needs Docker in WSL/Linux).
