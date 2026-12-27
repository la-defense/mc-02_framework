# Firmware glossary

| Term | Meaning in this project |
|---|---|
| MC-02 | STM32H723VG board package. A board alone does not select a vehicle. |
| RM-C | RoboMaster Type C (STM32F407IG). Only shared objects are built here; there is no RM-C firmware target. |
| Board role | The function of one controller, such as chassis or gimbal; not the MCU part number. |
| Product declaration | `vehicle/product.json` states which vehicle, board, role and preset are active or explicitly unconfigured. |
| Upper computer | sp_vision_25: camera acquisition, target detection/tracking, planning, and SP serial communication. |
| SP frame | The existing byte protocol between upper and lower computers. The lower computer receives 29-byte commands and transmits 43-byte state frames, both protected by CRC-16 with polynomial 0x1021, initial value 0xFFFF, reflected input/output and no final XOR. |
| Vision timeout | The firmware safety rule that clears stale upper-computer commands after the configured period without a valid frame. |
| Bare-board HIL | Bench communication and parsing validation with the MC-02 board and debugger connected and actuators disconnected. |
| Neutral command | A 29-byte SP frame with mode zero and zeroed aim values; it revokes upper-computer control. |
