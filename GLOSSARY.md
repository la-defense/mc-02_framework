# Firmware glossary

| Term | Meaning in this project |
|---|---|
| MC-02 | The STM32H723 lower computer and robot-control firmware. |
| Upper computer | sp_vision_25: camera acquisition, target detection/tracking, planning, and SP serial communication. |
| SP frame | The existing byte protocol between upper and lower computers. The lower computer receives 29-byte commands and transmits 43-byte state frames, both protected by CRC-16 with polynomial 0x1021, initial value 0xFFFF, reflected input/output and no final XOR. |
| Vision timeout | The firmware safety rule that clears stale upper-computer commands after the configured period without a valid frame. |
| Bare-board HIL | Bench communication and parsing validation with the MC-02 board and debugger connected and actuators disconnected. |
| All-zero mode 0 (ROI) | A valid SP command sent by `standard_mpc` when no visual target exists. In integrated auto-aim firmware it keeps the gimbal enabled, holds the yaw captured on entry, and lets pitch complete its startup lift to 0°; the shooter stays off. It cannot request absolute yaw zero in this profile. |
