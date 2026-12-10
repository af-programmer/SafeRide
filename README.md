# SafeRide
Smart safety unit for e-scooters / e-bikes (Arduino Uno, Freenove kit, Wokwi).

## Build
Set `BUILD_FOR_WOKWI` in `Config.h`: `1` = Wokwi simulation, `0` = Freenove hardware.

## UART commands (115200 baud)
`ARM`, `PARK`, `SENS 1-5`, `STATUS`, `RESET`, `DIAG`
