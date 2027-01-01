# year_2027_Dory
**Analogue + AI ROV**

### Project : Analogue + AI SBUS Teleoped Remote Operated Vehicle (ROV)

### Transmittor : RadioLink AT10 12 Channels transmitter

### Microcontroler : Raspberry Pi Pico  
### Programming Interface : Thonny with micropython
### PCA9685 Parser : I2C to 16 channels (PWM 0-15)
### Image Recognition : YoloV8

### Visual Camera : Composite CVBS, Left Claw + Center Chassis + Right Claw
### Display : 3 x 4" VHD analogue diaplay + 1 CVBS to USB Capture Converter

### Image Recognition Unit : Linux + YoloV8

prepare a micrropython program in thonny environment with Rasperbby Pi Pico as hardware to parse SBUS signal (16 channel) form RC controller and interpret (translate) into I2C to PCA9685 to control 10 channel PWM output with following mapping;



channel 1 (Sway) - PWM 0,1,2,3

channel 2 (Surge) - PWM 0,1,2,3

channel 3 - (Heave) PWM 4 and 5

channel 4 (YAW) - PWM 0,1,2,3

channel 5 - PWM 6

channel 6  - PWM 7

channel 7 - PWM 8

channel 8 - PWM 9

channel 9 - PWM 10

channel 10 - PWM 11

channel 11 - PWM 12

channel 12 - Fail-Safe





ROV motion using channel 1-4 (PWM 0-3) corresponding to Mecanum wheel configuration + 2 upward mount propeller responsible for diving (identical, therefor output PWM 4 and 5 are always equal);

channel 5-11 one to one mapping to PWM 6-12 for Robot Arms;

channel 12 Fail-Safe



## Hardward connection
SBUS to pico GP9 (UART1 RX) and PCA9685 SDA \& SCL to pico GP0 \& GP1 (I2C0)

4k7 pull up resistor connected to both SDA \& SDL correspondingly  
OE pin in PCA9685 is ground connected

PCS9685 Vcc to 3.3V to 5V and V+ to 5V separately

All devices are grounded properly



### Program precaution

1. Avoid Bit-shifting misalignment and Sync drifting, parse all 16 channels first and map to appropriate PWM output, discard what's not needed.

2. Bit Packing

3. Buffer Overflow

4. Deadband

