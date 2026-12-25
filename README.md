# BALANCER Project
# examples for mechatronics education at DHBW Stuttgart
## (C) 2026 [Prof. Tobias Flaemig](https://www.dhbw-stuttgart.de/studium/bachelor-studienangebot/technik/mechatronik/ansprechpersonen/prof-dr-ing-tobias-flaemig/)

[GitHub profile of Prof. Tobias Flaemig](https://github.com/tflaemig68)

the directories contains source and project files for STM32 using CubeIDE


**[BALi](./BALi)** is the main project and contains src ie main and all inc files

### BALi V3.0 followRoute

With both motors and the MPU present, select `followRoute`, turn the encoder
to choose route 1 or 2, hold the vehicle upright and press the encoder to start.
The five steps repeat until B1 is pressed. A fall or an MPU read error returns
to the menu. The display shows the route, step and remaining rotation in microsteps.

The [V1.3b motion task](https://github.com/tflaemig68/EDS_2024/blob/409a9e48b89cc6b0c965ad82c80049dc03d8429c/BALi/Src/main.c)
uses the right minus left wheel position for rotation. As in that version,
only rotation is controlled. Translation values in [route.h](BALi/Inc/route.h)
are displayed for reference. The balance loop runs every 7 ms and the route
task every 700 ms.

projects dirs with **_extentions** are configured for different hardware

**_NucF401** - ST-Nucleo Board with SMT32F401RE

**_BlckP**   - BlackPill with STM32F401CCU 


## LIBS
**[CMSIS](./CMSIS)** Common Microcontroller Software Interface Standard is a set of APIs, software component

**[MCAL](./MCAL)** SWLib for communication interfaces ie I2C, SPI

**[BALO](./BALO)**  SWLib for componenets ie MEMS, Display, Rot-Push-Buttom and a lot of documentation

## additional education projects 

**[HAL_Blinky1](./HAL_Blinky1)**  used the HAL config of CubeIDE as a starting practice with the Nucleo Board

**[BLINK2_BlckP](./BLINK2_BlckP)** Blinking example with the BlackPill

