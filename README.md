This is a PCB for a WeAct STM32G431CBU6 module to drive an ILX551B line scan camera sensor.

<img width="1550" height="2058" alt="image" src="https://github.com/user-attachments/assets/aaccb73d-a4e0-451a-9b7c-d64786379c4e" />


It is able to run as a USB webcam this way without too much in the way of supporting circuitry.

To test it, flash firmware.bin and use waterfall.py.

Other BOM items:
ILX551B
WeAct STM32G431CBU6 board
DIP-22 socket (strongly recommend using a socket over soldering the ILX551B directly in, as the soldering heat can damage it)
2 2x12 2.54mm header socket
