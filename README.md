# aeroflap
Developed a system similar to Formula 1 DRS which opens up a wing flap system based on drag through sensors. 

## Parts (Prototype 1)
1. RPi 3B
2. MPU6050
3. HCSR04
4. Breadboard

## The workflow (Prototype 1)
The HCSR04 samples for a minimum distance, considering it to be a straight. If it is a straight, and the drag parameters are appropriate (measured by the MPU6050), a servo is activated and its arm rotates to open up the wing flap. 

