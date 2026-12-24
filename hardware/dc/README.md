# DC carrier board v1 (110 x 85 mm, 2 layers) - never built or tested
Parts: U1,U2 DRV8871 (HTSOP-8, centre pad MUST be soldered: hot air or factory assembly); Q1 IRF4905 (reverse
polarity); D1 1N5819; R1,R2 30k (about 2.1 A motor limit); R3 1k; R4 100k; R5 22k; C1 100uF; C2 470uF 25V;
C3,C5,C8 100nF; C4,C6 47uF 25V; C7 470uF 16V; 5.08 mm screw terminals J5-J8,J11; headers; ESP32-S3 DevKit; GY-521.
Power: J6 motor battery 7-12 V (FUSED, 5 A, with a power e-stop). J5 regulated 5 V from a buck.
J11 regulated 6 V, 6 A or more, for the servos (check your servo's rating).
Motors: stall current should be under about 3.5 A. Encoders must give 3.3 V-safe A/B signals.
Firmware: firmware/dc_robot (ENABLE_MOTORS 0 until wheel and encoder directions are checked, wheels off ground).
Servos DO move on power-up to the centre pulse: fit the horns afterwards.
The low-battery cut is 9.6 V (3S LiPo); change VBAT_MIN for other batteries.
