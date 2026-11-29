/*************************************************************************
Title:    Axle Timing & Min Axle Time Test Generator
Authors:  Michael Petersen <railfan@drgw.net>
File:     ard-axletest.ino
License:  GNU General Public License v3

LICENSE:
    Copyright (C) 2026 Michael Petersen & Nathan Holmes

    This program is free software; you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation; either version 2 of the License, or
    any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

*************************************************************************
Hardware Connections (matches ard-axlesim):
    PINA   -> Arduino Pin 12 -> Connect to ckt-defect AXLE_A1 (Sensor 1)
    PINB   -> Arduino Pin 11 -> Connect to ckt-defect AXLE_A2 (Sensor 2)
    SWITCH -> Arduino Pin A5 -> Pushbutton to GND (trigger test pattern)

    DIP Switches (active low to GND with internal pullups):
    GPIO_A -> Arduino Pin 7 (Bit 0 - LSB)
    GPIO_B -> Arduino Pin 6 (Bit 1)
    GPIO_C -> Arduino Pin 5 (Bit 2)
    GPIO_D -> Arduino Pin 4 (Bit 3 - MSB)
    GPIO_E -> Arduino Pin 3 (Reserved / Modifier)

Serial Terminal: 115200 baud
    - Interactive commands available via USB serial
    - Type '0'-'9', 'a'-'f' to select mode
    - Type ' ' (Space) or 'r' to run active test pattern
    - Type 'g <micros>' to set custom gap for Mode 15
    - Type '?' or 'h' for help menu

Hardware Note:
    ckt-defect has a ~100 us hardware RC low-pass filter on each axle input.
    To ensure clean edge detection and capacitor charging/discharging:
    - Minimum pulse HIGH width = 500 us (5x tau)
    - Minimum pulse LOW gap    = 500 us (5x tau)
*************************************************************************/

#include <Arduino.h>

#define PINA     12
#ifdef PINB
#undef PINB
#endif
#define PINB     11
#define SWITCH   A5

#define GPIO_A   7
#define GPIO_B   6
#define GPIO_C   5
#define GPIO_D   4
#define GPIO_E   3

// Pulse High duration in microseconds (clean edge detection through 100us RC filter)
#define PULSE_WIDTH_US    2000UL   // 2.0 ms pulse width

// Sensor 2 delay in milliseconds (simulates 1-inch physical offset; in HO scale, 50 ms + pulse width measures ~95 MPH)
#define SENSOR_DELAY_MS   50UL     // 50 ms delay between PINA and PINB (~95 MPH in HO scale)

uint8_t activeMode = 0;
uint32_t customGapUs = 5000UL;
uint8_t lastButtonState = 1;
unsigned long debounceTimer = 0;
bool overrideModeViaSerial = false;

void printModeName(uint8_t m)
{
	switch (m)
	{
		case 0:  Serial.print(F("Clean Train (~95 MPH)")); break;
		case 1:  Serial.print(F("4.0 ms Boundary (< 5000 us)")); break;
		case 2:  Serial.print(F("6.0 ms Boundary (> 5000 us)")); break;
		case 3:  Serial.print(F("1.0 ms Contact Chatter")); break;
		case 4:  Serial.print(F("3.0 ms Transducer Ringing")); break;
		case 5:  Serial.print(F("Multi-Spike Chatter Burst")); break;
		case 6:  Serial.print(F("8.0 ms Dial Step (< 10000 us)")); break;
		case 7:  Serial.print(F("12.0 ms Dial Step (< 15000 us)")); break;
		case 8:  Serial.print(F("18.0 ms Dial Step (< 20000 us)")); break;
		case 9:  Serial.print(F("22.0 ms Upper Range (< 25000 us)")); break;
		case 10: Serial.print(F("27.0 ms Above Max (> 25000 us)")); break;
		case 11: Serial.print(F("Standard 8-Axle Train")); break;
		case 12: Serial.print(F("8-Axle Train with Chatter")); break;
		case 13: Serial.print(F("120 MPH High Speed Margin")); break;
		case 14: Serial.print(F("180 MPH Equiv (< 25000 us)")); break;
		case 15: Serial.print(F("Custom Microsecond Gap")); break;
	}
}

void printModeDesc(uint8_t m)
{
	switch (m)
	{
		case 0:  Serial.print(F("4 clean axles, 150ms truck gap")); break;
		case 1:  Serial.print(F("2 pairs with 4,000 us gap (4 pulses)")); break;
		case 2:  Serial.print(F("2 pairs with 6,000 us gap (4 pulses)")); break;
		case 3:  Serial.print(F("4 axles + 1,000 us bounce glitch (8 pulses)")); break;
		case 4:  Serial.print(F("4 axles + 3,000 us ringing spike (8 pulses)")); break;
		case 5:  Serial.print(F("4 axles + double bounce (1ms & 2.5ms) (12 pulses)")); break;
		case 6:  Serial.print(F("2 pairs with 8,000 us gap (4 pulses)")); break;
		case 7:  Serial.print(F("2 pairs with 12,000 us gap (4 pulses)")); break;
		case 8:  Serial.print(F("2 pairs with 18,000 us gap (4 pulses)")); break;
		case 9:  Serial.print(F("2 pairs with 22,000 us gap (4 pulses)")); break;
		case 10: Serial.print(F("2 pairs with 27,000 us gap (4 pulses)")); break;
		case 11: Serial.print(F("8 clean axles (~95 MPH, for minAxles=8)")); break;
		case 12: Serial.print(F("8 axles; axles 3 & 7 have 2ms bounce (10 pulses)")); break;
		case 13: Serial.print(F("4 axles, 31,250 us truck gap (120 MPH max)")); break;
		case 14: Serial.print(F("4 axles, 20,800 us truck gap (180 MPH equiv)")); break;
		case 15: Serial.print(F("2 pairs with custom gap (type 'g <us>')")); break;
	}
}

void printModeTarget(uint8_t m)
{
	switch (m)
	{
		case 0:  Serial.print(F("Any (0-25000 us)")); break;
		case 1:  Serial.print(F("Min Axle Time = 5000 us")); break;
		case 2:  Serial.print(F("Min Axle Time = 5000 us")); break;
		case 3:  Serial.print(F("Min Axle Time = 5000 us vs 0 us (or 100 us)")); break;
		case 4:  Serial.print(F("Min Axle Time = 5000 us vs 2000 us")); break;
		case 5:  Serial.print(F("Min Axle Time = 5000 us vs 0 us")); break;
		case 6:  Serial.print(F("Min Axle Time = 10000 us vs 7000 us")); break;
		case 7:  Serial.print(F("Min Axle Time = 15000 us vs 10000 us")); break;
		case 8:  Serial.print(F("Min Axle Time = 20000 us vs 15000 us")); break;
		case 9:  Serial.print(F("Min Axle Time = 25000 us vs 20000 us")); break;
		case 10: Serial.print(F("Min Axle Time = 25000 us (Max Dial)")); break;
		case 11: Serial.print(F("Any (0-25000 us)")); break;
		case 12: Serial.print(F("Min Axle Time = 5000 us vs 0 us")); break;
		case 13: Serial.print(F("Min Axle Time = 25000 us")); break;
		case 14: Serial.print(F("Min Axle Time = 25000 us vs 5000 us")); break;
		case 15: Serial.print(F("Dial Min Axle Time around custom gap")); break;
	}
}

void printModeExpected(uint8_t m)
{
	switch (m)
	{
		case 0:  Serial.print(F("AXLES: 4 (Clean pass)")); break;
		case 1:  Serial.print(F("AXLES: 2 (2nd pulse of pair rejected)")); break;
		case 2:  Serial.print(F("AXLES: 4 (Both pulses of pair accepted)")); break;
		case 3:  Serial.print(F("At 5000us: AXLES: 4 | At <=100us: AXLES: 8")); break;
		case 4:  Serial.print(F("At 5000us: AXLES: 4 | At 2000us: AXLES: 8")); break;
		case 5:  Serial.print(F("At 5000us: AXLES: 4 | At 0us: AXLES: 12")); break;
		case 6:  Serial.print(F("At 10000us: AXLES: 2 | At 7000us: AXLES: 4")); break;
		case 7:  Serial.print(F("At 15000us: AXLES: 2 | At 10000us: AXLES: 4")); break;
		case 8:  Serial.print(F("At 20000us: AXLES: 2 | At 15000us: AXLES: 4")); break;
		case 9:  Serial.print(F("At 25000us: AXLES: 2 | At 20000us: AXLES: 4")); break;
		case 10: Serial.print(F("AXLES: 4 (Always accepted, never blocked)")); break;
		case 11: Serial.print(F("AXLES: 8 (Full 2-car train)")); break;
		case 12: Serial.print(F("At 5000us: AXLES: 8 | At 0us: AXLES: 10")); break;
		case 13: Serial.print(F("AXLES: 4 (Margin holds at max speed)")); break;
		case 14: Serial.print(F("At 25000us: AXLES: 2 | At 5000us: AXLES: 4")); break;
		case 15: Serial.print(F("Filtered if gap <= minAxleTime, else 4")); break;
	}
}

// Accurate delay helper for microsecond intervals up to seconds
void preciseDelayUs(uint32_t us)
{
	if (us == 0) return;
	if (us >= 16000UL)
	{
		unsigned long ms = us / 1000UL;
		unsigned int remUs = us % 1000UL;
		delay(ms);
		if (remUs > 0)
		{
			delayMicroseconds(remUs);
		}
	}
	else
	{
		delayMicroseconds((unsigned int)us);
	}
}

// Drive a dual-sensor axle pulse: PINA immediately, PINB delayed by SENSOR_DELAY_MS
void emitDualAxlePulse(uint32_t pulseWidthUs = PULSE_WIDTH_US)
{
	// 1. Fire Sensor 1 (PINA)
	digitalWrite(PINA, HIGH);
	preciseDelayUs(pulseWidthUs);
	digitalWrite(PINA, LOW);

	// 2. Wait sensor transit delay
	delay(SENSOR_DELAY_MS);

	// 3. Fire Sensor 2 (PINB)
	digitalWrite(PINB, HIGH);
	preciseDelayUs(pulseWidthUs);
	digitalWrite(PINB, LOW);
}

// Emit a pair of pulses on PINA with exact rising-to-rising deltaUs
// Both high and low durations are sized to easily clear the 100us hardware RC filter
void emitPulsePair(uint32_t deltaUs, uint32_t pulseWidthUs = PULSE_WIDTH_US)
{
	if (pulseWidthUs >= deltaUs)
	{
		pulseWidthUs = deltaUs / 2;
	}
	uint32_t lowGapUs = deltaUs - pulseWidthUs;

	Serial.print(F("  -> Pulse 1 at t=0 us, width="));
	Serial.print(pulseWidthUs);
	Serial.print(F(" us | Pulse 2 at t="));
	Serial.print(deltaUs);
	Serial.println(F(" us"));

	// Pulse 1 on PINA
	digitalWrite(PINA, HIGH);
	preciseDelayUs(pulseWidthUs);
	digitalWrite(PINA, LOW);

	// Inter-pulse low gap
	preciseDelayUs(lowGapUs);

	// Pulse 2 on PINA
	digitalWrite(PINA, HIGH);
	preciseDelayUs(pulseWidthUs);
	digitalWrite(PINA, LOW);

	// Mirror pair onto PINB after sensor transit delay
	delay(SENSOR_DELAY_MS);

	digitalWrite(PINB, HIGH);
	preciseDelayUs(pulseWidthUs);
	digitalWrite(PINB, LOW);
	preciseDelayUs(lowGapUs);
	digitalWrite(PINB, HIGH);
	preciseDelayUs(pulseWidthUs);
	digitalWrite(PINB, LOW);
}

// Emits a clean axle followed by an immediate bounce/chatter glitch at deltaUs
// Ensures both main pulse and glitch pulse provide at least 500 us high and low,
// guaranteeing full charge/discharge across ckt-defect's 100 us RC filter.
void emitAxleWithGlitch(uint32_t deltaUs, uint32_t glitchWidthUs = 500UL)
{
	// Main pulse width: 500 us for tight 1 ms glitches, 1000 us for wider gaps
	uint32_t mainPulseWidthUs = (deltaUs <= 1500UL) ? 500UL : 1000UL;
	if (mainPulseWidthUs >= deltaUs)
	{
		mainPulseWidthUs = deltaUs / 2;
	}
	uint32_t lowGapUs = deltaUs - mainPulseWidthUs;

	Serial.print(F("  -> Main rising t=0 ("));
	Serial.print(mainPulseWidthUs);
	Serial.print(F("us), LOW gap ("));
	Serial.print(lowGapUs);
	Serial.print(F("us), Glitch rising t="));
	Serial.print(deltaUs);
	Serial.print(F("us (width="));
	Serial.print(glitchWidthUs);
	Serial.println(F("us)"));

	// 1. Main legitimate axle pulse on PINA
	digitalWrite(PINA, HIGH);
	preciseDelayUs(mainPulseWidthUs);
	digitalWrite(PINA, LOW);

	// 2. Low gap (ensures 100us RC filter on hardware discharges fully)
	preciseDelayUs(lowGapUs);

	// 3. Glitch spike on PINA
	digitalWrite(PINA, HIGH);
	preciseDelayUs(glitchWidthUs);
	digitalWrite(PINA, LOW);

	// 4. Mirror legitimate pulse to PINB
	delay(SENSOR_DELAY_MS);
	digitalWrite(PINB, HIGH);
	preciseDelayUs(PULSE_WIDTH_US);
	digitalWrite(PINB, LOW);
}

// Emits a 2-axle truck with realistic interleaved sensor timing:
// Axle 1 fires on PINA at t=0
// Axle 2 fires on PINA at t=truckGapUs
// Axle 1 fires on PINB at t=transitDelayUs
// Axle 2 fires on PINB at t=transitDelayUs + truckGapUs
void emitHighSpeedTruck(uint32_t truckGapUs, uint32_t transitDelayUs, uint32_t pulseWidthUs = 1000UL)
{
	Serial.print(F("  -> Truck: gap="));
	Serial.print(truckGapUs);
	Serial.print(F("us, transit="));
	Serial.print(transitDelayUs);
	Serial.println(F("us"));

	if (truckGapUs < transitDelayUs)
	{
		// Interleaved: Axle 2 reaches Sensor 1 before Axle 1 reaches Sensor 2
		// 1. Axle 1 on PINA (rising at t=0)
		digitalWrite(PINA, HIGH);
		preciseDelayUs(pulseWidthUs);
		digitalWrite(PINA, LOW);

		// Wait until Axle 2 on PINA (t=truckGapUs)
		preciseDelayUs(truckGapUs - pulseWidthUs);

		// 2. Axle 2 on PINA (rising at t=truckGapUs)
		digitalWrite(PINA, HIGH);
		preciseDelayUs(pulseWidthUs);
		digitalWrite(PINA, LOW);

		// Wait until Axle 1 on PINB (t=transitDelayUs)
		preciseDelayUs(transitDelayUs - truckGapUs - pulseWidthUs);

		// 3. Axle 1 on PINB (rising at t=transitDelayUs)
		digitalWrite(PINB, HIGH);
		preciseDelayUs(pulseWidthUs);
		digitalWrite(PINB, LOW);

		// Wait until Axle 2 on PINB (t=transitDelayUs + truckGapUs)
		preciseDelayUs(truckGapUs - pulseWidthUs);

		// 4. Axle 2 on PINB (rising at t=transitDelayUs + truckGapUs)
		digitalWrite(PINB, HIGH);
		preciseDelayUs(pulseWidthUs);
		digitalWrite(PINB, LOW);
	}
	else
	{
		// Non-interleaved: Axle 1 reaches Sensor 2 before Axle 2 reaches Sensor 1
		// 1. Axle 1 on PINA (rising at t=0)
		digitalWrite(PINA, HIGH);
		preciseDelayUs(pulseWidthUs);
		digitalWrite(PINA, LOW);

		// Wait until Axle 1 on PINB (t=transitDelayUs)
		preciseDelayUs(transitDelayUs - pulseWidthUs);

		// 2. Axle 1 on PINB (rising at t=transitDelayUs)
		digitalWrite(PINB, HIGH);
		preciseDelayUs(pulseWidthUs);
		digitalWrite(PINB, LOW);

		// Wait until Axle 2 on PINA (t=truckGapUs)
		preciseDelayUs(truckGapUs - transitDelayUs - pulseWidthUs);

		// 3. Axle 2 on PINA (rising at t=truckGapUs)
		digitalWrite(PINA, HIGH);
		preciseDelayUs(pulseWidthUs);
		digitalWrite(PINA, LOW);

		// Wait until Axle 2 on PINB (t=truckGapUs + transitDelayUs)
		preciseDelayUs(transitDelayUs - pulseWidthUs);

		// 4. Axle 2 on PINB (rising at t=truckGapUs + transitDelayUs)
		digitalWrite(PINB, HIGH);
		preciseDelayUs(pulseWidthUs);
		digitalWrite(PINB, LOW);
	}
}

// Execute the selected test pattern
void runTest(uint8_t mode)
{
	Serial.println(F("\n=================================================="));
	Serial.print(F(">>> EXECUTING TEST MODE "));
	Serial.print(mode);
	Serial.print(F(": "));
	printModeName(mode);
	Serial.println();
	Serial.print(F("Pattern:     "));
	printModeDesc(mode);
	Serial.println();
	Serial.print(F("Target Cfg:  "));
	printModeTarget(mode);
	Serial.println();
	Serial.print(F("Expected:    "));
	printModeExpected(mode);
	Serial.println();
	Serial.println(F("--------------------------------------------------"));

	switch (mode)
	{
		case 0: // Clean Train: 4 axles, 150 ms truck gap (~95 MPH)
			Serial.println(F("Emitting 4 clean axles (150 ms truck spacing)..."));
			for (uint8_t i = 1; i <= 4; ++i)
			{
				Serial.print(F("  Axle ")); Serial.println(i);
				emitDualAxlePulse();
				if (i == 2) delay(300); // Bolster gap between trucks
				else if (i < 4) delay(150); // Truck wheelbase gap
			}
			break;

		case 1: // 4.0 ms Boundary (< 5000 us threshold)
			Serial.println(F("Emitting Pair 1 (delta = 4,000 us)..."));
			emitPulsePair(4000UL);
			delay(400); // Gap between pairs
			Serial.println(F("Emitting Pair 2 (delta = 4,000 us)..."));
			emitPulsePair(4000UL);
			break;

		case 2: // 6.0 ms Boundary (> 5000 us threshold)
			Serial.println(F("Emitting Pair 1 (delta = 6,000 us)..."));
			emitPulsePair(6000UL);
			delay(400);
			Serial.println(F("Emitting Pair 2 (delta = 6,000 us)..."));
			emitPulsePair(6000UL);
			break;

		case 3: // 1.0 ms Contact Chatter glitch (rising edge at t=0, low at 500us, rising edge at t=1000us)
			Serial.println(F("Emitting 4 axles with 1,000 us bounce glitch..."));
			for (uint8_t i = 1; i <= 4; ++i)
			{
				Serial.print(F("  Axle ")); Serial.println(i);
				emitAxleWithGlitch(1000UL, 500UL);
				delay(200);
			}
			break;

		case 4: // 3.0 ms Transducer Ringing glitch (rising edge at t=0, low at 1000us, rising edge at t=3000us)
			Serial.println(F("Emitting 4 axles with 3,000 us ringing spike..."));
			for (uint8_t i = 1; i <= 4; ++i)
			{
				Serial.print(F("  Axle ")); Serial.println(i);
				emitAxleWithGlitch(3000UL, 500UL);
				delay(200);
			}
			break;

		case 5: // Multi-spike chatter burst (1.0 ms and 2.5 ms spikes)
			Serial.println(F("Emitting 4 axles with double-bounce chatter (1ms & 2.5ms)..."));
			for (uint8_t i = 1; i <= 4; ++i)
			{
				Serial.print(F("  Axle ")); Serial.print(i); Serial.println(F(" + 2 Glitch Spikes"));
				// Main pulse: 500 us high
				digitalWrite(PINA, HIGH); preciseDelayUs(500UL); digitalWrite(PINA, LOW);
				// Low gap to Spike 1: 500 us low (spike 1 rising edge at t=1000us)
				preciseDelayUs(500UL);
				// Spike 1: 500 us high
				digitalWrite(PINA, HIGH); preciseDelayUs(500UL); digitalWrite(PINA, LOW);
				// Low gap to Spike 2: 1000 us low (spike 2 rising edge at t=2500us)
				preciseDelayUs(1000UL);
				// Spike 2: 500 us high
				digitalWrite(PINA, HIGH); preciseDelayUs(500UL); digitalWrite(PINA, LOW);

				delay(SENSOR_DELAY_MS);
				digitalWrite(PINB, HIGH); preciseDelayUs(PULSE_WIDTH_US); digitalWrite(PINB, LOW);
				delay(200);
			}
			break;

		case 6: // 8.0 ms Dial Step
			Serial.println(F("Emitting 2 pairs with delta = 8,000 us..."));
			emitPulsePair(8000UL); delay(400); emitPulsePair(8000UL);
			break;

		case 7: // 12.0 ms Dial Step
			Serial.println(F("Emitting 2 pairs with delta = 12,000 us..."));
			emitPulsePair(12000UL); delay(400); emitPulsePair(12000UL);
			break;

		case 8: // 18.0 ms Dial Step
			Serial.println(F("Emitting 2 pairs with delta = 18,000 us..."));
			emitPulsePair(18000UL); delay(400); emitPulsePair(18000UL);
			break;

		case 9: // 22.0 ms Upper Range Step
			Serial.println(F("Emitting 2 pairs with delta = 22,000 us..."));
			emitPulsePair(22000UL); delay(400); emitPulsePair(22000UL);
			break;

		case 10: // 27.0 ms Above Max Step
			Serial.println(F("Emitting 2 pairs with delta = 27,000 us..."));
			emitPulsePair(27000UL); delay(400); emitPulsePair(27000UL);
			break;

		case 11: // Standard 8-Axle Train (2 cars)
			Serial.println(F("Emitting 8 clean axles (~95 MPH)..."));
			for (uint8_t i = 1; i <= 8; ++i)
			{
				Serial.print(F("  Axle ")); Serial.println(i);
				emitDualAxlePulse();
				if (i == 4) delay(400);       // Coupler between car 1 and car 2
				else if (i % 2 == 0) delay(250); // Bolster between trucks
				else delay(150);             // Truck axle wheelbase
			}
			break;

		case 12: // 8-Axle Train with Chatter on Axles 3 & 7
			Serial.println(F("Emitting 8-axle train with 2 ms chatter on axles 3 & 7..."));
			for (uint8_t i = 1; i <= 8; ++i)
			{
				if (i == 3 || i == 7)
				{
					Serial.print(F("  Axle ")); Serial.print(i); Serial.println(F(" (WITH 2ms CHATTER)"));
					emitAxleWithGlitch(2000UL, 500UL);
				}
				else
				{
					Serial.print(F("  Axle ")); Serial.println(i);
					emitDualAxlePulse();
				}
				if (i == 4) delay(400);
				else if (i % 2 == 0) delay(250);
				else delay(150);
			}
			break;

		case 13: // 120 MPH High Speed (31.25 ms truck gap, 41.24 ms transit delay)
			Serial.println(F("Emitting 4 axles at 120 MPH (transit=41.2ms, truck gap=31.25ms)..."));
			Serial.println(F("  Truck 1 (Axles 1 & 2):"));
			emitHighSpeedTruck(31250UL, 41240UL, 1000UL);
			delay(150); // Bolster gap between trucks
			Serial.println(F("  Truck 2 (Axles 3 & 4):"));
			emitHighSpeedTruck(31250UL, 41240UL, 1000UL);
			break;

		case 14: // 180 MPH Equivalent (20.8 ms truck gap, 27.49 ms transit delay)
			Serial.println(F("Emitting 4 axles at 180 MPH equiv (transit=27.5ms, truck gap=20.8ms)..."));
			Serial.println(F("  Truck 1 (Axles 1 & 2):"));
			emitHighSpeedTruck(20800UL, 27494UL, 1000UL);
			delay(150); // Bolster gap between trucks
			Serial.println(F("  Truck 2 (Axles 3 & 4):"));
			emitHighSpeedTruck(20800UL, 27494UL, 1000UL);
			break;

		case 15: // Custom Gap (customGapUs)
			Serial.print(F("Emitting 2 pairs with custom delta = "));
			Serial.print(customGapUs);
			Serial.println(F(" us..."));
			emitPulsePair(customGapUs);
			delay(400);
			emitPulsePair(customGapUs);
			break;
	}

	Serial.println(F(">>> PATTERN COMPLETE. Waiting for detector evaluation.\n"));
}

uint8_t readDipMode()
{
	uint8_t bitA = !digitalRead(GPIO_A);
	uint8_t bitB = !digitalRead(GPIO_B);
	uint8_t bitC = !digitalRead(GPIO_C);
	uint8_t bitD = !digitalRead(GPIO_D);
	return (bitD << 3) | (bitC << 2) | (bitB << 1) | bitA;
}

void printHelp()
{
	Serial.println(F("\n========================================================"));
	Serial.println(F("       AXLE TIMING & MIN AXLE TIME TEST GENERATOR"));
	Serial.println(F("========================================================"));
	Serial.println(F("Commands:"));
	Serial.println(F("  0-9, a-f  : Select Test Mode 0-15"));
	Serial.println(F("  <Space>/r : Run current test pattern"));
	Serial.println(F("  g <us>    : Set custom gap for Mode 15 (e.g. 'g 4500')"));
	Serial.println(F("  d         : Re-read hardware DIP switch mode"));
	Serial.println(F("  ? / h     : Print this help menu\n"));
	Serial.println(F("Available Test Modes:"));
	for (uint8_t i = 0; i < 16; ++i)
	{
		Serial.print(F("  ["));
		if (i < 10) Serial.print(i);
		else Serial.print((char)('a' + (i - 10)));
		Serial.print(F("] DIP "));
		if (i < 10) Serial.print(' ');
		Serial.print(i);
		Serial.print(F(" : "));
		printModeName(i);
		Serial.print(F(" -> Target: "));
		printModeTarget(i);
		Serial.println();
	}
	Serial.println(F("========================================================\n"));
}

void setup()
{
	Serial.begin(115200);

	pinMode(PINA, OUTPUT);
	pinMode(PINB, OUTPUT);
	digitalWrite(PINA, LOW);
	digitalWrite(PINB, LOW);

	pinMode(SWITCH, INPUT_PULLUP);
	pinMode(GPIO_A, INPUT_PULLUP);
	pinMode(GPIO_B, INPUT_PULLUP);
	pinMode(GPIO_C, INPUT_PULLUP);
	pinMode(GPIO_D, INPUT_PULLUP);
	pinMode(GPIO_E, INPUT_PULLUP);

	delay(100);
	lastButtonState = digitalRead(SWITCH);

	activeMode = readDipMode();
	printHelp();

	Serial.print(F("Initial Hardware DIP Mode: "));
	Serial.print(activeMode);
	Serial.print(F(" - "));
	printModeName(activeMode);
	Serial.println();
	Serial.println(F("Press SWITCH button (A5) or hit SPACE to run.\n"));
}

void loop()
{
	// 1. Check Serial input commands
	while (Serial.available() > 0)
	{
		char c = Serial.read();
		if (c == ' ' || c == 'r' || c == '\n' || c == '\r')
		{
			if (c == ' ' || c == 'r')
			{
				runTest(activeMode);
			}
		}
		else if (c >= '0' && c <= '9')
		{
			activeMode = c - '0';
			overrideModeViaSerial = true;
			Serial.print(F("Selected Mode: "));
			Serial.print(activeMode);
			Serial.print(F(" ("));
			printModeName(activeMode);
			Serial.println(F(")"));
		}
		else if (c >= 'a' && c <= 'f')
		{
			activeMode = 10 + (c - 'a');
			overrideModeViaSerial = true;
			Serial.print(F("Selected Mode: "));
			Serial.print(activeMode);
			Serial.print(F(" ("));
			printModeName(activeMode);
			Serial.println(F(")"));
		}
		else if (c == 'g' || c == 'G')
		{
			long val = Serial.parseInt();
			if (val > 0)
			{
				customGapUs = (uint32_t)val;
				activeMode = 15;
				overrideModeViaSerial = true;
				Serial.print(F("Set Custom Gap: "));
				Serial.print(customGapUs);
				Serial.println(F(" us (Switched to Mode 15)"));
			}
		}
		else if (c == 'd' || c == 'D')
		{
			overrideModeViaSerial = false;
			activeMode = readDipMode();
			Serial.print(F("Re-read DIP Switches: Mode "));
			Serial.print(activeMode);
			Serial.print(F(" ("));
			printModeName(activeMode);
			Serial.println(F(")"));
		}
		else if (c == '?' || c == 'h' || c == 'H')
		{
			printHelp();
		}
	}

	// 2. Poll hardware DIP switches if not overridden via serial
	if (!overrideModeViaSerial)
	{
		uint8_t dip = readDipMode();
		if (dip != activeMode)
		{
			activeMode = dip;
			Serial.print(F("DIP Switch Changed -> Mode "));
			Serial.print(activeMode);
			Serial.print(F(": "));
			printModeName(activeMode);
			Serial.println();
		}
	}

	// 3. Debounce hardware pushbutton on A5 (active LOW)
	if (millis() - debounceTimer >= 10)
	{
		debounceTimer = millis();
		uint8_t btn = digitalRead(SWITCH);
		if (lastButtonState == 1 && btn == 0) // Falling edge = button press
		{
			runTest(activeMode);
		}
		lastButtonState = btn;
	}
}
