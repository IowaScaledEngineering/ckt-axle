/*************************************************************************
Title:    Axle Counter Simulator
Authors:  Michael Petersen <railfan@drgw.net>
File:     ard-axlesim.ino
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

*************************************************************************/

#define   PINA     12
#define   PINB     11
#define   SWITCH   A5

#define   GPIO_A     7
#define   GPIO_B     6
#define   GPIO_C     5
#define   GPIO_D     4
#define   GPIO_E     3

// Structure to hold the 5 time variables (in ms)
struct AxleTiming {
	unsigned long wheel;
	unsigned long truck;
	unsigned long bolster;
	unsigned long coupler;
	unsigned long delay;
};

// Lookup table of configurable speeds (in MPH) indexed by 4-bit DIP/GPIO input (0-15)
const uint8_t SPEED_LOOKUP[16] = {
	5,  7, 10, 12, 15, 18, 20, 25,
	30, 33, 37, 42, 55, 75, 90, 120
};

// Global active timing parameters
AxleTiming currentTiming;

uint8_t buttonsPressed = 0;
unsigned long debounceMillis = 0;
uint8_t stateA = 0;
unsigned long microsA = 0;
unsigned long microsB = 0;
// Maximum expected delay in ms for circular bit buffer sizing
#define MAX_DELAY_MS 2048
uint8_t delayBuffer[MAX_DELAY_MS / 8];
uint16_t delayHead = 0;

void setPin(uint8_t pin, bool active)
{
	digitalWrite(pin, active ? 1 : 0);
}

void resetDelayLine()
{
	memset(delayBuffer, 0, sizeof(delayBuffer));
	delayHead = 0;
	setPin(PINB, false);
}

void updateDelayLine(bool pinAState, uint16_t delayMs)
{
	if (delayMs >= MAX_DELAY_MS)
	{
		delayMs = MAX_DELAY_MS - 1;
	}

	// Write current PINA state at delayHead
	uint16_t writeByte = delayHead >> 3;
	uint8_t writeBit = 1 << (delayHead & 7);
	if (pinAState)
	{
		delayBuffer[writeByte] |= writeBit;
	}
	else
	{
		delayBuffer[writeByte] &= ~writeBit;
	}

	// Read delayed state from (delayHead - delayMs)
	uint16_t readHead = (delayHead + MAX_DELAY_MS - delayMs) & (MAX_DELAY_MS - 1);
	uint16_t readByte = readHead >> 3;
	uint8_t readBit = 1 << (readHead & 7);
	bool pinBState = (delayBuffer[readByte] & readBit) != 0;

	setPin(PINB, pinBState);

	delayHead = (delayHead + 1) & (MAX_DELAY_MS - 1);
}

/**
 * Calculates scale timing parameters (HO Scale) given target speed in MPH.
 */
AxleTiming calculateTiming(uint8_t speedMph)
{
	AxleTiming t;
	if (speedMph == 0) speedMph = 1; // Prevent division by zero

	// Scale velocity in inches per millisecond
	// 1 MPH = 17.6 inches per second
	// v_ho = (speedMph * 17.6 in/s) / (87 scale factor * 1000 ms/s)
	float v_ho = (speedMph * 17.6f) / (87.0f * 1000.0f);

	// Physical dimensions (in real-world inches) converted to millisecond intervals
	t.wheel   = (unsigned long)(((22.0f / 87.0f) / v_ho) + 0.5f);        // 22" (0.25" HO) sensor chord block length
	t.truck   = (unsigned long)(((66.0f / 87.0f) / v_ho) + 0.5f);        // 5'6" truck axle spacing
	t.bolster = (unsigned long)(((573.0f / 87.0f) / v_ho) + 0.5f);      // 47'9" bolster distance
	t.coupler = (unsigned long)(((176.0f / 87.0f) / v_ho) + 0.5f);      // 14'8" coupler spacing
	t.delay   = (unsigned long)((1 / v_ho) + 0.5f);       // Sensor physical offset delay

	return t;
}

/**
 * Reads GPIO_A (LSB) to GPIO_D (MSB) to get lookup table index.
 * Inputs are active low due to INPUT_PULLUP.
 */
uint8_t readSpeedIndex()
{
	uint8_t bitA = !digitalRead(GPIO_A);
	uint8_t bitB = !digitalRead(GPIO_B);
	uint8_t bitC = !digitalRead(GPIO_C);
	uint8_t bitD = !digitalRead(GPIO_D);

	return (bitD << 3) | (bitC << 2) | (bitB << 1) | bitA;
}

/**
 * Prints current hardware state, selected speed, and calculated timing values over Serial.
 */
void logDebugInfo(uint8_t speedIdx, uint8_t speedMph, const AxleTiming &t)
{
	Serial.print(F("[DEBUG] DIP Index: "));
	Serial.print(speedIdx);
	Serial.print(F(" | Selected Speed: "));
	Serial.print(speedMph);
	Serial.println(F(" MPH"));

	Serial.print(F("        WHEEL:   "));
	Serial.print(t.wheel);
	Serial.println(F(" ms"));

	Serial.print(F("        TRUCK:   "));
	Serial.print(t.truck);
	Serial.println(F(" ms"));

	Serial.print(F("        BOLSTER: "));
	Serial.print(t.bolster);
	Serial.println(F(" ms"));

	Serial.print(F("        COUPLER: "));
	Serial.print(t.coupler);
	Serial.println(F(" ms"));

	Serial.print(F("        DELAY:   "));
	Serial.print(t.delay);
	Serial.println(F(" ms"));
}

void setup()
{
	Serial.begin(115200);

	digitalWrite(PINA, 0);
	digitalWrite(PINB, 0);
	pinMode(PINA, OUTPUT);
	pinMode(PINB, OUTPUT);
	pinMode(SWITCH, INPUT_PULLUP);

	pinMode(GPIO_A, INPUT_PULLUP);
	pinMode(GPIO_B, INPUT_PULLUP);
	pinMode(GPIO_C, INPUT_PULLUP);
	pinMode(GPIO_D, INPUT_PULLUP);
	pinMode(GPIO_E, INPUT_PULLUP);
	
	delay(100);
	buttonsPressed = !digitalRead(SWITCH);  // pre load

	// Initialize timing parameters from hardware setting
	uint8_t speedIdx = readSpeedIndex();
	uint8_t speedMph = SPEED_LOOKUP[speedIdx];
	currentTiming = calculateTiming(speedMph);

	logDebugInfo(speedIdx, speedMph, currentTiming);
	Serial.flush();

	resetDelayLine();
	microsB = micros();
}

uint8_t debounce(uint8_t debouncedState, uint8_t newInputs)
{
	static uint8_t clock_A = 0, clock_B = 0;
	uint8_t delta = newInputs ^ debouncedState; // Find all of the changes
	uint8_t changes;

	clock_A ^= clock_B; //Increment the counters
	clock_B  = ~clock_B;

	clock_A &= delta; //Reset the counters if no changes
	clock_B &= delta; //were detected.

	changes = ~((~delta) | clock_A | clock_B);
	debouncedState ^= changes;
	return(debouncedState);
}

void loop()
{
	uint8_t inputStatus;
	
	if( (millis() - debounceMillis) >= 10 )
	{
		// Every 10ms
		inputStatus = !digitalRead(SWITCH);
		buttonsPressed = debounce(buttonsPressed, inputStatus);
		debounceMillis += 10;
	}

	switch(stateA)
	{
		case 0:
			// While idle, ensure outputs are low and timers are in sync
			setPin(PINA, false);
			setPin(PINB, false);
			microsB = micros();

			if(buttonsPressed)
			{
				// Refresh active timing parameters when initiating sequence
				uint8_t speedIdx = readSpeedIndex();
				uint8_t speedMph = SPEED_LOOKUP[speedIdx];
				currentTiming = calculateTiming(speedMph);

				logDebugInfo(speedIdx, speedMph, currentTiming);
				Serial.flush(); // Ensure debug serial transmission finishes before pulses start

				resetDelayLine();
				stateA++;
			}
			break;
		case 1:
			setPin(PINA, true);
			microsA = micros();
			microsB = microsA;
			updateDelayLine(true, currentTiming.delay);
			stateA++;
			break;
		case 2:
			if( (micros() - microsA) >= (currentTiming.wheel * 1000UL) )
			{
				setPin(PINA, false);
				microsA += (currentTiming.wheel * 1000UL);
				stateA++;
			}
			break;
		case 3:
			if( (micros() - microsA) >= ((currentTiming.truck - currentTiming.wheel) * 1000UL) )
			{
				setPin(PINA, true);
				microsA += ((currentTiming.truck - currentTiming.wheel) * 1000UL);
				stateA++;
			}
			break;
		case 4:
			if( (micros() - microsA) >= (currentTiming.wheel * 1000UL) )
			{
				setPin(PINA, false);
				microsA += (currentTiming.wheel * 1000UL);
				stateA++;
			}
			break;
		case 5:
			if( (micros() - microsA) >= ((currentTiming.bolster - (currentTiming.wheel + currentTiming.truck)) * 1000UL) )
			{
				setPin(PINA, true);
				microsA += ((currentTiming.bolster - (currentTiming.wheel + currentTiming.truck)) * 1000UL);
				stateA++;
			}
			break;
		case 6:
			if( (micros() - microsA) >= (currentTiming.wheel * 1000UL) )
			{
				setPin(PINA, false);
				microsA += (currentTiming.wheel * 1000UL);
				stateA++;
			}
			break;
		case 7:
			if( (micros() - microsA) >= ((currentTiming.truck - currentTiming.wheel) * 1000UL) )
			{
				setPin(PINA, true);
				microsA += ((currentTiming.truck - currentTiming.wheel) * 1000UL);
				stateA++;
			}
			break;
		case 8:
			if( (micros() - microsA) >= (currentTiming.wheel * 1000UL) )
			{
				setPin(PINA, false);
				microsA += (currentTiming.wheel * 1000UL);
				stateA++;
			}
			break;
		case 9:
			if( (micros() - microsA) >= ((currentTiming.coupler - (currentTiming.wheel + currentTiming.truck)) * 1000UL) )
			{
				stateA = 0;
			}
			break;

		default:
			stateA = 0;
			break;
	}

	while( (micros() - microsB) >= 1000UL )
	{
		microsB += 1000UL;
		updateDelayLine(digitalRead(PINA), currentTiming.delay);
	}
}
