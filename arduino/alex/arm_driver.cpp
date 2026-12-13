/*
 * arm_driver.cpp
 * Four-servo robotic arm driver for Alex (Arduino Mega).
 *
 * Timer5 generates the servo pulses on PORTK (Mega pins 62 to 65).
 * Each joint moves towards its target a small step at a time, so
 * motion stays smooth, and every target is clamped to that joint's
 * safe range.
 */

#include "arm_driver.h"
#include <avr/interrupt.h>

// Pins on PORTK (Mega Pins 62-65)
#define B_BIT (1 << 0)
#define S_BIT (1 << 1)
#define E_BIT (1 << 2)
#define G_BIT (1 << 3)

// Internals
volatile float actualTicks[4] = {3000.0, 3000.0, 3000.0, 2277.0}; 
volatile int targetTicks[4] = {3000, 3000, 3000, 2277};

// stepSpeed 10.0 is relatively fast. 
// If it still grinds, try 'V 20' in your terminal to set it to 2.0
volatile float stepSpeed = 15.0; 

// UPDATED LIMITS: Full 0-180 for Base, Shoulder, Elbow. 20-85 for Gripper.
const int limits[4][2] = {
    {0, 180},   // Base
    {25, 175},   // Shoulder
    {25, 175},   // Elbow
    {20, 90}    // Gripper (Requested: 20 to 85)
};

// --- TIMER 5 ISR ---
ISR(TIMER5_COMPA_vect) {
    static uint8_t slot = 0;
    
    // 1. Force all servo pins LOW at the start of every slot
    PORTK &= ~0x0F; 

    // 2. Schedule the NEXT slot start
    OCR5A += 5000; 

    if (slot < 4) {
        // 3. Ultra-Smooth movement logic
        float diff = (float)targetTicks[slot] - actualTicks[slot];
        
        // Anti-Jitter: Only move if the difference is greater than 1.0 tick
        if (abs(diff) > 1.0) { 
            if (diff > 0) actualTicks[slot] += stepSpeed;
            else actualTicks[slot] -= stepSpeed;
        } else {
            actualTicks[slot] = (float)targetTicks[slot];
        }

        // 4. Set the pulse duration (Match B)
        // Ensure the pulse width is within safe 1ms-2ms (2000-4000 ticks) range
        int pulseWidth = (int)actualTicks[slot];
        OCR5B = (OCR5A - 5000) + pulseWidth;
        
        // 5. Turn pin ON
        PORTK |= (1 << slot);    
    }

    slot = (slot + 1) & 0x07; 
}

ISR(TIMER5_COMPB_vect) {
    PORTK &= ~0x0F; 
}

void armInit() {
    DDRK |= 0x0F; 

    TCCR5A = 0; 
    TCCR5B = 0;
    TCCR5B |= (1 << CS51); // Prescaler 8 (2 ticks per microsecond)

    OCR5A = TCNT5 + 5000;
    OCR5B = 0xFFFF; 

    TIMSK5 |= (1 << OCIE5A) | (1 << OCIE5B);
}

void handleArmCommand(char joint, int val) {
    int idx = -1;
    if (joint == 'V') { stepSpeed = (float)val / 10.0; return; }
    else if (joint == 'B') idx = 0;
    else if (joint == 'S') idx = 1;
    else if (joint == 'E') idx = 2;
    else if (joint == 'G') idx = 3;

    if (idx != -1) {
        // Apply the new limits
        val = constrain(val, limits[idx][0], limits[idx][1]);
        targetTicks[idx] = 2000L + ((long)val * 2000L / 180L);
    }
}

void armStop() {
    for(int i=0; i<4; i++) {
        targetTicks[i] = (int)actualTicks[i];
    }
}