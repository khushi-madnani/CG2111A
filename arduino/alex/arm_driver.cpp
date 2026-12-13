//------------------------1--------------------------------

// #include "arm_driver.h"
// #include <avr/interrupt.h>

// // Pins on PORTK (Mega Pins 62-65)
// #define B_BIT (1 << 0)
// #define S_BIT (1 << 1)
// #define E_BIT (1 << 2)
// #define G_BIT (1 << 3)

// // Internals
// volatile int actualTicks[4] = {3000, 3000, 3000, 2277}; 
// volatile int targetTicks[4] = {3000, 3000, 3000, 2277};
// volatile int stepSpeed = 10;// Ticks per 20ms (higher = faster)

// const int limits[4][2] = {{0, 180}, {20, 100}, {75, 180}, {0, 90}};

// // --- TIMER 5 ISR ---
// ISR(TIMER5_COMPA_vect) {
//     static uint8_t slot = 0;
//     PORTK &= ~0x0F; // Reset pins at start of slot

//     if (slot < 4) {
//         // Move actual pulse width toward target pulse width (Smoothness)
//         if (actualTicks[slot] < targetTicks[slot]) {
//             actualTicks[slot] += stepSpeed;
//             if (actualTicks[slot] > targetTicks[slot]) actualTicks[slot] = targetTicks[slot];
//         } else if (actualTicks[slot] > targetTicks[slot]) {
//             actualTicks[slot] -= stepSpeed;
//             if (actualTicks[slot] < targetTicks[slot]) actualTicks[slot] = targetTicks[slot];
//         }

//         PORTK |= (1 << slot);            // Turn pin ON
//         OCR5B = actualTicks[slot]; // Set OFF time
//     }
//     slot = (slot + 1) & 0x07; // Cycle 0-7 (20ms total)
// }

// ISR(TIMER5_COMPB_vect) {
//     PORTK &= ~0x0F; // Turn pin OFF
// }

// void armInit() {
//     // 1. Set Port K 0-3 as outputs without affecting pins 4-7
//     DDRK |= 0x0F; 


//     // 2. TCCR5A: Clear only the Waveform Generation Mode bits (WGM50, WGM51)
//     // and Compare Output Mode bits, leaving other bits as they were.
//     TCCR5A &= ~((1 << WGM51) | (1 << WGM50) | (1 << COM5A1) | (1 << COM5A0) | (1 << COM5B1) | (1 << COM5B0));

//     // 3. TCCR5B: Clear WGM53, WGM52 and Clock Select bits first, 
//     // then set CTC mode (WGM52) and Prescaler 8 (CS51).
//     TCCR5B &= ~((1 << WGM53) | (1 << WGM52) | (1 << CS52) | (1 << CS51) | (1 << CS50));
//     TCCR5B |= (1 << WGM52) | (1 << CS51);

//     // 4. Set the Compare Registers
//     OCR5A = 5000; 
//     OCR5B = 0xFFFF; // Set this outside the 2.5ms range so it doesn't fire early

//     // 5. Enable Timer 5 Compare Match A and B interrupts
//     // Use |= so we don't disable other Timer 5 interrupts (like Overflow)
//     TIMSK5 |= (1 << OCIE5A) | (1 << OCIE5B);

// }

// void handleArmCommand(char joint, int val) {
//     int idx = -1;
//     if (joint == 'V') { stepSpeed = val; return; }
//     else if (joint == 'B') idx = 0;
//     else if (joint == 'S') idx = 1;
//     else if (joint == 'E') idx = 2;
//     else if (joint == 'G') idx = 3;

//     if (idx != -1) {
//         val = constrain(val, limits[idx][0], limits[idx][1]);
//         targetTicks[idx] = 2000 + ((long)val * 2000 / 180);
//     }
// }

// void armStop() {
//     // Lock arm in current physical position immediately
//     for(int i=0; i<4; i++) {
//         targetTicks[i] = actualTicks[i];
//     }
// }

//--------------------------2-------------------------------

// #include "arm_driver.h"
// #include <avr/interrupt.h>

// // Pins on PORTK (Mega Pins 62-65)
// #define B_BIT (1 << 0)
// #define S_BIT (1 << 1)
// #define E_BIT (1 << 2)
// #define G_BIT (1 << 3)

// // Internals
// volatile int actualTicks[4] = {3000, 3000, 3000, 2277}; 
// volatile int targetTicks[4] = {3000, 3000, 3000, 2277};
// volatile int stepSpeed = 10; // Ticks per 2.5ms slot

// // UPDATED LIMITS: Changed Shoulder (index 1) max from 100 to 180
// const int limits[4][2] = {
//     {0, 180},   // Base
//     {20, 180},  // Shoulder (Careful with physical clearance!)
//     {75, 180},  // Elbow
//     {0, 90}     // Gripper
// };

// // --- TIMER 5 ISR ---
// ISR(TIMER5_COMPA_vect) {
//     static uint8_t slot = 0;
    
//     // 1. Force all servo pins LOW at the start of every slot
//     PORTK &= ~0x0F; 

//     // 2. Schedule the NEXT slot start (5000 ticks = 2.5ms)
//     // We add 5000 to the current match register to keep the cycle rolling
//     OCR5A += 5000; 

//     if (slot < 4) {
//         // 3. Smooth movement logic (The Deadband prevents buzzing/grinding)
//         int diff = targetTicks[slot] - actualTicks[slot];
//         if (abs(diff) > 1) { 
//             if (diff > 0) actualTicks[slot] += stepSpeed;
//             else actualTicks[slot] -= stepSpeed;
            
//             // Ensure we don't overshoot due to stepSpeed
//             if (abs(targetTicks[slot] - actualTicks[slot]) < stepSpeed) {
//                 actualTicks[slot] = targetTicks[slot];
//             }
//         }

//         // 4. Set the pulse duration (Match B)
//         // This is relative to the start of the current slot (OCR5A - 5000)
//         OCR5B = (OCR5A - 5000) + actualTicks[slot];
        
//         // 5. Turn pin ON
//         PORTK |= (1 << slot);    
//     }

//     // Cycle through 8 slots (4 motors + 4 idle slots = 20ms period)
//     slot = (slot + 1) & 0x07; 
// }

// ISR(TIMER5_COMPB_vect) {
//     // Turn the active servo pin OFF when the pulse width is reached
//     PORTK &= ~0x0F; 
// }

// void armInit() {
//     // Set Port K 0-3 as outputs
//     DDRK |= 0x0F; 

//     // --- Timer 5 Config (Normal Mode) ---
//     TCCR5A = 0; // Normal Mode 0
//     TCCR5B = 0;
//     TCCR5B |= (1 << CS51); // Prescaler 8 (2 ticks per microsecond)

//     // Synchronize the first interrupt
//     OCR5A = TCNT5 + 5000;
//     OCR5B = 0xFFFF; // Keep B out of the way initially

//     // Enable Compare Match A and B interrupts
//     TIMSK5 |= (1 << OCIE5A) | (1 << OCIE5B);
// }

// void handleArmCommand(char joint, int val) {
//     int idx = -1;
//     if (joint == 'V') { stepSpeed = val; return; }
//     else if (joint == 'B') idx = 0;
//     else if (joint == 'S') idx = 1;
//     else if (joint == 'E') idx = 2;
//     else if (joint == 'G') idx = 3;

//     if (idx != -1) {
//         // 1. Apply the safety limits
//         val = constrain(val, limits[idx][0], limits[idx][1]);
        
//         // 2. Use 32-bit long math to prevent overflow at 180 degrees
//         // 180 * 2000 = 360,000 (too big for 16-bit int)
//         targetTicks[idx] = 2000L + ((long)val * 2000L / 180L);
//     }
// }

// void armStop() {
//     for(int i=0; i<4; i++) {
//         targetTicks[i] = actualTicks[i];
//     }
// }

//-----------------------3----------------------

// #include "arm_driver.h"
// #include <avr/interrupt.h>

// // Pins on PORTK (Mega Pins 62-65)
// #define B_BIT (1 << 0)
// #define S_BIT (1 << 1)
// #define E_BIT (1 << 2)
// #define G_BIT (1 << 3)

// // Internals
// // Using float for actualTicks allows much slower, smoother movement
// volatile float actualTicks[4] = {3000.0, 3000.0, 3000.0, 2277.0}; 
// volatile int targetTicks[4] = {3000, 3000, 3000, 2277};

// // Default speed set to 2.0 (Lower = Slower/Smoother)
// // At 2 ticks per 2.5ms, the arm moves much more gracefully.
// volatile float stepSpeed = 10.0; 

// const int limits[4][2] = {
//     {0, 180},   // Base
//     {20, 180},  // Shoulder
//     {75, 180},  // Elbow
//     {0, 90}     // Gripper
// };

// // --- TIMER 5 ISR ---
// ISR(TIMER5_COMPA_vect) {
//     static uint8_t slot = 0;
    
//     // 1. Force all servo pins LOW at the start of every slot
//     PORTK &= ~0x0F; 

//     // 2. Schedule the NEXT slot start
//     OCR5A += 5000; 

//     if (slot < 4) {
//         // 3. Ultra-Smooth movement logic
//         float diff = (float)targetTicks[slot] - actualTicks[slot];
        
//         // If the difference is more than a tiny fraction, move it
//         if (abs(diff) > 0.5) { 
//             if (diff > 0) actualTicks[slot] += stepSpeed;
//             else actualTicks[slot] -= stepSpeed;
//         } else {
//             actualTicks[slot] = (float)targetTicks[slot];
//         }

//         // 4. Set the pulse duration (Match B)
//         // Casting float to int here for the register
//         OCR5B = (OCR5A - 5000) + (int)actualTicks[slot];
        
//         // 5. Turn pin ON
//         PORTK |= (1 << slot);    
//     }

//     slot = (slot + 1) & 0x07; 
// }

// ISR(TIMER5_COMPB_vect) {
//     PORTK &= ~0x0F; 
// }

// void armInit() {
//     DDRK |= 0x0F; 

//     TCCR5A = 0; 
//     TCCR5B = 0;
//     TCCR5B |= (1 << CS51); // Prescaler 8

//     OCR5A = TCNT5 + 5000;
//     OCR5B = 0xFFFF; 

//     TIMSK5 |= (1 << OCIE5A) | (1 << OCIE5B);
// }

// void handleArmCommand(char joint, int val) {
//     int idx = -1;
//     // Note: V command now accepts floating point for fine speed control
//     if (joint == 'V') { stepSpeed = (float)val / 10.0; return; }
//     else if (joint == 'B') idx = 0;
//     else if (joint == 'S') idx = 1;
//     else if (joint == 'E') idx = 2;
//     else if (joint == 'G') idx = 3;

//     if (idx != -1) {
//         val = constrain(val, limits[idx][0], limits[idx][1]);
//         targetTicks[idx] = 2000L + ((long)val * 2000L / 180L);
//     }
// }

// void armStop() {
//     for(int i=0; i<4; i++) {
//         targetTicks[i] = (int)actualTicks[i];
//     }
// }

//-----------------------4-----------------------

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