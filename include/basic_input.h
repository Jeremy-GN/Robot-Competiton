#ifndef basic_input_h
#define basic_input_h

// Pins for the buttons, switches and potentiometer on shield
#define BTN_DOWN 5
#define BTN_RIGHT 6
#define BTN_UP 7
#define BTN_CENTER 8
#define BTN_LEFT 9
#define SW1 8
#define SW2 9
#define SW3 10
#define SW4 11
#define POT_PIN 2

void BTN_Init(void);
void SW_Init(void);
void POT_Init(void);

#endif