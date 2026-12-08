/*
Author: J. Njuguna
CPEG222 Project 10 - IR Sensors, 11/19/26
NucleoF446ZE CMSIS STM32F4xx
Robot starts stopped, pressing the up button starts it, pressing the center button stops. The robot drives forward, turning to
stay on the line based on the readings from the IR sensors.
*/

#include "stm32f4xx.h"
#include "basic_input.h"
#include "IRSensors.h"
#include "SysClock180MHz.h"
#include "continuous_servo.h"
#include <stdint.h>
#include "OLED.h"
#include <stdio.h> // snprintf

char buffer[30]; // one row of OLED text

#define LED_PORT GPIOD // LED1 to LED8 are PD0 to PD7
#define LED1_PIN 0
#define LED2_PIN 1
#define LED4_PIN 3
#define LED5_PIN 4
#define LED7_PIN 6
#define LED8_PIN 7

// above the threshold = the sensor sees black and LED turns on, below the threshold = the sensor sees white and LED turns off
#define THRESH_IR1 1894
#define THRESH_IR2 1839
#define THRESH_IR3 1847
#define THRESH_IR4 1900
#define THRESH_IR5 1872

// Servo Feedback Configs
#define FB1_PIN 13
#define FB3_PIN 9
#define DUTY_MIN 29
#define DUTY_MAX 971
#define RPM_WINDOW_MS 20U
#define FEEDBACK_TIMEOUT_MS 300U
#define SERVO_NEUTRAL_US 1500
#define SERVO_MIN_US 1280
#define SERVO_MAX_US 1720
#define SERVO_MAX_OFFSET_US 220
#define SERVO_MAX_STEP_US 20
#define SPEED_KP_NUMERATOR 5.5
#define SPEED_KP_DENOMINATOR 4
#define SPEED_KI_DIVISOR 270
#define SPEED_INTEGRAL_LIMIT 20000
#define SPEED_KD_MULTIPLIER 0.8

volatile uint32_t systick_ms = 0;
volatile uint8_t target = 0;
volatile int32_t angle_l = 0;
volatile int32_t angle_r = 0;
volatile uint32_t feedback_l_ms = 0;
volatile uint32_t feedback_r_ms = 0;
volatile uint8_t feedback_l_valid = 0;
volatile uint8_t feedback_r_valid = 0;
volatile int32_t rpm_l = 0;
volatile int32_t rpm_r = 0;
volatile uint8_t start = 0; // 0: stop, 1: on
volatile uint8_t gap_recovery_state = 0; // 0=idle, 1=backing, 2=aligning, 3=searching
uint8_t online = 0;
uint8_t crossed = 0;
uint8_t leds_on = 0;
uint8_t state = 0;
volatile int weighted_position = 0;
int32_t prev_error = 0;


int weight_position(int sen1, int sen2, int sen3, int sen4, int sen5){
    int position = 0;
    position += sen1 * 2000;
    position += sen2 * 1500;
    position += sen4 * -1500;
    position += sen5 * -2000; 
    int total = sen1 + sen2 + sen3 + sen4 + sen5;
    if (total == 0) {
        return 0;
    }
    position /= total;
    return position;
}


void delay_ms(volatile uint32_t count) { // simple delay in ms
    count = count * 45000; // about 1 ms per count at 180 MHz
    while (count--) {
    }
}


void TIM1_CC_IRQHandler(void) {
    if (TIM1->SR & TIM_SR_CC1IF){ // an edge was detected on CH 1
        static uint16_t prevRise = 0; // time of the most recent rising edge
        static uint8_t haveRise = 0;
        static uint16_t lastCycle = 0; // length of last cycle
        uint16_t t = TIM1->CCR1; // edge time in ticks, reading it clears the flag
        if (GPIOE->IDR & (1 << FB3_PIN)){ // Rising edge
            if (haveRise) {
                lastCycle = t - prevRise;
            }
            prevRise = t;
            haveRise = 1;
        } else if (haveRise) { // Falling edge
            uint16_t high = t - prevRise;
            int32_t duty = 0; 
            if (lastCycle > 1000 && lastCycle < 1200) {     // skip a bad cycle (nominal is 1099 us)
                duty = ((int32_t)high * 1000) / lastCycle; // DUTY CYCLE = high time / cycle time.
                if (duty < DUTY_MIN) {
                    duty = DUTY_MIN;
                } else if (duty > DUTY_MAX) {
                    duty = DUTY_MAX;
                }
                // ANGLE: the servo sends 2.9 % duty at 0 degrees and 97.1 % at 360 degrees, so the duty cycle maps linearly onto the angle.
                angle_r = ((duty - DUTY_MIN) * 3599) / (DUTY_MAX - DUTY_MIN);
                feedback_r_ms = systick_ms;
                feedback_r_valid = 1;
            }
        }
    } if (TIM1->SR & TIM_SR_CC3IF){
        static uint16_t prevRise = 0; // time of the most recent rising edge
        static uint8_t haveRise = 0;
        static uint16_t lastCycle = 0; // length of last cycle
        uint16_t t = TIM1->CCR3; // edge time in ticks, reading it clears the flag
        if (GPIOE->IDR & (1 << FB1_PIN)){ // Rising edge
            if (haveRise) {
                lastCycle = t - prevRise;
            }
            prevRise = t;
            haveRise = 1;
        } else if (haveRise) { // Falling edge
            uint16_t high = t - prevRise;
            int32_t duty = 0; 
            if (lastCycle > 1000 && lastCycle < 1200) {     // skip a bad cycle (nominal is 1099 us)
                duty = ((int32_t)high * 1000) / lastCycle; // DUTY CYCLE = high time / cycle time.
                if (duty < DUTY_MIN) {
                    duty = DUTY_MIN;
                } else if (duty > DUTY_MAX) {
                    duty = DUTY_MAX;
                }
                // ANGLE: the servo sends 2.9 % duty at 0 degrees and 97.1 % at 360 degrees, so the duty cycle maps linearly onto the angle.
                angle_l = ((duty - DUTY_MIN) * 3599) / (DUTY_MAX - DUTY_MIN);
                feedback_l_ms = systick_ms;
                feedback_l_valid = 1;
            }
        }
    }
}


static int32_t measure_rpm(int32_t angle, int32_t *previous_angle, uint8_t *have_previous, uint32_t elapsed_ms) {
    if (!*have_previous) {
        *previous_angle = angle;
        *have_previous = 1;
        return 0;
    }

    int32_t delta = angle - *previous_angle;
    *previous_angle = angle;
    if (delta > 1800) {
        delta -= 3600;
    } else if (delta < -1800) {
        delta += 3600;
    }
    if (delta < 0) {
        delta = -delta;
    }

    return (delta * 50) / (3 * (int32_t)elapsed_ms);
}


static uint16_t speed_controller(int16_t signed_target_rpm, int32_t measured_rpm, uint8_t feedback_ok, uint16_t current_pulse,
                                int8_t motor_polarity, uint32_t elapsed_ms, int32_t *integral) {
    
    if (signed_target_rpm == 0 || !feedback_ok) {
        *integral = 0;
        return SERVO_NEUTRAL_US;
    }

    
    int8_t direction = (signed_target_rpm > 0) ? 1 : -1;
    int32_t target_rpm = (signed_target_rpm > 0) ? signed_target_rpm : -signed_target_rpm;
    int32_t error = target_rpm - measured_rpm;
    int32_t candidate_integral = *integral + error * (int32_t)elapsed_ms;
    if (candidate_integral > SPEED_INTEGRAL_LIMIT) {
        candidate_integral = SPEED_INTEGRAL_LIMIT;
    } else if (candidate_integral < -SPEED_INTEGRAL_LIMIT) {
        candidate_integral = -SPEED_INTEGRAL_LIMIT;
    }

    int32_t candidate_derivative = 1;
    if (prev_error != 0){
        candidate_derivative = (error - prev_error);
        if (candidate_derivative < 1){
            candidate_derivative = 1;
        }
    }
    prev_error = error;

    int32_t effort = (SPEED_KP_NUMERATOR * error) / SPEED_KP_DENOMINATOR
                   + candidate_integral / SPEED_KI_DIVISOR
                   + candidate_derivative * SPEED_KD_MULTIPLIER;
    if (!((effort > SERVO_MAX_OFFSET_US && error > 0) ||
          (effort < 0 && error < 0))) {
        *integral = candidate_integral;
    } else {
        effort = (SPEED_KP_NUMERATOR * error) / SPEED_KP_DENOMINATOR
               + *integral / SPEED_KI_DIVISOR
               + candidate_derivative * SPEED_KD_MULTIPLIER;
    }

    if (effort < 0) {
        effort = 0;
    } else if (effort > SERVO_MAX_OFFSET_US) {
        effort = SERVO_MAX_OFFSET_US;
    }

    int32_t pulse = SERVO_NEUTRAL_US
                  + (int32_t)motor_polarity * direction * effort;
    if (pulse < SERVO_MIN_US) {
        pulse = SERVO_MIN_US;
    } else if (pulse > SERVO_MAX_US) {
        pulse = SERVO_MAX_US;
    }

    int32_t pulse_change = pulse - current_pulse;
    if (pulse_change > SERVO_MAX_STEP_US) {
        pulse = current_pulse + SERVO_MAX_STEP_US;
    } else if (pulse_change < -SERVO_MAX_STEP_US) {
        pulse = current_pulse - SERVO_MAX_STEP_US;
    }
    return (uint16_t)pulse;
}

static void update_control(uint32_t now_ms, uint32_t elapsed_ms) {
    target = 15;

    static int32_t previous_angle_l = 0;
    static int32_t previous_angle_r = 0;
    static uint8_t have_previous_l = 0;
    static uint8_t have_previous_r = 0;
    static int32_t integral_l = 0;
    static int32_t integral_r = 0;

    uint8_t feedback_ok_l = feedback_l_valid && (uint32_t)(now_ms - feedback_l_ms) <= FEEDBACK_TIMEOUT_MS;
    uint8_t feedback_ok_r = feedback_r_valid && (uint32_t)(now_ms - feedback_r_ms) <= FEEDBACK_TIMEOUT_MS;
    rpm_l = 0;
    rpm_r = 0;
    if (feedback_ok_l) {
        rpm_l = measure_rpm(angle_l, &previous_angle_l, &have_previous_l, elapsed_ms);
    } else {
        have_previous_l = 0;
    }
    if (feedback_ok_r) {
        rpm_r = measure_rpm(angle_r, &previous_angle_r, &have_previous_r, elapsed_ms);
    } else {
        have_previous_r = 0;
    }

    static int16_t left_target = 0;
    static int16_t right_target = 0;

    float multiplier = 3 * (1620 + weighted_position)/1620.0;

    switch (state) {
        case 1: right_target = target * 3; left_target = target * 3; break; // forward
        case 2: left_target = multiplier * target; right_target = (1/(multiplier * 1.9)) * target; break; // right turn
        case 3: left_target = (1/(multiplier * 1.9)) * target; right_target = multiplier * target; break; // left turn
        case 4: left_target = 1.25 * target; right_target = -(int8_t)target; break; // tank turn right
        case 5: right_target = 1.25 * target; left_target = -(int8_t)target; break; // tank turn left
        case 6: left_target = 2.4 * target; right_target = -(int8_t)target * 1.40; break; // tank turn right
        case 7: right_target = 2.4 * target; left_target = -(int8_t)target * 1.40; break; // tank turn left
        //case 8: left_target = -(int8_t)target; right_target = -(int8_t)target; break; // reverse
        default: break; // stop
    }

    // Existing forward commands use CH1 above neutral and CH3 below neutral.
    TIM4->CCR1 = speed_controller(left_target, rpm_l, feedback_ok_l,
                                  (uint16_t)TIM4->CCR1, 1, elapsed_ms, &integral_l);
    TIM4->CCR3 = speed_controller(right_target, rpm_r, feedback_ok_r,
                                  (uint16_t)TIM4->CCR3, -1, elapsed_ms, &integral_r);
}


void EXTI9_5_IRQHandler(void){
    if (EXTI->PR & (1 << BTN_CENTER)){
        start = 0;
        state = 0;
        gap_recovery_state = 0;
        EXTI->PR = (1 << BTN_CENTER); //Clear pending button flag
    } else if (EXTI->PR & (1 << BTN_UP)){
        start = 1;
        state = 3;
        gap_recovery_state = 0;
        online = 0;
        EXTI->PR = (1 << BTN_UP); //Clear pending button flag
    } else {
        EXTI->PR = (1 << 5); //Clear pending button flag
        EXTI->PR = (1 << 6); //Clear pending button flag
        EXTI->PR = (1 << 9); //Clear pending button flag
    }
}


void SysTick_Handler(void) {
    systick_ms++;
}


int main(void) {
    SystemClock_Config();
    SystemCoreClockUpdate();
    PWM_Init();
    Capture_Init();
    BTN_Init();
    ADC3_Init_Specific_Pins(); // IR pins and ADC3
    OLED_Init();
    SysTick_Config(180000);

    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN; // Enable system configuration clock
    RCC->APB1ENR |= RCC_APB1ENR_TIM5EN; // Enable clock for TIM5

    // LEDs, PD0 to PD7 as outputs
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
    LED_PORT->MODER &= ~(0xFFFF << (LED1_PIN * 2)); // clear the mode bits
    LED_PORT->MODER |= (0x5555 << (LED1_PIN * 2));  // 01 = output

    uint32_t last_control_ms = systick_ms;
    uint32_t start_ms = systick_ms;

    while (1) {
        Read_ADC3_Channels(); // read the sensors
        weighted_position = weight_position(IRSensor1 - 167, IRSensor2 - 169, IRSensor3 - 165, IRSensor4 - 171, IRSensor5 - 225);

        snprintf(buffer, sizeof(buffer), "WP: %d    ", weighted_position);
        OLED_Print(0, 0, buffer);
        snprintf(buffer, sizeof(buffer), "Lines Crossed: %d    ", crossed);
        OLED_Print(1, 0, buffer);

        leds_on = 0;
        // IR1 -> LED1
        if (IRSensor1 > THRESH_IR1) {
            LED_PORT->BSRR = (1U << LED1_PIN);
            leds_on++;
        } else {
            LED_PORT->BSRR = (1U << (LED1_PIN + 16U));
        }
        // IR2 -> LED2
        if (IRSensor2 > THRESH_IR2) {
            LED_PORT->BSRR = (1U << LED2_PIN);
            leds_on++;
        } else {
            LED_PORT->BSRR = (1U << (LED2_PIN + 16U));
        }
        // IR3 -> LED4 and LED5
        if (IRSensor3 > THRESH_IR3) {
            LED_PORT->BSRR = (1U << LED4_PIN) | (1U << LED5_PIN);
            leds_on++;
        } else {
            LED_PORT->BSRR = (1U << (LED4_PIN + 16U)) | (1U << (LED5_PIN + 16U));
        }
        // IR4 -> LED7
        if (IRSensor4 > THRESH_IR4) {
            LED_PORT->BSRR = (1U << LED7_PIN);
            leds_on++;
        } else {
            LED_PORT->BSRR = (1U << (LED7_PIN + 16U));
        }
        // IR5 -> LED8
        if (IRSensor5 > THRESH_IR5) {
            LED_PORT->BSRR = (1U << LED8_PIN);
            leds_on++;
        } else {
            LED_PORT->BSRR = (1U << (LED8_PIN + 16U));
        }

        if (start == 1){
            if (leds_on == 5){
                int32_t now_ms = systick_ms;
                uint32_t elapsed_ms = now_ms - last_control_ms;
                if (online == 0) {
                    online = 1;
                    crossed++;
                    if (crossed == 2){
                        TIM4->CCR3 = 1500;
                        TIM4->CCR1 = 1500;
                        while(1){}
                    }
                    state = 1;
                    update_control(now_ms, elapsed_ms);
                    delay_ms(10);
                }
            } else {
                online = 0;
                uint32_t now_ms = systick_ms;
                uint32_t elapsed_ms = now_ms - last_control_ms;
                if (leds_on == 0){
                    if (now_ms - start_ms < 110000){
                        TIM4->CCR3 = 1570;
                        TIM4->CCR1 = 1460;
                    } else {
                        if (gap_recovery_state == 0) {
                            gap_recovery_state = 1;
                        }
                        if (gap_recovery_state == 1 || gap_recovery_state == 2) {
                            TIM4->CCR3 = 1570;
                            TIM4->CCR1 = 1460;
                        } else {
                            TIM4->CCR3 = 1470;
                            TIM4->CCR1 = 1560;
                        }
                    }
                } else {
                    if (gap_recovery_state == 1) {
                        gap_recovery_state = 2;
                    }
                    if (gap_recovery_state == 2 &&
                        weighted_position > -300 && weighted_position < 300) {
                        gap_recovery_state = 3;
                    }
                    if (weighted_position < 400 && weighted_position > -400){
                        state = 1;
                        if (elapsed_ms >= RPM_WINDOW_MS) {
                            last_control_ms = now_ms;
                            update_control(now_ms, elapsed_ms);
                        }
                    } else if (weighted_position >= 400 && weighted_position < 800){
                        state = 2;
                        if (elapsed_ms >= RPM_WINDOW_MS) {
                            last_control_ms = now_ms;
                            update_control(now_ms, elapsed_ms);
                        }
                    } else if (weighted_position <= -400 && weighted_position > -800){
                        state = 3;
                        if (elapsed_ms >= RPM_WINDOW_MS) {
                            last_control_ms = now_ms;
                            update_control(now_ms, elapsed_ms);
                        }
                    } else if (weighted_position >= 800 && weighted_position < 1380){
                        state = 4;
                        if (elapsed_ms >= RPM_WINDOW_MS) {
                            last_control_ms = now_ms;
                            update_control(now_ms, elapsed_ms);
                        }
                    } else if (weighted_position <= -800 && weighted_position > -1380){
                        state = 5;
                        if (elapsed_ms >= RPM_WINDOW_MS) {
                            last_control_ms = now_ms;
                            update_control(now_ms, elapsed_ms);
                        }
                    } else if (weighted_position >= 1380){
                        state = 6;
                        if (elapsed_ms >= RPM_WINDOW_MS) {
                            last_control_ms = now_ms;
                            update_control(now_ms, elapsed_ms);
                        }
                    } else if (weighted_position <= -1380){
                        state = 7;
                        if (elapsed_ms >= RPM_WINDOW_MS) {
                            last_control_ms = now_ms;
                            update_control(now_ms, elapsed_ms);
                        }
                    }
                }
            } 
        } else if (start == 0){
                TIM4->CCR3 = 1500;
                TIM4->CCR1 = 1500;
        }
    } 
    return 0;
}
