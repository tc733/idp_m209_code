from robot import Robot
import time
import machine
from machine import Pin, Timer

BUTTON_PIN = 11
LED_PIN = 26
DEBOUNCE_MS = 50

led = Pin(LED_PIN, Pin.OUT, value=0)
led_timer = Timer()


def led_blink(period_ms):
    led_timer.init(period=period_ms, mode=Timer.PERIODIC, callback=lambda t: led.toggle())


def led_off():
    led_timer.deinit()
    led.value(0)


led_blink(100)  # Robot() calibrates the hall sensor
robot = Robot(initial_heading=0)
led_off()
button = Pin(BUTTON_PIN, Pin.IN, Pin.PULL_UP)  # Button to GND: pressed = 0


def wait_for_release():
    while button.value() == 0:
        time.sleep_ms(10)
    time.sleep_ms(DEBOUNCE_MS)


def wait_for_press():
    wait_for_release() 
    while button.value() == 1:
        time.sleep_ms(10)
    time.sleep_ms(DEBOUNCE_MS)


def reset_irq(pin):
    robot.brake() 
    robot.idle()
    print("stopped")
    time.sleep_ms(2000)
    machine.reset() 


def main():
    side = 1
    robot.brake()
    
    robot.led.blink_yellow()
    robot.competition_2()
    robot.led.yellow_off()

    robot.brake()

if __name__ == "__main__":
    print("press to start")
    robot.led.yellow_on()
    wait_for_press()
    robot.led.yellow_off()
    wait_for_release() 
    button.irq(trigger=Pin.IRQ_FALLING, handler=reset_irq)

    main()

    while True: 
        time.sleep_ms(100)
