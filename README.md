LINK TO OUR WORKING GITHUB REPOSITORY WITH ALL SOFTWARE, MECHANICAL, AND ELECTRICAL FILES: https://github.com/ichasepigeons/partiB-IDP-M209

# M209 robot software

The competition controller runs on a Raspberry Pi Pico under MicroPython. `main.py` is the program entry point. `robot.py` contains the `Robot` class and the hardware interfaces for motion, ranging, magnetic polarity detection, and signals. [Program source](main.py) · [Robot and hardware source](robot.py)

## Program entry point

1. **Startup.** `main.py` starts toggling the yellow LED (GP26) every 100 ms, then creates `Robot(initial_heading=0)` with its heading set to north. The constructor initialises the hardware and calibrates the Hall sensor. Once it returns, the script stops the startup timer and turns the LED off.
2. **Start button.** GP11 is held high (`1`) by its internal pull-up and goes low (`0`) when the button connects it to ground. With yellow on, `wait_for_press()` first calls `wait_for_release()` to wait out any held press. Both helpers poll every 10 ms while waiting and pause for 50 ms once they read the target level. After detecting a press, the script turns yellow off, waits for release again, and registers `reset_irq` on `Pin.IRQ_FALLING` before calling `main()`.
3. **Competition run.** `main()` sets both drive motor PWM outputs to zero, starts yellow blinking with a 500 ms toggle interval, and calls `robot.competition_2()`, the top-rack-first route used in the final competition. When the routine returns, `main()` turns yellow off and sets both motor outputs to zero again. The program then waits for a reset.
4. **Stop and reset.** Once the interrupt is armed, a later press takes GP11 from `1` to `0` and invokes `reset_irq()` during or after the run. The handler calls `robot.brake()` to zero both drive motor PWM outputs and `robot.idle()` to park the gripper and lift. After the servos settle, it waits two more seconds and calls `machine.reset()`. The Pico restarts and waits for a new start press.

To use the alternate route, replace `robot.competition_2()` inside `main()` with `robot.competition_1()`, which starts at lower rack B. To debug, replace the competition_2() call in main.py with the relevant component function. [Procedure call](main.py#L55)

## Robot class

An instance of `Robot` wraps all internal states and logic for the physical robot. The class contains component motion functions (such as turns and grabs) and uses them to build up larger functions (such as search_rack) that are then sequentially executed during the competition. The instance of `Robot` also initializes the hardware classes using the correct pin numbers.

### Pin numbers

| Function | GPIO |
| --- | --- |
| Middle line trackers (left / right) | GP16 / GP19 |
| Edge line trackers (left / right) | GP17 / GP20 |
| Left motor direction / PWM | GP4 / GP5 |
| Right motor direction / PWM | GP7 / GP6 |
| Lift / gripper servo PWM (`SERVO1` / `SERVO2`) | GP15 / GP13 |
| VL53L0X distance sensor SDA / SCL (`I2C0`, 100 kHz) | GP8 / GP9 |
| Red / yellow / green LEDs | GP22 / GP26 / GP27 |
| Infrared receiver | GP14 |
| Hall sensor analogue input | GP28 |

These are GPIO numbers, NOT the numbers shown on PicoBot; convert them appropriately. Tracker inputs use pull-ups, and the Hall sensor uses a 3.3 V ADC reference.

### Functions 

| Interface | Behaviour |
| --- | --- |
| `Robot(initial_heading=EAST)` | Initialises hardware classes. Sets the heading and route-state dictionaries, then calibrates the Hall sensor; keep magnets away during startup calibration. |
| `_follow_line_step(speed, k_p)` | Applies proportional steering: the difference between the middle-left and middle-right tracker readings adjusts the left and right motor speeds. |
| `turn_left()` | Rotates the robot counterclockwise until the middle-right sensor re-finds the line. |
| `turn_right()` | Rotates the robot clockwise until the middle-left sensor re-finds the line. |
| `turn_around_c()` | Performs a clockwise 180° turn using the edge and middle sensors, then brakes. |
| `turn_around_cc()` | Performs a counterclockwise 180° turn using the opposite-side sensors, then brakes. |
| `turn_around(direction=1)` | Uses `turn_around_c()` for `direction=1` or `turn_around_cc()` for `direction=-1`. |
| `turn(side, clear_junction=True)` | Calls `turn_right()` for side `1` or `turn_left()` for side `-1`, then optionally moves forward until the edge sensors clear the junction. |
| `follow_line_for(duration_ms, brake=False, speed=FORWARD_SPEED)` | Uses proportional line following for the requested duration. |
| `follow_line_until_edge(side)` | Follows the line until the left edge sensor (`-1`), right edge sensor (`1`), or either edge sensor (`0`) is on white. |
| `brake()` | Sets both drive motor duties to zero. |
| `reverse_for(duration_ms, brake=False)` | Drives both motors in reverse at `REVERSE_SPEED` for the requested duration. |
| `reverse_until_junction(brake=False)` | Reverses until either edge sensor sees the junction. |
| `sniff(bottom_floor=True)` | Brakes, lowers and closes the grabber to detect a box, reads the Hall sensor, raises the grabber to a waiting height and returns polarity `+1`, `-1`, or `0`. |
| `pickup(bottom_floor=True)` | Moves the servos through the lower or upper rack pickup sequence and reverses briefly for bottom-rack clearance. |
| `putdown()` | Lowers the lifter, opens the pincher to release the box and restores the lifter to a raised position. |
| `idle()` | Moves the pincher open and the lifter to the idle height. |
| `slow_approach(target_dist=100, speed=40, timeout=1000)` | Follows line until close enough or the timeout expires. |
| `handle_leds(polarity)` | Lights red for north polarity (`+1`), green for south polarity (`-1`) and clears red and green for zero polarity (`0`) after dropoff. |
| `search_bottom_rack(side)` | Searches the six bottom-rack positions for the requested side (`+1` for rack A, `-1` for rack B), sniffs and picks up a detected box, then returns the detected polarity. |
| `top_shelf_sequence(side)` | Approaches a top-rack position, checks for a box, and sniffs and picks up the box if present. |
| `search_top_rack()` | Searches the top rack in the standard right-then-left order and returns the detected box polarity. |
| `search_top_rack_side(side)` | Searches the top rack in reverse, focusing on the side not cleared by previous top search. |
| `deposit_sequence()` | Aligns with delivery bay and puts box down, then reverses until junction ready to turn. |
| `deliver_box(start_pos, polarity, proceed=False)` | Routes from the start position, bottom rack or top floor to the delivery bay for the detected polarity. `proceed=True` continues towards a rack instead of returning to the starting box. |
| `go_to_rack(end_pos)` | Drives to rack A (`+1`), rack B (`-1`) or the top rack (`0`) from the starting route position. The top route waits for the traffic light through `IRSensor`. |
| `competition_1()` | Runs the alternate bottom-rack-then-top-rack competition sequence; resets route state, searches both bottom racks, then searches both top-rack sides while time remains. |
| `competition_2()` | Runs the final faster competition sequence: prioritises the top rack, uses detected polarity and rack-cleared state to choose later bottom/top searches, and performs a final top floor search if time permits. |
| `read_distance(t_window)` | Returns the average of distance samples collected for at least `t_window` milliseconds. |

### State variables

- **`bayFull`.** A dictionary keyed by polarity (`+1` for the north bays beside rack A, `-1` for the south bays beside rack B) that records whether the first bay for that polarity has been used. It is a dictionary so that the magnet polarity can be passed as an argument; the second bay is not tracked because only two boxes of each polarity are available.
- **`rackCleared`.** A dictionary keyed by lower-rack side (`+1` for rack A, `-1` for rack B) that records whether each rack has been searched. 
- **`topClearedSide`.** Stores the side of the last successful upper-rack pickup: `+1` for rack A (left), `-1` for rack B (right), or `0` before an upper-rack side is cleared. The opposite-side search uses `-topClearedSide` and works back from the far end.
- **`heading`.** Stores the direction that the robot is currently facing. `0` corresponds to NORTH (forwards when viewing traffic light), `1` corresponds to EAST, etc. Currently unused in code but useful for debugging or future additions. 


## Hardware classes and methods

Pin numbers in this section are the GPIO assignments in the final competition.

### Servo

`Servo` sends position commands to the lift and gripper servos over 50 Hz pulse-width modulation (PWM). The lift uses GP15 and the gripper uses GP13.

| Interface | Behaviour |
| --- | --- |
| `Servo(ServoPin)` | Opens the PWM output and sets its frequency to 50 Hz. |
| `set_angle(angle)` | Clamps the commanded angle to 0–90° and converts it to a 16-bit duty value using the class's linear angle-to-duty mapping. Clamping is strongly recommended as overturning the servos are likely to break the chassis|

### Motor

Each `Motor` controls one drive wheel through a direction pin and a 1 kHz PWM output. The left motor uses GP4 for direction and GP5 for PWM. The right motor uses GP7 for direction and GP6 for PWM. The `speed` parameter is a requested duty percentage clamped to 0–100%.

| Interface | Behaviour |
| --- | --- |
| `Motor(dirPin, PWMPin)` | Configures the direction and PWM outputs and starts with zero duty. |
| `Forward(speed=100)` | Sets the direction pin low and applies the requested duty. |
| `Reverse(speed=100)` | Sets the direction pin high and applies the requested duty. |
| `off()` | Sets the PWM duty to zero. |

### DistanceSensor

`DistanceSensor` wraps the VL53L0X time-of-flight driver and returns distances in millimetres. The competition configuration uses I²C0 at 100 kHz with SDA on GP8, SCL on GP9, and the sensor at address `0x29`. [VL53L0X driver](libs/VL53L0X/VL53L0X.py)

| Interface | Behaviour |
| --- | --- |
| `DistanceSensor(sda_pin, scl_pin, address=0x29, *, bus_id=0)` | Scans the bus for the configured address and applies the pre-range and final-range pulse settings. Raises `RuntimeError` if the address is absent or pulse-period calibration fails. |
| `start()` | Starts continuous ranging for repeated measurements. |
| `read()` | Returns the next range reading in millimetres. Triggers a single measurement if continuous ranging is idle. The driver can raise `TimeoutError` while waiting for the sensor. |
| `stop()` | Ends continuous ranging. |

### HallSensor

`HallSensor` classifies the difference between the current analogue reading and a magnet-free baseline. In the competition code, `+1` denotes north, `-1` denotes south, and `0` denotes no detected pole.

- **Hysteresis.** A new pole is detected when the magnitude of the signal deviation exceeds `threshold_on`. A lower `threshold_off` keeps the pole detected while the deviation has the same sign and its magnitude stays above that lower threshold. This reduces switching near the detection point.
- **Sampling.** `samples` sets the number of ADC readings per filtered result, and `sample_delay_ms` sets the delay between samples. The competition defaults are nine readings and a 3 ms delay. Increasing either setting makes each filtered read and the startup calibration take longer.
- **ADC input and scale.** `pin` selects the analogue input and defaults to GP28. `vref` sets the voltage-to-ADC-count conversion for both thresholds and defaults to 3.3 V.

| Interface | Behaviour |
| --- | --- |
| `HallSensor(...)` | Opens the configured ADC input, converts the voltage thresholds to ADC counts, and stores the sampling settings. |
| `read_filtered()` | Sorts one group of ADC samples and returns the middle value, or the upper middle value for an even sample count. |
| `calibrate()` | Gives the operator two seconds to remove magnets, then averages 30 filtered readings to establish the baseline and resets the stored polarity. Returns the baseline in ADC counts. |
| `read()` | Subtracts the baseline from a filtered reading and returns the resulting polarity code. Raises `RuntimeError` if calibration has yet to run. |
| `_classify(delta)` | Evaluates the change in ADC counts. It checks whether the previous pole still meets the retention threshold before testing for a pole at the detection threshold. |

### LEDController

`LEDController` drives the red polarity indicator on GP22, the yellow status indicator on GP26, and the green polarity indicator on GP27. The outputs default to active-high.

| Interface | Behaviour |
| --- | --- |
| `LEDController(active_high=True)` | Sets the active and inactive output levels and initialises all three LEDs to off. |
| `red_on()` and `red_off()` | Switch the red LED on or off. |
| `green_on()` and `green_off()` | Switch the green LED on or off. |
| `yellow_on()` and `yellow_off()` | Cancel blinking and set the yellow LED to the requested steady state. |
| `blink_yellow()` | Starts with yellow on, then toggles it every 500 ms for a one-second cycle. Repeated calls while blinking use the existing timer. |
| `show_polarity(polarity)` | Clears the red and green outputs, then lights red for `+1` or green for `-1`. A value of `0` leaves both off. |
| `all_off()` | Cancels yellow blinking and switches off all three LEDs. |
| `status()` | Returns the three GPIO levels, the active level, and whether yellow blinking is enabled. |
| `_stop_blink()` | Clears the blinking state and stops the timer when blinking is active. |
| `_toggle_yellow(timer)` | Handles a timer tick by toggling yellow while blinking is active. |

### IRSensor

`IRSensor` reads the traffic light through a digital infrared receiver on GP14. The receiver output stays high (`1`) while the light is red and drops low (`0`) when it turns green.

| Interface | Behaviour |
| --- | --- |
| `IRSensor(pin)` | Configures the receiver pin as a digital input with pull-up. |
| `wait_light(timeout_ms=10000)` | Waits up to `timeout_ms` for the red signal, then starts a fresh window of the same length to look for green. Returns `1` when it samples the green signal in the second window, or `0` if that window expires. |

If the signal stays low from the start, the first window runs to its timeout and the second accepts the low level immediately. This prevents a fault in IR sensor affecting the other tasks.
