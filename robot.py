import time
from machine import Pin, PWM, I2C, ADC, Timer
from libs.VL53L0X.VL53L0X import VL53L0X


### PIN NUMBERS
MOTOR1_DIR = 0
MOTOR1_PWM = 1
MOTOR2_DIR = 3
MOTOR2_PWM = 2
MOTOR3_DIR = 4
MOTOR3_PWM = 5
MOTOR4_DIR = 7
MOTOR4_PWM = 6

MID_LEFT = 16 
MID_RIGHT = 19 
EDGE_LEFT =  17 
EDGE_RIGHT = 20 

SERVO1 = 15 # Lifter, labelled J35 on Pico
SERVO2 = 13 # Pincher, labelled J36 on Pico

DISTANCE_I2C_ID = 0
DISTANCE_SDA = 8
DISTANCE_SCL = 9

RED_LED_PIN = 22
YELLOW_LED_PIN = 26
GREEN_LED_PIN = 27

IR_PIN = 14

HALL_PIN = 28

VREF = 3.3 
THRESHOLD_ON = 0.08 
THRESHOLD_OFF = 0.08 

SAMPLES = 9
SAMPLE_DELAY_MS = 3
LOOP_DELAY_MS = 10
###

FORWARD_SPEED = 100
REVERSE_SPEED = 50
ROTATION_SPEED = 100

ROTATION_ANGULAR_OFFSET = 0 # Time in miliseconds
SERVO_SETTLE_OFFSET = 500 # Time in miliseconds

NORTH = 0
EAST = 1
SOUTH = 2
WEST = 3

def read_tracker(tracker):
    raw = tracker.value()
    return raw

# Wraps all robot logic within a single class.
class Robot:
    def __init__(self, initial_heading=EAST):
        self.motorL = Motor(dirPin=MOTOR3_DIR, PWMPin=MOTOR3_PWM)
        self.motorR = Motor(dirPin=MOTOR4_DIR, PWMPin=MOTOR4_PWM)
        self.lifter = Servo(SERVO1)
        self.pincher = Servo(SERVO2)
        self.midL = Pin(MID_LEFT, Pin.IN, Pin.PULL_UP)
        self.midR = Pin(MID_RIGHT, Pin.IN, Pin.PULL_UP)
        self.edgeL = Pin(EDGE_LEFT, Pin.IN, Pin.PULL_UP)
        self.edgeR = Pin(EDGE_RIGHT, Pin.IN, Pin.PULL_UP)
        self.distSensor = DistanceSensor(DISTANCE_SDA, DISTANCE_SCL, bus_id=DISTANCE_I2C_ID)
        self.hallSensor = HallSensor()
        self.led = LEDController()
        self.irSensor = IRSensor(IR_PIN)
        self.heading = initial_heading # NORTH means forward when looking at traffic light
        self.rackCleared = {1: False, -1: False} # 1 = rack A, -1 = rack B, BOTTOM RACKS ONLY (for deposit -> search shortcut)
        self.bayFull = {1: False, -1: False} # Keeps track of whether the first bay is full or not. 
        # Bay 2 not tracked since there are 2 boxes of each polarity. 1 = north bay, -1 = south bay
        self.topClearedSide = 0 # 1 = rack A (ie left side), -1 = rack B (ie right side). 0 means didn't search top yet
        self.hallSensor.calibrate()

    def _follow_line_step(self, speed, k_p):

        u = k_p * (self.midL.value() - self.midR.value())

        self.motorL.Forward(speed - u)
        self.motorR.Forward(speed + u)

    def turn_left(self):
        # Avoid front sensors being falsely triggered by T-junction
        while self.midL.value() == 1 or self.midR.value() == 1:
            self.motorL.Reverse(ROTATION_SPEED)
            self.motorR.Forward(ROTATION_SPEED)

        # Perform rotation until both front sensors have seen the line
        while self.midR.value() == 0:
            self.motorL.Reverse(ROTATION_SPEED)
            self.motorR.Forward(ROTATION_SPEED)

        # Continue rotation for [ROTATION_ANGULAR_OFFSET] ms to ensure alignment
        time_start = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), time_start) < ROTATION_ANGULAR_OFFSET:
            self.motorL.Reverse(ROTATION_SPEED)
            self.motorR.Forward(ROTATION_SPEED)

        self.heading = (self.heading - 1) % 4 # zero (north) loops back to three (west)

    def turn_right(self):
        while self.midL.value() == 1 or self.midR.value() == 1:
            self.motorL.Forward(ROTATION_SPEED)
            self.motorR.Reverse(ROTATION_SPEED)
        print("All sensors black")    
        while self.midL.value() == 0:
            self.motorL.Forward(ROTATION_SPEED)
            self.motorR.Reverse(ROTATION_SPEED)
        print("Mid left on white")
        time_start = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), time_start) < ROTATION_ANGULAR_OFFSET:
            self.motorL.Forward(ROTATION_SPEED)
            self.motorR.Reverse(ROTATION_SPEED)
        print("Rotation complete")    

        self.heading = (self.heading + 1) % 4 # three (west) loops back down to zero (north)

    def turn_around_c(self): #clockwise
        time_start = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), time_start) < ROTATION_ANGULAR_OFFSET:
            self.motorL.Forward(ROTATION_SPEED)
            self.motorR.Reverse(ROTATION_SPEED)

        # Turn until at 90 degrees
        while self.edgeR.value() == 0:
            self.motorL.Forward(ROTATION_SPEED)
            self.motorR.Reverse(ROTATION_SPEED)
        while self.edgeR.value() == 1:
            self.motorL.Forward(ROTATION_SPEED)
            self.motorR.Reverse(ROTATION_SPEED)

        # Finish full 180 turn
        while self.midL.value() == 0:
            self.motorL.Forward(ROTATION_SPEED)
            self.motorR.Reverse(ROTATION_SPEED)

        time_start = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), time_start) < ROTATION_ANGULAR_OFFSET:
            self.motorL.Forward(ROTATION_SPEED)
            self.motorR.Reverse(ROTATION_SPEED)

        self.brake()

        self.heading = (self.heading + 2) % 4

    def turn_around_cc(self): #counterclockwise: sometimes needed to prevent collisions 
        time_start = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), time_start) < ROTATION_ANGULAR_OFFSET:
            self.motorL.Reverse(ROTATION_SPEED)
            self.motorR.Forward(ROTATION_SPEED)

        # Turn until at 90 degrees
        while self.edgeL.value() == 0:
            self.motorL.Reverse(ROTATION_SPEED)
            self.motorR.Forward(ROTATION_SPEED)
        while self.edgeL.value() == 1:
            self.motorL.Reverse(ROTATION_SPEED)
            self.motorR.Forward(ROTATION_SPEED)


        # Finish full 180 turn
        while self.midR.value() == 0:
            self.motorL.Reverse(ROTATION_SPEED)
            self.motorR.Forward(ROTATION_SPEED)

        time_start = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), time_start) < ROTATION_ANGULAR_OFFSET:
            self.motorL.Reverse(ROTATION_SPEED)
            self.motorR.Forward(ROTATION_SPEED)

        self.brake()

        self.heading = (self.heading + 2) % 4

    def turn_around(self, direction = 1): # 1 = clockwise, int argument useful for deriving turn direction from rack side
        if direction == 1:
            self.turn_around_c()
        elif direction == -1:
            self.turn_around_cc()


    def turn(self, side, clear_junction=True): # Useful when argument for side is a variable
        if side == 1:
            self.turn_right()
        elif side == -1:
            self.turn_left()

        # Move forward from junction so that it isn't double-counted
        if clear_junction: # Should only be false at the starting box 
            while self.edgeR.value() == 1 or self.edgeL.value() == 1:
                self._follow_line_step(ROTATION_SPEED, 0.3 * ROTATION_SPEED)

        self.brake()

    def follow_line_for(self, duration_ms, brake=False, speed=FORWARD_SPEED): # Ignores edge sensors, useful for clearing junctions
        time_start = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), time_start) < duration_ms:
                self._follow_line_step(speed, 0.3 * speed)
        if brake:
            self.motorL.off()
            self.motorR.off()

    def follow_line_until_edge(self, side): #-1 for left, 1 for right, 0 for either
        if side == -1:
            while self.edgeL.value() == 0:
                self._follow_line_step(FORWARD_SPEED, 0.3 * FORWARD_SPEED)
        elif side == 1:
            while self.edgeR.value() == 0:
                self._follow_line_step(FORWARD_SPEED, 0.3 * FORWARD_SPEED)
        elif side == 0:
            while self.edgeL.value() == 0 and self.edgeR.value() == 0: # When either sensor sees white, end function
                self._follow_line_step(FORWARD_SPEED, 0.3 * FORWARD_SPEED)
        else:
            raise ValueError("-1 for left, 1 for right, 0 for either")

    def brake(self):
        self.motorL.off()
        self.motorR.off()

    def reverse_for(self, duration_ms, brake=False): # Useful for calibrating offsets during box dropoff etc. 
        time_start = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), time_start) < duration_ms:
                self.motorL.Reverse(REVERSE_SPEED)
                self.motorR.Reverse(REVERSE_SPEED)
        if brake:
            self.motorL.off()
            self.motorR.off()

    def reverse_until_junction(self, brake=False): # No argument necessary, either side works
        while self.edgeL.value() == 0 and self.edgeR.value() == 0:
            self.motorL.Reverse(REVERSE_SPEED)
            self.motorR.Reverse(REVERSE_SPEED)
        if brake:
            self.motorL.off()
            self.motorR.off()

    # The only functions in Robot with access to Servo.set_angle() are the functions below.
    # Edit these with caution so that our robot doesn't snap in half again.
    # Lifter safe range: 0 - 80 deg, Pincher safe range: 0 - 40 deg (could change if gears are remounted)

    ######### BE VERY CAREFUL: SERVO FUNCTIONS BELOW ######### 

    def sniff(self, bottom_floor=True): # Lower grabber to box height and pinch to align hall sensor on tip of grabber
        self.brake() # Should always be still when sniffing
        self.pincher.set_angle(6)

        if bottom_floor: # Height of sensor must change to match height of box
            self.lifter.set_angle(35)
            time.sleep(SERVO_SETTLE_OFFSET/1000)
        else:
            self.lifter.set_angle(20)
            time.sleep(SERVO_SETTLE_OFFSET/1000)
            self.lifter.set_angle(0)
            time.sleep(SERVO_SETTLE_OFFSET/1000)


        time.sleep(0.5)
        result = self.hallSensor.read()
        print(result)
        self.brake()
        self.lifter.set_angle(10 + 30*bottom_floor) # 40 if bottom floor, 10 if top floor 
        return result # +1 for north pole, -1 for south pole, 0 if no box is found


    def pickup(self, bottom_floor=True): # Grabber must be in position set by idle() before this is called
        print("Picking up box")
        self.brake()
        if bottom_floor: # Compensate for height of rack
            self.lifter.set_angle(40)
        else:
            self.lifter.set_angle(25)
        time.sleep(SERVO_SETTLE_OFFSET / 1000)

        self.pincher.set_angle(13)
        time.sleep(SERVO_SETTLE_OFFSET / 1000)

        if bottom_floor:
            self.lifter.set_angle(45)
            time.sleep(SERVO_SETTLE_OFFSET / 1000)

        if bottom_floor==False: # Lifting too fast sometimes caused box to fall, so it is done incrementally
            self.lifter.set_angle(30)
            time.sleep(SERVO_SETTLE_OFFSET / 1000)
            self.lifter.set_angle(40)
            time.sleep(SERVO_SETTLE_OFFSET / 1000)

        if bottom_floor:
            self.reverse_for(500)

        self.lifter.set_angle(50)
        time.sleep(SERVO_SETTLE_OFFSET / 1000)
        self.lifter.set_angle(55)
        time.sleep(SERVO_SETTLE_OFFSET / 1000)
        self.lifter.set_angle(60)
        time.sleep(SERVO_SETTLE_OFFSET / 1000)

        print("Finished picking up box")


    def putdown(self): # Called at dropoff bay. 
        print("Putting down box")
        self.brake()

        self.lifter.set_angle(0)
        time.sleep(SERVO_SETTLE_OFFSET / 1000)

        self.pincher.set_angle(32) # Release box
        time.sleep(SERVO_SETTLE_OFFSET / 1000)

        self.lifter.set_angle(50)
        time.sleep(SERVO_SETTLE_OFFSET / 1000)
        print("Finished putting down box")


    def idle(self): # idle() should never be called in between pickup() and putdown() as this will drop the box
        print("Moving servos to idle position")
        self.pincher.set_angle(32)
        self.lifter.set_angle(50)
        time.sleep(SERVO_SETTLE_OFFSET / 1000)

    ######### BE VERY CAREFUL: SERVO FUNCTIONS ABOVE #########

    def slow_approach(self, target_dist=100, speed = 40, timeout = 1000): # Move forward at speed until target_dist is reached
        distance = self.read_distance(20) 
        time_start = time.ticks_ms() # 1 sec timeout prevents robot from going forward until collision on empty top racks
        while distance > target_dist and time.ticks_diff(time.ticks_ms(), time_start) < timeout: # type: ignore
                self._follow_line_step(speed, 0.3 * speed) 
                distance = self.read_distance(20) # Updated in 20 ms intervals
                print(distance)
        self.brake()

    def handle_leds(self, polarity): # Called during pickups and dropoffs. Useful when polarity is a variable
        if polarity == 1: # North pole
            self.led.red_on()
        elif polarity == -1: # South pole
            self.led.green_on()
        elif polarity == 0: # No magnetic box held
            self.led.red_off()
            self.led.green_off()

    def search_bottom_rack(self, side: int): # Start ON junction 1, end slightly after junction 1 with a box (hopefully)
        # assuming before first junction of rack area
        polarity = 0 
        rack = 0 # Rack counter increments and decrements as appropriate to track position
        while rack < 6 and polarity == 0: # Until box is found, or all racks exhausted 
            self.brake()
            self.idle()
            self.turn(side)
            print(f"Turning in to rack {rack}")
            self.follow_line_for(1000) # CALIBRATE THIS
            self.slow_approach(target_dist=103) # CALIBRATE THIS (should be close enough to sniff)
                    
            polarity = self.sniff()
            print(polarity)
            self.handle_leds(polarity)

            if polarity == 1 or polarity == -1: # If box found
                self.idle()
                self.slow_approach(target_dist=48) # CALIBRATE THIS (should be ideal distance for pickup)
                self.pickup()

            self.reverse_for(350) # CALIBRATE THIS
            self.brake()
            self.turn_around() # clockwise by default but it doesn't matter here
            self.follow_line_until_edge(-side)
            self.brake()

            if polarity != 0 or rack == 5:
                self.turn(-side) # Turn to SOUTH if search is over
                break
            else:
                self.turn(side) # Turn to NORTH if search continues
                self.follow_line_until_edge(side)
                rack += 1

        self.follow_line_for(300)
        while rack > 0: # Sequence to leave rack area while counting downwards
            self.follow_line_until_edge(-side)
            self.follow_line_for(300)
            rack -= 1
            print(f"Currently at rack {rack}")

        self.rackCleared[side] = True # Update internal state for future decision-making
        return polarity

    def top_shelf_sequence(self, side): # Sequence for approaching, detecting, & picking up box. +1 for Rack A, -1 for rack B
        polarity = 0

        self.follow_line_for(750) # CALIBRATE THIS
        self.brake()
        time.sleep(0.3)
        print(f"DONE MOVING, Distance = {self.read_distance(20)}")
        if self.read_distance(20) < 215: #type: ignore CALIBRATE THIS
            self.slow_approach(target_dist=112, timeout=750) # CALIBRATE THIS 
            polarity = self.sniff(False)
            print(polarity)
            self.handle_leds(polarity)

            if polarity == 1 or polarity == -1:
                self.idle()
                self.slow_approach(target_dist=48) # CALIBRATE THIS
                self.pickup(False)
                self.topClearedSide = side # Useful for second search through top floor
        if polarity != 0:
            self.reverse_for(450) # Make sure box doesn't hit anything
        self.reverse_for(350) # Reverse sequence should be performed whether box is picked up or not
        self.brake()
        self.turn_around(side) # To prevent hitting the rails on SOUTH side of top floor
        self.follow_line_until_edge(side)
        self.brake()

        return polarity


    def search_top_rack(self): 
        polarity = 0 
        rack = 0
        while rack < 6 and polarity == 0: # While search needs to continue
            self.idle()
            self.turn(1) # Search order is always right-left on the top floor, since it should never matter.

            polarity = self.top_shelf_sequence(-1)

            if polarity != 0: # If box already found, turn left and leave
                self.turn(-1)
                break

            self.idle() # Idle position stops distance sensor from seeing grabber mechanism
            self.brake()

            polarity = self.top_shelf_sequence(1)

            # Continue inwards if not found yet, turn to leave if found
            if polarity != 0 or rack == 5:
                self.turn(1)
                break
            else:
                self.turn(-1)
                self.brake()
                #self.follow_line_for(100)
                self.follow_line_until_edge(1)
                self.brake()
                rack += 1 # Searches both sides of each rack number before proceeding to the next rack

        self.follow_line_for(300)
        while rack > 0: # Exit sequence
            self.follow_line_until_edge(-1)
            self.follow_line_for(300)
            rack -= 1
            print(f"Currently at rack {rack}")

        self.brake()
        return polarity

    def search_top_rack_side(self, side): # +1 for rack A, -1 for rack B (rack B is on the right this time)
        polarity = 0 
        rack = 0
        while rack < 5: # Searches in reverse to save time since front-search was done beforehand
            self.follow_line_for(300)
            self.follow_line_until_edge(side)
            rack += 1
            print(f"Currently at rack {rack}")
        self.brake() # Should be at rack 5 now

        while rack >= 0 and polarity == 0: 
            if rack == 5:
                self.turn(-side)
            else:
                self.turn(side)
            self.idle()
            polarity = self.top_shelf_sequence(side)        
            self.turn(side)
            if rack > 0 and polarity == 0: # Shouldn't pass the final line before function ends
                self.follow_line_until_edge(side)
            else:
                break # Skip rest of search sequence if box is found
            self.brake()
            rack -= 1

        self.follow_line_for(300)
        while rack > 0: # Exit sequence
            self.follow_line_until_edge(-1)
            self.follow_line_for(300)
            rack -= 1
            print(f"Currently at rack {rack}")

        self.brake()
        return polarity 
    
    def deposit_sequence(self): # This can be called independently of which of the 4 bays we are at 
        self.follow_line_for(300)
        self.follow_line_until_edge(0)
        self.reverse_for(1265) # CALIBRATE THIS
        self.putdown()
        self.handle_leds(0)
        self.reverse_for(500)
        self.reverse_until_junction()
        self.brake()
        self.idle()

    def deliver_box(self, start_pos, polarity, proceed = False): # +1 for north bay/pole, -1 for south, 0 for upper floor. Proceed brings robot to rack near bay instead of starting box
        if polarity == 0: # Error: no box found. Go back to startpos. Should not normally be necessary
            if start_pos == 0:
                self.follow_line_for(500)
                self.follow_line_until_edge(0) # Until starting box
                self.follow_line_for(250)
                self.follow_line_until_edge(0)
                self.turn(polarity, clear_junction=False) # We want to be centred on starting box
                self.turn(polarity, clear_junction=False)
            else:
                for i in range(2): # Ignore 2 bays
                    self.follow_line_until_edge(polarity)
                    self.follow_line_for(400)
                self.follow_line_until_edge(polarity)
                self.turn(polarity)
                self.follow_line_for(1000)
                self.follow_line_until_edge(0)
                self.follow_line_for(250)
                self.follow_line_until_edge(0)
                self.turn(-polarity, clear_junction=False)
            return 0 # Terminates box delivery function to prevent further errors

        if start_pos == polarity:
            self.follow_line_until_edge(-polarity) # ie Left if North, Right if South
            if self.bayFull[polarity] == True: # Skip bay 1 if full
                self.follow_line_for(500)
                self.follow_line_until_edge(-polarity)
            self.turn(-polarity) # These will execute identically regardless
            self.deposit_sequence()
            self.turn(polarity)
            self.follow_line_for(500)
            if self.bayFull[polarity] == False: # Skip bay 2 if didn't deliver there
                self.follow_line_until_edge(-polarity)
                self.follow_line_for(500)

        elif start_pos == 0: # If we're coming in from top floor
            self.follow_line_for(500)
            self.follow_line_until_edge(0) # Until starting box
            self.follow_line_for(250)
            self.follow_line_until_edge(0)
            self.turn(polarity)
            self.follow_line_for(150)
            self.follow_line_until_edge(0)
            self.follow_line_for(1000) # Left starting box

        else: # If we're coming in from the opposite-side bottom rack
            for i in range(2): # Ignore 2 bays
                self.follow_line_until_edge(polarity)
                self.follow_line_for(400)
            self.follow_line_until_edge(polarity)
            self.turn(polarity)
            self.follow_line_for(1000)
            for i in range(3): # Ignore starting box
                self.follow_line_until_edge(polarity)
                self.follow_line_for(400) # Left starting box

        if start_pos != polarity: # As long as you're coming from starting box, the following parts are identical
            self.follow_line_until_edge(polarity) 
            self.turn(polarity)
            self.follow_line_for(1000) # We have reached delivery bay area
            
            self.follow_line_until_edge(polarity)
            if self.bayFull[polarity] == False:
                self.follow_line_for(500)
                self.follow_line_until_edge(polarity)
            self.turn(polarity)
            self.deposit_sequence()

            if proceed == True: # Shortcut, brings robot to rack A/B instead of starting box
                self.turn(-polarity)
                if self.bayFull[polarity] == True: # Skips bay 1 if we deposited into bay 2
                    self.follow_line_for(500)
                    self.follow_line_until_edge(polarity)
                self.follow_line_for(500)
                self.follow_line_until_edge(polarity) # We have reached rack
            if proceed == False: # Takes robot out of loading bay area
                self.turn(polarity)
                if self.bayFull[polarity] == False: # Skips bay 2 if we didn't deposit there
                    self.follow_line_for(500)
                    self.follow_line_until_edge(-polarity)
                self.follow_line_for(500) # Ready to move towards starting box

        if proceed == False: # Return to starting box if our destination isn't rack A or B
            self.follow_line_until_edge(-polarity)
            self.turn(-polarity)
            self.follow_line_for(1000)
            self.follow_line_until_edge(0)
            self.follow_line_for(300)
            self.follow_line_until_edge(-polarity)
            self.turn(-polarity, clear_junction=False) # We want to be centred on starting box
            # Back to start pos, facing NORTH

        self.bayFull[polarity] = True # Update at the very end since old state is useful for pathfinding logic

    def go_to_rack(self, end_pos): # +1 for rack A, -1 for rack B, 0 for upper rack

        if end_pos != 0:
            self.idle()
            self.turn(-end_pos)
            self.follow_line_for(2000) # Left starting box

            self.follow_line_until_edge(end_pos)
            self.turn(end_pos)
            self.follow_line_for(1000)
            for i in range(2): # Ignore 2 bays
                self.follow_line_until_edge(end_pos)
                self.follow_line_for(400)
            self.follow_line_until_edge(end_pos)
            
        elif end_pos == 0:
            self.idle()
            self.brake()
            self.irSensor.wait_light()
            self.follow_line_for(2000)
            self.follow_line_until_edge(0)
            self.brake()

    def competition_1(self): # B bottom -> A bottom -> Top -> Top # UNUSED IN FINAL COMPETITION, useful if top floor inconsistent
        time_start = time.ticks_ms()
        # Reset state
        self.heading = NORTH
        self.rackCleared = {1: False, -1: False}
        self.bayFull = {1: False, -1: False}
        self.topClearedSide = 0

        self.go_to_rack(-1) # rack B
        polarity = self.search_bottom_rack(-1)
        if polarity == 1:
            self.deliver_box(-1, (polarity if polarity else None), proceed=True) # continue to rack A without returning to start
            polarity = self.search_bottom_rack(1)

            self.deliver_box(1, polarity)
        elif polarity == -1:
            self.deliver_box(-1, -1)
            self.go_to_rack(1) # go to rack A from starting box
            polarity = self.search_bottom_rack(1)
            self.deliver_box(1, polarity)

        # THE HALFWAY MARK HAS BEEN ATTAINED. 2/4 boxes

        self.go_to_rack(0)
        polarity = self.search_top_rack()
        self.deliver_box(0, polarity)
        self.go_to_rack(0)
        polarity = self.search_top_rack_side(-self.topClearedSide) # Only search the rack on the top floor that we didn't take a box from yet
        self.deliver_box(0, polarity)

        if time.ticks_diff(time.ticks_ms(), time_start) < 4 * 60 * 1000: # if less than 4 minutes were spent
            self.competition_1() # Recursively call competition_1 if there's time left 

    def competition_2(self): # USED IN FINAL COMPETITION, much faster than comp1 since top floor is consistent
        # Top -> wherever it deposits -> other bottom (if on the way) OR top again -> top again OR other bottom
        # Best case: Top north -> bottom A north -> starting box -> top south -> bottom B south -> end
        # Worst case: Top north -> bottom A south -> bottom B north -> deliver to north -> starting box -> top south -> deliver to south -> end
        # Reset state
        time_start = time.ticks_ms()
        self.heading = NORTH
        self.rackCleared = {1: False, -1: False}
        self.bayFull = {1: False, -1: False}
        self.topClearedSide = 0

        self.go_to_rack(0)
        polarity = self.search_top_rack()
        self.deliver_box(0, polarity, proceed=True) # continue searching rack at delivered location regardless
        start_pos = polarity
        polarity = self.search_bottom_rack(polarity)
        self.deliver_box(start_pos, polarity, proceed = (not self.rackCleared[polarity])) # proceed again if we're at an unsearched rack
        if not self.rackCleared[polarity]: # if the rack we're at hasn't been searched yet
            start_pos = polarity
            polarity = self.search_bottom_rack(polarity)
            self.deliver_box(start_pos, polarity) # return to starting box here
            self.go_to_rack(0)
            polarity = self.search_top_rack_side(-self.topClearedSide)
            self.deliver_box(0, polarity)
        else:
            self.go_to_rack(0) # Go to top rack as 3rd box in this scenario
            polarity = self.search_top_rack_side(-self.topClearedSide)
            while polarity == 0:
                self.turn(1, clear_junction=False)
                self.turn(1, clear_junction=False)
                polarity = self.search_top_rack_side(-self.topClearedSide)
            self.deliver_box(0, polarity, proceed=True) # Since the last 2 boxes were the same pole, guaranteed to go to unsearched rack for delivery
            start_pos = polarity
            polarity = self.search_bottom_rack(polarity)
            self.deliver_box(start_pos, polarity)

        if time.ticks_diff(time.ticks_ms(), time_start) < 230 * 1000: # if 70 secs remain
            self.heading = NORTH
            self.rackCleared = {1: False, -1: False}
            self.bayFull = {1: False, -1: False}
            self.topClearedSide = 0
            self.go_to_rack(0) # Go for one more box if 60 seconds remain
            polarity = self.search_top_rack()
            self.deliver_box(0, polarity, proceed=False) 

        self.brake()

    def read_distance(self, t_window: int): # Returns average distance over time t_window in mm
        total = 0
        readings = 0
        self.distSensor.start()
        try:
            start_time = time.ticks_ms()
            while True:
                last_mm = self.distSensor.read()
                total += last_mm # type: ignore
                readings += 1
                elapsed_ms = time.ticks_diff(time.ticks_ms(), start_time)
                if elapsed_ms >= t_window:
                    break
        finally:
            self.distSensor.stop()

        average_mm = total / readings
        return average_mm

# Drives the lift or gripper servo with an angle command over PWM.
class Servo:
    MIN_DUTY = 1638 # 0°
    MID_DUTY = 4915 # 135°
    MAX_DUTY = 8192 # 270°

    def __init__(self, ServoPin):
        # Configure a PWM output for the servo control signal.
        self.servo = PWM(ServoPin)
        self.servo.freq(50)  # 50 Hz for servo

    def set_angle(self, angle):
       # Limit the command to 0–90° and map it to the servo's duty scale.
       if angle < 0:
           angle = 0
       if angle > 90: # Capped at 90 for safety purposes
           angle = 90
 
       duty = int(Servo.MIN_DUTY + (angle / 270) * (Servo.MAX_DUTY - Servo.MIN_DUTY))
       self.servo.duty_u16(duty)

# Drives one wheel using a direction pin and a PWM duty command.
class Motor:
    def __init__(self, dirPin, PWMPin):
        # Initialise the motor output with zero duty.
        self.mDir = Pin(dirPin, Pin.OUT)  # set motor direction pin
        self.pwm = PWM(Pin(PWMPin))  # set motor pwm pin
        self.pwm.freq(1000)  # set PWM frequency
        self.pwm.duty_u16(0)  # set duty cycle - 0=off
        
    def off(self):
        # Remove the drive command by setting duty to zero.
        self.pwm.duty_u16(0)
        
    def Forward(self, speed=100):
        # Select forward and clamp the requested duty percentage to 0–100.
        bounded_speed = max(0, min(100, speed))

        self.mDir.value(0)                     # forward = 0, reverse = 1 motor
        self.pwm.duty_u16(int(65535 * bounded_speed / 100))  # speed range 0-100 motor

    def Reverse(self, speed=100):
        # Select reverse and clamp the requested duty percentage to 0–100.
        bounded_speed = max(0, min(100, speed))
        
        self.mDir.value(1)
        self.pwm.duty_u16(int(65535 * bounded_speed / 100))

# Provides distance readings from the VL53L0X time-of-flight sensor.
class DistanceSensor:
    def __init__(self, sda_pin, scl_pin, address=0x29, *, bus_id=0):
        # Open the I²C bus and verify that the sensor responds before calibration.
        freq_hz = 100000
        i2c = I2C(
            bus_id,
            sda=Pin(sda_pin),
            scl=Pin(scl_pin),
            freq=freq_hz,
        )

        time.sleep(0.1)
        devices = i2c.scan()
        detected = address in devices
        if not detected:
            raise RuntimeError(
                f"VL53L0X not found at address {hex(address)} on I2C{bus_id}. "
                f"Check SDA=GP{sda_pin}, SCL=GP{scl_pin}, sensor power, and common GND."
            )

        self.sensor = VL53L0X(i2c, address=address)
        # Set the pre-range and final-range pulse periods in pulse clocks.
        for period_type, period_pclks in zip(self.sensor.vcsel_period_type, (18, 14)):
            calibrated = self.sensor.set_Vcsel_pulse_period(period_type, period_pclks)
            if not calibrated:
                raise RuntimeError(f"VL53L0X {period_type} calibration failed")

    def start(self):
        # Start continuous ranging for repeated reads.
        self.sensor.start()

    def read(self):
        # Return a distance in millimetres, triggering a single reading if idle.
        return self.sensor.read()

    def stop(self):
        # End continuous ranging after the sampling window.
        self.sensor.stop()

# Identifies magnetic polarity from the Hall voltage relative to a magnet-free baseline.
class HallSensor:
    def __init__(
        self,
        pin=HALL_PIN,
        *,
        vref=VREF,
        threshold_on=THRESHOLD_ON,
        threshold_off=THRESHOLD_OFF,
        samples=SAMPLES,
        sample_delay_ms=SAMPLE_DELAY_MS,
    ):
        # Convert the voltage thresholds to the scale returned by read_u16().
        self.adc = ADC(Pin(pin))
        self.vref = vref
        self.on_counts = int(threshold_on / vref * 65535)
        self.off_counts = int(threshold_off / vref * 65535)
        self.samples = samples
        self.sample_delay_ms = sample_delay_ms
        self.baseline = None
        self.state = 0

    def read_filtered(self):
        # Take spaced ADC samples and return the middle value after sorting.
        values = []
        for _ in range(self.samples):
            values.append(self.adc.read_u16())
            time.sleep(self.sample_delay_ms / 1000)

        values.sort()
        print(values)
        return values[len(values) // 2]

    def calibrate(self):
        # Allow time to remove magnets, then average 30 filtered readings.
        print("Remove magnets from sensor.")
        time.sleep(2)

        readings = [self.read_filtered() for _ in range(30)]
        self.baseline = sum(readings) / len(readings)
        self.state = 0

        print("Baseline ADC:", self.baseline)
        print("Calibration complete.")
        return self.baseline

    def _classify(self, delta):
        # Use the off threshold to retain a pole and the on threshold to detect one.
        if self.state == 1 and delta > self.off_counts:
            return 1
        if self.state == -1 and delta < -self.off_counts:
            return -1
        if delta > self.on_counts:
            return 1
        if delta < -self.on_counts:
            return -1
        return 0

    def read(self):
        # Report +1 for north, -1 for south, or 0 for no detected pole.
        if self.baseline is None:
            raise RuntimeError("calibrate() must be called before read()")

        raw = self.read_filtered()
        delta = raw - self.baseline
        self.state = self._classify(delta)
        return self.state

# Controls the red and green polarity LEDs and the yellow status LED.
class LEDController:

    def __init__(self, active_high=True):
        # Initialise all outputs to the off level for the configured polarity.
        self._on = int(active_high)
        self._off = 1 - self._on
        self._red = Pin(RED_LED_PIN, Pin.OUT, value=self._off)
        self._yellow = Pin(YELLOW_LED_PIN, Pin.OUT, value=self._off)
        self._green = Pin(GREEN_LED_PIN, Pin.OUT, value=self._off)
        self._timer = Timer()
        self._blinking = False

    def red_on(self):
        # Drive red to its active level.
        self._red.value(self._on)

    def red_off(self):
        # Drive red to its inactive level.
        self._red.value(self._off)

    def yellow_on(self):
        # Cancel blinking and hold yellow on.
        self._stop_blink()
        self._yellow.value(self._on)

    def yellow_off(self):
        # Cancel blinking and hold yellow off.
        self._stop_blink()
        self._yellow.value(self._off)

    def green_on(self):
        # Drive green to its active level.
        self._green.value(self._on)

    def green_off(self):
        # Drive green to its inactive level.
        self._green.value(self._off)

    def _stop_blink(self):
        # Clear the blinking flag before stopping the timer.
        if self._blinking:
            self._blinking = False
            self._timer.deinit()

    def _toggle_yellow(self, timer):
        # Ignore timer callbacks after blinking has been cancelled.
        if self._blinking:
            self._yellow.toggle()

    def blink_yellow(self):
        # Start with yellow on, then toggle it every 500 ms.
        if self._blinking:
            return
        self._yellow.value(self._on)
        self._blinking = True
        self._timer.init(period=500, mode=Timer.PERIODIC, callback=self._toggle_yellow)

    def show_polarity(self, polarity):
        # Clear both indicators, then light red for +1 or green for -1.
        self.red_off()
        self.green_off()
        if polarity == 1:
            self.red_on()
        elif polarity == -1:
            self.green_on()

    def all_off(self):
        # Stop the yellow timer and switch off all three LEDs.
        self.yellow_off()
        self.red_off()
        self.green_off()

    def status(self):
        """Current GPIO output levels and timer state, available from the REPL."""
        return {
            "red_gpio": self._red.value(),
            "yellow_gpio": self._yellow.value(),
            "green_gpio": self._green.value(),
            "active_level": self._on,
            "yellow_blinking": self._blinking,
        }

# Reads the digital IR receiver for the competition traffic light.
class IRSensor:
    def __init__(self, pin):
        # Use a pull-up so the undriven input reads high.
        self.pin = Pin(pin, Pin.IN, Pin.PULL_UP)

    def wait_light(self, timeout_ms=10000):
        # Wait up to timeout_ms for high, then start a fresh window to look for low.
        # Return 1 on any low in the second window, including an input held low.
        # Return 0 if that window expires.
        start = time.ticks_ms()
        while self.pin.value() == 0 and time.ticks_diff(time.ticks_ms(), start) < timeout_ms:
            pass
        start = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), start) < timeout_ms:
            current = self.pin.value()
            if not current:
                return 1
        return 0
