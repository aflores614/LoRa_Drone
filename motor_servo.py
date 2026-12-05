import RPi.GPIO as GPIO
import time

# Servo that sweeps the LiDAR (not used by main.py). Nothing touches the GPIO
# until init_servo() is called, and the pin clashes with the HC-SR04 north echo
# pin in distance_sensor.py (both use GPIO 26), so use only one of them.
servo_pin = 26  # Change to the pin you're using
pwm = None


def init_servo():
    global pwm
    GPIO.setmode(GPIO.BCM)
    GPIO.setup(servo_pin, GPIO.OUT)
    pwm = GPIO.PWM(servo_pin, 50)  # 50Hz is the typical frequency for servos
    pwm.start(0)  # Start PWM with 0% duty cycle (off)


def set_servo_angle(angle):
    try:
        duty = 2 + (angle / 18)   # Convert angle to duty cycle
        GPIO.output(servo_pin, True)
        pwm.ChangeDutyCycle(duty)
        time.sleep(0.1)
        GPIO.output(servo_pin, False)
        pwm.ChangeDutyCycle(duty)
    except Exception as e:
        print(f"Error in set_servo_angle: {e}")


def lidar_motor():
    init_servo()
    try:
        while True:
            for angle in range(80, 100, 1):
                set_servo_angle(angle)
                time.sleep(0.1)  # Adjust the delay to control speed
    finally:
        pwm.stop()
        GPIO.cleanup()
