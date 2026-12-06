# Forced rover arm state from the FollowCar goal server.
# RELEASE: controller/harness may arm; goal server not forcing.
# DISARM: force disarmed; RC forward cannot drive.
# ARM: force armed; RC steer/throttle may move the car.
uint8 RELEASE = 0
uint8 DISARM = 1
uint8 ARM = 2

uint8 command
