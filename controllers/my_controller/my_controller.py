from controller import Robot
import math

robot = Robot()
timestep = int(robot.getBasicTimeStep())
dt = timestep / 1000.0

imu = robot.getDevice("imu")
imu.enable(timestep)

gyro = robot.getDevice("gyro")
gyro.enable(timestep)

us020 = robot.getDevice("us020")
us020.enable(timestep)

left_motor = robot.getDevice("left_motor")
right_motor = robot.getDevice("right_motor")
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

left_sensor = robot.getDevice("left_sensor")
right_sensor = robot.getDevice("right_sensor")
left_sensor.enable(timestep)
right_sensor.enable(timestep)

K_angle = 95.0
K_gyro = 5.5
K_wheel_vel = 1.8

prev_wheel_pos = 0.0
MAX_VEL = 45.0

while robot.step(timestep) != -1:
    pitch = imu.getRollPitchYaw()[1]
    pitch_rate = gyro.getValues()[1]

    wheel_pos = 0.5 * (left_sensor.getValue() + right_sensor.getValue())
    wheel_vel = (wheel_pos - prev_wheel_pos) / dt
    prev_wheel_pos = wheel_pos

    dist = us020.getValue()
    if dist < 0.30:
        target_vel = -6.0
        status = "HALANGAN! Mundur"
    else:
        target_vel = 0.0
        status = "Aman"

    # Mode Auto Stand-Up: pacu roda ke bawah titik berat saat robot terjatuh (> 40 deg)
    if abs(pitch) > 0.70:
        velocity_cmd = MAX_VEL if pitch > 0 else -MAX_VEL
        status = "BANGUN OTOMATIS..."
    else:
        velocity_cmd = (
            (K_angle * pitch)
            + (K_gyro * pitch_rate)
            + (K_wheel_vel * (wheel_vel - target_vel))
        )
        velocity_cmd = max(-MAX_VEL, min(MAX_VEL, velocity_cmd))

    left_motor.setVelocity(velocity_cmd)
    right_motor.setVelocity(velocity_cmd)

    print(f"Pitch: {math.degrees(pitch):6.2f} deg | US-020: {dist:4.2f} m | {status}")