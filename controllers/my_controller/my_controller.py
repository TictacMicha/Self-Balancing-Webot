from controller import Supervisor
import csv
import math
import os

robot = Supervisor()
timestep = int(robot.getBasicTimeStep())
dt = timestep / 1000.0

self_node = robot.getSelf()
trans_field = self_node.getField("translation")
rot_field = self_node.getField("rotation")

# Sensor
imu = robot.getDevice("imu")
imu.enable(timestep)

gyro = robot.getDevice("gyro")
gyro.enable(timestep)

us020 = robot.getDevice("us020")
us020.enable(timestep)

# Aktuator Motor DC (Kiri & Kanan)
left_motor = robot.getDevice("left_motor")
right_motor = robot.getDevice("right_motor")
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

# Encoder Roda
left_sensor = robot.getDevice("left_sensor")
right_sensor = robot.getDevice("right_sensor")
left_sensor.enable(timestep)
right_sensor.enable(timestep)

# Parameter PID pada Aktuator + Damping Kecepatan Roda
SETPOINT_PITCH = 0.0  # Target sudut tegak (rad)
Kp = 95.0             # Proportional gain (respons terhadap error sudut pitch)
Ki = 15.0             # Integral gain (menghilangkan steady-state error)
Kd = 5.5              # Derivative gain (meredam laju jatuh / osilasi dari gyro)
K_wheel_vel = 1.8     # Damping kecepatan roda & tracking kecepatan target

INTEGRAL_LIMIT = 0.30 # Anti-windup batas akumulasi integral (rad*s)
MAX_VEL = 45.0        # Batas kecepatan sudut motor (rad/s)

integral_error = 0.0
prev_wheel_pos = 0.0
fallen_timer = 0.0
sim_time = 0.0

# Pencatatan telemetri CSV untuk grafik laporan SKM
log_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "telemetry_pid.csv")
log_file = open(log_path, mode="w", newline="", encoding="utf-8")
csv_writer = csv.writer(log_file)
csv_writer.writerow([
    "time_s",
    "pitch_deg",
    "pitch_rate_rad_s",
    "P_term",
    "I_term",
    "D_term",
    "wheel_vel_rad_s",
    "velocity_cmd_rad_s",
    "us020_dist_m",
    "status",
])

try:
    while robot.step(timestep) != -1:
        sim_time += dt

        # Pembacaan sensor IMU & Gyro
        pitch = imu.getRollPitchYaw()[1]
        pitch_rate = gyro.getValues()[1]

        # Pembacaan kecepatan roda dari encoder
        wheel_pos = 0.5 * (left_sensor.getValue() + right_sensor.getValue())
        wheel_vel = (wheel_pos - prev_wheel_pos) / dt
        prev_wheel_pos = wheel_pos

        # Pembacaan sensor ultrasonik US-020 (penghindar halangan)
        dist = us020.getValue()
        if dist < 0.30:
            target_vel = -6.0
            status = "HALANGAN! Mundur"
        else:
            target_vel = 0.0
            status = "Aman"

        # Safety cut-off + Auto-Reset Supervisor setelah terjatuh > 45 deg selama 1.5 detik
        if abs(pitch) > 0.78:
            left_motor.setVelocity(0.0)
            right_motor.setVelocity(0.0)
            integral_error = 0.0
            fallen_timer += dt
            if fallen_timer >= 1.5:
                pos = trans_field.getSFVec3f()
                trans_field.setSFVec3f([pos[0], pos[1], 0.0005])
                rot_field.setSFRotation([0, 1, 0, 0])
                self_node.resetPhysics()
                fallen_timer = 0.0
            csv_writer.writerow([
                f"{sim_time:.3f}",
                f"{math.degrees(pitch):.3f}",
                f"{pitch_rate:.4f}",
                "0.000",
                "0.000",
                "0.000",
                f"{wheel_vel:.3f}",
                "0.000",
                f"{dist:.3f}",
                "JATUH",
            ])
            print(f"Pitch: {math.degrees(pitch):6.2f} deg | JATUH (Auto-reset...)")
            continue

        fallen_timer = 0.0

        # Perhitungan Kendali PID pada Aktuator
        error = pitch - SETPOINT_PITCH
        integral_error += error * dt
        integral_error = max(-INTEGRAL_LIMIT, min(INTEGRAL_LIMIT, integral_error))

        p_term = Kp * error
        i_term = Ki * integral_error
        d_term = Kd * pitch_rate
        wheel_term = K_wheel_vel * (wheel_vel - target_vel)

        velocity_cmd = p_term + i_term + d_term + wheel_term
        velocity_cmd = max(-MAX_VEL, min(MAX_VEL, velocity_cmd))

        left_motor.setVelocity(velocity_cmd)
        right_motor.setVelocity(velocity_cmd)

        csv_writer.writerow([
            f"{sim_time:.3f}",
            f"{math.degrees(pitch):.3f}",
            f"{pitch_rate:.4f}",
            f"{p_term:.3f}",
            f"{i_term:.3f}",
            f"{d_term:.3f}",
            f"{wheel_vel:.3f}",
            f"{velocity_cmd:.3f}",
            f"{dist:.3f}",
            status,
        ])

        print(
            f"Pitch: {math.degrees(pitch):6.2f} deg | "
            f"PID(P:{p_term:6.1f} I:{i_term:5.2f} D:{d_term:5.1f}) | "
            f"Cmd: {velocity_cmd:6.2f} | US-020: {dist:4.2f} m | {status}"
        )
finally:
    log_file.close()
