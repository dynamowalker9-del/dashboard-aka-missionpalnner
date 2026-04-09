from pymavlink import mavutil
import matplotlib.pyplot as plt
import math

# Connect
master = mavutil.mavlink_connection('COM12', baud=115200)
master.wait_heartbeat()

print("Drone Connected")
user_input = input("Enter the coomand=")
if user_input =="ARM":
    master.arducopter_arm()
elif user_input.lower() in ['telemetry','telemetry data','data']:
    # Request data
    master.mav.request_data_stream_send(
    master.target_system,
    master.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL,
    50,
    1

       )

# Data
    roll_data, pitch_data, yaw_data = [], [], []
    ax_data, ay_data, az_data = [], [], []
    time_data = []

    t = 0
    paused = False

# Plot
    plt.ion()
    fig, axs = plt.subplots(2, 1, figsize=(9, 6))

# Gyro lines
    g1, = axs[0].plot([], [], label="Roll")
    g2, = axs[0].plot([], [], label="Pitch")
    g3, = axs[0].plot([], [], label="Yaw")

# Accel lines
    a1, = axs[1].plot([], [], label="Accel X")
    a2, = axs[1].plot([], [], label="Accel Y")
    a3, = axs[1].plot([], [], label="Accel Z")

# Crosshair lines
    gyro_cursor, = axs[0].plot([], [], 'r--')
    acc_cursor, = axs[1].plot([], [], 'r--')

# Titles
    axs[0].set_title("Gyroscope")
    axs[1].set_title("Accelerometer")

    for ax in axs:
        ax.legend()
        ax.grid()

# Text display
    text_gyro = axs[0].text(0.02, 0.9, '', transform=axs[0].transAxes)
    text_acc = axs[1].text(0.02, 0.9, '', transform=axs[1].transAxes)

# Smoothing
    alpha = 0.2
    smooth_roll = smooth_pitch = smooth_yaw = 0
    smooth_ax = smooth_ay = smooth_az = 0

# Keyboard interaction
    def on_key(event):
        global paused
        if event.key == ' ':
            paused = not paused
            print("Paused" if paused else "Resumed")

        elif event.key == 'c':
            roll_data.clear()
            pitch_data.clear()
            yaw_data.clear()
            ax_data.clear()
            ay_data.clear()
            az_data.clear()
            time_data.clear()
            print("Cleared Graph")

    fig.canvas.mpl_connect('key_press_event', on_key)

# Loop
    while True:

        if paused:
            plt.pause(0.1)
            continue

        msg1 = master.recv_match(type='ATTITUDE', blocking=False)
        msg2 = master.recv_match(type='RAW_IMU', blocking=False)

        if msg1 and msg2:

        # Gyro
            roll = math.degrees(msg1.roll)
            pitch = math.degrees(msg1.pitch)
            yaw = math.degrees(msg1.yaw)

            smooth_roll = alpha * roll + (1 - alpha) * smooth_roll
            smooth_pitch = alpha * pitch + (1 - alpha) * smooth_pitch
            smooth_yaw = alpha * yaw + (1 - alpha) * smooth_yaw

        # Accel
            ax_val = msg2.xacc / 1000
            ay_val = msg2.yacc / 1000
            az_val = msg2.zacc / 1000

            smooth_ax = alpha * ax_val + (1 - alpha) * smooth_ax
            smooth_ay = alpha * ay_val + (1 - alpha) * smooth_ay
            smooth_az = alpha * az_val + (1 - alpha) * smooth_az

        # Store
            roll_data.append(smooth_roll)
            pitch_data.append(smooth_pitch)
            yaw_data.append(smooth_yaw)

            ax_data.append(smooth_ax)
            ay_data.append(smooth_ay)
            az_data.append(smooth_az)

            time_data.append(t)
            t += 1

            if len(time_data) > 100:
                roll_data.pop(0)
                pitch_data.pop(0)
                yaw_data.pop(0)
                ax_data.pop(0)
                ay_data.pop(0)
                az_data.pop(0)
                time_data.pop(0)

        # Update lines
            g1.set_data(time_data, roll_data)
            g2.set_data(time_data, pitch_data)
            g3.set_data(time_data, yaw_data)

            a1.set_data(time_data, ax_data)
            a2.set_data(time_data, ay_data)
            a3.set_data(time_data, az_data)

            # Auto zoom
            axs[0].set_xlim(time_data[0], time_data[-1])
            axs[1].set_xlim(time_data[0], time_data[-1])

            gyro_vals = roll_data + pitch_data + yaw_data
            accel_vals = ax_data + ay_data + az_data

            axs[0].set_ylim(min(gyro_vals)-1, max(gyro_vals)+1)
            axs[1].set_ylim(min(accel_vals)-0.2, max(accel_vals)+0.2)

            # Crosshair at latest point
            x = time_data[-1]

            gyro_cursor.set_data([x, x], [min(gyro_vals), max(gyro_vals)])
            acc_cursor.set_data([x, x], [min(accel_vals), max(accel_vals)])

            # Live values display
            text_gyro.set_text(
                f"R:{smooth_roll:.2f} P:{smooth_pitch:.2f} Y:{smooth_yaw:.2f}"
            )

            text_acc.set_text(
                f"X:{smooth_ax:.2f} Y:{smooth_ay:.2f} Z:{smooth_az:.2f}"
            )
            print("GYROSCOPE=",roll,pitch,yaw,)
            print("ACCELEROMETER",ax_val,ay_val,az_val)
            plt.draw()
            plt.pause(0.001)

            