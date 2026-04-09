import asyncio, websockets, json
from pymavlink import mavutil
import math

master = mavutil.mavlink_connection('COM12', baud=115200)
master.wait_heartbeat()

# Request telemetry
master.mav.request_data_stream_send(
    master.target_system,
    master.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL,
    20,
    1
)

async def handler(ws):
    print("Client connected")

    while True:
        try:
            msg = await ws.recv()

            # If command received
            if msg == "ARM":
                print("Arming drone...")
                master.arducopter_arm()

            elif msg == "DISARM":
                print("Disarming drone...")
                master.arducopter_disarm()

        except:
            break


async def telemetry(ws):
    while True:
        msg1 = master.recv_match(type='ATTITUDE', blocking=False)
        msg2 = master.recv_match(type='RAW_IMU', blocking=False)

        if msg1 and msg2:
            data = {
                "raw_roll":  math.degrees(msg1.roll),
                "raw_pitch": math.degrees(msg1.pitch),
                "raw_yaw":   math.degrees(msg1.yaw),
                "raw_ax": msg2.xacc / 1000,
                "raw_ay": msg2.yacc / 1000,
                "raw_az": msg2.zacc / 1000,
            }
            await ws.send(json.dumps(data))

        await asyncio.sleep(0.05)


async def main(ws):
    await asyncio.gather(handler(ws), telemetry(ws))


async def server():
    async with websockets.serve(main, "0.0.0.0", 8765):
        print("Server running...")
        await asyncio.Future()

asyncio.run(server())