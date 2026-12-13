import asyncio
#from mavsdk import System
from actual_mission.sefine_util import sefine_system
from actual_mission.sefine_util import Flight_mode
from actual_mission.sefine_exceptions import sefine_connection_exception
#import subprocess
import pool_test_1
from waypoint_test import wp_main
from datetime import datetime
from recording import camera_process
from turning_test import turning_main
from linear_test import linear_main
from go_forward import go_forward_main
#from pymavlink import mavutil
#from actual_mission.sefine_util import sefine_system

#mission_process = None

# def send_mission_planner_message(drone : sefine_system, text: str, severity=mavutil.mavlink.MAV_SEVERITY_INFO):
       
#         if drone.__master:
#             try:
#                 # Pymavlink text verisini byte (encode) olarak bekleyebilir
#                 drone.__master.mav.statustext_send(
#                     severity,
#                     text.encode('utf-8')
#                 )
#                 print(f"Mission Planner'a mesaj gönderildi: {text}")
#             except Exception as e:
#                 print(f"Mesaj gönderilirken hata oluştu: {e}")

async def listen_color_messages(drone_arg : sefine_system, log_file):

    drone = drone_arg

    print("Color information expecting...")
    log_file.write("Color information expecting...\n")
    #send_mission_planner_message(drone, "Color information expecting...")
    while True:

        if drone.pwm_servo != -1:

            if 1250 < drone.pwm_servo < 1750:      
                pool_test_1.detected_color = "red_buoy"
                log_file.write("Color detected: red\n")
                #send_mission_planner_message("Color detected: red")
                print("red")
                break
            elif 1000 < drone.pwm_servo < 1250:    
                pool_test_1.detected_color = "green_buoy"
                log_file.write("Color detected: green\n")
                #send_mission_planner_message("Color detected: green")
                print("green")
                break
            elif 1750 < drone.pwm_servo < 2000:    
                pool_test_1.detected_color = "black_buoy"
                log_file.write("Color detected: black\n")
               # send_mission_planner_message("Color detected: black")
                print("black")
                break
            # elif 900 < drone.pwm < 1050:     
            #     pool_test_1.detected_color = "yellow_buoy"
            #     log_file.write("Color detected: yellow\n")
            #     print("yellow")
            #     break
            else:
                print("undeterminant signal")
                log_file.write("undeterminant signal\n")
                drone.pwm_servo = -1

        await asyncio.sleep(0.1)


async def listen_states(drone : sefine_system, log_file):

    flag = False

    print("Guided mode is being excepted...")
    log_file.write("Guided mode is being excepted...\n")

    try:

        while True:

            mode = drone.get_mode()

            if mode == Flight_mode.GUIDED:

                print("GUIDED")
                log_file.write("GUIDED")

                await wp_main(drone, log_file)
                await pool_test_1.pool_main(drone, log_file)
                
                #await go_forward_main(drone, log_file)

                return

                print("The mode has been changed.")
                print("Guided mode expecting...")
                

                #return

            await asyncio.sleep(0.1)

    except KeyboardInterrupt:

        print("Keyboard interrupt. Listen States finished.")
        log_file.write("Keyboard interrupt. Listen States finished.\n")
        


async def run():

    log_file = open("listener_log.log", "w")

    drone = sefine_system()

    log_file.write("Connecting...\n"),
    print("connecting")
    

    #await drone.connect(system_address="serial:///dev/ttyACM0:115200") # It will be indicated later.
    
    
    #starting_time = asyncio.get_event_loop().time()

    try:

        await drone.connect("/dev/ttyACM0", 115200)
        #await drone.connect("udpin:0.0.0.0:14550", baud=115200)

        while True:

            if drone.is_connected():

                log_file.write("The drone is connected\n")
                print("The drone is connected\n")
                break

            await asyncio.sleep(0.01)
            #passed_time = asyncio.get_event_loop().time() - starting_time

        await asyncio.sleep(15)

        await listen_color_messages(drone, log_file)

        while True:

            if  drone.is_armed():

                print("ARMED")
                log_file.write("ARMED\n")
                break

            await asyncio.sleep(0.01)

        await listen_states(drone, log_file)

    except sefine_connection_exception as e:

        log_file.write(e.get_message())

    except KeyboardInterrupt:
        print("Keyboard interrupt.")
        log_file.write("Keyboard interrupt.")

    except Exception as e:

        print(f"An exception thrown. {e}")
        log_file.write(f"An exception thrown. {e}\n")

    except:
        print("An unknown error occured.")
        log_file.write("An unknown error occured.\n")

    finally:

        log_file.close()
        drone.stop()
    #await pool_main(drone=drone)
    #await turning_main(drone)
    #await linear_main(drone, log_file)
    #camera_process(drone)



if __name__ == "__main__":

    asyncio.run(run())