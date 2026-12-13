import cv2 as cv
import numpy as np
from ultralytics import YOLO
#from mavsdk import System
#from mavsdk.offboard import OffboardError, VelocityBodyYawspeed
import asyncio
from dataclasses import dataclass
#from mavsdk.telemetry import FlightMode
import queue
import threading
from actual_mission.sefine_util import sefine_system, Position
from actual_mission.sefine_util import Flight_mode
from actual_mission.sefine_exceptions import sefine_camera_open_exception
from actual_mission.sefine_mission import Mission
import math
import copy
from dataclasses import replace
from datetime import timedelta
#from calculate_area import 
#from pathlib import Path
import time

#ef write_detected_objects(frame,):

@dataclass
class Coordinate:
    x: int
    y: int

@dataclass
class Yolo_object:
    confidence: float
    center: Coordinate
    class_id: int
    class_name: str
    vertices: list


xf : int = 0
yf : int = 0

# target_center_x = -1
# target_center_y = -1

is_locked : bool = False
is_found : bool = False

IMAGE_RES = (720, 1280)

drone : sefine_system = None

yolo_queue = queue.Queue() #For the data transfer between main thread and camera_scan thread.

detected_object = Yolo_object(0.0, Coordinate(0, 0), 0, "", [])

urgent_signal = asyncio.Event() # It is for communication between tasks.

is_right : bool = False

log_file = None

shutdown : bool = False

shutdown_th = threading.Event()

proceeding_distance = 2 #m

detected_color = None

flag_is_found = False

# async def listen_color_messages():

#     global drone
#     global detected_color

#     while drone.pwm == -1:

#         if drone.pwm != -1:

#             if 1150 < drone.pwm < 1250:      # Hedef: 1200
#                 detected_color = "red_buoy"
#                 break
#             elif 1450 < drone.pwm < 1550:    # Hedef: 1500
#                 detected_color = "green_buoy"
#                 break
#             elif 1750 < drone.pwm < 1850:    # Hedef: 1800
#                 detected_color = "blue_buoy"
#                 break
#             elif 900 < drone.pwm < 1050:     # Hedef: 1000 (Kapalı)
#                 print("Indeterminant color")
#                 drone.pwm = -1

#         await asyncio.sleep(0.1)


def calculate_distance_to_buoy():

    edge_1 = abs(detected_object.vertices[0].x - detected_object.vertices[1].x)
    edge_2 = abs(detected_object.vertices[0].y - detected_object.vertices[1].y)

    area = edge_1 * edge_2

    if area != 0:


        x = area / (720 * 1280)

        y = 0.4514 / math.sqrt(x)

        if y >= 5:
            y = 5
        elif y <= 2:
            y = 2
    # else:
    #     y = 100000

    return y
        

async def check_target_distance(set_point : Position, set_distance : float):

    while not urgent_signal.is_set() and not shutdown_th.is_set() and not is_found:

        current_position = replace(drone.telemetry.get_position())
        distance = Mission.get_distance(set_point, current_position)

        if abs(distance - set_distance) < 0.5:
            print("change direction distance")

            break

        await asyncio.sleep(0.1)

    await asyncio.sleep(1)

    #if is_found == True:

    #drone.go_forward(0, 0)
    await drone.apply_body_velocity(0, 0, 0, -1)


def get_angle_difference(target_yaw, current_yaw):
    diff = (target_yaw - current_yaw + 180) % 360 - 180
    return diff

async def check_target_degree(set_point : float, set_degree : float):

    target_yaw = (set_point + set_degree + 180) % 360 - 180

    while not urgent_signal.is_set() and not shutdown_th.is_set() and not is_found:
    
        current_yaw = drone.telemetry.attitude.get_yaw()
        remaining_diff = (target_yaw - current_yaw + 180) % 360 - 180

        #differance_abs = abs(differance)

        if abs(remaining_diff) < 5:
            print("change direction - degree")

            break

        await asyncio.sleep(0.05)

    await asyncio.sleep(1)
    
    #if is_found == True:

    await drone.apply_body_velocity(0, 0, 0, -1)

    
    

async def go(distance):

    current_position = replace(drone.telemetry.get_position())
    drone.go_forward(distance, 0)
    await check_target_distance(current_position, distance)

async def turn(degree):

    current_yaw = drone.telemetry.attitude.get_yaw()
    drone.go_forward(0, degree)
    await check_target_degree(current_yaw, degree)



async def control_is_found():

    global proceeding_distance
    index = 0
    degree = 30

    # await go(3)
    # await turn(90)
    # await turn(-180)
    # await turn(90)

    

    while not urgent_signal.is_set() and not shutdown_th.is_set():

        if is_found == False and flag_is_found == False:

            time_distance = 6
            

            await drone.apply_body_velocity(0.50, 0, 0, -1)
            await asyncio.sleep(time_distance)
            print("going")
            log_file.write("going\n")
            if is_found == True:
                continue

            await drone.apply_body_velocity(0, 0, 10, -1)
            await asyncio.sleep(9)
            print("turning")
            log_file.write("turning\n")
            if is_found == True:
                continue
        
            await drone.apply_body_velocity(0, 0, -10, -1)
            await asyncio.sleep(18)
            if is_found == True:
                continue 

            await drone.apply_body_velocity(0, 0, 10, -1)
            await asyncio.sleep(9)
            if is_found == True:
                continue   

            # print("Finished.")

            # break

        while is_found == False:

            #time_distance += 6

            await drone.apply_body_velocity(0, 0, 10, -1)
            await asyncio.sleep(4)
            if is_found == True:
                break

            await drone.apply_body_velocity(0.50, 0, 0, -1)
            await asyncio.sleep(time_distance)
            if is_found == True:
                break

            await drone.apply_body_velocity(0, 0, 10, -1)
            await asyncio.sleep(9)
            print("turning")
            log_file.write("turning\n")
            if is_found == True:
                continue
        
            await drone.apply_body_velocity(0, 0, -10, -1)
            await asyncio.sleep(18)
            if is_found == True:
                continue 

            await drone.apply_body_velocity(0, 0, 10, -1)
            await asyncio.sleep(9)
            if is_found == True:
                continue   



            await drone.apply_body_velocity(0, 0, -10, -1)
            await asyncio.sleep(8)
            if is_found == True:
                break

            await drone.apply_body_velocity(0.50, 0, 0, -1)
            await asyncio.sleep(time_distance)
            if is_found == True:
                break
            

        await asyncio.sleep(1)



async def listener_for_mode():

    global drone

    while not shutdown:

        mode = drone.get_mode()

        if mode is not Flight_mode.GUIDED:

            log_file.write(f"The available mode is {mode.name}\n")
            print(f"The available mode is {mode.name}\n")
            print("Target hitting mission is being cancelled...")
            log_file.write("Target hitting mission is being cancelled...\n")

            urgent_signal.set()

            break

        await asyncio.sleep(1)



async def check_lock():
    global is_locked
    global is_found
    global is_right

    while not urgent_signal.is_set() and not shutdown_th.is_set():

        if  is_found == True and abs(detected_object.center.x - xf) <= 100: #((60 * calculate_distance_to_buoy()) / 2):
            is_locked = True
            #print("locked")
        else:
            is_locked = False
            #print("unlocked")

            if is_found == True:
                if xf > detected_object.center.x:
                    is_right = False
                else:
                    is_right = True

        await asyncio.sleep(0.1)
    

async def check_rotation():

    while not urgent_signal.is_set() and not shutdown_th.is_set():

        if is_found == True and is_locked == False:
            await rotate()

        await asyncio.sleep(0.5)
        
async def rotate():

    global is_right
    global is_found
    global is_locked

    is_right_value = is_right
    flag = True

    yaw_speed = float(abs(xf - detected_object.center.x) * 0.05)

    if is_right == True:
        await drone.apply_body_velocity(0.0, 0.0, yaw_speed, -1)
    else:
        await drone.apply_body_velocity(0.0, 0.0, -yaw_speed, -1)

    

    while not urgent_signal.is_set()  and not shutdown_th.is_set():

        yaw_speed = float(abs(xf - detected_object.center.x) * 0.05)

        if is_right == True:

            await drone.apply_body_velocity(0.0, 0.0, yaw_speed, -1)

        else:

            await drone.apply_body_velocity(0.0, 0.0, -yaw_speed,  -1)


        if is_locked == True or is_found == False:
            break

        if is_right != is_right_value:
            flag = False
            break
            
        await asyncio.sleep(0.1)

    #await drone.apply_body_velocity(0.0, 0.0, 0.0, -1)

    if is_found == True and is_locked == True:
        #print("It is going to target..")
        

        await go_ahead()

    elif flag == False:

        return

async def go_ahead():

    global shutdown

    await drone.apply_body_velocity(0.60, 0.0, 0.0, -1)

    while not urgent_signal.is_set() and not shutdown_th.is_set():

        if is_found == False or is_locked == False:
            break

        #print("Going")

        edge_1 = abs(detected_object.vertices[0].x - detected_object.vertices[1].x)
        edge_2 = abs(detected_object.vertices[0].y - detected_object.vertices[1].y)

        area = edge_1 * edge_2

        if area > 500000:
            print("Hit!")
            log_file.write("Hit!")
            urgent_signal.set()
            shutdown = 1
            break

        await asyncio.sleep(0.1)

    
    await asyncio.sleep(1)
    await drone.apply_body_velocity(0.0, 0.0, 0.0, -1)

    #await asyncio.sleep(1)
        

async def take_objects():

    global is_found
    global is_locked

    while not urgent_signal.is_set() and not shutdown_th.is_set():
    
        flag = False

        pck = None

        try:

            while True:
                pck = yolo_queue.get_nowait()

        except:
            pass

        if pck is None:
            await asyncio.sleep(0.01)
            continue

        boxes = pck[0]
        model = pck[1]

        for box in boxes:
        
            x1, y1, x2, y2 = map(int, box.xyxy[0])

            confidence = float(box.conf[0])

            center_x = int((x1 + x2) / 2)
            center_y = int((y1 + y2) / 2)

            class_id = int(box.cls[0])
            class_name = model.names[class_id]

            detected_object.vertices.clear()

            if (class_name == detected_color) and confidence > 0.60:

                is_found = True
                flag = True

                if flag_is_found == False:
                    flag_is_found = True

                detected_object.class_name = class_name
                detected_object.class_id = class_id
                detected_object.center = Coordinate(center_x, center_y)
                detected_object.confidence = confidence
                detected_object.vertices  = [Coordinate(x1, y1), Coordinate(x2, y2)]
                # detected_object.vertices.append(Coordinate(x1, y1))
                # detected_object.vertices.append(Coordinate(x2, y2))

                break

        if flag == False:
            is_found = False
            is_locked = False


            #await drone.apply_body_velocity(0.0, 0.0, 0.0, -1)

        await asyncio.sleep(0.01)



def camera_process(stream, model, output_1, output_2):

    global xf
    global yf

    start = time.time()

    try:

        while not urgent_signal.is_set() and not shutdown_th.is_set():

            tm = time.time()

            ret, frame = stream.read()

            if not ret:
                raise sefine_camera_open_exception("An error occured during the streaming.")
                

            #frame = cv.rotate(frame, cv.ROTATE_90_CLOCKWISE)



            height = frame.shape[0]
            width = frame.shape[1]

            xf = int(width / 2)
            yf = int(height / 2)

            M = cv.getRotationMatrix2D((xf, yf), 270, 1.0)
            frame = cv.warpAffine(frame, M, (width, height))

            results = model(frame, verbose=False)

            annotated = results[0].plot()

            message = str(timedelta(seconds = (tm - start)))

            frame = cv.putText(frame, "+", (xf, yf), fontFace=cv.FONT_HERSHEY_SIMPLEX, fontScale=1, color=(0, 0, 0), thickness=4)
            frame = cv.putText(frame, message, (10, 10), fontFace=cv.FONT_HERSHEY_SIMPLEX, fontScale=1, color=(0, 100, 0), thickness=2)

            if is_locked == True:
                frame = cv.putText(frame, "LOCKED", (40, 40), fontFace=cv.FONT_HERSHEY_SIMPLEX, fontScale=1, color=(0, 100, 0), thickness=2)
            else:
                frame = cv.putText(frame, "UNLOCKED", (40, 70), fontFace=cv.FONT_HERSHEY_SIMPLEX, fontScale=1, color=(0, 100, 0), thickness=2)


            #write_detected_objects(results[0].boxes, frame, model)
            output_1.write(frame)
            output_2.write(annotated)

            #await take_objects(results[0].boxes, model)
            yolo_queue.put([results[0].boxes, model])

            #inp = cv.waitKey(1)
            

    except KeyboardInterrupt as e:
        raise KeyboardInterrupt(f"An exception has been thrown: {e}")
        

    except Exception as e:
        raise Exception(f"An unknown error occured. {e}")

    except:
        raise

    finally:
        stream.release()
        output_1.release()
        output_2.release()
        #cv.destroyAllWindows()
        log_file.write("All sources have been freed.\n")
        shutdown_th.set()




async def pool_main(drone_arg : sefine_system, log_file_arg):

    global drone
    global xf, yf
    global log_file
    global shutdown

    drone = drone_arg
    log_file = log_file_arg

    #await drone.apply_body_velocity(0.0, 0.0, 0.0, -1)

    stream = cv.VideoCapture(0)

    if not stream.isOpened():
        print("The camera could not be opened.")
        log_file.write("The camera could not be opened.")
        return

    stream.set(cv.CAP_PROP_FRAME_WIDTH, IMAGE_RES[0])
    stream.set(cv.CAP_PROP_FRAME_HEIGHT, IMAGE_RES[1])

    width = int(stream.get(3))
    height = int(stream.get(4))

    xf = width / 2
    yf = height / 2

    output_1 = cv.VideoWriter("test_1.mp4", fourcc=cv.VideoWriter_fourcc('m', 'p', '4', 'v'), fps=stream.get(cv.CAP_PROP_FPS), frameSize=(int(stream.get(3)), int(stream.get(4))))
    output_2 = cv.VideoWriter("test_2.mp4", fourcc=cv.VideoWriter_fourcc('m', 'p', '4', 'v'), fps=stream.get(cv.CAP_PROP_FPS), frameSize=(int(stream.get(3)), int(stream.get(4))))

    

    model = YOLO("best_2.engine", task="detect")

    try:

        #await listen_color_messages()

        #print("Color detected.")

        print("The tasks and camera_process thread are being created.")
        log_file.write("The tasks and camera_process thread are being created.\n")

        camera_scan_thread = threading.Thread(target=camera_process, args=(stream, model, output_1, output_2))

        camera_scan_thread.start()
        control_is_found_task = asyncio.create_task(control_is_found())
        check_lock_task = asyncio.create_task(check_lock())
        check_rotation_task = asyncio.create_task(check_rotation())
        #camera_process_task = asyncio.create_task(camera_process(stream, model, output_1, output_2)),
        take_objects_task = asyncio.create_task(take_objects())
        listener_for_mode_task = asyncio.create_task(listener_for_mode())

        tasks = [
            control_is_found_task,
            check_lock_task,
            check_rotation_task,
            take_objects_task,
            listener_for_mode_task
        ]


    except sefine_camera_open_exception as e:
        log_file.write(e.get_message())
        print(e.get_message())
        urgent_signal.set()
        shutdown = True

    except Exception as e:
        #log_file.write(e)
        print(f"pool main error {e}")
        urgent_signal.set()
        shutdown = True

    except KeyboardInterrupt:
        print("Keyboard_interrupt.")

    except:
        log_file.write("An unknown error occured.\n")
        print("An unknown error occured.")
        urgent_signal.set()
        shutdown = True

    finally:

        await asyncio.gather(
            check_lock_task,
            check_rotation_task,
            #camera_process_task,
            listener_for_mode_task,
            take_objects_task,
            control_is_found_task,
            return_exceptions=True
        )

        camera_scan_thread.join()
        

    print("All tasks are terminated successfully.")
    log_file.write("All tasks are terminated successfully.\n")

    

