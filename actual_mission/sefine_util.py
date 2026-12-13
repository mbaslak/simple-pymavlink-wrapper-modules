from pymavlink import mavutil
import asyncio
from enum import Enum
import time
import math
from dataclasses import dataclass
from actual_mission.sefine_exceptions import sefine_connection_exception, sefine_attitude_exception
#from actual_mission.sefine_mission import Mission

_TYPE_MASK_BODY_VELOCITY = (
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
)  

_TYPE_MASK_BODY_DISTANCE_COMMAND = (
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)

@dataclass
class Position:

    lon : float
    lat : float

class Flight_mode(Enum):
    MANUAL = "manual"
    ACRO = "acro"
    STEERING = "steering"
    HOLD = "hold"
    LOITER = "loiter"
    FOLLOW = "follow"
    SIMPLE = "simple"
    DOCK = "dock"
    CIRCLE = "circle"
    AUTO = "auto"
    GUIDED = "guided"
    INITIALISING = "initialising"
    RTL = "rtl"
    SMART_RTL = "smart_rtl"
    EMPTY = "empty"


        

class Attitude:

    def __init__(self):

        self.yaw : float = None
        self.pitch : float = None
        self.roll : float = None

    def get_yaw(self) -> float:

        if self.yaw != None:
            return self.yaw
        else:
            raise sefine_attitude_exception("There is no yaw information")

    def get_pitch(self) -> float:
    
            if self.pitch != None:
                return self.pitch
            else:
                raise sefine_attitude_exception("There is no pitch information")

    def get_roll(self) -> float:
    
            if self.roll != None:
                return self.roll
            else:
                raise sefine_attitude_exception("There is no roll information")

class Telemetry:

    def __init__(self):

        self.attitude = Attitude()
        self.position = Position(0, 0)

    def get_attitude(self):

        return self.attitude

    def get_position(self):

        return self.position



class sefine_system:


    def __init__(self):

        self.__mode : Flight_mode = Flight_mode.EMPTY
        self.__connected : bool = False
        self.__armed : bool = False
        #self.__tasks : list[asyncio.Task] = []
        self.__heartbeat_check_task_t : asyncio.Task = None
        self.__body_velocity_task_t : asyncio.Task = None
        self.__last_heartbeat = None
        self.__master = None
        self.telemetry = Telemetry()
        self.mission_queue = asyncio.Queue()
        self.__listen_mission : bool = False
        self.pwm_servo = -1
        self.pwm_rc = -1
        #self.__is_there_body_velocity_task : bool = False
        #self.__guided = False

       

        #log_file = None

    def go_forward(self, distance_meters : float, yaw_degree : float):

        yaw_rad = math.radians(yaw_degree)

        if self.__body_velocity_task_t is not None and not self.__body_velocity_task_t.done():
            self.__body_velocity_task_t.cancel()

        self.__master.mav.set_position_target_local_ned_send(
            0, self.__master.target_system, self.__master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED, _TYPE_MASK_BODY_DISTANCE_COMMAND,
            distance_meters, 0, 0, 0, 0, 0, 0, 0, 0, yaw_rad, 0
        )

    # async def check_target_distance(self, set_point : Position, set_distance : float):

    #     while True:

    #         current_position = self.drone.telemetry.get_position()
    #         distance = Mission.__get_distance(set_point, current_position)

    #         if abs(distance - set_distance) < 0.5:
    #             print("change direction")

    #             break

    #         asyncio.sleep(0.1)

    def set_listen_mission(self, state = False):

        if state == True : 
            self.__listen_mission = True
        else:
            self.__listen_mission = False

    def get_master(self):

        return self.__master
       
    def stop(self):


        if self.__heartbeat_check_task_t is not None:
            self.__heartbeat_check_task_t.cancel()

        if self.__body_velocity_task_t is not None:
            self.__body_velocity_task_t.cancel()

        if self.__master:
            self.__master.close()

        print("The manually has been disconnected.")

    def __assign_mode(self, mode_str : str):

        #print(mode_str)

        if mode_str == "MANUAL":
            self.__mode = Flight_mode.MANUAL
        elif mode_str == "ACRO":
            self.__mode = Flight_mode.ACRO
        elif mode_str == "STEERING":
            self.__mode = Flight_mode.STEERING
        elif mode_str == "HOLD":
            self.__mode = Flight_mode.HOLD
        elif mode_str == "LOITER":
            self.__mode = Flight_mode.LOITER
        elif mode_str == "FOLLOW":
            self.__mode = Flight_mode.FOLLOW
        elif mode_str == "SIMPLE":
            self.__mode = Flight_mode.SIMPLE
        elif mode_str == "DOCK":
            self.__mode = Flight_mode.DOCK
        elif mode_str == "CIRCLE":
            self.__mode = Flight_mode.CIRCLE
        elif mode_str == "AUTO":
            self.__mode = Flight_mode.AUTO
        elif mode_str == "GUIDED":
            self.__mode = Flight_mode.GUIDED
        elif mode_str == "INITIALISING":
            self.__mode = Flight_mode.MANUAL
        elif mode_str == "RTL":
            self.__mode = Flight_mode.RTL
        elif mode_str == "SMART_RTL":
            self.__mode = Flight_mode.SMART_RTL
       

    def get_mode(self):

        return self.__mode

    async def connect(self, connection_str, baud):

        for attempt in range(10):
            try:
                self.__master = await asyncio.to_thread(
                    mavutil.mavlink_connection, connection_str, baud
                )
                hb = await asyncio.to_thread(self.__master.wait_heartbeat, timeout=10)
                if hb is not None and self.__master.target_system:
                    break
                self.__master.close()
            except Exception as e:
                print(f"connection trail: {attempt+1}/{10} unsuccessful: {e}")
            await asyncio.sleep(2)
        else:
            raise sefine_connection_exception("Heartbeat could not be got.")

        # self.__master = await asyncio.to_thread(
        #     mavutil.mavlink_connection, connection_str, baud
        # )

        # hb =  await asyncio.to_thread(self.__master.wait_heartbeat(timeout=50))

        # if not self.__master.target_system:
        #     print("Timeout")
        #     raise sefine_connection_exception("sefine timeout.")
        #     #If you safely connected to drone, don't forget to call stop()

        print("Drone is connected.")



        self.__connected = True
        self.__last_heartbeat = time.time()

        #For For color messages from mission planner
        self.__master.mav.request_data_stream_send(
            self.__master.target_system, 
            self.__master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS, 
            10, # Veri hızı (Hz) - Saniyede 10 kez mesaj yollar
            1   # Akışı başlat (1: Başlat, 0: Durdur)
        )

        #self.__tasks.append(asyncio.create_task(self.__heartbeat_check_listener()))
        self.__heartbeat_check_task_t = asyncio.create_task(self.__heartbeat_check_listener())
        # self.__tasks.append(asyncio.create_task(self.__arming_listener()))
        # self.__tasks.append(asyncio.create_task(self.__connection_state_listener()))

        



    # async def __flight_mode_listener(self):
    #     pass

    async def __set_body_velocity(self, vx, vy, yaw_speed_deg):

        #print("Speed setting", flush=True)

        yaw_speed_rad = math.radians(yaw_speed_deg)

        # type_mask = (
        #     mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE |
        #     mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE |
        #     mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE |
        #     mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE |
        #     mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
        #     mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
        #     mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
        #     mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
        #     mavutil.mavlink.POSITION_TARGET_TYPEMASK_FORCE_SET |
        #     mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
        # )

        try:

            self.__master.mav.set_position_target_local_ned_send(
                0,                                   
                self.__master.target_system,               
                self.__master.target_component,             
                mavutil.mavlink.MAV_FRAME_BODY_NED,  
                _TYPE_MASK_BODY_VELOCITY,                          
                0, 0, 0,                             
                vx, vy, 0,       
                0, 0, 0,                            
                0,                                   
                yaw_speed_rad                         
            )

        except Exception as e:

            print(f"An error occured in set_position_target_local_ned_send function : {e}")

    async def apply_body_velocity(self, vx, vy, yaw_speed_deg, duration):

        if self.is_guided_and_ready():

            try:
                if self.__body_velocity_task_t is not None and not self.__body_velocity_task_t.done():
                    self.__body_velocity_task_t.cancel()
                    #await self.__set_body_velocity(0, 0, 0)

                    try:
                        await self.__body_velocity_task_t # Eski task'ın fiilen kapanmasını bekle
                    except asyncio.CancelledError:
                        pass

                    # try:
                    #     await self.__body_velocity_task_t      # iptalin oturmasini bekle
                    # except asyncio.CancelledError:
                    #     pass

                self.__body_velocity_task_t = asyncio.create_task(self.__body_velocity_task(
                                                vx, vy, yaw_speed_deg, duration
                                            ))
                print("Body velocity task is created.")
                #self.__is_there_body_velocity_task = True

                # try:
                #     await self.__body_velocity_task_t
                # except asyncio.CancelledError:
                #     pass

            except Exception as e:

                print(f"An error occured in body velocity creation : {e}")
        else:


            print("The drone cannot have a body velocity unless it is in guided and armed.")
            # self.stop()
            # exit(1)

    async def __body_velocity_task(self, vx, vy, yaw_speed_deg, duration):

        try:

            #print("Body velocity is being applied.")

            if duration != -1:


                for index in range(int(duration * 10)):

                    await self.__set_body_velocity(vx, vy, yaw_speed_deg)

                    await asyncio.sleep(0.1)

                await self.__set_body_velocity(0, 0, 0)

            else:

                while True:
                    await self.__set_body_velocity(vx, vy, yaw_speed_deg)
                    
                    await asyncio.sleep(0.05)

        # except asyncio.CancelledError:

        #     print("Body velocity task is cancelled.")

        #     raise

        except asyncio.CancelledError:

            print(f"body velocity is cancelled.")

        except Exception as e:

            print(f"An error occured in body velocity task: {e}")



    # async def __arming_listener(self):


    #     while self.is_connected():
            


    async def __heartbeat_check_listener(self):

        #try:

            while self.is_connected():

                try:

                    while True:

                        msg = self.__master.recv_match(blocking=False)

                        if not msg:
                            break

                        if msg and msg.get_type() == "HEARTBEAT":
                            self.__last_heartbeat = time.time()

                            self.__armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

                            mode_str = mavutil.mode_string_v10(msg)

                            self.__assign_mode(mode_str)

                            #print("heartbeat")

                        elif msg.get_type() == "ATTITUDE":

                            self.telemetry.attitude.roll = math.degrees(msg.roll)
                            self.telemetry.attitude.pitch = math.degrees(msg.pitch)
                            self.telemetry.attitude.yaw = math.degrees(msg.yaw)

                        elif msg.get_type() == "GLOBAL_POSITION_INT":

                            self.telemetry.position.lat = msg.lat / 1e7
                            self.telemetry.position.lon = msg.lon / 1e7

                        elif (self.__listen_mission == True) and (msg.get_type() in ['MISSION_COUNT', 'MISSION_ITEM_INT']):
                            await self.mission_queue.put(msg)

                        elif msg.get_type() == "POSITION_TARGET_LOCAL_NED":
                            print(f"[#85] frame={msg.coordinate_frame} mask={msg.type_mask} "
                            f"x={msg.x:.2f} y={msg.y:.2f} yaw={math.degrees(msg.yaw):.1f}")

                        elif msg.get_type() == "STATUSTEXT":
                            print(f"[AP] {msg.text}")

                        elif msg.get_type() == "RC_CHANNELS":
                            self.pwm_rc = msg.chan9_raw
                            print(f"rc = {self.pwm_rc}")

                        elif msg.get_type() == "SERVO_OUTPUT_RAW":
                            self.pwm_servo = msg.servo9_raw
                            print(f"servo = {self.pwm_servo}")


                    if time.time() - self.__last_heartbeat > 10:
                        self.__connected = False
                        self.stop()
                        exit(1)
                        #raise RuntimeError("Disconnected.")
                        

                    # await asyncio.sleep(0.01)
                except Exception as e:
                    print(f"An error occured in heartbeat_listener : {e}")

                await asyncio.sleep(0.01)

    def is_armed(self):
        return self.__armed
    
    def is_connected(self):
        return self.__connected

    def is_guided_and_ready(self):

        if self.is_connected() and self.is_armed() and self.get_mode() == Flight_mode.GUIDED:
            return True
        else:
            return False
    

    # def close(self):
    #     self.log_file.close()
