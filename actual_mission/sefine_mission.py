from dataclasses import dataclass
from enum import IntEnum
from actual_mission.sefine_exceptions import sefine_mission_exception
import threading
from actual_mission.sefine_util import sefine_system, Position
import math
import asyncio
from pymavlink import mavutil

R : int = 6371 # km

class Mission_state(IntEnum):
    SPECIAL = 0
    STANDARD = 1

@dataclass
class Mission_Item:

    position : Position
    state : Mission_state
    acceptance_distance : float = 2.0 # 1.0 m It might be changed.

       
class Mission:

    def __init__(self, drone : sefine_system):

        # if len(coordinate_list) <= 0:
        #     raise sefine_mission_exception("Mission size error.")

        if not drone.is_guided_and_ready():
            raise sefine_mission_exception("The should be armed and guided.")

        self.__coordinate_list : list[Mission_Item] = []
        self.__index = 0
        #self.__size = len(coordinate_list)
        self.__size = 0
        self.__drone = drone
        self.__download_successful : bool = False
        self.__completed : bool = False
        self.__drone.set_listen_mission(True)


    def get_size(self):

        return self.__size

    def __plug_in_wp(self, item_msg):

        

        self.__coordinate_list.append(
            Mission_Item(
                position=Position(item_msg.y / 10**7, item_msg.x / 10**7),
                state=Mission_state.SPECIAL,
                #acceptance_distance=item_msg.param2
            )
        )

        print(f"lat = {item_msg.x / 10**7}, lon = {item_msg.y / 10**7} acceptance distance = {item_msg.param2}")
        

        

    async def download_mission(self):

        self.__drone.mission_queue._queue.clear()

        master = self.__drone.get_master()

        master.mav.mission_request_list_send(master.target_system, master.target_component)

        try:

            mission_message = await asyncio.wait_for(self.__drone.mission_queue.get(), timeout=5.0)

            if mission_message.get_type() == "MISSION_COUNT" and mission_message.count > 0:

                self.__size = mission_message.count

                for i in range(self.get_size()):

                    master.mav.mission_request_int_send(master.target_system, master.target_component, i)

                    item_msg = await asyncio.wait_for(self.__drone.mission_queue.get(), timeout=5.0)

                    if item_msg.get_type() == "MISSION_ITEM_INT":

                        if item_msg.seq != 0:
                            self.__plug_in_wp(item_msg)

                    else:
                        print("The message is not 'MISSION_ITEM_INT'.")
                        break

            else:
                raise sefine_mission_exception("Mission download unsuccessful. Message type, or mission size inconsistent.")

            self.__download_successful = True

            print("Mission download successful.")

        except asyncio.TimeoutError as e:

            print("Mission download unsuccessful. Timeout")

        





    async def target_control(self, target : Position, acceptance_distance : float):

        while True:

            print(f"It proceeds to {self.__index + 1} th target")

            if self.__drone.telemetry.get_position().lat != 0 and self.__drone.telemetry.get_position().lon != 0 and self.__get_distance(target, self.__drone.telemetry.get_position()) <= acceptance_distance:
                break

            await asyncio.sleep(0.1)

        self.__index += 1
        print("The target is arrived.")


    async def start_mission(self):

        if self.__download_successful == False:

            print("Mission could not be started, since it was not downloaded.")

            raise sefine_mission_exception("Mission download unsuccessful. Message type inconsistent.")

        print("Mission started.")

        for mission_item in self.__coordinate_list:

            self.go_to(mission_item.position)

            await self.target_control(mission_item.position, mission_item.acceptance_distance)

        print("Mission completed.")
        

        self.__drone.set_listen_mission(False)
        self.__completed = True


    def is_completed(self):

        return self.__completed

    @staticmethod
    def get_distance(pos_1 : Position, pos_2 : Position) -> float:

        lat_1_rad = math.radians(pos_1.lat)
        lon_1_rad = math.radians(pos_1.lon)

        lat_2_rad = math.radians(pos_2.lat)
        lon_2_rad = math.radians(pos_2.lon)

        delta_lat = lat_2_rad - lat_1_rad
        delta_lon = lon_2_rad - lon_1_rad

        a = math.sin(delta_lat / 2) ** 2 + math.cos(lat_1_rad) * math.cos(lat_2_rad) * math.sin(delta_lon / 2) ** 2

        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))

        return R * c * 1000 # m


    def go_to(self, target : Position):

        master = self.__drone.get_master()

        POSITION_ONLY_MASK = (
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )
        
        master.mav.set_position_target_global_int_send(
            0,
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            POSITION_ONLY_MASK,
            int(target.lat * 10**7), # It should be multiplied by 10 ^ 7
            int(target.lon * 10**7),
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        )



