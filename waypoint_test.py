from actual_mission.sefine_mission import Mission
from actual_mission.sefine_util import sefine_system
from actual_mission.sefine_exceptions import sefine_mission_exception
from actual_mission.sefine_util import Flight_mode
import asyncio

shutdown : bool = False

async def listener_for_mode(drone : sefine_system, log_file):

    while not shutdown:

        mode = drone.get_mode()

        if mode is not Flight_mode.GUIDED:

            log_file.write(f"The available mode is {mode.name}\n")
            print(f"The available mode is {mode.name}\n")
            print("Target hitting mission is being cancelled...")

            #urgent_signal.set()

            break

        await asyncio.sleep(1)

async def wp_main(drone_arg : sefine_system, log_file):


    try:

        mission = Mission(drone=drone_arg)

        await mission.download_mission()

        # for wp in mission.__coordinate_list:
        #     print(f"lat = {wp.position.lat} lon = {wp.position.lon}")

        await mission.start_mission()   

    except sefine_mission_exception as e:

        print(e.get_message())
        log_file.write(e.get_message())

    except Exception as e:

        print(f"An error occured. {e}")

    except KeyboardInterrupt:

        print("Keyboard interrupt")

    except:

        print("An unknowm error occured.")

    

    

