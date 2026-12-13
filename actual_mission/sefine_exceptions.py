

class sefine_camera_open_exception(Exception):

    def __init__(self, message):
        self.__message = message

    def get_message(self):

        return self.__message

class sefine_connection_exception(Exception):

    def __init__(self, message):
        self.__message = message

    def get_message(self):

        return self.__message

class sefine_mission_exception(Exception):

    
    def __init__(self, message):
        self.__message = message

    def get_message(self):

        return self.__message

class sefine_attitude_exception(Exception):

    
    def __init__(self, message):
        self.__message = message

    def get_message(self):

        return self.__message

