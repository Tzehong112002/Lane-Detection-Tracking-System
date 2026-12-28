#lane detection
import sys
import cv2
import numpy as np
import torch
import datetime
from ultrafastLaneDetector import UltrafastLaneDetector, ModelType
from models.common import DetectMultiBackend
from utils.general import check_img_size, non_max_suppression, scale_boxes, xyxy2xywh
from utils.torch_utils import select_device
from utils.plots import Annotator
from PyQt5.QtWidgets import QApplication, QMainWindow, QWidget, QVBoxLayout, QPushButton, QLabel
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtCore import QTimer , Qt
from PyQt5.QtGui import QImage, QPixmap, QFont 
from PyQt5.QtGui import QIcon 
from PyQt5 import QtCore, QtGui, QtWidgets
from PyQt5.QtTextToSpeech import QTextToSpeech

#retrieve location
import serial
import pynmea2
import threading
import math
import time
import requests
import threading
import winsound

#webMaps
from PyQt5.QtWebEngineWidgets import QWebEngineView
from PyQt5.QtCore import pyqtSignal, QDateTime
from PyQt5.QtCore import pyqtSignal
import folium
import os

#wheather
import requests
import datetime
import base64

#graph
import sys
import matplotlib.pyplot as plt
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from PyQt5.QtWidgets import QApplication, QMainWindow, QVBoxLayout
import numpy as np  # Import numpy for mean calculation

#logging
import folium
from reportlab.lib.pagesizes import letter
from reportlab.pdfgen import canvas
from selenium import webdriver
from PIL import Image
from PyQt5.QtWidgets import QMessageBox

#wifi
import socket

from PyQt5.QtWidgets import QApplication, QMainWindow, QWidget, QVBoxLayout, QPushButton, QLabel, QLineEdit, QFrame, QCheckBox

#emergency 
from twilio.rest import Client
import time

#validation
import re

#voice
import sys
import speech_recognition as sr
from google.cloud import speech





model_path = "road_lane/lane_model/tusimple_18.pth"
model_type = ModelType.TUSIMPLE
use_gpu = torch.cuda.is_available()
lane_detector = UltrafastLaneDetector(model_path, model_type, use_gpu)

device = select_device('')
model = DetectMultiBackend("road_lane/yolov5s.pt", device=device)
names = model.module.names if hasattr(model, 'module') else model.names

logo_straight = cv2.imread('road_lane/imges/straight.png')
logo_cross = cv2.imread('road_lane/imges/cross.png')

fps_start_time = datetime.datetime.now()
frameCount = 0

#speed############################################################
DEFAULT_SPEEDS = {
    'motorway': 110,  # Speed limit for expressways
    'trunk': 120,     # Speed limit for expressways with a central reservation
    'primary': 90,    # Speed limit for Federal Roads
    'secondary': 80,  # Speed limit for State Roads
    'tertiary': 60,   # Speed limit for Town Areas
    'unclassified': 50,  # Speed limit for unclassified road types
    'residential': 50 ,   # Speed limit for residential areas
    
    # Add other road types as needed
}



# Print the type of update_time for debugging
    #print(type(update_time))
def create_map(lat, lon, speed, speed_limit, street_type, update_time, file_path='map.html'):
    m = folium.Map(location=[lat, lon], zoom_start=30)

    # Convert QDateTime to datetime.datetime if necessary
    if isinstance(update_time, QtCore.QDateTime):
        update_time = update_time.toPyDateTime()

    formatted_time = update_time.strftime("%Y-%m-%d %H:%M:%S")

    popup_message = folium.Html(f'''
        <b>Latitude:</b> {lat}<br>
        <b>Longitude:</b> {lon}<br>
        <b>Speed:</b> {speed} km/h<br>
        <b>Speed Limit:</b> {speed_limit} km/h<br>
        <b>Street Type:</b> {street_type}<br>
        <b>Last Updated:</b> {formatted_time}
        ''', script=True)

    popup = folium.Popup(popup_message, max_width=300, parse_html=True)

    # Use a simple red dot icon
    folium.CircleMarker(
        location=[lat, lon],
        radius=10,             # Size of the circle marker
        color='red',
        fill=True,
        fill_color='red',
        popup=popup
    ).add_to(m)

    m.save(file_path)
    return file_path



class App(QMainWindow):
    update_map_signal = pyqtSignal(float, float, float, float, str, QDateTime)
    gps_data_updated = pyqtSignal(float, float, float)
    OPENWEATHER_API_KEY = os.getenv("OPENWEATHER_API_KEY", "")
    

    def __init__(self):
        super().__init__()

        #init location variable
        self.current_lat = None
        self.current_lon = None
        self.current_speed = 0
        self.current_speed_limit = 0
        self.current_street_type = 'Unknown'


        #init wheather variable
        self.forecast_data = None
        self.current_weather_data = None
        self.last_weather_update = None

        #init graph variable
        self.x_data = []  # Initialize x_data
        self.y_data = []  # Initialize y_data

        # set timer temperature
        self.weather_update_timer = QTimer(self)
        self.weather_update_timer.timeout.connect(self.fetch_weather_data)
        self.fetch_weather_data()
        self.weather_update_timer.start(3600000)  # 1 hour interval
        #self.weather_update_timer.start(100)  # 1 hour interval

        #set route logging
        self.route_log = []
        with open('route_log.txt', 'w') as file:
            pass

        #report
        self.start_time = datetime.datetime.now()  # Store the start time

        # Set up a timer to periodically check WiFi status
        self.wifi_check_timer = QTimer(self)
        self.wifi_check_timer.timeout.connect(self.check_wifi_status)
        self.wifi_check_timer.start(10000)  # Check every 10 seconds, for example

        # Set up a timer for periodic GPS status check
        self.gps_check_timer = QTimer(self)
        self.gps_check_timer.timeout.connect(self.check_gps_connection)
        self.gps_check_timer.start(10000)  # Check every 10 seconds



        self.timer = QTimer()
        self.init_gps()
        if self.is_gps_connected():
            self.gps_thread = threading.Thread(target=self.read_gps, daemon=True)
            self.gps_thread.start()

        self.gps_data_updated.connect(self.update_gps_display)

        #emergency contact
        self.first_cross_time = None
        self.cross_counter = 0
        self.last_increment_time = 0 
        self.emergency_contact_number = ""

       # Initialize the speech recognizer
        self.recognizer = sr.Recognizer()
        self.microphone = sr.Microphone()

        # Start the listening thread
        self.stop_listening = False
        self.listen_thread = threading.Thread(target=self.listen_for_commands, daemon=True)
        self.listen_thread.start()

        #check voice
        # Inside __init__ method of App class
        self.mic_check_timer = QTimer(self)
        self.mic_check_timer.timeout.connect(self.check_microphone_status)
        self.mic_check_timer.start(5000)  # Check every 5 seconds

        self.reset_label_timer = QTimer(self)
        self.reset_label_timer.setInterval(5000)  # 5 seconds
        self.reset_label_timer.timeout.connect(self.reset_recognized_text)


        


        

        self.screen_width = 1920   # heres your screen width
        self.screen_height = 1080  # here your screen height
        self.x_axis = self.screen_width
        self.y_axis = self.screen_height

        

        
        
        self.camera_running = False  # Track whether the camera is running or not
        self.detection_running = False  # Track whether detection is running or not
        self.cap = None  # Camera capture object
        self.camera_on_pressed = False  # Track if "camera_on" button is pressed

        self.setWindowTitle("Lane and Vehicle Detection")
        self.setGeometry(0, 0, self.screen_width, self.screen_height)
        self.setStyleSheet("background-color: grey;")
   
        self.central_widget = QWidget()
        
        self.speech = QTextToSpeech(self)

#display maps
        self.map_view = QWebEngineView(self)
        # Adjust the size and position to fit the left half of the screen
        self.map_view.setGeometry(50, 50, self.screen_width - 500, self.screen_height - 200)
        # Set the stylesheet to remove the border and frame
        self.map_view.setStyleSheet("QWebEngineView { border-style: none; }")
        self.map_view.hide()  # Initially hide the map
        self.update_map_signal.connect(self.load_map)

#display weather
        self.weather_label = QLabel(self)
        weather_label_width = self.screen_width - 500
        weather_label_height = 530  # Adjust the height as needed
        self.weather_label.setGeometry(50, 50, weather_label_width, weather_label_height)
        self.weather_label.setAlignment(Qt.AlignCenter)  # Center align the text
        self.weather_label.setStyleSheet("QLabel { background-color : white; color : black; font: 20pt; }")
        self.weather_label.setTextFormat(Qt.RichText)
        self.weather_label.hide()


#display setting
        
        
        
        self.emergency_contact_label = QLabel(self)
        self.emergency_contact_label.setGeometry(50, 50, self.screen_width - 500, self.screen_height - 200)
        self.emergency_contact_label.setStyleSheet("background-color: white;")
        self.emergency_contact_label.hide()

        # Add a title label for "Alert Settings" above the existing separator_line
        self.contact_settings_title_label = QLabel("Emergency People Setting", self.emergency_contact_label)
        self.contact_settings_title_label.setGeometry(50, 60, 300, 20)
        self.contact_settings_title_label.setFont(QFont("", 16, QFont.Bold))

        self.emergency_contact_prompt = QLabel("Emergency Contact:", self.emergency_contact_label)
        self.emergency_contact_prompt.setGeometry(50, 60+60, 150, 30)  # Adjust size and position as needed
        self.emergency_contact_prompt.setAlignment(Qt.AlignRight)  # Align the text to the right

        self.settings_title_label = QLabel("Settings", self.emergency_contact_label)
        self.settings_title_label.setAlignment(Qt.AlignCenter)
        self.settings_title_label.setGeometry(50, 10, self.screen_width - 600, 40)
        self.settings_title_label.setStyleSheet("font-size: 24px;")  # Adjust font size as needed

        


        self.emergency_contact_input = QLineEdit(self.emergency_contact_label)
        self.emergency_contact_input.setPlaceholderText("Enter emergency contact number")
        self.emergency_contact_input.setGeometry(210, 60+60, self.screen_width - 760, 30)  # Adjust size and position as needed


        self.save_contact_button = QPushButton("Save Contact", self.emergency_contact_label)
        self.save_contact_button.setGeometry(50, 100+60, 200, 30)  # Adjust size and position as needed
        self.save_contact_button.clicked.connect(self.save_contact)

        # Add a title label for "Alert Settings" above the existing separator_line
        self.alert_settings_title_label = QLabel("Alert Settings", self.emergency_contact_label)
        self.alert_settings_title_label.setGeometry(50, 360, 300, 20)
        self.alert_settings_title_label.setFont(QFont("", 16, QFont.Bold))

        # Separator Line
        self.separator_line = QFrame(self.emergency_contact_label)
        self.separator_line.setGeometry(50, 400, self.screen_width - 600, 20)  # Adjust geometry as needed
        self.separator_line.setFrameShape(QFrame.HLine)
        self.separator_line.setFrameShadow(QFrame.Sunken)


        # Speed Limit Alert Setting Checkbox
        self.speed_limit_alert_checkbox = QCheckBox("Speed Limit Alert", self.emergency_contact_label)
        self.speed_limit_alert_checkbox.setGeometry(50, 420, 200, 30)  # First checkbox
        self.speed_limit_alert_checkbox.setChecked(False)
        self.speed_limit_alert_checkbox.stateChanged.connect(self.speed_limit_alert_changed)

        # Checkbox for enabling/disabling emergency messaging
        self.emergency_message_checkbox = QCheckBox("Enable Emergency Messaging", self.emergency_contact_label)
        self.emergency_message_checkbox.setGeometry(270, 420, 200, 30)  # Second checkbox, 20px right from the first
        self.emergency_message_checkbox.setChecked(False)

        # Checkbox for enabling/disabling notification sound
        self.notification_sound_checkbox = QCheckBox("Enable Notification Sound", self.emergency_contact_label)
        self.notification_sound_checkbox.setGeometry(490, 420, 200, 30)  # Third checkbox, 20px right from the second
        self.notification_sound_checkbox.setChecked(False)


        # Separator Line
        self.speed_setting_separator = QFrame(self.emergency_contact_label)
        self.speed_setting_separator.setFrameShape(QFrame.HLine)
        self.speed_setting_separator.setFrameShadow(QFrame.Sunken)
        self.speed_setting_separator.setGeometry(50, 450, self.screen_width - 600, 20)  # Adjust geometry

        self.create_speed_limit_settings()  # Initialize the speed limit settings UI




        







 # Matplotlib graph setup
        # Set up the graph widget
        self.figure, self.ax = plt.subplots()
        self.canvas = FigureCanvas(self.figure)
        self.graph_widget = QWidget(self)
        self.graph_layout = QVBoxLayout(self.graph_widget)
        self.graph_layout.addWidget(self.canvas)

        # Adjust the graph widget position to reduce space
        graph_widget_width = weather_label_width
        graph_widget_height = 430  # Keep the height as is
        graph_widget_x = 50
        graph_widget_y = weather_label_height + 50  # Reduced the additional space from 100 to 50
        self.graph_widget.setGeometry(graph_widget_x, graph_widget_y, graph_widget_width, graph_widget_height)
        self.graph_widget.hide()


        self.cross_time_label = QLabel("Crossed the line", self)
        self.cross_time_label.setGeometry(self.x_axis - 400, self.y_axis - 1000, 350, 50)
        self.cross_time_label.setFont(QFont("", 16, QFont.Bold))
        self.cross_time_label.setStyleSheet("background-color: red; border: 1px solid black; padding: 10px;")
        self.cross_time_label.hide()

        self.straight_line_label = QLabel("Keep straight", self)
        self.straight_line_label.setGeometry(self.x_axis - 400, 50, 350, 50)
        self.straight_line_label.setFont(QFont("", 16, QFont.Bold))
        self.straight_line_label.setStyleSheet("background-color: green; border: 1px solid black; padding: 10px;")
        self.straight_line_label.hide()
       
       
        

        


#initialization code
        #gps
        self.init_gps()
        self.previous_lat = None
        self.previous_lon = None
        self.previous_time = None

        self.video_label = QLabel(self)
        self.video_label.setGeometry(50, 50, self.screen_width - 500 , self.screen_height - 200)
        self.video_label.setStyleSheet("border: 2px solid black; background-color: white;")

        # Assuming video_label is already defined with setGeometry
        video_label_geometry = self.video_label.geometry()
        video_label_y = video_label_geometry.y()  # y-position of video_label
        video_label_height = video_label_geometry.height()  # height of video_label
        # Calculate the y-position for the user and setting frames
        user_setting_frame_y = video_label_y + video_label_height



        ############## start button ####################
        image_path_car = 'road_lane/icons/icon_start.png'
        image_car = QImage(image_path_car)

        # Get the image dimensions
        image_width_car = image_car.width()  # Half the width
        image_height_car = image_car.height()  # Half the height
        self.button = QPushButton(self)
        # self.button.setGeometry(500, 780, image_width_car, image_height_car)
        self.button.setGeometry(self.x_axis - 400, self.y_axis - 750, image_width_car, image_height_car)  # here you can adjust the cordinates where you want to set button postion s just change the numbers foe example 400 is the s xairs motion and 800 is the y axis motion  
        
        self.button.setIcon(QIcon(image_path_car))
        self.button.setIconSize(QtCore.QSize(image_width_car,image_height_car)) # Adjust the size as needed
        self.button.clicked.connect(self.start_detection)
        # ##########################################################
        
        
        ############## stop_car button ####################
        image_path_car_stop = 'road_lane/icons/icon_stop.png'
   
        image_car_stop = QImage(image_path_car_stop)

        # Get the image dimensions
        image_width_car_stop = image_car_stop.width()  # Half the width
        image_height_car_stop = image_car_stop.height()   # Half the height
        self.button_stop = QPushButton(self)
        # self.button.setGeometry(500, 780, image_width_car, image_height_car)
        self.button_stop.setGeometry(self.x_axis - 200 , self.y_axis - 750, image_width_car_stop, image_height_car_stop)
        
        self.button_stop.setIcon(QIcon(image_path_car_stop))
        self.button_stop.setIconSize(QtCore.QSize(image_width_car_stop,image_height_car_stop)) # Adjust the size as needed
        self.button_stop.clicked.connect(self.stop_detection)
        # ##########################################################

        #make left button parallel 
        button_stop_geometry = self.button_stop.geometry()
        x_common = button_stop_geometry.x()  # x-position of button_stop
        width_common = button_stop_geometry.width()  # width of button_stop

        #make right button parallel
        button_geometry_right = self.button.geometry()
        x_common_right = button_geometry_right.x()  # x-position of button
        width_common_right = button_geometry_right.width()  # width of button
        
        



        ################ home button ###################
   
        image_path_home = 'road_lane/icons/icon_home.jpg'
        image_home = QImage(image_path_home)

        # Get the image dimensions
        image_width_home = image_home.width()   # Half the width
        image_height_home = image_home.height()   # Half the height

        # Set button geometry according to the adjusted dimensions
        self.home = QPushButton(self)
        self.home.setGeometry(x_common_right, self.y_axis - 450, width_common_right, image_height_home)
        self.home.setIcon(QIcon(image_path_home))
        self.home.setIconSize(QtCore.QSize(image_width_home, image_height_home))
        self.home_label = QLabel("Home", self)
        self.home_label.setAlignment(Qt.AlignCenter)
        self.home_label.setGeometry(x_common_right, self.y_axis - 450-40, width_common_right, 40)
        self.home_label.setFont(QFont("", 16, QFont.Bold))
        self.home_label.setStyleSheet("background-color: white; border: 1px solid black; padding: 10px;")
        self.home.clicked.connect(self.start_home)
    
        ###############################################################

        
        



        # ################ map button ###################
        image_path_map = 'road_lane/icons/icon_map.jpg'
        image_map = QImage(image_path_map)

        # Get the image dimensions
        image_width_map = image_map.width()   # Half the width
        image_height_map = image_map.height()   # Half the height
        self.map = QPushButton(self)
        self.map.setGeometry(x_common, self.y_axis - 450, width_common, image_height_map)
        self.map.setIcon(QIcon(image_path_map))
        self.map.setIconSize(QtCore.QSize(300,600)) 
        self.map_label = QLabel("Map", self)
        self.map_label.setAlignment(Qt.AlignCenter)
        self.map_label.setGeometry(x_common, self.y_axis - 450-40, width_common, 40)
        self.map_label.setFont(QFont("", 16, QFont.Bold))
        self.map_label.setStyleSheet("background-color: white; border: 1px solid black; padding: 10px;")
        self.map.clicked.connect(self.start_map)
        # ###############################################################
        

        # ################ user button ###################
        image_path_user = 'road_lane/icons/icon_user.jpg'
        image_user = QImage(image_path_user)
        # Get the image dimensions
        image_width_user = image_user.width()  # Half the width
        image_height_user = image_user.height()   # Half the height
        self.user = QPushButton(self)
        self.user.setGeometry(x_common_right, user_setting_frame_y - image_height_user , width_common_right, image_height_user)
        self.user.setIcon(QIcon(image_path_user))
        self.user.setIconSize(QtCore.QSize(300,600)) 
        self.user_label = QLabel("Report", self)
        self.user_label.setAlignment(Qt.AlignCenter)
        self.user_label.setGeometry(x_common_right, user_setting_frame_y - image_height_user - 40 , width_common_right, 40)
        self.user_label.setFont(QFont("", 16, QFont.Bold))
        self.user_label.setStyleSheet("background-color: white; border: 1px solid black; padding: 10px;")# Adjust the size as needed
        self.user.clicked.connect(self.start_user)
        # ###############################################################


        #  ################ setting button ###################
        image_path_setting = 'road_lane/icons/icon_setting.jpg'
        image_setting = QImage(image_path_setting)

        # Get the image dimensions
        image_width_setting = image_setting.width()   # Half the width
        image_height_setting = image_setting.height()   # Half the height
        self.setting = QPushButton(self)
        self.setting.setGeometry(x_common, user_setting_frame_y - image_height_setting, width_common, image_height_setting)
        self.setting.setIcon(QIcon(image_path_setting))
        self.setting.setIconSize(QtCore.QSize(300,600)) # Adjust the size as needed
        self.setting_label = QLabel("setting", self)
        self.setting_label.setAlignment(Qt.AlignCenter)
        self.setting_label.setGeometry(x_common, user_setting_frame_y - image_height_setting - 40, width_common, 40)
        self.setting_label.setFont(QFont("", 16, QFont.Bold))
        self.setting_label.setStyleSheet("background-color: white; border: 1px solid black; padding: 10px;")# Adjust the size as needed
        self.setting.clicked.connect(self.start_setting)
        ###############################################################
        
        
        
        #  ################ camera on ###################
        image_camera_path = 'road_lane/icons/icon_camera_on.jpg'
        image_camera_on = QImage(image_camera_path)

        # Get the image dimensions
        image_width_camera = image_camera_on.width()   # Half the width
        image_height_camera = image_camera_on.height()   # Half the height
        self.camera_on_button = QPushButton(self)
        self.camera_on_button.setGeometry(x_common_right, self.y_axis - 900, width_common_right, image_height_camera) # cahnge numbers x axis and y postion of icon move
        self.camera_on_button.setIcon(QIcon(image_camera_path))
        self.camera_on_button.setIconSize(QtCore.QSize(300,600)) # Adjust the size as needed
        self.camera_on_label = QLabel("Camera On", self)
        self.camera_on_label.setAlignment(Qt.AlignCenter)
        self.camera_on_label.setGeometry(x_common_right, self.y_axis - 940, width_common_right, 40)   # chnage the label of icon (x axis, y axis , with , height )
        self.camera_on_label.setFont(QFont("", 16, QFont.Bold))
        self.camera_on_label.setStyleSheet("background-color: white; border: 1px solid black; padding: 10px;") # also change the color of labesl like red black, blue 
        self.camera_on_button.clicked.connect(self.camera_on)
        ###############################################################
        
        
        #  ################ camera off ###################
        image_camera_path_off = 'road_lane/icons/icon_camera_off.jpg'
        image_camera_off = QImage(image_camera_path_off)

        # Get the image dimensions
        image_width_camera_off = image_camera_off.width()  # Half the width
        image_height_camera_off = image_camera_off.height()   # Half the height
        self.camera_of = QPushButton(self)
        self.camera_of.setGeometry(x_common, self.y_axis - 900, width_common, image_height_camera_off)
        self.camera_of.setIcon(QIcon(image_camera_path_off))
        self.camera_of.setIconSize(QtCore.QSize(300,600))
        self.camera_of_label = QLabel("Camera Off", self)
        self.camera_of_label.setAlignment(Qt.AlignCenter)
        self.camera_of_label.setGeometry(x_common, self.y_axis - 940, width_common, 40)
        self.camera_of_label.setFont(QFont("", 16, QFont.Bold))
        self.camera_of_label.setStyleSheet("background-color: white; border: 1px solid black; padding: 10px;")

        self.camera_of.clicked.connect(self.close_window)
        ###############################################################

        #wifi status box
        # Create a WiFi status label
        self.wifi_status_label = QLabel(self)
        self.wifi_status_label.setGeometry(self.button.geometry().x(), 
                                           self.button.geometry().y() + self.button.geometry().height() + 10, 
                                           self.button.geometry().width(), 
                                           30)  
        self.wifi_status_label.setAlignment(Qt.AlignCenter)
        self.wifi_status_label.setStyleSheet("QLabel { background-color: red; border: 2px solid black; }")
        self.wifi_status_label.setText("WiFi: Checking...")

        #gps status
        self.gps_status_label = QLabel(self)
        # Set the initial text and style (assuming self.button_stop is your stop button)
        self.gps_status_label.setText("GPS Status: Checking...")
        self.gps_status_label.setStyleSheet("QLabel { background-color: red; border: 2px solid black;}")
        self.gps_status_label.setGeometry(self.button_stop.geometry().x(),
                                        self.button_stop.geometry().y() + self.button_stop.geometry().height() + 10,
                                        self.button_stop.geometry().width(),
                                        30)  # Adjust size and position as needed
        self.gps_status_label.setAlignment(Qt.AlignCenter)

        # mic status
        self.mic_status_label = QLabel(self)
        mic_label_y = self.wifi_status_label.geometry().bottom() + 10  # 10 pixels below the wifi_status_label
        self.mic_status_label.setGeometry(self.wifi_status_label.geometry().x(), mic_label_y, self.wifi_status_label.geometry().width(), 30)
        self.mic_status_label.setAlignment(Qt.AlignCenter)
        self.mic_status_label.setStyleSheet("QLabel { background-color: red; border: 2px solid black; }")
        self.mic_status_label.setText("Microphone: Checking...")

        #regonization text
        regonization_label_y = self.gps_status_label.geometry().bottom() + 10 
        self.recognized_text_label = QLabel(self)
        self.recognized_text_label.setGeometry(self.gps_status_label.geometry().x(), regonization_label_y, self.gps_status_label.geometry().width(), 30)  # Adjust the position and size as needed
        self.recognized_text_label.setText("Recognized Text: None")
        self.recognized_text_label.setStyleSheet("QLabel { background-color: grey; border: 1px solid black; }")
        self.recognized_text_label.setAlignment(Qt.AlignCenter)


        

        
        
        
        

    def init_gps(self):
        # if self.is_gps_connected():
        #     self.gps_thread = threading.Thread(target=self.read_gps, daemon=True)
        # else:
        #     print("GPS not connected. Continuing without GPS functionality.")
        pass

    def check_gps_connection(self):
        if self.is_gps_connected():
            self.gps_check_timer.stop()  # Stop checking once GPS is connected
            self.init_gps_reading()  # Initialize GPS reading
        else:
            print("GPS not connected. Checking again in 10 seconds...")

    def init_gps_reading(self):
        self.gps_thread = threading.Thread(target=self.read_gps, daemon=True)
        self.gps_thread.start()




    def check_wifi_status(self):
        # Try to connect to a common host (like Google's primary DNS server) to check for internet connectivity.
        try:
            # Timeout for the socket connection in seconds
            timeout = 1
            socket.setdefaulttimeout(timeout)
            # Try to establish a socket connection to check internet availability
            host = socket.gethostbyname("www.google.com")
            s = socket.create_connection((host, 80), 2)
            s.close()
            self.wifi_status_label.setStyleSheet("QLabel { background-color : green; border: 2px solid black; }")
            self.wifi_status_label.setText("WiFi: Connected")
        except Exception as e:
            self.wifi_status_label.setStyleSheet("QLabel { background-color : red;  border: 2px solid black;}")
            self.wifi_status_label.setText("WiFi: Not Connected")



       
    def camera_on(self):
        self.emergency_contact_label.hide()
        self.graph_widget.hide()
        self.video_label.show()
        if not self.camera_running:
            #straight line
            # self.cap = cv2.VideoCapture('road_lane/videoTest/test5.mp4')

            #rain
            #self.cap = cv2.VideoCapture('road_lane/videoTest/rain.mkv')

            #open camera
            self.cap = cv2.VideoCapture(1)

            im0s = self.capture_frame()
            im0s = cv2.cvtColor(im0s, cv2.COLOR_BGR2RGB)
            height, width, channel = im0s.shape
            bytes_per_line = 3 * width
            q_img = QImage(im0s.data, width, height, bytes_per_line, QImage.Format_RGB888)
            self.video_label.setPixmap(QPixmap.fromImage(q_img))
                
            self.camera_running = True
            self.timer.start(30)  # Start a timer to capture frames (30ms interval)
            self.camera_on_pressed = True  # Set the flag to indicate "camera_on" button is pressed
      
            
    def camera_off(self):
        self.emergency_contact_label.hide()
        if self.camera_running:
            self.camera_running = False
            self.timer.stop()  # Stop the frame capture timer
            self.camera_on_pressed = False # Reset the flag to indicate "camera_on" button is not pressed
            self.cap.release()
       

    def close_window(self):
        app.quit()
        
    
    def playNotification(self):
        if self.notification_sound_checkbox.isChecked():
            self.speech.say("Line Crossed!")
        else:
            #print("Notification sound is disabled.")
            pass

    # def label_crossed(self):
    #     self.cross_time_label = QLabel("Crossed the line", self)
    #     self.cross_time_label.setGeometry(self.x_axis - 400, self.y_axis - 1000, 250, 50)
    #     self.cross_time_label.setFont(QFont("", 16, QFont.Bold))
    #     self.cross_time_label.setStyleSheet("background-color: red; border: 1px solid black; padding: 10px;")

    def start_detection(self):
        self.emergency_contact_label.hide()
        if self.camera_running and not self.detection_running:
            self.detection_running = True
            if self.detection_running:
                self.timer.timeout.connect(self.update_frame)
            

    def stop_detection(self):
        self.emergency_contact_label.hide()
        self.show_video_label()
        if self.camera_running:
            self.camera_running = False
            self.timer.stop()  # Stop the frame capture timer
            self.camera_on_pressed = False # Reset the flag to indicate "camera_on" button is not pressed
            self.cap.release()
            
      
    def start_home(self):
        self.map_view.hide()
        self.video_label.hide()
        self.weather_label.show()
        self.graph_widget.show()
        #self.hide_all_Setting()
        self.emergency_contact_label.hide()

        if self.current_lat is not None and self.current_lon is not None:
            self.display_weather(self.current_lat, self.current_lon)
            self.display_forecast(self.current_lat, self.current_lon)
        else:
            print("GPS data not available for weather update.")


        
        
    def start_map(self):
        self.video_label.hide()  # Hide the video label
        self.weather_label.hide()
        self.graph_widget.hide()
        self.map_view.show()     # Show the map view
        # self.hide_all_Setting()
        self.emergency_contact_label.hide()
        
        # Check if GPS data is available
        if self.current_lat is not None and self.current_lon is not None:
            # Update the map with the current GPS data
            self.load_map(self.current_lat, self.current_lon, self.current_speed,
                        self.current_speed_limit, self.current_street_type,
                        QDateTime.currentDateTime())
        else:
            # Show a message or handle the case when GPS data is not available
            print("GPS data not available")

    def alert_driver(self):
        # Check if the speed limit alert is enabled
        if self.speed_limit_alert_checkbox.isChecked():
            # Logic for the alert (e.g., sound beep, show warning, etc.)
            frequency = 2500  # Set Frequency To 2500 Hertz
            duration = 1000   # Set Duration To 1000 ms == 1 second
            winsound.Beep(frequency, duration)
        else:
            # If the checkbox is not checked, do not execute the alert
            pass




    def start_setting(self):
        # Hide other UI components
        self.video_label.hide()
        self.weather_label.hide()
        self.graph_widget.hide()
        self.map_view.hide()

        # Show the settings widgets
        self.emergency_contact_label.show()



        


 
    def start_user(self):
        # Check if WiFi and GPS are connected
        
        # print( self.is_wifi_connected())
        # print( self.has_valid_gps_data())
        if not self.is_wifi_connected() or not self.has_valid_gps_data():
            # Show a warning message if either WiFi or GPS is not connected
            QMessageBox.warning(self, "Connection Error", "<font color='red'>WiFi and GPS must be connected to generate the report.</font>")
            return

        # Proceed with report generation
        reply = self.show_confirmation_dialog("Generate Report", "Do you want to generate the report?")
        if reply == QMessageBox.Yes:
                
                # Read the route log
                route = self.read_route_log()

                # Create a map
                map_file = self.create_route_map(route)

                if map_file:
                    # Convert HTML map to image
                    image_path = 'route_map.png'
                    self.convert_html_to_image(map_file, image_path)

                    # Generate a PDF
                    self.generate_pdf(image_path)

                    print("PDF generated successfully.")
                else:
                    print("Failed to generate PDF.")
 

    def query_overpass_api(self, lat, lon, query_tags):
        overpass_url = "http://overpass-api.de/api/interpreter"
        overpass_query = f"""
        [out:json];
        way(around:30.0,{lat},{lon}){query_tags};
        out;
        """
        response = requests.get(overpass_url, params={'data': overpass_query})
        return response.json()


    def get_speed_limit(self, lat, lon, default_speed=50):
        overpass_url = "http://overpass-api.de/api/interpreter"
        overpass_query = f"""
        [out:json];
        way(around:30.0,{lat},{lon})[maxspeed];
        out;
        """
        try:
            response = requests.get(overpass_url, params={'data': overpass_query})
            response.raise_for_status()
            data = response.json()
            if data['elements']:
                return int(data['elements'][0]['tags']['maxspeed'].split()[0])
            else:
                return default_speed
        except requests.RequestException:
            print("Failed to connect to Overpass API. Using default speed limit.")
            return default_speed


    
    def read_gps(self):
        while True:
            try:
                # Check if the GPS is connected
                if not self.is_gps_connected():
                    print("GPS not connected. Retrying in 10 seconds...")
                    time.sleep(10)  # Wait for 10 seconds before trying to reconnect
                    continue  # Retry the connection

                # If GPS is connected, initialize the serial connection
                self.gps_serial = serial.Serial('COM3', baudrate=9600, timeout=1)

                self.previous_lat = None
                self.previous_lon = None
                self.previous_time = time.time()

                print("GPS reading started...")

                while True:
                    data = self.gps_serial.readline()
                    if data.startswith(b'$GPGGA'):
                        msg = pynmea2.parse(data.decode('utf-8').strip())
                        current_time = time.time()

                        #testing
                        # latitude = msg.latitude
                        # longitude = msg.longitude 

                        latitude = msg.latitude
                        longitude = msg.longitude
                        if not latitude or not longitude:
                            continue  # Wait for a real GPS fix; do not use a hardcoded location.

              

                        if self.previous_lat is not None and self.previous_lon is not None:
                            
                        
                            distance = self.haversine(self.previous_lat, self.previous_lon, latitude, longitude)
                            time_diff = current_time - self.previous_time
                            speed = (distance / time_diff) * 3.6 if time_diff > 0 else 0  # Speed in km/h

                            speed_limit, street_type = self.get_speed_limit_and_type(latitude, longitude)


                             # Assign a default speed limit if None is returned
                            if speed_limit is None:
                                speed_limit = DEFAULT_SPEEDS.get('residential', 50)  # Assuming residential speed limit as default

                            # Update the stored GPS data
                            self.current_lat = latitude
                            self.current_lon = longitude
                            self.current_speed = speed
                            self.current_speed_limit = speed_limit
                            self.current_street_type = street_type

                            # Emit the signal with the updated data
                            self.update_map_signal.emit(latitude, longitude, speed, speed_limit, street_type, QDateTime.currentDateTime())
                            # Emit the signal with the updated data
                            self.gps_data_updated.emit(latitude, longitude, speed)
                            self.update_graph(speed)

                            # Alert the driver if speed exceeds the limit
                            if speed > speed_limit:
                                self.alert_driver()

                            # Print GPS data to the terminal
                            print(f"GPS Data: Lat: {latitude}, Lon: {longitude}, Speed: {speed} km/h")

                            self.previous_lat, self.previous_lon, self.previous_time = latitude, longitude, current_time

                            # Logging the route
                            self.route_log.append((latitude, longitude))
                            self.save_route_log()

                            #gps status
                            if latitude == 0 and longitude == 0:
                                self.gps_status_label.setText("GPS Status: No Data")
                                self.gps_status_label.setStyleSheet("QLabel { background-color: yellow; border: 2px solid black;}")
                            else:
                                self.gps_status_label.setText(f"GPS Status: Connected ")
                                self.gps_status_label.setStyleSheet("QLabel { background-color: green; border: 2px solid black;}")
                        else:
                            # Initialize previous_lat and previous_lon for the first time
                            self.previous_lat, self.previous_lon = msg.latitude, longitude
                            self.current_speed, self.current_speed_limit, self.current_street_type = 0, 0, 'Unknown'

            except pynmea2.ParseError as pe:
                print(f"GPS data parse error: {pe}")
            except serial.SerialException as se:
                print(f"Serial port error: {se}")
                time.sleep(10)  # Wait for 10 seconds before trying to reconnect
            except Exception as e:
                print(f"Error in GPS Data Processing: {e}")
                break  # Break the loop in case of an unexpected error
            finally:
                if self.gps_serial and self.gps_serial.is_open:
                    self.gps_serial.close()
                    print("GPS serial port closed.")




    def display_weather(self, lat, lon):
        url = f"https://api.openweathermap.org/data/2.5/weather?lat={lat}&lon={lon}&appid={self.OPENWEATHER_API_KEY}&units=metric"
        try:
            response = requests.get(url)
            response.raise_for_status()
            self.current_weather_data = response.json()  # Store the fetched data
            self.update_weather_info()  # Update the UI
            self.last_weather_update = datetime.datetime.now()  # Update the last weather update time
        except requests.RequestException as e:
            print(f"Error fetching current weather data: {e}")

    def print_weather_data(self, weather_data=None, forecast_data=None):
        try:
            # CSS for formatting the layout
            weather_info = "<style>"
            weather_info += "table { width: 100%; border-collapse: collapse; margin-top: 10px; }"
            weather_info += "th, td { border: 1px solid black; text-align: center; padding: 5px; }"
            weather_info += "th { background-color: #f2f2f2; }"
            weather_info += "td { vertical-align: top; }"
            weather_info += ".weather-data, .gps-data { width: 50%; }"
            weather_info += ".gps-data { text-align: right; }"
            weather_info += ".update-time { text-align: center; margin-top: 10px; }"
            weather_info += "</style>"

            # Start of the content in a table
            weather_info += "<table>"
            weather_info += "<tr><th class='weather-data'>Weather Information</th><th class='gps-data'>Driving Information</th></tr>"
            weather_info += "<tr>"

            # Weather data in the left column
            weather_info += "<td class='weather-data'>"
            if weather_data:
                main_weather = weather_data['weather'][0]['main']
                description = weather_data['weather'][0]['description']
                icon_code = weather_data['weather'][0]['icon']
                icon_url = f"http://openweathermap.org/img/w/{icon_code}.png"
                
                # Extract temperature, wind_speed, and visibility
                temp = weather_data['main']['temp']
                wind_speed = weather_data['wind']['speed']
                visibility = weather_data.get('visibility', 'Not available')

                # Get the base64 image string and add it to the weather_info
                base64_image = self.get_base64_image(icon_url)
                if base64_image:
                    weather_info += f"<img src='{base64_image}' style='height:50px; width:50px;' /><br>"

                weather_info += (f"<strong>Current Weather:</strong><br>"
                                f"Weather: {main_weather}, Description: {description}<br>"
                                f"Temperature: {temp}°C, Wind Speed: {wind_speed} m/s, Visibility: {visibility} meters<br>")

                # Add space or divider before Forecast
                weather_info += "<br><hr><strong>Forecast:</strong><br>"
                if forecast_data:
                    for entry in forecast_data['list'][:3]:  # Adjust the number of entries as needed
                        dt = datetime.datetime.utcfromtimestamp(entry['dt'])
                        temp = entry['main']['temp']
                        description = entry['weather'][0]['description']
                        weather_info += f"{dt.strftime('%Y-%m-%d %H:%M:%S')}: {description}, Temp: {temp}°C<br>"

            weather_info += "</td>"  # Close weather-data td


            # GPS data in the right column
            weather_info += "<td class='gps-data'>"
            if self.current_lat is not None and self.current_lon is not None:
                weather_info += f"<div>Latitude: {self.current_lat}</div>"
                weather_info += f"<div>Longitude: {self.current_lon}</div>"
                weather_info += f"<div>Speed: {self.current_speed} km/h</div>"
            weather_info += "</td>"  # Close gps-data td

            weather_info += "</tr></table>"  # Close table row and table

            # Last update time
            if self.last_weather_update:
                last_update_str = self.last_weather_update.strftime('%Y-%m-%d %H:%M:%S')
                weather_info += f"<div class='update-time'>Last Updated: {last_update_str}</div>"

            self.weather_label.setText(weather_info)
        except KeyError:
            self.weather_label.setText("Error processing weather data.")


    
    def display_forecast(self, lat, lon):
        url = f"https://api.openweathermap.org/data/2.5/forecast?lat={lat}&lon={lon}&appid={self.OPENWEATHER_API_KEY}&units=metric"
        try:
            response = requests.get(url)
            response.raise_for_status()
            self.forecast_data = response.json()  # Store the fetched data
            self.update_weather_info()  # Update the UI
            self.last_weather_update = datetime.datetime.now()  # Update the last weather update time
        except requests.RequestException as e:
            print(f"Error fetching forecast data: {e}")
            
    def update_weather_info(self):
        # Update the weather label with both current weather and forecast data
        self.print_weather_data(self.current_weather_data, self.forecast_data)

    def fetch_weather_data(self):
        if not self.OPENWEATHER_API_KEY:
            return
        if self.current_lat is not None and self.current_lon is not None:
            self.display_weather(self.current_lat, self.current_lon)
            self.display_forecast(self.current_lat, self.current_lon)
            self.last_weather_update = datetime.datetime.now()  # Update the last weather update time
        else:
            print("GPS data not available for weather update.")

    def haversine(self, lat1, lon1, lat2, lon2):
        R = 6371e3  # Radius of the Earth in meters
        phi1 = math.radians(lat1)
        phi2 = math.radians(lat2)
        delta_phi = math.radians(lat2 - lat1)
        delta_lambda = math.radians(lon2 - lon1)
        a = math.sin(delta_phi/2) * math.sin(delta_phi/2) + math.cos(phi1) * math.cos(phi2) * math.sin(delta_lambda/2) * math.sin(delta_lambda/2)
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
        return R * c  # Distance in meters
    
    
    


    # Function to get the speed limit and street type
    def get_speed_limit_and_type(self, lat, lon):
        try:
            data = self.query_overpass_api(lat, lon, '["maxspeed"]')
            street_type = None
            speed_limit = None
            if data:
                for element in data.get('elements', []):
                    if 'maxspeed' in element.get('tags', {}):
                        speed_limit = int(element['tags']['maxspeed'].split()[0])
                        street_type = element.get('tags', {}).get('highway', '')
                        break
            if not speed_limit:
                data = self.query_overpass_api(lat, lon, '["highway"]')
                if data:
                    for element in data.get('elements', []):
                        street_type = element.get('tags', {}).get('highway', '')
                        if street_type:
                            if street_type == 'motorway' and self.is_built_up_area(lat, lon):
                                speed_limit = 50  # Reduced speed limit for expressways in built-up areas
                            else:
                                speed_limit = DEFAULT_SPEEDS.get(street_type, 30)  # Use default if no specific match
                            break
            return speed_limit, street_type
        except Exception as e:
            print(f"Error retrieving data from Overpass API: {e}")
            # Use a default speed limit or a different method to get speed limit
            speed_limit = DEFAULT_SPEEDS.get('residential', 50)
            street_type = 'Unknown'
        return speed_limit, street_type


# Function to determine if the location is within a built-up area
    def is_built_up_area(self,lat, lon):
        query_types = '["landuse"="residential"]["landuse"="commercial"]["landuse"="industrial"]'
        data = self.query_overpass_api(lat, lon, query_types)
        return bool(data and data.get('elements'))
    
    def is_gps_connected(self):
        try:
            # Open the GPS serial port
            self.gps_serial = serial.Serial('COM3', baudrate=9600, timeout=1)
            # Test read
            self.gps_serial.readline()
            # Close immediately after check
            self.gps_serial.close()
            return True
        except Exception as e:
            print(f"GPS connection error: {e}")
            return False


    def load_map(self, lat, lon, speed, speed_limit, street_type, update_time):
        # This method should only update the map, not change its visibility
        map_html = create_map(lat, lon, speed, speed_limit, street_type, update_time)
        local_url = QtCore.QUrl.fromLocalFile(os.path.abspath(map_html))
        self.map_view.load(local_url)

    

    def show_video_label(self):
        self.map_view.hide()  # Hide the map view
        self.video_label.show()  # Show the video label


    def update_gps_display(self, lat, lon, speed):
        # Update the weather label with the new GPS data
        self.current_lat = lat
        self.current_lon = lon
        self.current_speed = speed
        self.print_weather_data(self.current_weather_data, self.forecast_data)

    def update_graph(self, new_speed):
        # Append new data
        self.x_data.append(len(self.x_data))  # Assuming each update is a new time point
        self.y_data.append(new_speed)

        # Clear and update plot
        self.ax.clear()
        self.ax.plot(self.x_data, self.y_data, 'b-', label='Speed')  # 'b-' sets the line color to blue

        # Calculate and plot the average speed
        if self.y_data:
            avg_speed = np.mean(self.y_data)
            self.ax.axhline(y=avg_speed, color='r', linestyle='--', label=f'Average Speed: {avg_speed:.2f} km/h')

        # Setting the title and labels
        self.ax.set_title('Speed Over Time')
        self.ax.set_xlabel('Time')
        self.ax.set_ylabel('Speed (km/h)')
        self.ax.legend()

        self.canvas.draw()

    def get_base64_image(self, url):
        try:
            response = requests.get(url)
            response.raise_for_status()
            image_data = response.content
            base64_data = base64.b64encode(image_data).decode()
            return f"data:image/png;base64,{base64_data}"
        except requests.RequestException as e:
            print(f"Error fetching image: {e}")
            return None
        
    def is_gps_connected(self):
        try:
            # Open the GPS serial port
            self.gps_serial = serial.Serial('COM3', baudrate=9600, timeout=1)
            # Test read
            self.gps_serial.readline()
            # Close immediately after check
            self.gps_serial.close()
            return True
        except Exception as e:
            print(f"GPS connection error: {e}")
            return False

    def check_gps_connection(self):
        if self.is_gps_connected():
            self.gps_status_label.setText("GPS Status: Connected")
            self.gps_status_label.setStyleSheet("QLabel { background-color: green; border: 2px solid black;}")
            self.gps_check_timer.stop()  # Stop checking once GPS is connected
            self.init_gps_reading()  # Initialize GPS reading
        else:
            self.gps_status_label.setText("GPS Status: Not Connected")
            self.gps_status_label.setStyleSheet("QLabel { background-color: red; border: 2px solid black;}")

    ############function logging file #############    
    def save_route_log(self):
        with open('route_log.txt', 'a') as file:  # Open in append mode
            if self.route_log:
                # Append only the new data
                for lat, lon in self.route_log:
                    file.write(f"{lat}, {lon}\n")
                # Clear the route log list after saving
                self.route_log.clear()

    def read_route_log(self):
        route = []
        with open('route_log.txt', 'r') as file:
            for line in file:
                lat, lon = map(float, line.strip().split(', '))
                route.append((lat, lon))
        return route
    
    def create_route_map(self, route):
        if not route:
            print("No route data available.")
            return None

        m = folium.Map(location=route[0], zoom_start=30)
        folium.PolyLine(route, color="red", weight=2.5, opacity=1).add_to(m)

        # Fit the map to the bounds of the route
        m.fit_bounds([route[0], route[-1]])

        m.save('route_map.html')
        return 'route_map.html'


        
    
    def convert_html_to_image(self, html_file, output_image):
        options = webdriver.ChromeOptions()
        options.add_argument('--headless')
        options.add_argument('--window-size=1920,1080')  # Large window size for better quality

        driver = webdriver.Chrome(options=options)
        driver.get("file://" + os.path.abspath(html_file))
        driver.save_screenshot(output_image)
        driver.quit()




    def generate_pdf(self, image_path):
        pdf_path = "route.pdf"
        c = canvas.Canvas(pdf_path, pagesize=letter)

        # Capture end time
        end_time = datetime.datetime.now()
        route = self.read_route_log()  # Read route log

        if route:
            # Calculate total distance
            total_distance = self.haversine(route[0][0], route[0][1], route[-1][0], route[-1][1])

        try:
            # Title for the first page
            c.setFont("Helvetica-Bold", 16)
            title_y_position = 770
            c.drawString(200, title_y_position, "Route Map Overview")

            # Add image of the route on the first page
            img = Image.open(image_path)
            img_width, img_height = img.size
            aspect = img_height / float(img_width)
            max_width, max_height = 500, 500

            # Adjust the image size
            if aspect > 1:
                img_height = min(max_height, img_height)
                img_width = img_height / aspect 
            else:
                img_width = min(max_width, img_width)
                img_height = img_width * aspect

            # Calculate position to center the image
            x_position = (letter[0] - img_width) / 2
            y_position = (letter[1] - img_height) / 2

            c.drawImage(image_path, x_position, y_position, width=img_width, height=img_height)

            # Move to the next page for details
            c.showPage()

            # Title for the second page
            c.setFont("Helvetica-Bold", 16)
            c.drawString(200, 750, "Route Map Information")  # Adjusted y-position for visibility

            # Add details in a table format on the second page
            c.setFont("Helvetica", 12)
            details_y_position = 720  # Starting position for the details
            c.drawString(50, details_y_position, f"Start Time: {self.start_time.strftime('%Y-%m-%d %H:%M:%S')}")
            c.drawString(50, details_y_position - 20, f"End Time: {end_time.strftime('%Y-%m-%d %H:%M:%S')}")
            c.drawString(50, details_y_position - 40, f"Total Distance: {total_distance:.2f} meters")

            c.drawString(50, details_y_position - 60, "Route Coordinates:")
            y_position = details_y_position - 80
            for lat, lon in route:
                c.drawString(50, y_position, f"{lat}, {lon}")
                y_position -= 20
                if y_position < 50:  # Check for page end
                    c.showPage()  # Add a new page
                    y_position = 750  # Reset y_position for the new page

        finally:
            c.save()  # Ensure the file is saved











    def get_image_dimensions(self, image_path):
        # Open the image and get its size
        img = Image.open(image_path)
        return img.size  # Returns (width, height)

    def capture_screenshots_along_route(route, output_folder):
        if not route:
            print("No route data available.")
            return

        driver = webdriver.Chrome()
        for i, location in enumerate(route):
            # Create a map for each location
            m = folium.Map(location=location, zoom_start=16)
            folium.PolyLine(route, color="red", weight=2.5, opacity=1).add_to(m)
            map_file = f'{output_folder}/temp_map_{i}.html'
            m.save(map_file)

            # Open the map and take a screenshot
            driver.get("file://" + os.path.abspath(map_file))
            screenshot_file = f'{output_folder}/screenshot_{i}.png'
            driver.save_screenshot(screenshot_file)
            time.sleep(1)  # Adjust timing as needed

        driver.quit()
   
    def save_contact(self):
        # Retrieve the input text
        contact_number = self.emergency_contact_input.text().strip()

        # Validate the contact number
        if self.is_valid_phone_number(contact_number):
            # Update the emergency contact number with the user input
            self.emergency_contact_number = f'whatsapp:+{contact_number}'
            print(f"Saved Emergency Contact: {self.emergency_contact_number}")
            # Optionally, show a confirmation message to the user
            QMessageBox.information(self, "Success", "Emergency contact number saved successfully.")
        else:
            # Show an error message
            QMessageBox.warning(self, "Invalid Input", "Please enter a valid contact number.")


    def hide_all_Setting(self):
        self.emergency_contact_label.hide()
        self.emergency_contact_input.hide()
        self.save_contact_button.hide()
        self.settings_title_label.hide()

    def speed_limit_alert_changed(self, state):
        if state == Qt.Checked:
            print("Speed limit alert is enabled")
        else:
            print("Speed limit alert is disabled")

    def send_emergency_message(self):
        if self.emergency_message_checkbox.isChecked():
            # Check if GPS data is available
            if self.current_lat != 0 and self.current_lon != 0:
                location_info = f"Latitude: {self.current_lat}, Longitude: {self.current_lon}"
                google_maps_link = f"https://www.google.com/maps/?q={self.current_lat},{self.current_lon}"
            else:
                location_info = self.get_address_from_ip()
                google_maps_link = f"https://www.google.com/maps/search/?api=1&query={location_info.replace(' ', '+')}"

            message_body = f"Emergency alert! The vehicle has crossed lane lines repeatedly.\nLocation: {location_info}\nGoogle Maps: {google_maps_link}"

            try:
                account_sid = os.getenv("TWILIO_ACCOUNT_SID", "")
                auth_token = os.getenv("TWILIO_AUTH_TOKEN", "")
                sender = os.getenv("TWILIO_WHATSAPP_FROM", "")
                if not all((account_sid, auth_token, sender, self.emergency_contact_number)):
                    print("Emergency messaging is not configured.")
                    return
                client = Client(account_sid, auth_token)

                message = client.messages.create(
                    body=message_body,
                    from_=sender,
                    to=self.emergency_contact_number  # Replace with your phone number
                )
                print(f"Emergency message sent: {message.sid}")
            except Exception as e:
                print(f"Failed to send emergency message: {e}")
        else:
            #print("Emergency messaging is disabled.")
            pass

    def get_public_ip_address(self):
        try:
            response = requests.get('https://icanhazip.com')
            if response.status_code == 200:
                return response.text.strip()
            else:
                return None
        except requests.RequestException as e:
            print(f"Error fetching public IP address: {e}")
            return None

    def get_address_from_ip(self):
        ip_address = self.get_public_ip_address()
        if ip_address:
            try:
                response = requests.get(f'http://ip-api.com/json/{ip_address}')
                if response.status_code == 200:
                    data = response.json()
                    if data['status'] == 'success':
                        return f"{data['city']}, {data['country']}"
                    else:
                        return "Location not available"
                else:
                    return "Location not available"
            except requests.RequestException as e:
                print(f"Error fetching location from IP address: {e}")
                return "Location not available"
        else:
            return "Location not available"
        
    def create_speed_limit_settings(self):
        self.speed_limit_inputs = {}
        self.error_labels = {}

        # Assuming speed_setting_separator's geometry is already set
        separator_bottom = self.speed_setting_separator.geometry().bottom()

        # Title Label
        title_label_y = separator_bottom + 10  # 10 pixels below the separator
        title_label = QLabel("Adjust Speed Limits", self.emergency_contact_label)
        title_label.setGeometry(50, title_label_y, 300, 30)
        title_label.setFont(QFont("", 16, QFont.Bold))

        road_types = ['motorway', 'trunk', 'primary', 'secondary', 'tertiary', 'unclassified', 'residential']
        y_position = title_label_y + 40  # Start 40 pixels below the title label

        for road_type in road_types:
            # Create Label
            label = QLabel(f"{road_type.capitalize()} speed limit:", self.emergency_contact_label)
            label.setGeometry(50, y_position, 200, 30)

            # Create Input Field
            input_field = QLineEdit(self.emergency_contact_label)
            input_field.setGeometry(260, y_position, 100, 30)
            input_field.setText(str(DEFAULT_SPEEDS[road_type]))

            self.speed_limit_inputs[road_type] = input_field
            y_position += 40  # Increase the Y position for the next input field

        for road_type, input_field in self.speed_limit_inputs.items():
            # Create Error Label
            error_label = QLabel("Invalid input", self.emergency_contact_label)
            error_label.setGeometry(input_field.geometry().right() + 10, input_field.geometry().y(), 150, 30)
            error_label.setStyleSheet("color: red;")
            error_label.hide()

            self.error_labels[road_type] = error_label
        
        # Save button
        self.save_speeds_button = QPushButton("Save Speed Limits", self.emergency_contact_label)
        self.save_speeds_button.setGeometry(50, y_position, 200, 30)
        self.save_speeds_button.clicked.connect(self.save_speed_limits)



    def save_speed_limits(self):
        valid = True
        new_speed_limits = {}  # Temporary dictionary to store new speed limits

        for road_type, input_field in self.speed_limit_inputs.items():
            speed_limit_str = input_field.text().strip()
            error_label = self.error_labels[road_type]

            if not self.is_valid_speed_limit(speed_limit_str):
                valid = False
                error_label.setText("Invalid speed limit")
                error_label.show()
            else:
                error_label.hide()
                new_speed_limits[road_type] = float(speed_limit_str)  # Store the valid speed limit

        if valid:
            # Update the DEFAULT_SPEEDS with new speed limits
            for road_type, speed_limit in new_speed_limits.items():
                DEFAULT_SPEEDS[road_type] = speed_limit

            QMessageBox.information(self, "Success", "Speed limits updated successfully.")
        else:
            QMessageBox.warning(self, "Invalid Input", "Please correct the invalid speed limits.")


    def show_confirmation_dialog(self, title, message):
        msgBox = QMessageBox(self)
        msgBox.setIcon(QMessageBox.Question)
        msgBox.setWindowTitle(title)
        msgBox.setText(message)
        msgBox.setStandardButtons(QMessageBox.Yes | QMessageBox.No)
        msgBox.setDefaultButton(QMessageBox.No)
        msgBox.move(self.frameGeometry().center())  # Center the message box
        return msgBox.exec_()
    

    #validation
    def is_valid_phone_number(self, number):
        # Regular expression for validating a phone number
        # This is a simple example and might need to be adjusted based on your requirements
        pattern = r"^\+?\d{10,15}$"  # International-format phone number
        return re.match(pattern, number) is not None
    
    def is_valid_speed_limit(self, speed_limit):
        try:
            speed = float(speed_limit)
            return 0 <= speed <= 200  # Example range: 0 to 200 km/h
        except ValueError:
            return False
        
    # Helper method to check WiFi connection status
    def is_wifi_connected(self):
        try:
            # Try to establish a socket connection to check internet availability
            host = socket.gethostbyname("www.google.com")
            s = socket.create_connection((host, 80), 2)
            s.close()
            return True
        except Exception as e:
            return False
        
    def has_valid_gps_data(self):
        # Check if latitude and longitude are valid
        return self.current_lat is not None and self.current_lon is not None and self.current_lat != 0 and self.current_lon != 0

    def listen_for_commands(self):
        while not self.stop_listening:
            with self.microphone as source:
                self.recognizer.adjust_for_ambient_noise(source)
                print("Listening for commands...")
                audio_data = self.recognizer.listen(source)

            try:
                # Use Google Cloud Speech-to-Text
                credential_path = os.getenv("SPEECH_CREDENTIALS_PATH", "road_lane/voice/voiceKey.json")
                if not os.path.isfile(credential_path):
                    time.sleep(1)
                    continue
                with open(credential_path, encoding="utf-8") as credentials_file:
                    text = self.recognizer.recognize_google_cloud(audio_data, credentials_json=credentials_file.read())
                print(f"Recognized: {text}")
                self.recognized_text_label.setText(f"Recognized Text: {text}")
                self.reset_label_timer.start()  # Start the timer

                # Check for specific voice commands
                if "open dashboard" in text.lower():
                    self.start_home()
                    self.speech.say("openning dashboard") 
                #maps
                elif "open maps" in text.lower():
                    self.start_map()
                    self.speech.say("openning maps")  
                #report
                # elif "make a report" in text.lower():
                #     self.start_user()
                #     self.speech.say("generating report")
                #   
                #settings
                elif "open setting" in text.lower():
                    self.trigger_setting()
                #open camera
                elif "open camera" in text.lower():
                    self.trigger_camera_on()
                #close camera
                elif "close camera" in text.lower():
                    self.close_window() 

                #start processing   
                elif "process" in text.lower():
                    self.start_detection()

                #stop processing
                elif "stop " in text.lower():
                    self.stop_detection()
                    self.speech.say("stoping processing")

            except sr.UnknownValueError:
                self.recognized_text_label.setText(f"could not understand audio")
                print("Google Speech Recognition could not understand audio")
            except sr.RequestError as e:
                self.recognized_text_label.setText(f"Could not request results")

                print(f"Could not request results from Google Speech Recognition service; {e}")

            # Optional delay to prevent rapid re-listening in case of a quick response
        time.sleep(0.05)

    def trigger_setting(self):
        self.setting.clicked.emit()

    def trigger_camera_on(self):
        self.camera_on_button.clicked.emit()

    def closeEvent(self, event):
        # Stop listening when the application is closing
        self.stop_listening = True
        self.listen_thread.join()  # Wait for the listening thread to finish
        event.accept()

    def check_microphone_status(self):
        try:
            with sr.Microphone() as source:
                # Try to record a small amount of audio
                self.recognizer.record(source, duration=1)
            self.mic_status_label.setStyleSheet("QLabel { background-color : green; border: 2px solid black; }")
            self.mic_status_label.setText("Microphone: Connected")
        except Exception as e:
            self.mic_status_label.setStyleSheet("QLabel { background-color : red; border: 2px solid black;}")
            self.mic_status_label.setText("Microphone: Not Connected")

    def reset_recognized_text(self):
        self.recognized_text_label.setText("Recognized Text: None")
        self.reset_label_timer.stop()  # Stop the timer

#detect lane ------------------------------------------
    def intersect(self ,A, B, C, D):
        def ccw(A, B, C):
            return (C[1] - A[1]) * (B[0] - A[0]) > (B[1] - A[1]) * (C[0] - A[0])
        return ccw(A, C, D) != ccw(B, C, D) and ccw(A, B, C) != ccw(A, B, D)
    
    def capture_frame(self):
        ret, im0s = self.cap.read()
        
        # (480, 640, 3)
        if not ret:
            self.timer.stop()
            return 
        return im0s

   
    def update_frame(self):
        global frameCount ,logo_straight, logo_cross
        im0s = self.capture_frame()
       
        height, width, _ = im0s.shape 

        
        reference_point = (width // 2, height - 20)
        # print(reference_point)
        ratio = width/200000
        # cv2.circle(im0s, reference_point, 10, (0, 255, 0), -1)
        new_height = height // 10
        new_width = width // 10

        logo_straight = cv2.resize(logo_straight, (new_width, new_height))
        logo_cross = cv2.resize(logo_cross, (new_width, new_height))

        img = letterbox(im0s, 640, stride=32, auto=True)[0]
        img = img.transpose((2, 0, 1))[::-1]
        img = np.ascontiguousarray(img)
        img = torch.from_numpy(img).to(device)
        img = img.float()
        img /= 255.0
        if img.ndimension() == 3:
            img = img.unsqueeze(0)
        pred = model(img)
        
        pred = non_max_suppression(pred, 0.6, 0.2, max_det=1000)

        im0s = lane_detector.detect_lanes(im0s)
 

        annotator = Annotator(im0s, line_width=2 ,pil=not ascii)
        for det in pred:
            if det is not None and len(det):
                det[:, :4] = scale_boxes(img.shape[2:], det[:, :4], im0s.shape).round()
                for *xyxy, conf, cls in reversed(det):
                    label = f'{names[int(cls)]} {conf:.2f}'
                    im0s = cv2.rectangle(im0s, (int(xyxy[0]), int(xyxy[1])), (int(xyxy[2]), int(xyxy[3])), (255, 0, 0), 2)
                    im0s = cv2.putText(im0s, label, (int(xyxy[0]), int(xyxy[1]) - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)
                    mid_x = int(xyxy[0]+ xyxy[2])/2
                    mid_y = int(xyxy[1]+xyxy[3])/2
                    apx_distance = round((((height-int(xyxy[3])))*ratio)*4.5,1)
                    mid_xy =[mid_x,mid_y]
                    try:
                        annotator.dist(mid_xy, apx_distance)
                    except:
                        pass

                    lane_points = lane_detector.lanes_points
                    left_lane_points = lane_points[1]
                    right_lane_points = lane_points[2]

                  
                    
                    arrow_start = (600 , 480)  # adjust arrow staring point  720  , 1280 here (600 is the postion of x axis and 480 y axis  you can log or short the arroe coordinates if the arroe the crooses the line the crooses shoewlabel show and alert sound ringing)
                
                    arrow_end = (600, 400) # adjust arrow ending  point
               
                    cv2.arrowedLine(im0s, arrow_start, arrow_end, (0, 0, 255), 3, tipLength=0.5)
                    if left_lane_points and len(left_lane_points) >= 2:
                        crossed_left_lane = self.intersect(left_lane_points[0], left_lane_points[-1], arrow_start, arrow_end)
                    else:
                        crossed_left_lane = False

                    if right_lane_points and len(right_lane_points) >= 2:
                        crossed_right_lane = self.intersect(right_lane_points[0], right_lane_points[-1], arrow_start, arrow_end)
                    else:
                        crossed_right_lane = False

                    current_time = time.time()
                    if crossed_left_lane or crossed_right_lane:
                        im0s[500:500 + logo_cross.shape[0], 500:500 + logo_cross.shape[1]] = logo_cross
                        cv2.putText(im0s, 'Crossed', (510, 450), cv2.FONT_HERSHEY_COMPLEX_SMALL, 1, (0, 0, 255), 2)
                        self.cross_time_label.show()
                        self.straight_line_label.hide()
                        self.playNotification()
                        time.sleep(0.05)
                        if self.first_cross_time is None:
                            # First crossing
                            self.first_cross_time = current_time
                            self.cross_counter = 1
                            self.last_increment_time = current_time
                            #print("First crossing detected. Counter:", self.cross_counter)
                        else:
                            # Subsequent crossings with a cooldown of 5 seconds
                            if current_time - self.last_increment_time >= 5:
                                self.cross_counter += 1
                                self.last_increment_time = current_time
                                print("Crossing detected after cooldown. Counter:", self.cross_counter)

                        if self.cross_counter >= 6:
                            #print("Sending emergency message. Counter:", self.cross_counter)
                            self.send_emergency_message()
                            # Reset after sending the message
                            self.first_cross_time = None
                            self.cross_counter = 0
                            self.last_increment_time = None

                    # Reset if 60 seconds passed since the first crossing
                    elif self.first_cross_time and current_time - self.first_cross_time > 60:
                        #print("60 seconds passed since first crossing. Resetting counter.")
                        self.first_cross_time = None
                        self.cross_counter = 0
                        self.last_increment_time = None
                 
                    
                    else:
                        im0s[500:500 + logo_straight.shape[0], 500:500 + logo_straight.shape[1]] = logo_straight
                        cv2.putText(im0s, 'Keep Straight', (510, 450), cv2.FONT_HERSHEY_COMPLEX_SMALL, 1, (0, 255, 0), 2)
                        self.cross_time_label.hide()
                        self.straight_line_label.show()


        frameCount += 1
        fps_end_time = datetime.datetime.now()
        time_diff = fps_end_time - fps_start_time
        fps = (frameCount / time_diff.seconds) if time_diff.seconds != 0 else 0.0
        fps_text = "FPS: {:.2f}".format(fps)
        cv2.putText(im0s, fps_text, (5, 30), cv2.FONT_HERSHEY_COMPLEX_SMALL, 1, (0, 0, 255), 1)

        im0s = cv2.cvtColor(im0s, cv2.COLOR_BGR2RGB)
        height, width, channel = im0s.shape
   
        bytes_per_line = 3 * width
        q_img = QImage(im0s.data, width, height, bytes_per_line, QImage.Format_RGB888)
        self.video_label.setPixmap(QPixmap.fromImage(q_img))
                
      


def letterbox(im, new_shape=(640, 640), color=(114, 114, 114), auto=True, scaleFill=False, scaleup=True, stride=32):
    shape = im.shape[:2]
    if isinstance(new_shape, int):
        new_shape = (new_shape, new_shape)
    r = min(new_shape[0] / shape[0], new_shape[1] / shape[1])
    r = min(r, 1.0)
    ratio = r, r
    new_unpad = int(round(shape[1] * r)), int(round(shape[0] * r))
    dw, dh = new_shape[1] - new_unpad[0], new_shape[0] - new_unpad[1]
    dw, dh = np.mod(dw, stride), np.mod(dh, stride)
    dw /= 2
    dh /= 2
    im = cv2.resize(im, new_unpad, interpolation=cv2.INTER_LINEAR)
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    im = cv2.copyMakeBorder(im, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
    return im, ratio, (dw, dh)


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = App()
    window.setWindowIcon(QIcon('road_lane/icons/icon_system.png'))
    # window.showFullScreen()
    window.show()
    sys.exit(app.exec_())




