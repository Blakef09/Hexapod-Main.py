# -*- coding: utf-8 -*-
import threading
import heapq
import time
import cv2
import numpy as np
import cmd
print("Using cmd module from:", cmd.__file__)
import pygame
import sys
import math
import os
os.environ["QT_AUTO_SCREEN_SCALE_FACTOR"] = "1"
os.environ["QT_ENABLE_HIGHDPI_SCALING"] = "1"
from ui_led import Ui_led
from ui_face import Ui_Face
from ui_client import Ui_client
from PyQt5 import QtCore, QtGui, QtWidgets
from PyQt5.QtCore import *
from PyQt5.QtWidgets import *
from PyQt5.QtGui import *
from Client import *
from Calibration import *
from queue import PriorityQueue
from Navigation import astar
from collections import deque


class MyWindow(QMainWindow, Ui_client):
    def __init__(self):
        super(MyWindow, self).__init__()
        self.setupUi(self)

        # Navigation Button
        self.navButton = QPushButton(self)

        self.navButton.setText("Navigation")

        self.navButton.setGeometry(
            50,
            50,
            150,
            50
        )

        self.navButton.show()

        self.navButton.clicked.connect(
            self.showNavigationWindow
        )

        self.setWindowIcon(QIcon('Picture/logo_Mini.png'))
        self.Video.setScaledContents(True)
        self.Video.setPixmap(QPixmap('Picture/Spider_client.png'))

        self.client = Client()
        file = open('IP.txt', 'r')
        self.lineEdit_IP_Adress.setText(str(file.readline()))
        file.close()

        self.Key_W = False
        self.Key_A = False
        self.Key_S = False
        self.Key_D = False
        self.Key_Space = False

        self.jump_pressed = False
        self.navigationWindow = None

        # ---- FIX: replaces stop_thread.py. Threads check this event instead
        # of being force-killed, which is unsafe on Python 3.9+/3.12. ----
        self._shutdown_event = threading.Event()
        self.videoThread = None
        self.instructionThread = None

        # Button click event
        self.Button_Connect.clicked.connect(self.connect)
        self.Button_Video.clicked.connect(self.video)
        self.Button_IMU.clicked.connect(self.imu)
        self.Button_Calibration.clicked.connect(self.showCalibrationWindow)
        self.Button_LED.clicked.connect(self.showLedWindow)
        self.Button_Face_ID.clicked.connect(self.showFaceWindow)
        self.Button_Face_Recognition.clicked.connect(self.faceRecognition)
        self.Button_Sonic.clicked.connect(self.sonic)
        self.Button_Relax.clicked.connect(self.relax)
        self.Button_Buzzer.pressed.connect(self.buzzer)
        self.Button_Buzzer.released.connect(self.buzzer)



        # Slider
        self.slider_head.setMinimum(50)
        self.slider_head.setMaximum(180)
        self.slider_head.setSingleStep(1)
        self.slider_head.setValue(90)
        self.slider_head.valueChanged.connect(self.headUpAndDown)

        self.slider_head_1.setMinimum(0)
        self.slider_head_1.setMaximum(180)
        self.slider_head_1.setSingleStep(1)
        self.slider_head_1.setValue(90)
        self.slider_head_1.valueChanged.connect(self.headLeftAndRight)

        self.slider_speed.setMinimum(2)
        self.slider_speed.setMaximum(10)
        self.slider_speed.setSingleStep(1)
        self.slider_speed.setValue(8)
        self.slider_speed.valueChanged.connect(self.speed)
        self.client.move_speed = str(self.slider_speed.value())

        self.slider_roll.setMinimum(-15)
        self.slider_roll.setMaximum(15)
        self.slider_roll.setSingleStep(1)
        self.slider_roll.setValue(0)
        self.slider_roll.valueChanged.connect(self.setRoll)

        self.slider_Z.setMinimum(-20)
        self.slider_Z.setMaximum(20)
        self.slider_Z.setSingleStep(1)
        self.slider_Z.setValue(0)
        self.slider_Z.valueChanged.connect(self.setZ)

        # checkbox
        self.ButtonActionMode1.setChecked(True)
        self.ButtonActionMode1.toggled.connect(lambda: self.actionMode(self.ButtonActionMode1))
        self.ButtonActionMode2.setChecked(False)
        self.ButtonActionMode2.toggled.connect(lambda: self.actionMode(self.ButtonActionMode2))
        self.ButtonGaitMode1.setChecked(True)
        self.ButtonGaitMode1.toggled.connect(lambda: self.gaitMode(self.ButtonGaitMode1))
        self.ButtonGaitMode2.setChecked(False)
        self.ButtonGaitMode2.toggled.connect(lambda: self.gaitMode(self.ButtonGaitMode2))

        # Timer
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh_image)

        self.timer_power = QTimer(self)
        self.timer_power.timeout.connect(self.power)

        self.timer_sonic = QTimer(self)
        self.timer_sonic.timeout.connect(self.getSonicData)

        # Variable
        self.power_value = [100, 100]
        self.move_point = [325, 635]
        self.move_flag = False
        self.drawpoint = [[800, 180], [800, 650]]
        self.action_flag = 1
        self.gait_flag = 1

        # Radar UI - stores distance for angles 0-180
        self.scan_distances = [0] * 181

        self.setMinimumSize(1200, 800)
        self.showMaximized()

        pygame.init()
        pygame.joystick.init()

        self.joy = None
        if pygame.joystick.get_count() > 0:
            self.joy = pygame.joystick.Joystick(0)
            self.joy.init()

        self.controller_timer = QTimer(self)
        self.controller_timer.timeout.connect(self.read_controller)
        self.controller_timer.start(50)

        self.label_controller = QLabel(self)
        self.label_controller.setGeometry(20, 20, 200, 30)
        self.label_controller.setText("Controller: Checking...")

        self.Button_Navigation = QPushButton(
            "Navigation",
            self
        )

        self.Button_Navigation.setGeometry(
            20,
            500,
            150,
            40
        )

        self.Button_Navigation.clicked.connect(
            self.showNavigationWindow
        )

    # keyboard
    def keyPressEvent(self, event):
        if self.joy is not None:
            return
        if (event.key() == Qt.Key_C):
            print("C")
            self.connect()
        if (event.key() == Qt.Key_V):
            try:
                print("V")
                self.video()
            except Exception as e:
                print(e)

        if (event.key() == Qt.Key_R):
            print("R")
            self.relax()
        if (event.key() == Qt.Key_L):
            print("L")
            self.showLedWindow()
        if (event.key() == Qt.Key_B):
            print("B")
            self.imu()
        if (event.key() == Qt.Key_F):
            print("F")
            self.faceRecognition()
        if (event.key() == Qt.Key_U):
            print("U")
            self.sonic()
        if (event.key() == Qt.Key_I):
            print("I")
            self.showFaceWindow()
        if (event.key() == Qt.Key_T):
            print("T")
            self.showCalibrationWindow()
        if (event.key() == Qt.Key_Y):
            print("Y")
            self.buzzer()

        if event.isAutoRepeat():
            pass
        else:
            if event.key() == Qt.Key_W:
                self.Key_W = True
                print("W")
                self.move_point = [325, 535]
                self.move()
            elif event.key() == Qt.Key_S:
                self.Key_S = True
                print("S")
                self.move_point = [325, 735]
                self.move()
            elif event.key() == Qt.Key_A:
                self.Key_A = True
                print("A")
                self.move_point = [225, 635]
                self.move()
            elif event.key() == Qt.Key_D:
                self.Key_D = True
                print("D")
                self.move_point = [425, 635]
                self.move()

    def keyReleaseEvent(self, event):
        if self.joy is not None:
            return
        if (event.key() == Qt.Key_W):
            if not (event.isAutoRepeat()) and self.Key_W == True:
                print("release W")
                self.Key_W = False
                self.move_point = [325, 635]
                self.move()
        elif (event.key() == Qt.Key_A):
            if not (event.isAutoRepeat()) and self.Key_A == True:
                print("release A")
                self.Key_A = False
                self.move_point = [325, 635]
                self.move()
        elif (event.key() == Qt.Key_S):
            if not (event.isAutoRepeat()) and self.Key_S == True:
                print("release S")
                self.Key_S = False
                self.move_point = [325, 635]
                self.move()
        elif (event.key() == Qt.Key_D):
            if not (event.isAutoRepeat()) and self.Key_D == True:
                print("release D")
                self.Key_D = False
                self.move_point = [325, 635]
                self.move()

    def paintEvent(self, e):
        try:
            qp = QPainter()
            qp.begin(self)
            qp.setPen(QPen(Qt.white, 2, Qt.SolidLine))
            qp.drawRect(700, 80, 200, 200)
            qp.drawRect(700, 550, 200, 200)
            qp.setRenderHint(QPainter.Antialiasing)

            # steering wheel
            qp.setPen(Qt.NoPen)
            qp.setBrush(QBrush(Qt.gray))
            qp.drawEllipse(QPoint(325, 635), 100, 100)
            qp.setBrush(QBrush(QColor(0, 138, 255)))
            qp.drawEllipse(QPoint(self.move_point[0], self.move_point[1]), 15, 15)
            qp.setPen(QPen(QColor(0, 138, 255), 2, Qt.SolidLine))
            x1 = round(math.sqrt(100 ** 2 - (self.move_point[1] - 635) ** 2) + 325)
            y1 = round(math.sqrt(100 ** 2 - (self.move_point[0] - 325) ** 2) + 635)
            qp.drawLine(x1, self.move_point[1], 650 - x1, self.move_point[1])
            qp.drawLine(self.move_point[0], 1270 - y1, self.move_point[0], y1)

            # attitude
            qp.drawLine(self.drawpoint[0][0], 80, self.drawpoint[0][0], 280)
            qp.drawLine(700, self.drawpoint[0][1], 900, self.drawpoint[0][1])
            self.label_attitude.move(self.drawpoint[0][0] + 10, self.drawpoint[0][1] + 10)
            pitch = round((180 - self.drawpoint[0][1]) / 100.0 * 15)
            yaw = round((self.drawpoint[0][0] - 800) / 100.0 * 15)
            self.label_attitude.setText(str((yaw, pitch)))

            # position
            qp.drawLine(self.drawpoint[1][0], 550, self.drawpoint[1][0], 750)
            qp.drawLine(700, self.drawpoint[1][1], 900, self.drawpoint[1][1])
            self.label_position.move(self.drawpoint[1][0] + 10, self.drawpoint[1][1] + 10)
            y = round((650 - self.drawpoint[1][1]) / 100.0 * 40)
            x = round((self.drawpoint[1][0] - 800) / 100.0 * 40)
            self.label_position.setText(str((x, y)))

            # Radar UI
            radar_center_x = 525
            radar_center_y = 280
            radar_radius = 150

            qp.setPen(QPen(QColor(0, 255, 0, 100), 2, Qt.SolidLine))
            qp.drawArc(radar_center_x - radar_radius, radar_center_y - radar_radius,
                       radar_radius * 2, radar_radius * 2, 0, 180 * 16)

            qp.setPen(QPen(Qt.red, 4, Qt.SolidLine))
            for angle in range(181):
                dist = getattr(self, 'scan_distances', [0] * 181)[angle]
                if dist > 0:
                    scaled_dist = min((dist / 300.0) * radar_radius, radar_radius)
                    rad = math.radians(180 - angle)
                    px = radar_center_x + scaled_dist * math.cos(rad)
                    py = radar_center_y - scaled_dist * math.sin(rad)
                    qp.drawPoint(int(px), int(py))

            current_angle = self.slider_head_1.value()
            qp.setPen(QPen(QColor(0, 255, 0, 200), 2, Qt.SolidLine))
            current_rad = math.radians(180 - current_angle)
            lx = radar_center_x + radar_radius * math.cos(current_rad)
            ly = radar_center_y - radar_radius * math.sin(current_rad)
            qp.drawLine(radar_center_x, radar_center_y, int(lx), int(ly))

            qp.end()
        except Exception as e:
            print(e)

    def showNavigationWindow(self):

        self.navigationWindow = NavigationWindow(
            self.client
        )

        self.navigationWindow.show()


    # ---------------------------------------------------------------
    # FIXED: only sends a command / repaints when the intended state
    # actually changes, instead of every 50ms regardless of input.
    # This is what was causing the "infinite command spam" and the
    # robot never returning to a stopped state after stick release.
    # ---------------------------------------------------------------
    def read_controller(self):
        if self.joy is None:
            if pygame.joystick.get_count() > 0:
                self.joy = pygame.joystick.Joystick(0)
                self.joy.init()
                self.label_controller.setText("Controller: Connected")
            else:
                self.label_controller.setText("Controller: Not Found")
            return

        pygame.event.pump()

        # LEFT AND RIGHT BUMPER
        lb = self.joy.get_button(4)
        rb = self.joy.get_button(5)

        # TURN ON THE SPOT (BUMPERS)
        if lb or rb:
            self.move_point = [325, 635]  # stop walking

            if lb:
                angle = -12   # turn left
            else:
                angle = 12    # turn right

            command = cmd.CMD_MOVE + "#" + str(self.gait_flag) + "#0#0#" \
                + str(self.client.move_speed) + "#" + str(angle) + '\n'

            self.client.send_data(command)
            return

        a = self.joy.get_button(0)

        # JUMP (A BUTTON)
        if a and not self.jump_pressed:
            self.jump_pressed = True

            command = cmd.CMD_MOVE + "#" + str(self.gait_flag) + "#0#0#" \
                + str(self.client.move_speed) + "#0#JUMP\n"

            self.client.send_data(command)
            return

        if not a:
            self.jump_pressed = False

        # LEFT STICK
        lx = self.joy.get_axis(0)
        ly = self.joy.get_axis(1)

        # RIGHT STICK
        rx = self.joy.get_axis(3)
        ry = self.joy.get_axis(4)

        def dz(v, d=0.15):
            return 0 if abs(v) < d else v

        lx = dz(lx)
        ly = dz(ly)
        rx = dz(rx)
        ry = dz(ry)

        # MOVEMENT (LEFT STICK) - only send/repaint on real change
        new_move_point = [int(325 + lx * 100), int(635 + ly * 100)]
        if new_move_point != self.move_point:
            self.move_point = new_move_point
            self.move()
            self.update()

        # ATTITUDE (RIGHT STICK) - setValue only fires valueChanged
        # (which triggers setRoll/setZ -> attitude()/position()) when
        # the value actually differs, so this naturally stops spamming
        # once the stick stops moving.
        new_roll = int(rx * 15)
        if new_roll != self.slider_roll.value():
            self.slider_roll.setValue(new_roll)

        new_z = int(-ry * 20)
        if new_z != self.slider_Z.value():
            self.slider_Z.setValue(new_z)

        self.label_controller.setText("Controller: Connected")

    def mouseMoveEvent(self, event):
        x = event.pos().x()
        y = event.pos().y()
        if x >= 700 and x <= 900:
            if y >= 80 and y <= 280:
                try:
                    self.drawpoint = [[800, 180], [800, 650]]
                    if self.move_flag:
                        self.move_point = [325, 635]
                        self.move_flag = False
                        self.move()
                    if self.Button_IMU.text() == "Close":
                        self.Button_IMU.setText("Balance")

                    self.drawpoint[0][0] = x
                    self.drawpoint[0][1] = y
                    self.update()
                    self.attitude()
                except Exception as e:
                    print(e)
            elif y >= 550 and y <= 750:
                try:
                    self.drawpoint = [[800, 180], [800, 650]]
                    if self.move_flag:
                        self.move_point = [325, 635]
                        self.move_flag = False
                        self.move()
                    if self.Button_IMU.text() == "Close":
                        self.Button_IMU.setText("Balance")
                    self.move_point = [325, 635]
                    self.drawpoint[1][0] = x
                    self.drawpoint[1][1] = y
                    self.update()
                    self.position()
                except Exception as e:
                    print(e)
        elif x >= 225 and x <= 425 and y >= 550 and y <= 750:
            r = (x - 325) ** 2 + (635 - y) ** 2
            self.drawpoint = [[800, 180], [800, 650]]
            if self.Button_IMU.text() == "Close":
                self.Button_IMU.setText("Balance")
            if r < 10000:
                self.move_flag = True
                self.move_point[0] = x
                self.move_point[1] = y
                self.move()
                self.update()
            else:
                x = x - 325
                y = 635 - y
                angle = math.atan2(y, x)
                self.move_point[0] = 100 * math.cos(angle) + 325
                self.move_point[1] = 635 - 100 * math.sin(angle)
                self.move()
                self.update()
        elif self.move_flag == True:
            x = x - 325
            y = 635 - y
            angle = math.atan2(y, x)
            self.move_point[0] = 100 * math.cos(angle) + 325
            self.move_point[1] = 635 - 100 * math.sin(angle)
            self.move()
            self.update()

    def mousePressEvent(self, event):
        x = event.pos().x()
        y = event.pos().y()
        if x >= 700 and x <= 900:
            if y >= 80 and y <= 280:
                try:
                    self.drawpoint = [[800, 180], [800, 650]]
                    if self.move_flag:
                        self.move_point = [325, 635]
                        self.move_flag = False
                        self.move()
                    if self.Button_IMU.text() == "Close":
                        self.Button_IMU.setText("Balance")
                    self.drawpoint[0][0] = x
                    self.drawpoint[0][1] = y
                    self.update()
                    self.attitude()
                except Exception as e:
                    print(e)
            elif y >= 550 and y <= 750:
                try:
                    self.drawpoint = [[800, 180], [800, 650]]
                    if self.move_flag:
                        self.move_point = [325, 635]
                        self.move_flag = False
                        self.move()
                    if self.Button_IMU.text() == "Close":
                        self.Button_IMU.setText("Balance")
                    self.drawpoint[1][0] = x
                    self.drawpoint[1][1] = y
                    self.update()
                    self.position()
                except Exception as e:
                    print(e)
        elif x >= 225 and x <= 425 and y >= 550 and y <= 750:
            r = (x - 325) ** 2 + (635 - y) ** 2
            self.drawpoint = [[800, 180], [800, 650]]
            if self.Button_IMU.text() == "Close":
                self.Button_IMU.setText("Balance")
            if r < 10000:
                self.move_flag = True
                self.move_point[0] = x
                self.move_point[1] = y
                self.move()
                self.update()
            else:
                x = x - 325
                y = 635 - y
                angle = math.atan2(y, x)
                self.move_point[0] = 100 * math.cos(angle) + 325
                self.move_point[1] = 635 - 100 * math.sin(angle)
                self.move()
                self.update()
        elif self.move_flag == True:
            x = x - 325
            y = 635 - y
            angle = math.atan2(y, x)
            self.move_point[0] = 100 * math.cos(angle) + 325
            self.move_point[1] = 635 - 100 * math.sin(angle)
            self.move()
            self.update()

    def mouseReleaseEvent(self, event):
        x = event.pos().x()
        y = event.pos().y()
        if self.move_flag:
            self.move_point = [325, 635]
            self.move_flag = False
            self.move()
        self.update()

    def map(self, value, fromLow, fromHigh, toLow, toHigh):
        return (toHigh - toLow) * (value - fromLow) / (fromHigh - fromLow) + toLow

    def faceRecognition(self):
        try:
            if self.Button_Face_Recognition.text() == "Face Recog":
                self.client.fece_recognition_flag = True

                self.faceWindow = faceWindow(self.client)
                self.faceWindow.setWindowModality(Qt.ApplicationModal)
                self.faceWindow.show()

                self.Button_Face_Recognition.setText("Close")

            else:
                self.client.fece_recognition_flag = False

                if hasattr(self, 'faceWindow') and self.faceWindow is not None:
                    self.faceWindow.close()
                    self.faceWindow = None

                self.Button_Face_Recognition.setText("Face Recog")

        except Exception as e:
            print("Face recognition error:", repr(e))

    def move(self):
        try:
            x = self.map((self.move_point[0] - 325), 0, 100, 0, 35)
            y = self.map((635 - self.move_point[1]), 0, 100, 0, 35)
            if self.action_flag == 1:
                angle = 0
            else:
                if x != 0 or y != 0:
                    angle = math.degrees(math.atan2(x, y))

                    if angle < -90 and angle >= -180:
                        angle = angle + 360
                    if angle >= -90 and angle <= 90:
                        angle = self.map(angle, -90, 90, -10, 10)
                    else:
                        angle = self.map(angle, 270, 90, 10, -10)
                else:
                    angle = 0
            speed = self.client.move_speed
            command = cmd.CMD_MOVE + "#" + str(self.gait_flag) + "#" + str(round(x)) + "#" + str(round(y)) \
                      + "#" + str(speed) + "#" + str(round(angle)) + '\n'
            print(command)
            self.client.send_data(command)
        except Exception as e:
            print(e)

    def relax(self):
        try:
            if self.Button_Relax.text() == "Relax":
                self.Button_Relax.setText("Relaxed")
                command = cmd.CMD_SERVOPOWER + "#" + "0" + '\n'
            else:
                self.Button_Relax.setText("Relax")
                command = cmd.CMD_SERVOPOWER + "#" + "1" + '\n'
            print(command)
            self.client.send_data(command)
        except Exception as e:
            print(e)

    def attitude(self):
        r = self.map((self.drawpoint[0][0] - 800), -100, 100, -15, 15)
        p = self.map((180 - self.drawpoint[0][1]), -100, 100, -15, 15)
        y = self.slider_roll.value()
        command = cmd.CMD_ATTITUDE + "#" + str(round(r)) + "#" + str(round(p)) + "#" + str(round(y)) + '\n'
        print(command)
        self.client.send_data(command)

    def position(self):
        x = self.map((self.drawpoint[1][0] - 800), -100, 100, -40, 40)
        y = self.map((650 - self.drawpoint[1][1]), -100, 100, -40, 40)
        z = self.slider_Z.value()
        command = cmd.CMD_POSITION + "#" + str(round(x)) + "#" + str(round(y)) + "#" + str(round(z)) + '\n'
        print(command)
        self.client.send_data(command)

    def closeEvent(self, event):
        print("Closing client...")

        try:
            self.timer.stop()
            self.timer_power.stop()
            self.timer_sonic.stop()
            self.controller_timer.stop()

            # Stop navigation
            if self.navigationWindow is not None:
                try:
                    self.navigationWindow.stop_scan()
                    self.navigationWindow.send_stop_command()
                except Exception as e:
                    print("Navigation shutdown error:", repr(e))

            # Tell our own threads to stop
            self._shutdown_event.set()
            self.client.tcp_flag = False

            # Stop robot movement
            try:
                self.client.send_data(
                    cmd.CMD_MOVE + "#1#0#0#0#0\n"
                )
            except Exception as e:
                print("Could not send final stop:", repr(e))

            # Close ONLY our socket
            try:
                if hasattr(self.client, "client_socket1"):
                    self.client.client_socket1.close()
            except Exception as e:
                print("Socket close error:", repr(e))

            # Wait briefly for receive thread
            if self.instructionThread is not None:
                if self.instructionThread.is_alive():
                    self.instructionThread.join(timeout=1.0)

            self.instructionThread = None

        except Exception as e:
            print("Client shutdown error:", repr(e))

        event.accept()

    def restriction(self, var, v_min, v_max):
        if var < v_min:
            return v_min
        elif var > v_max:
            return v_max
        else:
            return var

    def video(self):
        try:
            if self.Button_Video.text() == 'Open Video':
                self.timer.start(30)
                self.Button_Video.setText('Close Video')
                print("Video opened")
            else:
                self.timer.stop()
                self.Button_Video.setText('Open Video')
                self.Video.clear()
                self.Video.setPixmap(
                    QPixmap('Picture/Spider_client.png')
                )
                print("Video closed")
        except Exception as e:
            print("Video error:", repr(e))

    def power(self):
        try:
            command = cmd.CMD_POWER + '\n'
            self.client.send_data(command)
            self.progress_Power1.setFormat(str(self.power_value[0]) + "V")
            self.progress_Power2.setFormat(str(self.power_value[1]) + "V")
            self.progress_Power1.setValue(self.restriction(round((float(self.power_value[0]) - 5.00) / 3.40 * 100), 0, 100))
            self.progress_Power2.setValue(self.restriction(round((float(self.power_value[1]) - 7.00) / 1.40 * 100), 0, 100))
        except Exception as e:
            print(e)

    # ---- FIX: loop now checks self._shutdown_event so it exits cleanly
    # when the window closes, instead of relying on stop_thread to kill it.
    def receive_instruction(self, ip):
        print("Starting receive thread...")

        # Connect to Raspberry Pi
        try:
            self.client.client_socket1.connect((ip, 5002))
            self.client.tcp_flag = True
            print("Connection Successful!")

        except Exception as e:
            print("Connect to server Failed!")
            print("Reason:", e)

            self.client.tcp_flag = False

            # IMPORTANT:
            # Do not continue into the receive loop if connection failed.
            return

        # Receive loop
        while not self._shutdown_event.is_set() and self.client.tcp_flag:

            try:
                alldata = self.client.receive_data()

                # Connection was closed
                if alldata is None or alldata == '':
                    print("Server disconnected.")
                    break

            except (ConnectionResetError,
                    ConnectionAbortedError,
                    BrokenPipeError,
                    TimeoutError,
                    OSError) as e:

                print("Connection lost:", e)
                break

            except Exception as e:

                # An unexpected error should NOT kill the program
                print("Receive error:", repr(e))
                break

            try:
                cmdArray = alldata.split('\n')

                # Remove empty final element
                if cmdArray and cmdArray[-1] == "":
                    cmdArray.pop()

                for oneCmd in cmdArray:

                    if not oneCmd:
                        continue

                    try:
                        data = oneCmd.split("#")

                        print(data)

                        if not data:
                            continue

                        # -----------------------------
                        # SONIC
                        # -----------------------------
                        if data[0] == cmd.CMD_SONIC:

                            if len(data) < 2:
                                print("Invalid SONIC response:", data)
                                continue

                            try:
                                distance = float(data[1])
                            except ValueError:
                                print("Invalid SONIC distance:", data)
                                continue

                            print(
                                f"[SONIC RAW] distance={distance:.1f}cm"
                            )

                            if distance < 0:
                                print(
                                    f"[SONIC] Invalid negative distance: "
                                    f"{distance}"
                                )
                                continue

                            if self.navigationWindow:
                                try:
                                    if self.navigationWindow.rescan_mode:
                                        self.navigationWindow.process_rescan_distance(distance)
                                    else:
                                        self.navigationWindow.process_scan(distance)
                                except Exception as e:
                                    print("Navigation scan error:", repr(e))

                            current_angle = self.slider_head_1.value()

                            if 0 <= current_angle <= 180:
                                self.scan_distances[current_angle] = distance

                            self.update()

                        # -----------------------------
                        # POWER
                        # -----------------------------
                        elif data[0] == cmd.CMD_POWER:

                            try:
                                if len(data) == 3:
                                    self.power_value[0] = data[1]
                                    self.power_value[1] = data[2]

                            except Exception as e:
                                print("Power data error:", repr(e))

                    except Exception as e:
                        # Bad packet should NOT kill receive thread
                        print(
                            "Command processing error:",
                            repr(e),
                            "data:",
                            oneCmd
                        )

            except Exception as e:
                # Bad packet should NOT kill the application
                print("Packet processing error:", repr(e))

        # Receive loop ended
        self.client.tcp_flag = False

        print("Receive thread stopped.")

    # CONNECT
    def connect(self):
        try:
            file = open('IP.txt', 'w')
            file.write(self.lineEdit_IP_Adress.text())
            file.close()

            if self.Button_Connect.text() == 'Connect':

                self._shutdown_event.clear()

                self.IP = self.lineEdit_IP_Adress.text()

                self.client.turn_on_client(self.IP)

                # ==========================================
                # CAMERA DISABLED
                # ==========================================
                self.videoThread = threading.Thread(
                    target=self.client.receiving_video,
                    args=(self.IP,),
                    daemon=True
                )
                self.videoThread.start()

                # ==========================================
                # RECEIVE SENSOR / ROBOT DATA
                # ==========================================
                self.instructionThread = threading.Thread(
                    target=self.receive_instruction,
                    args=(self.IP,),
                    daemon=True
                )

                self.instructionThread.start()

                self.Button_Connect.setText('Disconnect')

                self.timer_power.start(3000)

                # Controller
                pygame.joystick.quit()
                pygame.joystick.init()

                self.joy = None

                if pygame.joystick.get_count() > 0:
                    self.joy = pygame.joystick.Joystick(0)
                    self.joy.init()

            else:
                print("Disconnecting from Raspberry Pi...")

                # Tell our receive thread to stop
                self._shutdown_event.set()
                self.client.tcp_flag = False

                # Stop timers that send commands
                self.timer_power.stop()
                self.timer_sonic.stop()
                self.timer.stop()

                # Stop the robot WITHOUT shutting down the Raspberry Pi server
                try:
                    stop_command = cmd.CMD_MOVE + "#1#0#0#0#0\n"
                    self.client.send_data(stop_command)
                except Exception as e:
                    print("Could not send stop command:", e)

                # Close only the client-side socket
                try:
                    if hasattr(self.client, "client_socket1"):
                        self.client.client_socket1.close()
                except Exception as e:
                    print("Socket close error:", e)

                # Wait for receive thread to finish
                if self.instructionThread is not None and self.instructionThread.is_alive():
                    self.instructionThread.join(timeout=1.0)

                self.instructionThread = None

                self.Button_Connect.setText('Connect')

                print("Disconnected. Raspberry Pi server should remain running.")

        except Exception as e:
            print(e)

    # Mode
    # actionMode
    def actionMode(self, mode):
        if mode.text() == "Action Mode 1":
            if mode.isChecked() == True:
                self.ButtonActionMode1.setChecked(True)
                self.ButtonActionMode2.setChecked(False)
                self.action_flag = 1
        elif mode.text() == "Action Mode 2":
            if mode.isChecked() == True:
                self.ButtonActionMode1.setChecked(False)
                self.ButtonActionMode2.setChecked(True)
                self.action_flag = 2

    # gaitMode
    def gaitMode(self, mode):
        if mode.text() == "Gait Mode 1":
            if mode.isChecked() == True:
                self.ButtonGaitMode1.setChecked(True)
                self.ButtonGaitMode2.setChecked(False)
                self.gait_flag = 1
        elif mode.text() == "Gait Mode 2":
            if mode.isChecked() == True:
                self.ButtonGaitMode1.setChecked(False)
                self.ButtonGaitMode2.setChecked(True)
                self.gait_flag = 2

    # Slider
    def speed(self):
        self.client.move_speed = str(self.slider_speed.value())
        self.label_speed.setText(str(self.slider_speed.value()))

    def setZ(self):
        self.label_Z.setText(str(self.slider_Z.value()))
        self.position()

    def setRoll(self):
        self.label_roll.setText(str(self.slider_roll.value()))
        self.attitude()

    def headUpAndDown(self):
        try:
            angle = str(self.slider_head.value())
            self.label_head.setText(angle)
            command = cmd.CMD_HEAD + "#" + "0" + "#" + angle + '\n'
            self.client.send_data(command)
            print(command)
        except Exception as e:
            print(e)

    def headLeftAndRight(self):
        try:
            angle = str(180 - self.slider_head_1.value())
            self.label_head_1.setText(angle)
            command = cmd.CMD_HEAD + "#" + "1" + "#" + angle + '\n'
            self.client.send_data(command)
            print(command)
        except Exception as e:
            print(e)

    # BUZZER
    def buzzer(self):
        if self.Button_Buzzer.text() == 'Buzzer':
            command = cmd.CMD_BUZZER + '#1' + '\n'
            self.client.send_data(command)
            self.Button_Buzzer.setText('Noise')
        else:
            command = cmd.CMD_BUZZER + '#0' + '\n'
            self.client.send_data(command)
            self.Button_Buzzer.setText('Buzzer')

    # BALANCE
    def imu(self):
        if self.Button_IMU.text() == 'Balance':
            command = cmd.CMD_BALANCE + '#1' + '\n'
            self.client.send_data(command)
            self.Button_IMU.setText("Close")
        else:
            command = cmd.CMD_BALANCE + '#0' + '\n'
            self.client.send_data(command)
            self.Button_IMU.setText('Balance')

    # SONIC
    def sonic(self):
        if self.Button_Sonic.text() == 'Sonic':
            self.timer_sonic.start(100)
            self.Button_Sonic.setText('Close')
        else:
            self.timer_sonic.stop()
            self.Button_Sonic.setText('Sonic')

    def getSonicData(self):
        command = cmd.CMD_SONIC + '\n'
        self.client.send_data(command)

    def showCalibrationWindow(self):
        command = cmd.CMD_CALIBRATION + '\n'
        self.client.send_data(command)
        self.calibrationWindow = calibrationWindow(self.client)
        self.calibrationWindow.setWindowModality(Qt.ApplicationModal)
        self.calibrationWindow.show()

    # LED
    def showLedWindow(self):
        try:
            self.ledWindow = ledWindow(self.client)
            self.ledWindow.setWindowModality(Qt.ApplicationModal)
            self.ledWindow.show()
        except Exception as e:
            print(e)

    # Face
    def showFaceWindow(self):
        try:
            self.faceWindow = faceWindow(self.client)
            self.faceWindow.setWindowModality(Qt.ApplicationModal)
            self.faceWindow.show()
            self.client.fece_id = True
        except Exception as e:
            print("Face window error:", repr(e))

    def refresh_image(self):
        try:
            if self.client.video_flag == False:
                if not isinstance(self.client.image, np.ndarray):
                    return

                if self.client.image.size == 0:
                    return

                image = self.client.image.copy()
                height, width = image.shape[:2]

                image = cv2.cvtColor(
                    image,
                    cv2.COLOR_BGR2RGB
                )

                QImg = QImage(
                    image.data,
                    width,
                    height,
                    3 * width,
                    QImage.Format_RGB888
                ).copy()

                self.Video.setPixmap(
                    QPixmap.fromImage(QImg)
                )

                self.client.video_flag = True

        except Exception as e:
            print("Video refresh error:", repr(e))


class faceWindow(QMainWindow, Ui_Face):
    def __init__(self, client):
        super(faceWindow, self).__init__()
        self.setupUi(self)
        self.setWindowIcon(QIcon('Picture/logo_Mini.png'))
        self.Button_Read_Face.clicked.connect(self.readFace)
        self.client = client
        self.face_image = ''
        self.photoCount = 0
        self.timeout = 0
        self.name = ''
        self.readFaceFlag = False
        # Timer
        self.timer1 = QTimer(self)
        self.timer1.timeout.connect(self.faceDetection)
        self.timer1.start(10)

        self.timer2 = QTimer(self)
        self.timer2.timeout.connect(self.facePhoto)

    def closeEvent(self, event):
        self.timer1.stop()
        self.timer2.stop()
        self.client.fece_id = False
        self.client.fece_recognition_flag = False
        event.accept()

    def readFace(self):
        try:
            if self.Button_Read_Face.text() == "Read Face":
                self.Button_Read_Face.setText("Reading")
                self.timer2.start(10)
                self.timeout = time.time()
            else:
                self.timer2.stop()
                if self.photoCount != 0:
                    self.Button_Read_Face.setText("Waiting ")
                    self.client.face.trainImage()
                    QMessageBox.information(self, "Message", "success", QMessageBox.Yes)
                self.Button_Read_Face.setText("Read Face")
                self.lineEdit.setText("")
                self.name = ""
                self.photoCount = 0
        except Exception as e:
            print(e)

    def facePhoto(self):
        try:
            if self.photoCount == 30:
                self.photoCount = 0
                self.timer2.stop()
                self.Button_Read_Face.setText("Waiting ")
                self.client.face.trainImage()
                QMessageBox.information(self, "Message", "success", QMessageBox.Yes)
                self.Button_Read_Face.setText("Read Face")
                self.lineEdit.setText("")
                self.name = ""
            if len(self.face_image) > 0:
                self.name = self.lineEdit.text()
                if len(self.name) > 0:

                    height, width = self.face_image.shape[:2]
                    QImg = QImage(self.face_image.data.tobytes(), width, height, 3 * width, QImage.Format_RGB888)
                    self.label_photo.setPixmap(QPixmap.fromImage(QImg))

                    second = int(time.time() - self.timeout)
                    if second > 1:
                        self.saveFcaePhoto()
                        self.timeout = time.time()
                    else:
                        self.Button_Read_Face.setText("Reading " + str(1 - second) + "S   " + str(self.photoCount) + "/30")
                    self.face_image = ''
                else:
                    QMessageBox.information(self, "Message", "Please enter your name", QMessageBox.Yes)
                    self.timer2.stop()
                    self.Button_Read_Face.setText("Read Face")
        except Exception as e:
            print(e)

    def saveFcaePhoto(self):
        cv2.cvtColor(self.face_image, cv2.COLOR_BGR2RGB, self.face_image)
        cv2.imwrite('Face/' + str(len(self.client.face.name)) + '.jpg', self.face_image)
        self.client.face.name.append([str(len(self.client.face.name)), str(self.name)])
        self.client.face.Save_to_txt(self.client.face.name, 'Face/name')
        self.client.face.name = self.client.face.Read_from_txt('Face/name')
        self.photoCount += 1
        self.Button_Read_Face.setText("Reading " + str(0) + " S " + str(self.photoCount) + "/30")

    def faceDetection(self):
        try:
            if len(self.client.image) > 0:
                gray = cv2.cvtColor(self.client.image, cv2.COLOR_BGR2GRAY)
                faces = self.client.face.detector.detectMultiScale(gray, 1.2, 5)
                if len(faces) > 0:
                    for (x, y, w, h) in faces:
                        self.face_image = self.client.image[y - 5:y + h + 5, x - 5:x + w + 5]
                        cv2.rectangle(self.client.image, (x - 20, y - 20), (x + w + 20, y + h + 20), (0, 255, 0), 2)
                if self.client.video_flag == False:
                    height, width, bytesPerComponent = self.client.image.shape
                    cv2.cvtColor(self.client.image, cv2.COLOR_BGR2RGB, self.client.image)
                    QImg = QImage(self.client.image.data.tobytes(), width, height, 3 * width, QImage.Format_RGB888)
                    self.label_video.setPixmap(QPixmap.fromImage(QImg))
                    self.client.video_flag = True
        except Exception as e:
            print(e)


class calibrationWindow(QMainWindow, Ui_calibration):
    def __init__(self, client):
        super(calibrationWindow, self).__init__()
        self.setupUi(self)
        self.setWindowIcon(QIcon('Picture/logo_Mini.png'))
        self.label_picture.setScaledContents(True)
        self.label_picture.setPixmap(QPixmap('Picture/Spider_calibration.png'))
        self.point = self.Read_from_txt('point')
        self.set_point(self.point)
        self.client = client
        self.leg = 'one'
        self.x = 0
        self.y = 0
        self.z = 0
        self.radioButton_one.setChecked(True)
        self.radioButton_one.toggled.connect(lambda: self.leg_point(self.radioButton_one))
        self.radioButton_two.setChecked(False)
        self.radioButton_two.toggled.connect(lambda: self.leg_point(self.radioButton_two))
        self.radioButton_three.setChecked(False)
        self.radioButton_three.toggled.connect(lambda: self.leg_point(self.radioButton_three))
        self.radioButton_four.setChecked(False)
        self.radioButton_four.toggled.connect(lambda: self.leg_point(self.radioButton_four))
        self.radioButton_five.setChecked(False)
        self.radioButton_five.toggled.connect(lambda: self.leg_point(self.radioButton_five))
        self.radioButton_six.setChecked(False)
        self.radioButton_six.toggled.connect(lambda: self.leg_point(self.radioButton_six))
        self.Button_Save.clicked.connect(self.save)
        self.Button_X1.clicked.connect(self.X1)
        self.Button_X2.clicked.connect(self.X2)
        self.Button_Y1.clicked.connect(self.Y1)
        self.Button_Y2.clicked.connect(self.Y2)
        self.Button_Z1.clicked.connect(self.Z1)
        self.Button_Z2.clicked.connect(self.Z2)

    def X1(self):
        self.get_point()
        self.x += 1
        command = cmd.CMD_CALIBRATION + '#' + self.leg + '#' + str(self.x) + '#' + str(self.y) + '#' + str(self.z) + '\n'
        self.client.send_data(command)
        self.set_point()

    def X2(self):
        self.get_point()
        self.x -= 1
        command = cmd.CMD_CALIBRATION + '#' + self.leg + '#' + str(self.x) + '#' + str(self.y) + '#' + str(self.z) + '\n'
        self.client.send_data(command)
        self.set_point()

    def Y1(self):
        self.get_point()
        self.y += 1
        command = cmd.CMD_CALIBRATION + '#' + self.leg + '#' + str(self.x) + '#' + str(self.y) + '#' + str(self.z) + '\n'
        self.client.send_data(command)
        self.set_point()

    def Y2(self):
        self.get_point()
        self.y -= 1
        command = cmd.CMD_CALIBRATION + '#' + self.leg + '#' + str(self.x) + '#' + str(self.y) + '#' + str(self.z) + '\n'
        self.client.send_data(command)
        self.set_point()

    def Z1(self):
        self.get_point()
        self.z += 1
        command = cmd.CMD_CALIBRATION + '#' + self.leg + '#' + str(self.x) + '#' + str(self.y) + '#' + str(self.z) + '\n'
        self.client.send_data(command)
        self.set_point()

    def Z2(self):
        self.get_point()
        self.z -= 1
        command = cmd.CMD_CALIBRATION + '#' + self.leg + '#' + str(self.x) + '#' + str(self.y) + '#' + str(self.z) + '\n'
        self.client.send_data(command)
        self.set_point()

    def set_point(self, data=None):
        if data == None:
            if self.leg == "one":
                self.one_x.setText(str(self.x))
                self.one_y.setText(str(self.y))
                self.one_z.setText(str(self.z))
                self.point[0][0] = self.x
                self.point[0][1] = self.y
                self.point[0][2] = self.z
            elif self.leg == "two":
                self.two_x.setText(str(self.x))
                self.two_y.setText(str(self.y))
                self.two_z.setText(str(self.z))
                self.point[1][0] = self.x
                self.point[1][1] = self.y
                self.point[1][2] = self.z
            elif self.leg == "three":
                self.three_x.setText(str(self.x))
                self.three_y.setText(str(self.y))
                self.three_z.setText(str(self.z))
                self.point[2][0] = self.x
                self.point[2][1] = self.y
                self.point[2][2] = self.z
            elif self.leg == "four":
                self.four_x.setText(str(self.x))
                self.four_y.setText(str(self.y))
                self.four_z.setText(str(self.z))
                self.point[3][0] = self.x
                self.point[3][1] = self.y
                self.point[3][2] = self.z
            elif self.leg == "five":
                self.five_x.setText(str(self.x))
                self.five_y.setText(str(self.y))
                self.five_z.setText(str(self.z))
                self.point[4][0] = self.x
                self.point[4][1] = self.y
                self.point[4][2] = self.z
            elif self.leg == "six":
                self.six_x.setText(str(self.x))
                self.six_y.setText(str(self.y))
                self.six_z.setText(str(self.z))
                self.point[5][0] = self.x
                self.point[5][1] = self.y
                self.point[5][2] = self.z
        else:
            self.one_x.setText(str(data[0][0]))
            self.one_y.setText(str(data[0][1]))
            self.one_z.setText(str(data[0][2]))
            self.two_x.setText(str(data[1][0]))
            self.two_y.setText(str(data[1][1]))
            self.two_z.setText(str(data[1][2]))
            self.three_x.setText(str(data[2][0]))
            self.three_y.setText(str(data[2][1]))
            self.three_z.setText(str(data[2][2]))
            self.four_x.setText(str(data[3][0]))
            self.four_y.setText(str(data[3][1]))
            self.four_z.setText(str(data[3][2]))
            self.five_x.setText(str(data[4][0]))
            self.five_y.setText(str(data[4][1]))
            self.five_z.setText(str(data[4][2]))
            self.six_x.setText(str(data[5][0]))
            self.six_y.setText(str(data[5][1]))
            self.six_z.setText(str(data[5][2]))

    def get_point(self):
        if self.leg == "one":
            self.x = int(self.one_x.text())
            self.y = int(self.one_y.text())
            self.z = int(self.one_z.text())
        elif self.leg == "two":
            self.x = int(self.two_x.text())
            self.y = int(self.two_y.text())
            self.z = int(self.two_z.text())
        elif self.leg == "three":
            self.x = int(self.three_x.text())
            self.y = int(self.three_y.text())
            self.z = int(self.three_z.text())
        elif self.leg == "four":
            self.x = int(self.four_x.text())
            self.y = int(self.four_y.text())
            self.z = int(self.four_z.text())
        elif self.leg == "five":
            self.x = int(self.five_x.text())
            self.y = int(self.five_y.text())
            self.z = int(self.five_z.text())
        elif self.leg == "six":
            self.x = int(self.six_x.text())
            self.y = int(self.six_y.text())
            self.z = int(self.six_z.text())

    def save(self):
        command = cmd.CMD_CALIBRATION + '#' + 'save' + '\n'
        self.client.send_data(command)

        self.point[0][0] = self.one_x.text()
        self.point[0][1] = self.one_y.text()
        self.point[0][2] = self.one_z.text()

        self.point[1][0] = self.two_x.text()
        self.point[1][1] = self.two_y.text()
        self.point[1][2] = self.two_z.text()

        self.point[2][0] = self.three_x.text()
        self.point[2][1] = self.three_y.text()
        self.point[2][2] = self.three_z.text()

        self.point[3][0] = self.four_x.text()
        self.point[3][1] = self.four_y.text()
        self.point[3][2] = self.four_z.text()

        self.point[4][0] = self.five_x.text()
        self.point[4][1] = self.five_y.text()
        self.point[4][2] = self.five_z.text()

        self.point[5][0] = self.six_x.text()
        self.point[5][1] = self.six_y.text()
        self.point[5][2] = self.six_z.text()

        self.Save_to_txt(self.point, 'point')
        reply = QMessageBox.information(self,
                                         "Message",
                                         "Saved successfully",
                                         QMessageBox.Yes)

    def Read_from_txt(self, filename):
        file1 = open(filename + ".txt", "r")
        list_row = file1.readlines()
        list_source = []
        for i in range(len(list_row)):
            column_list = list_row[i].strip().split("\t")
            list_source.append(column_list)
        for i in range(len(list_source)):
            for j in range(len(list_source[i])):
                list_source[i][j] = int(list_source[i][j])
        file1.close()
        return list_source

    def Save_to_txt(self, list, filename):
        file2 = open(filename + '.txt', 'w')
        for i in range(len(list)):
            for j in range(len(list[i])):
                file2.write(str(list[i][j]))
                file2.write('\t')
            file2.write('\n')
        file2.close()

    def leg_point(self, leg):
        if leg.text() == "One":
            if leg.isChecked() == True:
                self.leg = "one"
        elif leg.text() == "Two":
            if leg.isChecked() == True:
                self.leg = "two"
        elif leg.text() == "Three":
            if leg.isChecked() == True:
                self.leg = "three"
        elif leg.text() == "Four":
            if leg.isChecked() == True:
                self.leg = "four"
        elif leg.text() == "Five":
            if leg.isChecked() == True:
                self.leg = "five"
        elif leg.text() == "Six":
            if leg.isChecked() == True:
                self.leg = "six"


class ColorDialog(QtWidgets.QColorDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setOptions(self.options() | QtWidgets.QColorDialog.DontUseNativeDialog)
        for children in self.findChildren(QtWidgets.QWidget):
            classname = children.metaObject().className()
            if classname not in ("QColorPicker", "QColorLuminancePicker"):
                children.hide()


class ledWindow(QMainWindow, Ui_led):
    def __init__(self, client):
        super(ledWindow, self).__init__()
        self.setupUi(self)
        self.client = client
        self.setWindowIcon(QIcon('Picture/logo_Mini.png'))
        self.hsl = [0, 0, 1]
        self.rgb = [0, 0, 0]
        self.dial_color.setRange(0, 360)
        self.dial_color.setNotchesVisible(True)
        self.dial_color.setWrapping(True)
        self.dial_color.setPageStep(10)
        self.dial_color.setNotchTarget(10)
        self.dial_color.valueChanged.connect(self.dialValueChanged)
        composite_2f = lambda f, g: lambda t: g(f(t))
        self.hsl_to_rgb255 = composite_2f(self.hsl_to_rgb01, self.rgb01_to_rgb255)
        self.hsl_to_rgbhex = composite_2f(self.hsl_to_rgb255, self.rgb255_to_rgbhex)
        self.rgb255_to_hsl = composite_2f(self.rgb255_to_rgb01, self.rgb01_to_hsl)
        self.rgbhex_to_hsl = composite_2f(self.rgbhex_to_rgb255, self.rgb255_to_hsl)
        self.colordialog = ColorDialog()
        self.colordialog.currentColorChanged.connect(self.onCurrentColorChanged)
        lay = QtWidgets.QVBoxLayout(self.widget)
        lay.addWidget(self.colordialog, alignment=QtCore.Qt.AlignCenter)

        self.pushButtonLightsOut.clicked.connect(self.lightsOut)
        self.radioButtonOne.setChecked(True)
        self.radioButtonOne.toggled.connect(lambda: self.ledMode(self.radioButtonOne))
        self.radioButtonTwo.setChecked(False)
        self.radioButtonTwo.toggled.connect(lambda: self.ledMode(self.radioButtonTwo))
        self.radioButtonThree.setChecked(False)
        self.radioButtonThree.toggled.connect(lambda: self.ledMode(self.radioButtonThree))
        self.radioButtonFour.setChecked(False)
        self.radioButtonFour.toggled.connect(lambda: self.ledMode(self.radioButtonFour))
        self.radioButtonFive.setChecked(False)
        self.radioButtonFive.toggled.connect(lambda: self.ledMode(self.radioButtonFive))

    def lightsOut(self):
        command = cmd.CMD_LED_MOD + '#' + '0' + '\n'
        self.client.send_data(command)

    def ledMode(self, index):
        if index.text() == "Mode 1":
            if index.isChecked() == True:
                command = cmd.CMD_LED_MOD + '#' + '1' + '\n'
                self.client.send_data(command)
        elif index.text() == "Mode 2":
            if index.isChecked() == True:
                command = cmd.CMD_LED_MOD + '#' + '2' + '\n'
                self.client.send_data(command)
        elif index.text() == "Mode 3":
            if index.isChecked() == True:
                command = cmd.CMD_LED_MOD + '#' + '3' + '\n'
                self.client.send_data(command)
        elif index.text() == "Mode 4":
            if index.isChecked() == True:
                command = cmd.CMD_LED_MOD + '#' + '4' + '\n'
                self.client.send_data(command)
        elif index.text() == "Mode 5":
            if index.isChecked() == True:
                command = cmd.CMD_LED_MOD + '#' + '5' + '\n'
                self.client.send_data(command)

    def mode1Color(self):
        if (self.radioButtonOne.isChecked() == True) or (self.radioButtonThree.isChecked() == True):
            command = cmd.CMD_LED + '#' + str(self.rgb[0]) + '#' + str(self.rgb[1]) + '#' + str(self.rgb[2]) + '\n'
            self.client.send_data(command)

    def onCurrentColorChanged(self, color):
        try:
            self.rgb = self.rgbhex_to_rgb255(color.name())
            self.hsl = self.rgb255_to_hsl(self.rgb)
            self.changeHSLText()
            self.changeRGBText()
            self.mode1Color()
            self.update()
        except Exception as e:
            print(e)

    def paintEvent(self, e):
        try:
            qp = QPainter()
            qp.begin(self)
            brush = QBrush(QColor(self.rgb[0], self.rgb[1], self.rgb[2]))
            qp.setBrush(brush)
            qp.drawRect(20, 10, 80, 30)
            qp.end()
        except Exception as e:
            print(e)

    def dialValueChanged(self):
        try:
            self.lineEdit_H.setText(str(self.dial_color.value()))
            self.changeHSL()
            self.hex = self.hsl_to_rgbhex((self.hsl[0], self.hsl[1], self.hsl[2]))
            self.rgb = self.rgbhex_to_rgb255(self.hex)
            self.changeRGBText()
            self.mode1Color()
            self.update()
        except Exception as e:
            print(e)

    def changeHSL(self):
        self.hsl[0] = float(self.lineEdit_H.text())
        self.hsl[1] = float(self.lineEdit_S.text())
        self.hsl[2] = float(self.lineEdit_L.text())

    def changeHSLText(self):
        self.lineEdit_H.setText(str(int(self.hsl[0])))
        self.lineEdit_S.setText(str(round(self.hsl[1], 1)))
        self.lineEdit_L.setText(str(round(self.hsl[2], 1)))

    def changeRGBText(self):
        self.lineEdit_R.setText(str(self.rgb[0]))
        self.lineEdit_G.setText(str(self.rgb[1]))
        self.lineEdit_B.setText(str(self.rgb[2]))

    def rgb255_to_rgbhex(self, rgb: np.array) -> str:
        f = lambda n: 0 if n < 0 else 255 if n > 255 else int(n)
        return '#%02x%02x%02x' % (f(rgb[0]), f(rgb[1]), f(rgb[2]))

    def rgbhex_to_rgb255(self, rgbhex: str) -> np.array:
        if rgbhex[0] == '#':
            rgbhex = rgbhex[1:]
        r = int(rgbhex[0:2], 16)
        g = int(rgbhex[2:4], 16)
        b = int(rgbhex[4:6], 16)
        return np.array((r, g, b))

    def rgb01_to_rgb255(self, rgb: np.array) -> np.array:
        return rgb * 255

    def rgb255_to_rgb01(self, rgb: np.array) -> np.array:
        return rgb / 255

    def rgb01_to_hsl(self, rgb: np.array) -> np.array:
        r, g, b = rgb
        lmin = min(r, g, b)
        lmax = max(r, g, b)
        if lmax == lmin:
            h = 0
        elif lmin == b:
            h = 60 + 60 * (g - r) / (lmax - lmin)
        elif lmin == r:
            h = 180 + 60 * (b - g) / (lmax - lmin)
        elif lmin == g:
            h = 300 + 60 * (r - b) / (lmax - lmin)
        else:
            h = 0
        s = lmax - lmin
        l = (lmax + lmin) / 2
        hsl = np.array((h, s, l))
        return hsl

    def hsl_to_rgb01(self, hsl: np.array) -> np.array:
        h, s, l = hsl
        lmin = l - s / 2
        lmax = l + s / 2
        ldif = lmax - lmin
        if h < 60:
            r, g, b = lmax, lmin + ldif * (0 + h) / 60, lmin
        elif h < 120:
            r, g, b = lmin + ldif * (120 - h) / 60, lmax, lmin
        elif h < 180:
            r, g, b = lmin, lmax, lmin + ldif * (h - 120) / 60
        elif h < 240:
            r, g, b = lmin, lmin + ldif * (240 - h) / 60, lmax
        elif h < 300:
            r, g, b = lmin + ldif * (h - 240) / 60, lmin, lmax
        else:
            r, g, b = lmax, lmin, lmin + ldif * (360 - h) / 60
        rgb = np.array((r, g, b))
        return rgb

class NavigationWindow(QMainWindow):

    # =========================================================
    # MOVEMENT
    # =========================================================

    FORWARD_SPEED_CM_PER_SEC = 15.4
    LATERAL_SPEED_CM_PER_SEC = 13.0

    FORWARD_COMMAND_MAGNITUDE = 80
    LATERAL_COMMAND_MAGNITUDE = 65

    INVERT_FORWARD = False
    INVERT_LATERAL = False
    INVERT_SCAN_ANGLE = False

    MOVE_MULTIPLIER = 1.1

    ARRIVE_THRESHOLD_CM = 3.0
    MIN_COMMAND_DISTANCE_CM = 4.0

    WAYPOINT_PAUSE_SECONDS = 0.35
    MOVE_COMMAND_INTERVAL = 0.25

    # Prevent small unwanted movement on the other axis.
    # A value of 2.5 means one direction must be at least
    # 2.5x stronger than the other before it is locked.
    AXIS_LOCK_RATIO = 2.5

    # =========================================================
    # ROTATION
    # =========================================================

    # You said the robot only turns about 45 degrees using
    # the previous timing, so this is deliberately adjustable.
    ROTATION_TIME_MS = 36000
    ROTATION_SPEED = 3
    ROTATION_TURN = 8

    # =========================================================
    # MAP
    # =========================================================

    SENSOR_MAX_RANGE_CM = 260.0
    CELL_SIZE_CM = 10.0
    WINDOW_SIZE_PX = 800

    # =========================================================
    # ULTRASONIC
    # =========================================================

    SENSOR_TIMEOUT_VALUE = 300.0
    SENSOR_TIMEOUT_TOLERANCE = 1.0
    MAX_RETRIES_PER_ANGLE = 5

    SETTLE_TICKS = 3

    # 10 x 100ms = 1 second.
    INITIAL_ZERO_SETTLE_TICKS = 10

    SAMPLES_PER_ANGLE = 2

    # =========================================================
    # STUCK SENSOR
    # =========================================================

    STUCK_EXACT_TOLERANCE_CM = 0.15
    STUCK_EXACT_REPEATS_REQUIRED = 8

    STUCK_RESCAN_COUNT = 3

    RESCAN_CHANGE_THRESHOLD_CM = 3.0

    # Wait after moving back to suspicious angle.
    # 10 x 100ms = 1 second.
    RESCAN_START_DELAY_TICKS = 10

    # =========================================================
    # PATH
    # =========================================================

    CORNER_LOOKAHEAD_CM = 30.0
    MIN_CORNER_SPEED_FACTOR = 0.4

    NEAREST_FREE_CELL_SEARCH_RADIUS = 6
    OBSTACLE_CLEARANCE_CELLS = 1

    ENABLE_BALANCE_BEFORE_SCAN = False

    # =========================================================
    # INITIALISE
    # =========================================================

    def __init__(self, client):
        super().__init__()

        self.client = client

        self.setWindowTitle("Hexapod Navigation")
        self.resize(
            self.WINDOW_SIZE_PX,
            self.WINDOW_SIZE_PX
        )

        self.scale_px_per_cm = (
            (self.WINDOW_SIZE_PX / 2)
            / self.SENSOR_MAX_RANGE_CM
        )

        world_extent_cm = (
            self.SENSOR_MAX_RANGE_CM * 2
        )

        self.map_size = max(
            1,
            int(
                world_extent_cm
                / self.CELL_SIZE_CM
            )
        )

        # =====================================================
        # ROBOT STATE
        # =====================================================

        self.robot_position = [
            0.0,
            0.0
        ]

        self.robot_heading = 0.0

        self.target_position = None

        self.position_history = []

        # =====================================================
        # MAP
        # =====================================================

        self.scan_points = []
        self.walls = []

        self.grid = [
            [0 for _ in range(self.map_size)]
            for _ in range(self.map_size)
        ]

        # =====================================================
        # PATH
        # =====================================================

        self.path = []
        self.path_index = 0

        # =====================================================
        # BUTTONS
        # =====================================================

        self.startButton = QPushButton(
            "Start Scan",
            self
        )

        self.startButton.setGeometry(
            20,
            20,
            120,
            40
        )

        self.stopButton = QPushButton(
            "Stop Scan",
            self
        )

        self.stopButton.setGeometry(
            160,
            20,
            120,
            40
        )

        self.rotateButton = QPushButton(
            "Rotate 180 && Scan",
            self
        )

        self.rotateButton.setGeometry(
            300,
            20,
            160,
            40
        )

        self.emergencyButton = QPushButton(
            "EMERGENCY STOP",
            self
        )

        self.emergencyButton.setGeometry(
            480,
            20,
            160,
            40
        )

        self.emergencyButton.setStyleSheet(
            "background-color: red; "
            "color: white; "
            "font-weight: bold;"
        )

        self.startButton.clicked.connect(
            self.start_scan
        )

        self.stopButton.clicked.connect(
            self.stop_scan
        )

        self.rotateButton.clicked.connect(
            self.rotate_and_scan
        )

        self.emergencyButton.clicked.connect(
            self.emergency_stop
        )

        # =====================================================
        # SCAN STATE
        # =====================================================

        self.scanning = False
        self.rotation_in_progress = False

        self.servo_angle = 0
        self.scan_step = 2

        self.scan_state = 'need_command'

        self.settle_ticks_remaining = 0

        self.current_angle = None

        self.samples_collected = []

        self.pending_angle_queue = deque()

        self.retry_counts = {}

        # =====================================================
        # RESCAN STATE
        # =====================================================

        self.suspicious_angle = None
        self.suspicious_distance = None

        self.rescan_remaining = 0
        self.rescan_readings = []

        self.rescan_mode = False

        # =====================================================
        # SENSOR REPEAT STATE
        # =====================================================

        self.last_valid_distance = None
        self.exact_repeat_count = 0

        self.stuck_detected = False
        self.stuck_at_angle = None

        self.was_aborted = False

        # =====================================================
        # SCAN TIMER
        # =====================================================

        self.scan_timer = QTimer(self)

        self.scan_timer.timeout.connect(
            self.perform_scan_step
        )

        # =====================================================
        # MOVEMENT
        # =====================================================

        self._last_move_command_time = 0.0
        self._last_tick_time = time.time()

        self.movement_paused_until = 0.0
        self.movement_pause_stop_sent = False

        self.move_timer = QTimer(self)

        self.move_timer.timeout.connect(
            self.move_robot
        )

        self.move_timer.start(30)

    # =========================================================
    # LED
    # =========================================================

    def set_led_color(self, r, g, b):
        try:
            mode_command = (
                cmd.CMD_LED_MOD
                + '#1\n'
            )

            self.client.send_data(
                mode_command
            )

            color_command = (
                cmd.CMD_LED
                + '#'
                + str(r)
                + '#'
                + str(g)
                + '#'
                + str(b)
                + '\n'
            )

            self.client.send_data(
                color_command
            )

        except Exception as e:
            print(
                "set_led_color error:",
                repr(e)
            )

    def led_scanning(self):
        self.set_led_color(
            255,
            0,
            0
        )

    def led_scan_complete(self):
        self.set_led_color(
            0,
            255,
            0
        )

    def led_scan_aborted(self):
        self.set_led_color(
            255,
            165,
            0
        )

    def beep_once(self, duration_ms=250):
        try:
            self.client.send_data(
                cmd.CMD_BUZZER
                + '#1\n'
            )

            QTimer.singleShot(
                duration_ms,
                lambda: self.client.send_data(
                    cmd.CMD_BUZZER
                    + '#0\n'
                )
            )

        except Exception as e:
            print(
                "beep_once error:",
                repr(e)
            )

    # =========================================================
    # COORDINATES
    # =========================================================

    def map_value(
        self,
        value,
        fromLow,
        fromHigh,
        toLow,
        toHigh
    ):
        return (
            (toHigh - toLow)
            * (value - fromLow)
            / (fromHigh - fromLow)
            + toLow
        )

    def screen_to_world(self, sx, sy):
        cx = self.WINDOW_SIZE_PX / 2
        cy = self.WINDOW_SIZE_PX / 2

        rel_x = (
            (sx - cx)
            / self.scale_px_per_cm
        )

        rel_y = -(
            (sy - cy)
            / self.scale_px_per_cm
        )

        wx = (
            self.robot_position[0]
            + rel_x
        )

        wy = (
            self.robot_position[1]
            + rel_y
        )

        return wx, wy

    def world_to_screen(self, wx, wy):
        cx = self.WINDOW_SIZE_PX / 2
        cy = self.WINDOW_SIZE_PX / 2

        rel_x = (
            wx
            - self.robot_position[0]
        )

        rel_y = (
            wy
            - self.robot_position[1]
        )

        sx = (
            cx
            + rel_x
            * self.scale_px_per_cm
        )

        sy = (
            cy
            - rel_y
            * self.scale_px_per_cm
        )

        return sx, sy

    def world_to_grid(self, wx, wy):
        half = self.map_size // 2

        gx = (
            int(
                wx
                / self.CELL_SIZE_CM
            )
            + half
        )

        gy = (
            int(
                wy
                / self.CELL_SIZE_CM
            )
            + half
        )

        gx = min(
            max(gx, 0),
            self.map_size - 1
        )

        gy = min(
            max(gy, 0),
            self.map_size - 1
        )

        return gx, gy

    def grid_to_world(self, gx, gy):
        half = self.map_size // 2

        wx = (
            (gx - half)
            * self.CELL_SIZE_CM
            + self.CELL_SIZE_CM / 2
        )

        wy = (
            (gy - half)
            * self.CELL_SIZE_CM
            + self.CELL_SIZE_CM / 2
        )

        return wx, wy

    def line_of_sight_clear(
        self,
        wx1,
        wy1,
        wx2,
        wy2
    ):
        dist = math.hypot(
            wx2 - wx1,
            wy2 - wy1
        )

        if dist == 0:
            return True

        steps = max(
            2,
            int(
                dist
                / (self.CELL_SIZE_CM / 2)
            )
        )

        for i in range(
            steps + 1
        ):
            t = i / steps

            x = (
                wx1
                + (wx2 - wx1)
                * t
            )

            y = (
                wy1
                + (wy2 - wy1)
                * t
            )

            gx, gy = (
                self.world_to_grid(
                    x,
                    y
                )
            )

            if self.grid[gx][gy] == 1:
                return False

        return True

    def find_nearest_free_cell(
        self,
        target
    ):
        tx, ty = target

        if self.grid[tx][ty] == 0:
            return target

        best = None
        best_dist = None

        for r in range(
            1,
            self.NEAREST_FREE_CELL_SEARCH_RADIUS + 1
        ):
            for dx in range(
                -r,
                r + 1
            ):
                for dy in range(
                    -r,
                    r + 1
                ):

                    if max(
                        abs(dx),
                        abs(dy)
                    ) != r:
                        continue

                    nx = tx + dx
                    ny = ty + dy

                    if (
                        0 <= nx < self.map_size
                        and
                        0 <= ny < self.map_size
                    ):
                        if self.grid[nx][ny] == 0:
                            d = (
                                dx * dx
                                + dy * dy
                            )

                            if (
                                best_dist is None
                                or
                                d < best_dist
                            ):
                                best_dist = d
                                best = (
                                    nx,
                                    ny
                                )

            if best is not None:
                return best

        return None

    # =========================================================
    # TURN / SPEED
    # =========================================================

    def upcoming_turn_severity(self):
        if (
            self.target_position is None
            or
            self.path_index + 1 >= len(self.path)
        ):
            return 0.0

        current_target = (
            self.target_position
        )

        next_target = (
            self.path[
                self.path_index + 1
            ]
        )

        seg1x = (
            current_target[0]
            - self.robot_position[0]
        )

        seg1y = (
            current_target[1]
            - self.robot_position[1]
        )

        seg2x = (
            next_target[0]
            - current_target[0]
        )

        seg2y = (
            next_target[1]
            - current_target[1]
        )

        mag1 = math.hypot(
            seg1x,
            seg1y
        )

        mag2 = math.hypot(
            seg2x,
            seg2y
        )

        if mag1 == 0 or mag2 == 0:
            return 0.0

        cos_angle = (
            seg1x * seg2x
            + seg1y * seg2y
        ) / (
            mag1 * mag2
        )

        cos_angle = max(
            -1.0,
            min(1.0, cos_angle)
        )

        turn_deg = math.degrees(
            math.acos(cos_angle)
        )

        return min(
            turn_deg / 90.0,
            1.0
        )

    def current_speed_factor(
        self,
        distance_to_target
    ):
        severity = (
            self.upcoming_turn_severity()
        )

        if (
            severity <= 0.0
            or
            distance_to_target
            >= self.CORNER_LOOKAHEAD_CM
        ):
            return 1.0

        approach = (
            1.0
            - (
                distance_to_target
                / self.CORNER_LOOKAHEAD_CM
            )
        )

        return (
            1.0
            - severity
            * approach
            * (
                1.0
                - self.MIN_CORNER_SPEED_FACTOR
            )
        )

    # =========================================================
    # SCANNING
    # =========================================================

    def start_scan(self):
        if self.scanning:
            print(
                "Scan already in progress"
            )
            return

        if self.rotation_in_progress:
            print(
                "Rotation already in progress"
            )
            return

        print(
            "================================"
        )
        print(
            "STARTING FRONT SCAN"
        )
        print(
            "================================"
        )

        # Cancel navigation.
        self.target_position = None
        self.path = []
        self.path_index = 0

        # Stop robot completely.
        self.send_stop_command()

        # Stop movement timer so nothing else can
        # issue movement commands while scanning.
        self.move_timer.stop()

        time.sleep(0.2)

        self.scan_points.clear()
        self.walls.clear()

        self.robot_heading = 0.0
        self.servo_angle = 0

        self.suspicious_angle = None
        self.suspicious_distance = None

        self.rescan_remaining = 0
        self.rescan_readings = []
        self.rescan_mode = False

        self.scan_state = 'initial_zero'

        self.settle_ticks_remaining = (
            self.INITIAL_ZERO_SETTLE_TICKS
        )

        self.current_angle = None
        self.samples_collected = []

        self.pending_angle_queue.clear()
        self.retry_counts.clear()

        self.last_valid_distance = None
        self.exact_repeat_count = 0

        self.stuck_detected = False
        self.stuck_at_angle = None
        self.was_aborted = False

        self.scanning = True

        self.move_servo(0)

        print(
            "Servo at 0 degrees."
        )

        print(
            "Waiting 1 second before "
            "first ultrasonic reading..."
        )

        self.led_scanning()

        self.scan_timer.start(
            100
        )

    # =========================================================
    # ROTATE 180
    # =========================================================

    def rotate_and_scan(self):
        if self.scanning:
            print(
                "Can't rotate while a scan "
                "is in progress"
            )
            return

        if self.rotation_in_progress:
            print(
                "Rotation already in progress"
            )
            return

        print(
            "================================"
        )
        print(
            "ROTATING ROBOT"
        )
        print(
            "================================"
        )

        self.target_position = None
        self.path = []
        self.path_index = 0

        self.send_stop_command()

        self.move_timer.stop()

        time.sleep(0.2)

        self.rotation_in_progress = True

        command = (
            cmd.CMD_MOVE
            + "#1#0#0#"
            + str(self.ROTATION_SPEED)
            + "#"
            + str(self.ROTATION_TURN)
            + "\n"
        )

        print(
            "Rotation command:",
            command.strip()
        )

        print(
            "Rotation duration:",
            self.ROTATION_TIME_MS / 1000,
            "seconds"
        )

        self.client.send_data(
            command
        )

        QTimer.singleShot(
            self.ROTATION_TIME_MS,
            self._begin_second_sweep
        )

    def _begin_second_sweep(self):
        self.send_stop_command()

        time.sleep(0.2)

        self.rotation_in_progress = False

        self.robot_heading = (
            self.robot_heading + 180.0
        ) % 360.0

        self.servo_angle = 0

        self.scan_state = 'initial_zero'

        self.settle_ticks_remaining = (
            self.INITIAL_ZERO_SETTLE_TICKS
        )

        self.current_angle = None

        self.samples_collected = []

        self.pending_angle_queue.clear()
        self.retry_counts.clear()

        self.last_valid_distance = None
        self.exact_repeat_count = 0

        self.suspicious_angle = None
        self.suspicious_distance = None

        self.rescan_remaining = 0
        self.rescan_readings = []
        self.rescan_mode = False

        self.stuck_detected = False
        self.stuck_at_angle = None
        self.was_aborted = False

        self.move_servo(0)

        self.scanning = True

        print(
            "Rotation finished."
        )

        print(
            "Robot heading:",
            self.robot_heading
        )

        print(
            "Holding servo at 0 degrees "
            "for 1 second..."
        )

        self.led_scanning()

        self.scan_timer.start(
            100
        )

    # =========================================================
    # STOP
    # =========================================================

    def stop_scan(self):
        print(
            "Scanning stopped"
        )

        self.scanning = False
        self.rotation_in_progress = False

        self.scan_timer.stop()

        self.scan_state = 'need_command'

        self.pending_angle_queue.clear()
        self.retry_counts.clear()

        self.rescan_mode = False
        self.rescan_remaining = 0
        self.rescan_readings = []

        self.send_stop_command()

        self.led_scan_complete()

        if not self.move_timer.isActive():
            self.move_timer.start(30)

    # =========================================================
    # EMERGENCY
    # =========================================================

    def emergency_stop(self):
        print(
            "EMERGENCY STOP triggered"
        )

        self.scanning = False
        self.rotation_in_progress = False

        self.scan_timer.stop()

        self.target_position = None
        self.path = []
        self.path_index = 0

        self.rescan_mode = False
        self.rescan_remaining = 0
        self.rescan_readings = []

        self.pending_angle_queue.clear()
        self.retry_counts.clear()

        self.movement_paused_until = 0.0
        self.movement_pause_stop_sent = False

        self.send_stop_command()

        if not self.move_timer.isActive():
            self.move_timer.start(30)

        self.set_led_color(
            255,
            0,
            0
        )

        self.update()

    # =========================================================
    # SERVO
    # =========================================================

    def move_servo(self, angle):
        angle = max(
            0,
            min(
                180,
                int(angle)
            )
        )

        inverted_angle = (
            180 - angle
        )

        command = (
            cmd.CMD_HEAD
            + "#1#"
            + str(inverted_angle)
            + "\n"
        )

        self.client.send_data(
            command
        )

        print(
            f"[{time.time():.3f}] "
            f"Servo commanded to: "
            f"{angle} "
            f"(sent as {inverted_angle})"
        )

    def request_distance(self):
        if not self.scanning:
            return

        command = (
            cmd.CMD_SONIC
            + '\n'
        )

        self.client.send_data(
            command
        )

        print(
            f"[{time.time():.3f}] "
            f"Distance requested"
        )

    # =========================================================
    # SCAN STATE MACHINE
    # =========================================================

    def perform_scan_step(self):
        if not self.scanning:
            return

        # -----------------------------------------------------
        # Initial 0 degree hold.
        # -----------------------------------------------------

        if self.scan_state == 'initial_zero':
            self.settle_ticks_remaining -= 1

            if self.settle_ticks_remaining > 0:
                return

            print(
                "[SCAN] 0 degree hold complete"
            )

            self.current_angle = 0
            self.samples_collected = []

            self.request_distance()

            self.pending_angle_queue.append(
                0
            )

            self.scan_state = (
                'awaiting_response'
            )

            return

        # -----------------------------------------------------
        # Waiting for normal sensor response.
        # -----------------------------------------------------

        if (
            self.scan_state
            == 'awaiting_response'
        ):
            return

        # -----------------------------------------------------
        # Rescan.
        # -----------------------------------------------------

        if self.rescan_mode:

            # Wait before taking the first
            # rescan reading.
            if self.scan_state == 'rescan_delay':
                self.settle_ticks_remaining -= 1

                if self.settle_ticks_remaining > 0:
                    return

                print(
                    "[RESCAN] "
                    "1 second wait complete"
                )

                self.request_distance()

                self.scan_state = (
                    'rescan_waiting'
                )

                return

            # Small delay between additional
            # rescan readings.
            if (
                self.scan_state
                == 'rescan_settling'
            ):
                self.settle_ticks_remaining -= 1

                if self.settle_ticks_remaining > 0:
                    return

                self.request_distance()

                self.scan_state = (
                    'rescan_waiting'
                )

                return

            return

        # -----------------------------------------------------
        # Normal servo settling.
        # -----------------------------------------------------

        if self.scan_state == 'settling':
            self.settle_ticks_remaining -= 1

            if self.settle_ticks_remaining > 0:
                return

            self.request_distance()

            self.pending_angle_queue.append(
                self.current_angle
            )

            self.scan_state = (
                'awaiting_response'
            )

            return

        # -----------------------------------------------------
        # Finished.
        # -----------------------------------------------------

        if self.servo_angle > 180:
            print(
                "Sweep complete "
                "(heading",
                self.robot_heading,
                ")"
            )

            self.finish_scan()

            return

        # -----------------------------------------------------
        # Move to next scan angle.
        # -----------------------------------------------------

        self.current_angle = (
            self.servo_angle
        )

        self.samples_collected = []

        self.move_servo(
            self.servo_angle
        )

        self.scan_state = 'settling'

        self.settle_ticks_remaining = (
            self.SETTLE_TICKS
        )

    # =========================================================
    # NORMAL SENSOR RESPONSE
    # =========================================================

    def process_scan(self, distance):
        if self.rescan_mode:
            self.process_rescan_distance(
                distance
            )
            return

        if (
            not self.scanning
            or
            not self.pending_angle_queue
        ):
            print(
                f"[SONIC] "
                f"distance={distance:.1f}cm "
                f"(ignored)"
            )
            return

        label_angle = (
            self.pending_angle_queue.popleft()
        )

        self.scan_state = 'need_command'

        # -----------------------------------------------------
        # 300cm timeout
        # -----------------------------------------------------

        is_timeout = (
            abs(
                distance
                - self.SENSOR_TIMEOUT_VALUE
            )
            <= self.SENSOR_TIMEOUT_TOLERANCE
        )

        if is_timeout:
            retries = (
                self.retry_counts.get(
                    label_angle,
                    0
                )
            )

            if (
                retries
                < self.MAX_RETRIES_PER_ANGLE
            ):
                retries += 1

                self.retry_counts[
                    label_angle
                ] = retries

                print(
                    f"[{time.time():.3f}] "
                    f"[SONIC] "
                    f"servo_angle="
                    f"{label_angle:3d} "
                    f"timeout "
                    f"({distance:.1f}cm) "
                    f"- retry "
                    f"{retries}/"
                    f"{self.MAX_RETRIES_PER_ANGLE}"
                )

                self.request_distance()

                self.pending_angle_queue.append(
                    label_angle
                )

                self.scan_state = (
                    'awaiting_response'
                )

                return

            print(
                f"[SONIC] "
                f"servo_angle="
                f"{label_angle} "
                f"failed after "
                f"{self.MAX_RETRIES_PER_ANGLE} "
                f"retries"
            )

            self.retry_counts.pop(
                label_angle,
                None
            )

            self.samples_collected.clear()

            self._finalize_angle(
                label_angle,
                None
            )

            return

        self.retry_counts.pop(
            label_angle,
            None
        )

        # Invalid
        if distance <= 0:
            self.samples_collected.clear()

            self._finalize_angle(
                label_angle,
                None
            )

            return

        # -----------------------------------------------------
        # Two readings per angle.
        # -----------------------------------------------------

        self.samples_collected.append(
            distance
        )

        print(
            f"[SONIC] "
            f"angle={label_angle} "
            f"sample "
            f"{len(self.samples_collected)}/"
            f"{self.SAMPLES_PER_ANGLE}: "
            f"{distance:.1f}cm"
        )

        if (
            len(self.samples_collected)
            < self.SAMPLES_PER_ANGLE
        ):
            self.request_distance()

            self.pending_angle_queue.append(
                label_angle
            )

            self.scan_state = (
                'awaiting_response'
            )

            return

        average_distance = (
            sum(
                self.samples_collected
            )
            / len(
                self.samples_collected
            )
        )

        self.samples_collected.clear()

        print(
            f"[SONIC] "
            f"angle={label_angle} "
            f"average="
            f"{average_distance:.1f}cm"
        )

        # -----------------------------------------------------
        # Out of mapping range.
        # -----------------------------------------------------

        if (
            average_distance
            > self.SENSOR_MAX_RANGE_CM
        ):
            print(
                f"[SONIC] "
                f"angle={label_angle} "
                f"average="
                f"{average_distance:.1f}cm "
                f"-> out of map range"
            )

            self._finalize_angle(
                label_angle,
                None
            )

            return

        # -----------------------------------------------------
        # Constant reading detection.
        # -----------------------------------------------------

        if (
            self.last_valid_distance
            is not None
            and
            abs(
                average_distance
                - self.last_valid_distance
            )
            <= self.STUCK_EXACT_TOLERANCE_CM
        ):
            self.exact_repeat_count += 1
        else:
            self.exact_repeat_count = 1

        self.last_valid_distance = (
            average_distance
        )

        # -----------------------------------------------------
        # Suspicious repeated reading.
        # -----------------------------------------------------

        if (
            self.exact_repeat_count
            >= self.STUCK_EXACT_REPEATS_REQUIRED
            and
            not self.rescan_mode
        ):
            print()
            print(
                "======================================"
            )
            print(
                "SUSPICIOUS CONSTANT SENSOR READING"
            )
            print(
                "Angle:",
                label_angle
            )
            print(
                "Distance:",
                average_distance
            )
            print(
                "STOPPING AND RESCANNING ANGLE"
            )
            print(
                "======================================"
            )

            self.suspicious_angle = (
                label_angle
            )

            self.suspicious_distance = (
                average_distance
            )

            self.rescan_remaining = (
                self.STUCK_RESCAN_COUNT
            )

            self.rescan_readings = []
            self.rescan_mode = True

            # Completely stop robot.
            self.send_stop_command()

            # Return servo to suspicious angle.
            self.move_servo(
                label_angle
            )

            # IMPORTANT:
            # Wait one full second before
            # taking the first rescan reading.
            self.scan_state = (
                'rescan_delay'
            )

            self.settle_ticks_remaining = (
                self.RESCAN_START_DELAY_TICKS
            )

            self.last_valid_distance = None
            self.exact_repeat_count = 0

            return

        self._finalize_angle(
            label_angle,
            average_distance
        )

    # =========================================================
    # RESCAN RESPONSE
    # =========================================================

    def process_rescan_distance(
        self,
        distance
    ):
        if (
            not self.scanning
            or
            not self.rescan_mode
        ):
            return

        print(
            f"[RESCAN] "
            f"angle="
            f"{self.suspicious_angle} "
            f"distance="
            f"{distance:.1f}cm"
        )

        # -----------------------------------------------------
        # 300cm or more during a confirmed rescan:
        # accept as clear and continue.
        # -----------------------------------------------------

        if (
            distance
            >= self.SENSOR_TIMEOUT_VALUE
        ):
            print(
                f"[RESCAN] "
                f"{distance:.1f}cm "
                f"-> beyond 300cm, "
                f"accepting as clear"
            )

            angle = (
                self.suspicious_angle
            )

            self.rescan_mode = False
            self.rescan_remaining = 0
            self.rescan_readings = []

            self.suspicious_angle = None
            self.suspicious_distance = None

            self.last_valid_distance = None
            self.exact_repeat_count = 0

            self._finalize_angle(
                angle,
                None
            )

            return

        if distance > 0:
            self.rescan_readings.append(
                distance
            )

        self.rescan_remaining -= 1

        if self.rescan_remaining > 0:
            self.scan_state = (
                'rescan_settling'
            )

            self.settle_ticks_remaining = (
                self.SETTLE_TICKS
            )

            return

        # -----------------------------------------------------
        # No valid rescan results.
        # -----------------------------------------------------

        if not self.rescan_readings:
            print(
                "[RESCAN] "
                "No valid readings -> gap"
            )

            angle = (
                self.suspicious_angle
            )

            self.rescan_mode = False
            self.rescan_remaining = 0
            self.rescan_readings = []

            self.suspicious_angle = None
            self.suspicious_distance = None

            self.last_valid_distance = None
            self.exact_repeat_count = 0

            self._finalize_angle(
                angle,
                None
            )

            return

        # -----------------------------------------------------
        # Calculate verified average.
        # -----------------------------------------------------

        average = (
            sum(
                self.rescan_readings
            )
            / len(
                self.rescan_readings
            )
        )

        print(
            f"[RESCAN] "
            f"original="
            f"{self.suspicious_distance:.1f}cm "
            f"average="
            f"{average:.1f}cm"
        )

        if abs(
            average
            - self.suspicious_distance
        ) >= self.RESCAN_CHANGE_THRESHOLD_CM:
            print(
                "[RESCAN] Reading changed -> "
                "using new distance"
            )
        else:
            print(
                "[RESCAN] Reading remained "
                "similar -> confirmed"
            )

        angle = (
            self.suspicious_angle
        )

        self.rescan_mode = False
        self.rescan_remaining = 0
        self.rescan_readings = []

        self.suspicious_angle = None
        self.suspicious_distance = None

        self.last_valid_distance = None
        self.exact_repeat_count = 0

        self._finalize_angle(
            angle,
            average
        )

    # =========================================================
    # FINISH SCAN
    # =========================================================

    def finish_scan(self):
        self.scanning = False

        self.scan_timer.stop()

        self.rescan_mode = False
        self.rescan_remaining = 0
        self.rescan_readings = []

        self.scan_state = 'need_command'

        self.pending_angle_queue.clear()
        self.retry_counts.clear()

        self.send_stop_command()

        self.connect_walls()

        self.led_scan_complete()
        self.beep_once()

        print(
            "Map updated."
        )

        print(
            "Scan points:",
            len(self.scan_points)
        )

        if not self.move_timer.isActive():
            self.move_timer.start(30)

        self.update()

    # =========================================================
    # FINALIZE SCAN POINT
    # =========================================================

    def _finalize_angle(
        self,
        label_angle,
        distance_or_none
    ):
        if distance_or_none is None:
            self.scan_points.append(
                None
            )

            print(
                f"[{time.time():.3f}] "
                f"[SONIC] "
                f"servo_angle="
                f"{label_angle:3d} "
                f"-> gap"
            )

        elif (
            distance_or_none
            <= self.SENSOR_MAX_RANGE_CM
        ):
            physical_angle = (
                180
                - label_angle
            )

            effective_angle = (
                -physical_angle
                if self.INVERT_SCAN_ANGLE
                else physical_angle
            )

            angle = math.radians(
                self.robot_heading
                + effective_angle
            )

            x = (
                self.robot_position[0]
                + math.cos(angle)
                * distance_or_none
            )

            y = (
                self.robot_position[1]
                + math.sin(angle)
                * distance_or_none
            )

            self.scan_points.append(
                [x, y]
            )

            self.add_obstacle(
                x,
                y
            )

            print(
                f"[{time.time():.3f}] "
                f"[SONIC] "
                f"servo_angle="
                f"{label_angle:3d} "
                f"heading="
                f"{self.robot_heading:5.1f} "
                f"distance="
                f"{distance_or_none:6.1f}cm "
                f"-> point="
                f"({x:6.1f}, {y:6.1f})"
            )

        else:
            self.scan_points.append(
                None
            )

            print(
                f"[{time.time():.3f}] "
                f"[SONIC] "
                f"servo_angle="
                f"{label_angle:3d} "
                f"distance="
                f"{distance_or_none:6.1f}cm "
                f"-> OUT OF RANGE"
            )

        self.servo_angle += (
            self.scan_step
        )

        self.current_angle = None
        self.scan_state = 'need_command'

        self.update()

    # =========================================================
    # OBSTACLES
    # =========================================================

    def add_obstacle(self, x, y):
        gx, gy = (
            self.world_to_grid(
                x,
                y
            )
        )

        c = (
            self.OBSTACLE_CLEARANCE_CELLS
        )

        for dx in range(
            -c,
            c + 1
        ):
            for dy in range(
                -c,
                c + 1
            ):
                nx = gx + dx
                ny = gy + dy

                if (
                    0 <= nx < self.map_size
                    and
                    0 <= ny < self.map_size
                ):
                    self.grid[nx][ny] = 1

    def connect_walls(self):
        self.walls = []

        for i in range(
            len(self.scan_points) - 1
        ):
            p1 = self.scan_points[i]
            p2 = self.scan_points[i + 1]

            if (
                p1 is not None
                and
                p2 is not None
            ):
                self.walls.append(
                    (p1, p2)
                )

    # =========================================================
    # A*
    # =========================================================

    def astar_path(
        self,
        start,
        target
    ):
        if start == target:
            return [start]

        if (
            self.grid[
                target[0]
            ][target[1]]
            == 1
        ):
            print(
                "Target cell is blocked"
            )
            return None

        def neighbors(node):
            x, y = node

            for dx, dy in (
                (1, 0),
                (-1, 0),
                (0, 1),
                (0, -1)
            ):
                nx = x + dx
                ny = y + dy

                if (
                    0 <= nx < self.map_size
                    and
                    0 <= ny < self.map_size
                    and
                    self.grid[nx][ny] == 0
                ):
                    yield (
                        nx,
                        ny
                    )

        def heuristic(a, b):
            return (
                abs(a[0] - b[0])
                + abs(a[1] - b[1])
            )

        open_heap = [
            (0, start)
        ]

        came_from = {}
        g_score = {
            start: 0
        }

        visited = set()

        while open_heap:
            _, current = (
                heapq.heappop(
                    open_heap
                )
            )

            if current in visited:
                continue

            visited.add(current)

            if current == target:
                path = [current]

                while current in came_from:
                    current = (
                        came_from[current]
                    )

                    path.append(
                        current
                    )

                path.reverse()

                return path

            for nxt in neighbors(
                current
            ):
                tentative_g = (
                    g_score[current]
                    + 1
                )

                if (
                    nxt not in g_score
                    or
                    tentative_g
                    < g_score[nxt]
                ):
                    g_score[nxt] = (
                        tentative_g
                    )

                    came_from[nxt] = (
                        current
                    )

                    priority = (
                        tentative_g
                        + heuristic(
                            nxt,
                            target
                        )
                    )

                    heapq.heappush(
                        open_heap,
                        (
                            priority,
                            nxt
                        )
                    )

        return None

    # =========================================================
    # CLICK TO MOVE
    # =========================================================

    def mousePressEvent(
        self,
        event
    ):
        try:
            if self.scanning:
                return

            if self.rotation_in_progress:
                return

            sx = event.pos().x()
            sy = event.pos().y()

            if sy < 80:
                return

            wx, wy = (
                self.screen_to_world(
                    sx,
                    sy
                )
            )

            print(
                "Destination (cm):",
                round(wx, 1),
                round(wy, 1)
            )

            start = (
                self.world_to_grid(
                    *self.robot_position
                )
            )

            target = (
                self.world_to_grid(
                    wx,
                    wy
                )
            )

            if (
                self.grid[
                    target[0]
                ][target[1]]
                == 1
            ):
                adjusted = (
                    self.find_nearest_free_cell(
                        target
                    )
                )

                if adjusted is None:
                    print(
                        "Clicked point is blocked "
                        "and no free cell nearby"
                    )
                    return

                print(
                    "Clicked cell was blocked - "
                    "using nearest free cell",
                    adjusted
                )

                target = adjusted

                wx, wy = (
                    self.grid_to_world(
                        *target
                    )
                )

            start_was_blocked = (
                self.grid[
                    start[0]
                ][start[1]]
                == 1
            )

            if start_was_blocked:
                self.grid[
                    start[0]
                ][start[1]
                ] = 0

            grid_path = (
                self.astar_path(
                    start,
                    target
                )
            )

            if start_was_blocked:
                self.grid[
                    start[0]
                ][start[1]
                ] = 1

            if not grid_path:
                print(
                    "AI path: no route found"
                )

                if self.line_of_sight_clear(
                    self.robot_position[0],
                    self.robot_position[1],
                    wx,
                    wy
                ):
                    print(
                        "Direct line to click "
                        "is clear"
                    )

                    self.path = [
                        [wx, wy]
                    ]

                else:
                    print(
                        "Direct line is blocked "
                        "and no route exists"
                    )

                    return

            else:
                print(
                    "AI path:",
                    grid_path
                )

                # Keep the actual A* waypoints.
                world_path = [
                    list(
                        self.grid_to_world(
                            gx,
                            gy
                        )
                    )
                    for gx, gy in grid_path
                ]

                if self.line_of_sight_clear(
                    world_path[-1][0],
                    world_path[-1][1],
                    wx,
                    wy
                ):
                    world_path[-1] = [
                        wx,
                        wy
                    ]

                else:
                    print(
                        "Exact click point "
                        "not safely reachable"
                    )

                self.path = world_path

            self.path_index = 0

            self.target_position = (
                self.path[0]
            )

            self.movement_paused_until = 0.0
            self.movement_pause_stop_sent = False

            self._last_tick_time = (
                time.time()
            )

            if not self.move_timer.isActive():
                self.move_timer.start(30)

            self.update()

        except Exception as e:
            print(
                "Navigation click error:",
                repr(e)
            )

    # =========================================================
    # MOVEMENT COMMAND
    # =========================================================

    def send_walk_command(
        self,
        x_offset,
        y_offset
    ):
        x_offset = max(
            -100,
            min(
                100,
                x_offset
            )
        )

        y_offset = max(
            -100,
            min(
                100,
                y_offset
            )
        )

        x_cmd = self.map_value(
            x_offset,
            -100,
            100,
            -35,
            35
        )

        y_cmd = self.map_value(
            y_offset,
            -100,
            100,
            -35,
            35
        )

        speed = getattr(
            self.client,
            "move_speed",
            "4"
        )

        command = (
            cmd.CMD_MOVE
            + "#1#"
            + str(round(x_cmd))
            + "#"
            + str(round(y_cmd))
            + "#"
            + str(speed)
            + "#0\n"
        )

        print(
            f"Walk command -> "
            f"x={round(x_cmd)} "
            f"y={round(y_cmd)} "
            f"speed={speed}"
        )

        self.client.send_data(
            command
        )

    def send_stop_command(self):
        try:
            command = (
                cmd.CMD_MOVE
                + "#1#0#0#0#0\n"
            )

            self.client.send_data(
                command
            )

        except Exception as e:
            print(
                "Stop command error:",
                repr(e)
            )

    # =========================================================
    # ROBOT MOVEMENT
    # =========================================================

    def move_robot(self):
        # Navigation is completely disabled while scanning
        # or rotating.
        if (
            self.scanning
            or
            self.rotation_in_progress
        ):
            return

        now = time.time()

        # -----------------------------------------------------
        # Waypoint pause
        # -----------------------------------------------------

        if (
            now
            < self.movement_paused_until
        ):
            if not self.movement_pause_stop_sent:
                self.send_stop_command()
                self.movement_pause_stop_sent = True

            return

        if self.target_position is None:
            return

        dt = (
            now
            - self._last_tick_time
        )

        self._last_tick_time = now

        dt = min(
            dt,
            0.1
        )

        dx = (
            self.target_position[0]
            - self.robot_position[0]
        )

        dy = (
            self.target_position[1]
            - self.robot_position[1]
        )

        distance = math.hypot(
            dx,
            dy
        )

        # -----------------------------------------------------
        # Arrived
        # -----------------------------------------------------

        if (
            distance
            <= self.ARRIVE_THRESHOLD_CM
        ):
            self.robot_position = (
                list(
                    self.target_position
                )
            )

            self.position_history.append(
                list(
                    self.robot_position
                )
            )

            self.send_stop_command()

            self.path_index += 1

            if (
                self.path
                and
                self.path_index
                < len(self.path)
            ):
                self.target_position = (
                    self.path[
                        self.path_index
                    ]
                )

                self.movement_paused_until = (
                    now
                    + self.WAYPOINT_PAUSE_SECONDS
                )

                self.movement_pause_stop_sent = True

                print(
                    "Waypoint reached - "
                    "stopping before "
                    "next direction"
                )

            else:
                print(
                    "Arrived"
                )

                self.target_position = None

                self.path = []

                self.path_index = 0

                self.movement_paused_until = 0.0

                self.movement_pause_stop_sent = False

                self.send_stop_command()

            self.update()

            return

        # -----------------------------------------------------
        # Convert world target into robot-relative
        # movement.
        # -----------------------------------------------------

        theta = math.radians(
            self.robot_heading
        )

        forward = (
            -dx
            * math.sin(theta)
            +
            dy
            * math.cos(theta)
        )

        right = (
            dx
            * math.cos(theta)
            +
            dy
            * math.sin(theta)
        )

        if self.INVERT_FORWARD:
            forward = -forward

        if self.INVERT_LATERAL:
            right = -right

        magnitude = math.hypot(
            forward,
            right
        )

        if magnitude == 0:
            self.send_stop_command()
            return

        # =====================================================
        # HARD AXIS LOCK
        # =====================================================
        #
        # This is intentionally aggressive.
        #
        # If movement is clearly sideways, forward becomes
        # EXACTLY zero.
        #
        # If movement is clearly forward/backward, sideways
        # becomes EXACTLY zero.
        #
        # This prevents a tiny unwanted component from making
        # the hexapod twist/slide during strafing.
        # =====================================================

        if (
            abs(right)
            >= abs(forward)
            * self.AXIS_LOCK_RATIO
        ):
            forward_dir = 0.0
            right_dir = (
                1.0
                if right > 0
                else -1.0
            )

        elif (
            abs(forward)
            >= abs(right)
            * self.AXIS_LOCK_RATIO
        ):
            right_dir = 0.0
            forward_dir = (
                1.0
                if forward > 0
                else -1.0
            )

        else:
            forward_dir = (
                forward
                / magnitude
            )

            right_dir = (
                right
                / magnitude
            )

        # =====================================================
        # SPEED
        # =====================================================

        speed_factor = (
            self.current_speed_factor(
                distance
            )
        )

        forward_strength = (
            self.FORWARD_COMMAND_MAGNITUDE
            * self.MOVE_MULTIPLIER
            * speed_factor
        )

        lateral_strength = (
            self.LATERAL_COMMAND_MAGNITUDE
            * self.MOVE_MULTIPLIER
            * speed_factor
        )

        # =====================================================
        # COMMAND
        # =====================================================

        if (
            now
            - self._last_move_command_time
            >= self.MOVE_COMMAND_INTERVAL
            and
            distance
            > self.MIN_COMMAND_DISTANCE_CM
        ):
            x_offset = (
                right_dir
                * lateral_strength
            )

            y_offset = (
                forward_dir
                * forward_strength
            )

            print(
                f"dx={dx:.1f} "
                f"dy={dy:.1f} "
                f"forward={forward:.1f} "
                f"right={right:.1f} "
                f"speed_factor="
                f"{speed_factor:.2f}"
            )

            self.send_walk_command(
                x_offset,
                y_offset
            )

            self._last_move_command_time = now

        # =====================================================
        # DEAD RECKONING
        # =====================================================

        if (
            forward_dir == 0.0
            and
            right_dir != 0.0
        ):
            effective_speed = (
                self.LATERAL_SPEED_CM_PER_SEC
            )

        elif (
            right_dir == 0.0
            and
            forward_dir != 0.0
        ):
            effective_speed = (
                self.FORWARD_SPEED_CM_PER_SEC
            )

        else:
            effective_speed = (
                abs(forward_dir)
                * self.FORWARD_SPEED_CM_PER_SEC
                +
                abs(right_dir)
                * self.LATERAL_SPEED_CM_PER_SEC
            )

        step_cm = (
            effective_speed
            * speed_factor
            * dt
        )

        step_cm = min(
            step_cm,
            distance
        )

        self.robot_position[0] += (
            dx
            / distance
        ) * step_cm

        self.robot_position[1] += (
            dy
            / distance
        ) * step_cm

        self.update()

    # =========================================================
    # DRAW
    # =========================================================

    def paintEvent(self, event):
        painter = QPainter(self)

        painter.setRenderHint(
            QPainter.Antialiasing
        )

        robot_sx, robot_sy = (
            self.world_to_screen(
                *self.robot_position
            )
        )

        # Sensor range
        painter.setPen(
            QPen(
                QColor(
                    100,
                    150,
                    255
                ),
                1,
                Qt.DashLine
            )
        )

        painter.setBrush(
            Qt.NoBrush
        )

        r_px = (
            self.SENSOR_MAX_RANGE_CM
            * self.scale_px_per_cm
        )

        painter.drawEllipse(
            int(
                robot_sx - r_px
            ),
            int(
                robot_sy - r_px
            ),
            int(
                r_px * 2
            ),
            int(
                r_px * 2
            )
        )

        # Position history
        painter.setPen(
            QPen(
                QColor(
                    150,
                    150,
                    150
                ),
                2
            )
        )

        for hx, hy in self.position_history:
            hsx, hsy = (
                self.world_to_screen(
                    hx,
                    hy
                )
            )

            painter.drawPoint(
                int(hsx),
                int(hsy)
            )

        # Robot
        painter.setBrush(
            Qt.red
        )

        painter.setPen(
            QPen(
                Qt.green,
                4
            )
        )

        painter.drawEllipse(
            int(
                robot_sx - 10
            ),
            int(
                robot_sy - 10
            ),
            20,
            20
        )

        # Heading
        heading_rad = math.radians(
            self.robot_heading + 90
        )

        arrow_len_cm = 25

        fx = (
            self.robot_position[0]
            +
            arrow_len_cm
            * math.cos(
                heading_rad
            )
        )

        fy = (
            self.robot_position[1]
            +
            arrow_len_cm
            * math.sin(
                heading_rad
            )
        )

        fsx, fsy = (
            self.world_to_screen(
                fx,
                fy
            )
        )

        painter.setPen(
            QPen(
                QColor(
                    255,
                    165,
                    0
                ),
                3
            )
        )

        painter.drawLine(
            int(robot_sx),
            int(robot_sy),
            int(fsx),
            int(fsy)
        )

        # Target
        if self.target_position:
            tx, ty = (
                self.world_to_screen(
                    *self.target_position
                )
            )

            painter.setBrush(
                Qt.green
            )

            painter.drawEllipse(
                int(tx - 8),
                int(ty - 8),
                16,
                16
            )

        # Scan points
        painter.setPen(
            QPen(
                Qt.black,
                5
            )
        )

        for point in self.scan_points:
            if point is not None:
                sx, sy = (
                    self.world_to_screen(
                        point[0],
                        point[1]
                    )
                )

                painter.drawPoint(
                    int(sx),
                    int(sy)
                )

        # Walls
        painter.setPen(
            QPen(
                Qt.black,
                2
            )
        )

        for p1, p2 in self.walls:
            sx1, sy1 = (
                self.world_to_screen(
                    p1[0],
                    p1[1]
                )
            )

            sx2, sy2 = (
                self.world_to_screen(
                    p2[0],
                    p2[1]
                )
            )

            painter.drawLine(
                int(sx1),
                int(sy1),
                int(sx2),
                int(sy2)
            )

        # Path
        if len(self.path) > 1:
            painter.setPen(
                QPen(
                    Qt.green,
                    3
                )
            )

            screen_path = [
                self.world_to_screen(
                    p[0],
                    p[1]
                )
                for p in self.path
            ]

            for i in range(
                len(screen_path) - 1
            ):
                x1, y1 = (
                    screen_path[i]
                )

                x2, y2 = (
                    screen_path[i + 1]
                )

                painter.drawLine(
                    int(x1),
                    int(y1),
                    int(x2),
                    int(y2)
                )

        painter.end()

if __name__ == '__main__':
    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_EnableHighDpiScaling, True)
    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_UseHighDpiPixmaps, True)

    app = QApplication(sys.argv)

    myshow = MyWindow()

    myshow.resize(1400, 900)
    myshow.showMaximized()

    sys.exit(app.exec_())