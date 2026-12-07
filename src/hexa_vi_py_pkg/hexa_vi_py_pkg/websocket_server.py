#!/usr/bin/env python3
import threading
import rclpy
from rclpy.node import Node
from hexa_vi_interfaces.msg import Can
from hexa_vi_interfaces.msg import ControlParameters
from hexa_vi_interfaces.msg import Motor
# from hexa_vi_interfaces.srv import ActivateDataGather
from hexa_vi_interfaces.msg import PatientNumber
from hexa_vi_interfaces.msg import Report

from functools import partial
import time
import asyncio
import websockets
import json
import subprocess
import os
import signal
import sqlite3
import shutil
import base64
import aiofiles

RECORD_DIR = "records/"
DB_DIR = "records/hexa.sqlite3"
CHUNK_SIZE = 32768
STORAGE_THRESHOLD = 300 * 1024

def init_db():
    os.makedirs(RECORD_DIR, exist_ok=True)
    conn = sqlite3.connect(DB_DIR)
    cursor = conn.cursor()
    cursor.execute("""
        CREATE TABLE IF NOT EXISTS patients (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            patient_id TEXT UNIQUE NOT NULL,
            name TEXT NOT NULL,
            gender TEXT NOT NULL,
            age TEXT NOT NULL,
            height TEXT NOT NULL,
            weight  TEXT NOT NULL       
        )
    """)
    conn.commit()
    conn.close()


def add_patient(patient_id, name, gender, age, height, weight):
    conn = sqlite3.connect(DB_DIR)
    cursor = conn.cursor()
    try:
        cursor.execute("INSERT INTO patients (patient_id, name, gender, age, height, weight) VALUES (?, ?, ?, ?, ?, ?)", 
                       (patient_id, name, gender, age, height, weight))
        conn.commit()
        return json.dumps({
                    "status": "success",
                    "action": "add_patient"
                    })
    except sqlite3.IntegrityError:
        return json.dumps({
                    "status": "error",
                    "action": "patient_exists"
                    })
    finally:
        conn.close()

def get_patients():
    conn = sqlite3.connect(DB_DIR)
    cursor = conn.cursor()
    cursor.execute("SELECT id, patient_id, name, gender, age, height, weight FROM patients")
    patients = [{"id": row[0], "patient_id": row[1], "name": row[2], "gender": row[3], "age": row[4], "height": row[5], "weight": row[6]} for row in cursor.fetchall()]
    conn.close()
    return patients

def edit_patient(patient_id, new_name=None, new_gender=None, new_age=None, new_height=None, new_weight=None):
    conn = sqlite3.connect(DB_DIR)
    cursor = conn.cursor()

    # Create an empty list for the fields to update
    update_fields = []
    update_values = []

    if new_name:
        update_fields.append("name = ?")
        update_values.append(new_name)
    if new_gender:
        update_fields.append("gender = ?")
        update_values.append(new_gender)
    if new_age:
        update_fields.append("age = ?")
        update_values.append(new_age)
    if new_height:
        update_fields.append("height = ?")
        update_values.append(new_height)
    if new_weight:
        update_fields.append("weight = ?")
        update_values.append(new_weight)

    # If no fields to update, return an error
    if not update_fields:
        conn.close()
        return {"status": "error", "action": "missing_info"}

    # Build the SQL query dynamically
    update_query = f"UPDATE patients SET {', '.join(update_fields)} WHERE patient_id = ?"
    update_values.append(patient_id)

    # Execute the query
    cursor.execute(update_query, update_values)
    conn.commit()
    conn.close()
    
    return json.dumps({
                "status": "success",
                "action": "update_patient"
                })


def delete_patient(patient_id):
    conn = sqlite3.connect(DB_DIR)
    cursor = conn.cursor()
    cursor.execute("DELETE FROM patients WHERE patient_id = ?", (patient_id,))
    conn.commit()
    conn.close()
    return json.dumps({
                "status": "success",
                "action": "delete_patient"
                })

class Websocket_server_node(Node):

    def __init__(self):
        super().__init__('websocket_server')
        
        self.subscription= self.create_subscription(Can, 'CANdata', self.timer_callback, 10)
        self.publisher_ = self.create_publisher(ControlParameters, 'ControlParameters', 10)
        self.publisher_1 = self.create_publisher(PatientNumber, 'PatientNumber', 10)
        self.publisher_2 = self.create_publisher(Report, 'Report', 10)
        self.timer_1 = self.create_timer(0.003, self.WSParameter)
        self.timer_2 = self.create_timer(0.003, self.web_report)
        
        self.process = None # use for enabling and disabling the launch file which includes SMCMotor, CANInterface and hexa controller nodes
        self.data_gather_process = None
        self.report_process = None
        self.active_client = None
        self.client_lock = asyncio.Lock()
        # Control parameters
        self.mode = 0
        self.time = 0
        self.activate = False
        self.timestamp = ""
        self.is_left = False
        self.right_assistance = 0.0
        self.left_assistance = 0.0
        self.right_assistance_time = 0
        self.left_assistance_time = 0
        self.right_delay = 0
        self.left_delay = 0
        self.patient_id = ""
        self.patient_name = ""
        self.leg_length = 0.0
        self.right_motor_pos = 0.0
        self.left_motor_pos = 0.0
        self.right_motor_torq =  0.0
        self.left_motor_torq = 0.0
        self.epsilon = 0.05
        self.start_assist_angle = 0.2
        self.end_assist_angle = 0.7
        self.y_right_start = 0.5
        self.y_right_end = 0.74
        self.y_left_start = 0.2
        self.y_left_end = 0.74
        self.right_velocity_threshold = 0.2
        self.left_velocity_threshold = 0.2
        self.right_motor_temp = 0.0
        self.left_motor_temp = 0.0
        self.right_leg_status = -1
        self.left_leg_status = -1

    def web_data(self):
        web_data_msg = PatientNumber()
        web_data_msg.activate = self.activate
        web_data_msg.patientid = self.patient_id
        web_data_msg.patientname = self.patient_name
        web_data_msg.timestamp = self.timestamp

        self.publisher_1.publish(web_data_msg)
        
    def web_report(self):
        web_report_msg = Report()
        web_report_msg.patient_id = self.patient_id
        web_report_msg.patient_name = self.patient_name
        web_report_msg.leg_length = self.leg_length
        web_report_msg.right_coef = self.right_leg_status
        web_report_msg.left_coef = self.left_leg_status

        self.publisher_2.publish(web_report_msg)

    def cpu_temperature(self):
        output = subprocess.check_output(['vcgencmd', 'measure_temp'])
        temp = float(output.decode('utf-8').split('=')[1].split("'")[0])
        return temp

    def timer_callback(self, data):
        self.listentime = time.time()
        self.right_motor_pos = data.smcr_pos
        self.left_motor_pos = data.smcl_pos * (-1)
        self.right_motor_vel = data.smcr_vel
        self.left_motor_vel = data.smcl_vel * (-1)
        self.right_motor_torq =  data.smcr_trq
        self.left_motor_torq = data.smcl_trq * (-1)
        self.right_motor_temp = data.smcr_temp
        self.left_motor_temp = data.smcl_temp 


    def WSParameter(self):
        web_msg = ControlParameters()
        web_msg.mode = self.mode
        web_msg.is_left = self.is_left
        web_msg.right_velocity_threshold = self.right_velocity_threshold
        web_msg.left_velocity_threshold = self.left_velocity_threshold
        web_msg.right_assistance = self.right_assistance
        web_msg.left_assistance = self.left_assistance
        web_msg.right_assistance_time = self.right_assistance_time
        web_msg.left_assistance_time = self.left_assistance_time
        web_msg.right_delay = self.right_delay 
        web_msg.left_delay = self.left_delay 
        
        web_msg.epsilon = self.epsilon
        web_msg.start_assist_angle = self.start_assist_angle
        web_msg.end_assist_angle = self.end_assist_angle
        web_msg.y_right_start = self.y_right_start
        web_msg.y_right_end = self.y_right_end
        web_msg.y_left_start = self.y_left_start
        web_msg.y_left_end = self.y_left_end


        self.publisher_.publish(web_msg)

    def initialization(self):
        self.mode = 0
        self.is_left = False
        self.right_assistance = 0.0
        self.left_assistance = 0.0
        self.right_assistance_time = 0
        self.left_assistance_time = 0
        self.right_delay = 0
        self.left_delay = 0
        self.right_motor_pos = 0.0
        self.left_motor_pos = 0.0
        self.right_motor_torq =  0.0
        self.left_motor_torq = 0.0
        self.epsilon = 0.05
        self.start_assist_angle = 0.2
        self.end_assist_angle = 0.7
        self.right_velocity_threshold = 0.2
        self.left_velocity_threshold = 0.2


    def stop_ros_nodes(self):
        if self.process:
            print(f"Terminating process: {self.process.pid}")
            try:
                os.killpg(os.getpgid(self.process.pid), signal.SIGTERM)
                self.process.wait(timeout=10) 
                print("ROS nodes terminated successfully.")
            except subprocess.TimeoutExpired:
                print("Force killing ROS nodes...")
                os.killpg(os.getpgid(self.process.pid), signal.SIGKILL)
            except Exception as e:
                print(f"Error terminating ROS nodes: {e}")
            finally:
                self.process = None
        else:
            print("No ROS process is currently running.")

    def disable(self):
        # Initialize the control params to default value
        self.initialization()
        # Publish the default parameters immediatly
        self.WSParameter()
        time.sleep(0.1)
        # Stop the launch file
        self.stop_ros_nodes()

    async def assist_response(self, websocket):
        try:
            while self.mode in [1,2,3,4]:
                #  print("enter here")
                 response = json.dumps({
                                "status": "success",
                                "action": "assist",
                                "mode": self.mode,
                                "right_position": self.right_motor_pos,
                                "right_torque": self.right_motor_torq,
                                "left_position": self.left_motor_pos,
                                "left_torque": self.left_motor_torq,
                                "right_motor_temp": self.right_motor_temp,
                                "left_motor_temp": self.left_motor_temp,
                                "raspberry_temp": self.cpu_temperature()
                            })
                #  print(f"THETA LEFT: {self.left_motor_pos:.2f}")
                #  print(f"THETA RIGHT: {self.right_motor_pos:.2f}")
                #  print("-------------------------------") 
                 await websocket.send(response)
                 await asyncio.sleep(0.005)
        except websocket.exceptions.connectionClosed:
            print("Client disconnected")
            
    async def handle_client(self, websocket):
        async with self.client_lock:
            if self.active_client is not None:
                try:
                    await websocket.send(json.dumps({
                        "status": "error",
                        "action": "can_not_connected"
                    }))
                    await websocket.close()
                    print("Reject new connection: server is busy")
                    return
                except:
                    return
                
            self.active_client = websocket
            print(f"Client connected with {websocket}")
        try:
            async for message in websocket:
                print(f"Received message: {message}")
                
                try:
                    data = json.loads(message)
                    
                    if data.get("action") == "ping":
                         response = json.dumps({
                                "status": "success",
                                "action": "pong"
                            }) 
                              
                    elif data.get("action") == "enable": # Enable the launch file which includes SMCMotor, CANInterface and hexa controller nodes
                        # Start the launch file
                        self.process = subprocess.Popen(
                            ["ros2", "launch", "hexa_vi_robot_bringup", "hexa_vi_app.launch.py"],
                            preexec_fn=os.setsid
                        )
                        time.sleep(3)
                        # Initialize the control params to default value after enabling launch file
                        self.initialization()

                        response = json.dumps({
                                "status": "success",
                                "action": "enable"
                            }) 
                        
                    elif data.get("action") == "disable" : # Disable the launch file which includes SMCMotor, CANInterface and hexa controller nodes
                        self.disable()

                        response = json.dumps({
                                "status": "success",
                                "action": "disable"
                            }) 
                
                    elif data.get("action") == "shutdown":
                        response = json.dumps({"status": "disabled", "action": "shutdown"})
                    elif data.get("action") == "start_record":
                        print("Start data gather node")
                        usage = shutil.disk_usage('/')
                        free_bytes = usage.free
                        print(f"The free storage: {free_bytes}")

                        if free_bytes < STORAGE_THRESHOLD:
                            # Send error message if free storage is below 300KB
                            response = json.dumps({
                                "status": "error",
                                "action": "start_record"
                            })
                            await websocket.send(response)

                        else:
                            self.patient_id = data.get("patient_id")
                            self.patient_name = data.get("patient_name")
                            self.web_data()
                            self.data_gather_process = subprocess.Popen(
                                ["ros2", "run", "hexa_vi_cpp_pkg", "data_gather"],
                                preexec_fn=os.setsid
                            )
                            time.sleep(2)

                            print(f"The patient id is {self.patient_id}")
                            # self.call_activate_data_log(self.patient_id)
                            response = json.dumps({
                                    "status": "success",
                                    "action": "start_record"
                                }) 


                    elif data.get("action") == "stop_record":
                        print("Stop data gather node")
                        self.patient_id = data.get("patient_id")
                        self.patient_name = data.get("patient_name")
                        self.activate = data.get("activate")
                        self.timestamp = data.get("timestamp")
                        self.web_data()
                        if self.data_gather_process:
                            print(f"Terminating process: {self.data_gather_process.pid}")
                            try:
                                os.killpg(os.getpgid(self.data_gather_process.pid), signal.SIGTERM)
                                self.data_gather_process.wait(timeout=10) 
                                print("ROS nodes terminated successfully.")
                            except subprocess.TimeoutExpired:
                                print("Force killing ROS nodes...")
                                os.killpg(os.getpgid(self.data_gather_process.pid), signal.SIGKILL)
                            except Exception as e:
                                response = json.dumps({
                                "status": "error",
                                "action": "stop_record"
                                }) 
                                print(f"Error terminating ROS nodes: {e}")
                            finally:
                                self.data_gather_process = None
                                
                            script_path = "scripts/append_csv.bash"
                            user_folder = f"{RECORD_DIR}/{self.patient_id}_{self.patient_name}"

                            # Run the script
                            self.data_gather_process = subprocess.run(
                                [script_path, user_folder],
                                capture_output=True,
                                text=True
                            )

                            print(self.data_gather_process.stdout)
                            print(self.data_gather_process.stderr) 
                            response = json.dumps({
                                "status": "success",
                                "action": "stop_record"
                            }) 
                        else:
                            response = json.dumps({
                                "status": "error",
                                "action": "stop_record"
                                })
                            print("No ROS process is currently running.")

                        
                    elif data.get("action") == "get_patient_records":
                        self.patient_id = data.get("patient_id")
                        self.patient_name = data.get("patient_name")
                        dir_name = f"{self.patient_id}_{self.patient_name}/"
                        path = os.path.join(RECORD_DIR, dir_name)
                        print(path)

                        if not self.patient_id:
                            response = json.dumps({ 
                                "status": "error",
                                "action": "get_patient_records"
                            })
                            continue

                        patient_files = []

                        try:
                            # Check if the directory exists before listing files
                            if os.path.exists(path) and os.path.isdir(path):
                                files = os.listdir(path)
                                if files:
                                    for f in files:
                                        if f.endswith(".csv"):
                                            patient_files.append({"file_name": f})

                                    response = json.dumps({
                                        "status": "success",
                                        "action": "get_patient_records",
                                        "patient_id": self.patient_id,
                                        "files": patient_files
                                    })
                                else:
                                    response = json.dumps({
                                        "status": "error",
                                        "action": "empty_record",
                                        "files": []
                                    })
                            else:
                                response = json.dumps({
                                    "status": "error",
                                    "action": "directory_not_found",
                                    "files": []
                                })

                        except Exception as e:
                            print(f"Error: {e}")
                            response = json.dumps({
                                "status": "error",
                                "action": "server_error",
                                "message": str(e)
                            })


                    elif data.get("action") == "download_file":
                        self.patient_id = data.get("patient_id")
                        self.patient_name = data.get("patient_name")
                        file_name = data.get("file_name")
                        dir_name = f"{self.patient_id}_{self.patient_name}"
                        patient_dir = os.path.join(RECORD_DIR, dir_name)
                        file_path = os.path.join(patient_dir, file_name)
                        file_size = os.path.getsize(file_path)

                        print(f"The file_size if: {file_size}, the file name is {file_name}, the file path is {file_path}, the patien id is: {self.patient_id}")
                        
                        if os.path.exists(file_path):
                            print("Start downloading....")
                            
                            response = json.dumps({
                                "status": "success",
                                "action": "file_info",
                                "file_name": file_name,
                                "file_size": file_size               
                            })
                            await websocket.send(response)
                            
                            async with aiofiles.open(file_path, "rb") as f:
                                while True:
                                    chunk = await f.read(CHUNK_SIZE)
                                    if not chunk:
                                        break
                                    
                                    encoded_chunk = base64.b64encode(chunk).decode("utf-8")
                                    
                                    response = json.dumps({
                                        "status": "success",
                                        "action": "download_file",
                                        "file_name": file_name,
                                        "content": encoded_chunk
                                    })
                                    await websocket.send(response)
                                    
                            response = json.dumps({
                                "status": "success",
                                "action": "end_download"
                            })

                    elif data.get("action") == "generate_pdf":
                        self.patient_id = data.get("patient_id")
                        self.patient_name = data.get("patient_name")
                        self.leg_length = float(data.get("leg_length"))
                        self.right_leg_status = int(data.get("right_leg"))
                        self.left_leg_status = int(data.get("left_leg"))
                        
                        print(f"name: {self.patient_name}, id: {self.patient_id}, length: {self.leg_length}, right_status: {self.right_leg_status}, left_status: {self.left_leg_status}")
                        

                        dir_path = f"{RECORD_DIR}/{self.patient_id}_{self.patient_name}"

                        # Check if directory exists
                        if not os.path.exists(dir_path):
                            response = json.dumps({
                                "status": "error",
                                "action": "generate_pdf_directory_not_found"
                            })
                            print("Directory not found.")
                        else:
                            # Check if directory is empty
                            if not os.listdir(dir_path):
                                response = json.dumps({
                                    "status": "error",
                                    "action": "generate_pdf_directory_empty"
                                })
                                print("Directory exists but is empty.")
                            else:
                                # Start gaid_analysis
                                self.report_process = subprocess.Popen(
                                    ["ros2", "run", "hexa_vi_py_pkg", "gaid_analysis"],
                                    preexec_fn=os.setsid
                                )
                                print("Process has been started")
                                time.sleep(3)
                                self.web_report()

                                self.report_process.wait()
                                return_code = self.report_process.returncode

                                if return_code == 0:
                                    response = json.dumps({
                                        "status": "success",
                                        "action": "generate_pdf"
                                    })
                                    print("Report process finished successfully.")
                                else:
                                    response = json.dumps({
                                        "status": "error",
                                        "action": "generate_pdf"
                                    })
                                    print(f"Report process failed with return code: {return_code}")

                                print(f"The patient id: {self.patient_id}, the patient name: {self.patient_name}, the leg length: {self.leg_length}")

                        
                    elif data.get("action") == "download_pdf":
                        self.patient_id = data.get("patient_id")
                        self.patient_name = data.get("patient_name")

                        dir_name = f"{self.patient_id}_{self.patient_name}"
                        dir_path = os.path.join(RECORD_DIR, dir_name)
                        file_name = f"{self.patient_id}_{self.patient_name}_report.pdf"
                        file_path = os.path.join(dir_path, file_name)
                        file_size = os.path.getsize(file_path)

                        if os.path.exists(file_path):
                            print("Start downloading....")
                            
                            response = json.dumps({
                                "status": "success",
                                "action": "pdf_file_info",
                                "file_name": file_name,
                                "file_size": file_size               
                            })
                            await websocket.send(response)
                            
                            async with aiofiles.open(file_path, "rb") as f:
                                while True:
                                    chunk = await f.read(CHUNK_SIZE)
                                    if not chunk:
                                        break
                                    
                                    encoded_chunk = base64.b64encode(chunk).decode("utf-8")
                                    
                                    response = json.dumps({
                                        "status": "success",
                                        "action": "download_pdf_file",
                                        "file_name": file_name,
                                        "content": encoded_chunk
                                    })
                                    await websocket.send(response)
                                    
                            response = json.dumps({
                                "status": "success",
                                "action": "end_download_pdf"
                            })
                        else:
                            response = json.dumps({
                                "status": "error",
                                "action": "file_not_found"
                            })
                            
                                                   
                    elif data.get("action") == "delete_patient_history":
                        self.patient_id = data.get("patient_id")
                        self.patient_name = data.get("patient_name")
                        
                        print(f"The patient id: {self.patient_id}, the patient name: {self.patient_name}")
                        
                        if self.patient_id:
                            dir_name = f"{self.patient_id}_{self.patient_name}"
                            deleted_path = os.path.join(RECORD_DIR, dir_name)
                            if os.path.exists(deleted_path):
                                shutil.rmtree(deleted_path)
                                response = json.dumps({
                                    "status": "success",
                                    "action": "delete_patient_history"
                                })
                                print(f"Directory {deleted_path} and all its contents have been deleted")
                            else:
                                response = json.dumps({
                                    "status": "error", 
                                    "action": "history_not_found"
                                    })
                                print(f"Error deleting directory {deleted_path}")
                        else:
                            response = json.dumps({
                                "status": "error", 
                                "action": "missing_info"
                            })

                    elif data.get("action") == "delete_record":
                        print(f"{data} deleted")
                        self.patient_id = data.get("patient_id")
                        self.patient_name = data.get("patient_name")
                        file_name = data.get("file_name")
                        dir_name = f"{self.patient_id}_{self.patient_name}"
                        path = os.path.join(RECORD_DIR, dir_name)

                        deleted_path = os.path.join(path, file_name)
                        if os.path.exists(deleted_path) and os.path.isfile(deleted_path):
                            os.remove(deleted_path)

                            response = json.dumps({
                                "status": "success",
                                "action": "delete_record"
                            })
                            print(f"{deleted_path} deleted successfully")
                        else:
                            print("File not found")
                            response = json.dumps({
                                "status": "error",
                                "action": "delete_record"
                            })

                    #     if os.path.exists(file_path):
                    #         with open(file_path, "r") as f:
                    #             content = f.read()
                    #         response = json.dumps({
                    #             "status": "success",
                    #             "action": "download",
                    #             "file_name": file_name,
                    #             "content": content
                    #         })
                        # else:
                        #     response = json.dumps({
                        #         "status": "error",
                        #         "message": "File not found"
                        #     })

                    elif data.get("action") == "released": # Released the hold button in manual mode
                        print("Manual released")
                        # Send zero torque
                        self.right_assistance = 0.0
                        self.left_assistance = 0.0

                        response = json.dumps({
                                "status": "success",
                                "action": "released"
                            }) 
                        
                    elif data.get("action") == "initialize": # Initialize the control params
                        print("initialization")
                        # Initialize the control params to default value
                        self.initialization()

                        response = json.dumps({
                                "status": "success",
                                "action": "initialize"
                            }) 
                        
                    elif data.get("action") == "get_patients":
                         response = json.dumps({
                                "status": "success",
                                "action": "get_patients",
                                "patients": get_patients()
                            }) 
                    
                    elif data.get("action") == "add_patient":
                        self.patient_id = data.get("ID")
                        name = data.get("name")
                        gender = data.get("gender")
                        age = data.get("age")
                        height = data.get("height")
                        weight = data.get("weight")
                        if self.patient_id and name and gender and age and height and weight:
                            response = add_patient(self.patient_id, name, gender, age, height, weight)
                        else:
                            response = json.dumps({
                                "status": "error",
                                "action": "missing_info"
                            })

                    elif data.get("action") == "edit_patient":
                        self.patient_id = data.get("ID")
                        name = data.get("name")
                        gender = data.get("gender")
                        age = data.get("age")
                        height = data.get("height")
                        weight = data.get("weight")
                        if self.patient_id and name:
                            response = edit_patient(self.patient_id, name, gender, age, height, weight)
                        else:
                            response = json.dumps({
                                "status": "error",
                                "action": "missing_info"
                            })

                    elif data.get("action") == "delete_patient":
                        self.patient_id = data.get("patient_id")
                        self.patient_name = data.get("patient_name")
                        if self.patient_id:
                            response = delete_patient(self.patient_id)
                            dir_name = f"{self.patient_id}_{self.patient_name}"
                            deleted_path = os.path.join(RECORD_DIR, dir_name)
                            try:
                                shutil.rmtree(deleted_path)
                                print(f"Directory {deleted_path} and all its contents have been deleted")
                            except Exception as e:
                                print(f"Error deleting directory {deleted_path}")
                        else:
                            response = json.dumps({
                                "status": "error", 
                                "action": "missing_info"
                                })

                        #     try:
                        #         shutil.rmtree(deleted_path)
                        #         print(f"Directory {deleted_path} and all its contents have been deleted")
                        #     except Exception as e:
                        #         print(f"Error deleting directory {deleted_path}")
                        # else:
                        #     response = json.dumps({
                        #         "status": "error", 
                        #         "action": "missing_info"
                        #         })
                            
                            
                    elif data.get("action") == "control_params":
                        self.epsilon = float(data.get("epsilon"))
                        self.start_assist_angle = float(data.get("start_assist_angle"))
                        self.end_assist_angle = float(data.get("end_assist_angle"))
                        self.right_velocity_threshold = float (data.get("velocity_threshold"))
                        self.left_velocity_threshold = float (data.get("velocity_threshold"))

                        print(f"The message is {data}")

                        response = json.dumps({
                                "status": "success", 
                                "action": "control_params"})


                    elif data.get("action") == "assist": # Send mode from app

                        self.mode = int (data.get("mode"))

                        if data.get("mode") == 1: # mode 1 -> Automatic
                            self.right_assistance = float (data.get("right_assistance_value"))
                            self.right_assistance_time = int(data.get("right_assistance_time"))
                            self.left_assistance = float (data.get("left_assistance_value"))
                            self.left_assistance_time = int(data.get("left_assistance_time"))
                            print(f"Mode: Automatic, right assistance value: {self.right_assistance}, right velocity: {self.right_velocity_threshold}, right assistance time: {self.right_assistance_time}, left assistance value: {self.left_assistance}, left velocity: {self.left_velocity_threshold}, left assistance time: {self.left_assistance_time}")
                            # response = json.dumps({
                            #     "status": "success",
                            #     "action": "assist",
                            #     "right_torque": self.right_motor_torq,
                            #     "left_torque": self.left_motor_torq
                            # }) 
                            
                            asyncio.create_task(self.assist_response(websocket))
                            # response = json.dumps({
                            #     "status": "success",
                            #     "action": "assist",
                            #     "mode": "Automatic"
                            # })     
                                        
                        elif data.get("mode") == 2: # mode 2 -> Semi Automatic
                            self.weak_leg =int(data.get("weak_leg"))
                            if self.weak_leg == 1: # Left leg selected
                                self.is_left = True
                            elif self.weak_leg == 2: # Right leg selected
                                self.is_left = False
                            self.right_assistance = float (data.get("right_assistance_value"))
                            self.left_assistance = float (data.get("left_assistance_value"))
                            self.right_assistance_time = int (data.get("right_assistance_time"))
                            self.left_assistance_time = int (data.get("left_assistance_time"))
                            self.right_delay = int (data.get("right_delay"))
                            self.left_delay = int (data.get("left_delay"))

                            print(f"Mode: SemiAutomatic, weak leg: {self.weak_leg}, right assistance value: {self.right_assistance}, right assistance time: {self.right_assistance_time}, right delay: {self.right_delay}, left assistance value: {self.left_assistance}, left assistance time: {self.left_assistance_time}, left delay: {self.left_delay}")

                            asyncio.create_task(self.assist_response(websocket))
                        
                            # response = json.dumps({
                            #     "status": "success",
                            #     "action": "assist",
                            #     "mode": "SemiAutomatic",
                            #     "right_position": self.right_motor_pos,
                            #     "left_position": self.left_motor_pos
                            # })
                            
                        elif data.get("mode") == 3: # mode 3 -> Manual
                            self.weak_leg = int (data.get("weak_leg"))
                            if self.weak_leg == 1: # Left leg selected
                                self.is_left = True
                            elif self.weak_leg == 2: # Right leg selected
                                self.is_left = False
                            self.right_assistance = float (data.get("right_assistance_value"))
                            self.left_assistance = float (data.get("left_assistance_value"))
        
                            print(f"Mode: Manual, right assistance value: {self.right_assistance}, left assistance value: {self.left_assistance}")
                            
                            asyncio.create_task(self.assist_response(websocket))

                            # response = json.dumps({
                            #     "status": "success",
                            #     "action": "assist",
                            #     "mode": "Manual",
                            #     "right_position": self.right_motor_pos,
                            #     "left_position": self.left_motor_pos
                            # })

                        elif data.get("mode") == 4: # mode 4 -> Fuzzy
                            self.right_assistance = float (data.get("right_assistance_value"))
                            # self.right_assistance_time = int(data.get("right_assistance_time"))
                            self.left_assistance = float (data.get("left_assistance_value"))
                            # self.left_assistance_time = int(data.get("left_assistance_time"))
                            print(f"Mode: Fuzzy, right assistance value: {self.right_assistance}, left assistance value: {self.left_assistance}")
                            
                            asyncio.create_task(self.assist_response(websocket))

                            # response = json.dumps({
                            #     "status": "success",
                            #     "action": "assist",
                            #     "mode": "Fuzzy",
                            #     "right_position": self.right_motor_pos,
                            #     "left_position": self.left_motor_pos
                            # })

                        else: # If error accurs send error message to app
                            response = json.dumps({
                                "status": "error",
                                "action": "Invalid Mode"
                            })
                     
                    
                    await websocket.send(response) # Send a message to app
                    print(f"Sent response: {response}")

                except json.JSONDecodeError:
                    print("Invalid JSON received")
                    await websocket.send("Invalid JSON received")

        except websockets.exceptions.ConnectionClosed as e:
            print(f"Client disconnected: {e}")
        finally:
            # Clean up when client disconnects
            async with self.client_lock:
                if self.active_client == websocket:
                    self.active_client = None
                    print("Active client cleared")
            
            # Disable system when client disconnects
            self.disable()
    

async def start_websocket_server(node):
    server = await websockets.serve(node.handle_client, "127.0.0.1", 1383)
    print("WebSocket server started on ws://127.0.0.1:1383")
    await server.wait_closed()

def main(args=None):
    rclpy.init(args=args)
    node = Websocket_server_node()
    init_db()

    # Run ROS 2 spinning in a separate thread
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    # Run the asyncio event loop for the WebSocket server in the main thread
    loop = asyncio.get_event_loop()
    loop.run_until_complete(start_websocket_server(node))

    # Cleanup
    node.destroy_node()
    rclpy.shutdown()
    ros_thread.join()

if __name__ == "__main__":
    main()
