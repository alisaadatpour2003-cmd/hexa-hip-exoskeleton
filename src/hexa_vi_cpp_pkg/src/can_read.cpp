#include <chrono>
#include <memory>
#include <iostream>
#include <fstream>
#include <thread>
#include <mutex>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <cstring>
#include <unistd.h>
#include <vector>
#include <sys/time.h>
#include <ctime>

#include <fcntl.h>
#include <unistd.h>
#include <linux/i2c-dev.h>

#include "rclcpp/rclcpp.hpp"
#include "hexa_vi_interfaces/msg/can.hpp"


using namespace std::chrono_literals;
using namespace std;
// Mutex to protect concurrent access to shared resources
std::mutex mutex;

// MPU9250 register addresses
#define MPU9250_ADDRESS 0x68
#define WHO_AM_I        0x75

std::string canInterface = "can1"; // Adjust the interface name as needed

const int ACCEL_XOUT_H = 0x3B;
const int gyro_XOUT_H = 0x43;
int motor_ids[2] = {0x1, 0x2};
int CAN_Socket ;

int enc1_counter=0;
int enc2_counter=0;
int mot1_counter=0;
int mot2_counter=0;

int imu3_counter=0;
int imu4_counter=0;
int imu5_counter=0;

struct timeval time_now{};
time_t time_start;
time_t time_n;
time_t time_new;
long microseconds;

    int Gyro_flag[3] = {0,0,0};
    int Acc_flag[3] = {0,0,0};
    int enc_flag[2] = {0,0};
    int motor_flag[2] = {0,0};
    int smc_flag[2] = {0,0};
    int fsr_flag[4]={0,0,0,0};

float b_ax=0.0,b_ay=0.0,b_az=0.0,b_gx=0.0,b_gy=0.0,b_gz=0.0;
float ax3=0.0,ay3=0.0,az3=0.0,gx3=0.0,gy3=0.0,gz3=0.0,ax4=0.0,ay4=0.0,az4=0.0,gx4=0.0,gy4=0.0,gz4=0.0,ax5=0.0,ay5=0.0,az5=0.0,gx5=0.0,gy5=0.0,gz5=0.0,enc1=0.0,enc2=0.0,mp1=0.0,mv1=0,mt1=0.0,mp2=0.0,mv2=0.0,mt2=0.0;
float smc1_p=0.0, smc1_v=0.0, smc1_tq=0.0, smc1_temp = 0.0;
float smc2_p=0.0, smc2_v=0.0, smc2_tq=0.0, smc2_temp = 0.0;

float sum_bgx=0,sum_bgy=0,sum_bgz=0,sum_bax=0,sum_bay=0,sum_baz=0,sum_taxr=0,sum_tayr=0,sum_tazr=0,sum_tgxr=0,sum_tgyr=0,sum_tgzr=0,sum_taxl=0,sum_tayl=0,sum_tazl=0,sum_tgxl=0,sum_tgyl=0,sum_tgzl=0,sum_mrp=0,sum_mrv=0,sum_mlp=0,sum_mlv=0,sum_encr=0,sum_encl=0.0,sum_smcmrp=0.0,sum_smcmrv=0.0,sum_smcmlp=0.0,sum_smcmlv=0.0;

int fsr[16]={0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0};

//float gathered_data[49]={0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0}; //33+16(fsr)
//////////////////////////////////////////////////////////////////////////////////////////////////////////
float uint_to_float(int x_int, float x_min, float x_max,int bits){
  /// converts unsigned int to float, given range and number of bits ///
  float span = x_max - x_min;
  float offset = x_min;
  return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}
////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////
int SMC_float_to_uint(float x, int bits){
    float val = 0;
    if(x >= 0){
        val = x;
    }else{
        val=((float)((1 << bits) - 1)) + x;
    }
  return (int)((val));
}
/// @brief /////////////////////////////////////////////////////////////////////
void decodeMotorFrame(const unsigned char* CAN_reply_msg, float* response) {
  // Unpack ints from CAN buffer
  int id = CAN_reply_msg[0];
  int p_int = (CAN_reply_msg[1] << 8) | CAN_reply_msg[2];
  int v_int = (CAN_reply_msg[3] << 4) | (CAN_reply_msg[4] >> 4);
  int i_int = ((CAN_reply_msg[4] & 0xF) << 8) | CAN_reply_msg[5];
  // Convert unsigned ints to floats
  float P = uint_to_float(p_int, -12.5f, 12.5f, 16);
  float V = uint_to_float(v_int, -50.0f, 50.0f, 12);
  float T = uint_to_float(i_int, -65.0f, 65.0f, 12);
    // Assign the results to the motor_response array
  response[0] = id;
  response[1] = P;
  response[2] = V;
  response[3] = T;
  response[4] = 0;    
  response[5] = 1;      //flag
}
//////////////////////////////////////////////////////////////////////////////////
void decodeSMCData(const unsigned char* CAN_reply_msg, float* response) {
  response[0] = 321;
  response[1] = (((float)((CAN_reply_msg[7] << 8) | CAN_reply_msg[6])*360.0)/65536.0);        //in degree(position)
  uint16_t  m1_v = (CAN_reply_msg[5] << 8) | CAN_reply_msg[4];                     
  if(m1_v & 0x8000){
    response[2] = (m1_v- 0x10000) / 9;
  }else{
    response[2] = (m1_v) / 9;
  }                                                                             //dps(velocity)
  uint16_t m1_tr = (CAN_reply_msg[3]<< 8) | CAN_reply_msg[2];
  if(m1_tr & 0x8000)
  {
    response[3] = (m1_tr- 0x10000) * (20.0/2048.0);
  }else{
    response[3] = (m1_tr) * (20.0/2048.0);
  }                     
  response[4] = (CAN_reply_msg[1]);
  response[5] = 1;     
}
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////// Function to decode the sensor data using a specific method////////////////////////////////////
void decodeSensorData(const can_frame& frame) {
  float decoded_response[5];
  // cout<<frame.can_id<<endl;
/////////////////SMC MOTORS///////////////////////////////////////////////////////
  if(frame.can_id==322){
    if((frame.data[0] == 0xA1) & frame.data[1]>10){
      decodeSMCData(frame.data, decoded_response);
      smc1_p = decoded_response[1];
      smc1_v = decoded_response[2];
      smc1_tq = decoded_response[3];
      smc1_temp = decoded_response[4];
      //cout<<smc1_p<<endl;
      smc_flag[0] = 1;
    }       
  }

  if(frame.can_id==321){
    if((frame.data[0] == 0xA1) & frame.data[1]>10){
      decodeSMCData(frame.data, decoded_response);
      smc2_p = decoded_response[1];   //
      smc2_v = decoded_response[2];
      smc2_tq = decoded_response[3];
      smc2_temp = decoded_response[4];
      //cout<<smc2_p<<endl;
      smc_flag[1] = 1;
    }       
  }
///////////encoder1 decode////////////////////////////////////////////////////////
  if(frame.can_id==1092){
    enc1=(float)((frame.data[1]*256) + frame.data[0]);;  
    enc_flag[0]=1;       //flag
    }
    ///////////encoder2 decode
  if(frame.can_id==1093){
    enc2=(float)((frame.data[1]*256) + frame.data[0]);;        
    enc_flag[1]=1;        //flag   
    }
/////////////////motor decode////////////////////////////////////////////////////
  if(frame.can_id==0){
    decodeMotorFrame(frame.data, decoded_response);
    if(decoded_response[0]==1){
      mp1=decoded_response[1];
      mv1=decoded_response[2];
      mt1=decoded_response[3];
      motor_flag[0]=1;
    }else if(decoded_response[0]==2){
      mp2=decoded_response[1];
      mv2=decoded_response[2];
      mt2=decoded_response[3];
      motor_flag[1]=1;
    }
  }
// //////////////imu decode///////////////////////////////////////////////////////
  if(frame.can_id==5){
    if (frame.can_dlc == 7) {                                         ///DLC7-------> GX GY GZ
      int gx=(float)((frame.data[0]*256) + frame.data[1]);
      int gy=(float)((frame.data[2]*256) + frame.data[3]);
      int gz=(float)((frame.data[4]*256) + frame.data[5]);
      int sign=(int)(frame.data[6]);

      if(sign==1){
        gx5=-gx/131.0;
        gy5=gy/131.0;
        gz5=gz/131.0;
      }else if(sign==2){
        gx5=gx/131.0;
        gy5=-gy/131.0;
        gz5=gz/131.0;                  
      }else if(sign==3){
        gx5=-gx/131.0;
        gy5=-gy/131.0;
        gz5=gz/131.0;                    
      }else if(sign==4){
        gx5=gx/131.0;
        gy5=gy/131.0;
        gz5=-gz/131.0;                 
      }else if(sign==5){
        gx5=-gx/131.0;
        gy5=gy/131.0;
        gz5=-gz/131.0;                    
      }else if(sign==6){
        gx5=gx/131.0;
        gy5=-gy/131.0;
        gz5=-gz/131.0;                   
      }else if(sign==7){
        gx5=-gx/131.0;
        gy5=-gy/131.0;
        gz5=-gz/131.0;  
      }else if(sign==0){               
        gx5=gx/131.0;
        gy5=gy/131.0;
        gz5=gz/131.0;                   
      }
      Gyro_flag[0]=1; 

    }else if (frame.can_dlc == 8){                                                   ///DLC=8---------->   ACC X   &    ACC Y
      int ax=(float)((frame.data[0] << 8) | frame.data[1]); 
      int ay=(float)((frame.data[2] << 8) | frame.data[3]);
      int az=(float)((frame.data[4] << 8) | frame.data[5]);
      int sign=(int)(frame.data[6]);;

      if(sign==1){
        ax5=-ax/16384.0;
        ay5=ay/16384.0;
        az5=az/16384.0;
      }else if(sign==2){
        ax5=ax/16384.0;
        ay5=-ay/16384.0;
        az5=az/16384.0;
      }else if(sign==3){
        ax5=-ax/16384.0;
        ay5=-ay/16384.0;
        az5=az/16384.0;                 
      }else if(sign==4){
        ax5=ax/16384.0;
        ay5=ay/16384.0;
        az5=-az/16384.0;
      }else if(sign==5){
        ax5=-ax/16384.0;
        ay5=ay/16384.0;
        az5=-az/16384.0;
      }else if(sign==6){
        ax5=ax/16384.0;
        ay5=-ay/16384.0;
        az5=-az/16384.0;
      }else if(sign==7){
        ax5=-ax/16384.0;
        ay5=-ay/16384.0;
        az5=-az/16384.0;
      }else if(sign==0){
        ax5=ax/16384.0;
        ay5=ay/16384.0;
        az5=az/16384.0;
      }
      Acc_flag[0]=1; 
    }
  }
/////////////////////////////////////////////////////////////////////////////////
    if(frame.can_id==4){
      if (frame.can_dlc == 7) {                                         ///DLC7-------> GX GY GZ
        int gx=(float)((frame.data[0]*256) + frame.data[1]);
        int gy=(float)((frame.data[2]*256) + frame.data[3]);
        int gz=(float)((frame.data[4]*256) + frame.data[5]);
        int sign=(int)(frame.data[6]);

        if(sign==1){
          gx4=-gx/131.0;
          gy4=gy/131.0;
          gz4=gz/131.0;
        }else if(sign==2){
          gx4=gx/131.0;
          gy4=-gy/131.0;
          gz4=gz/131.0;                  
        }else if(sign==3){
          gx4=-gx/131.0;
          gy4=-gy/131.0;
          gz4=gz/131.0;                    
        }else if(sign==4){
          gx4=gx/131.0;
          gy4=gy/131.0;
          gz4=-gz/131.0;                 
        }else if(sign==5){
          gx4=-gx/131.0;
          gy4=gy/131.0;
          gz4=-gz/131.0;                    
        }else if(sign==6){
          gx4=gx/131.0;
          gy4=-gy/131.0;
          gz4=-gz/131.0;                   
        }else if(sign==7){
          gx4=-gx/131.0;
          gy4=-gy/131.0;
          gz4=-gz/131.0;  
        }else if(sign==0){               
          gx4=gx/131.0;
          gy4=gy/131.0;
          gz4=gz/131.0;                   
        }
        Gyro_flag[1]=1; 

      }else if (frame.can_dlc == 8){                                                   ///DLC=8---------->   ACC X   &    ACC Y
        int ax=(float)((frame.data[0] << 8) | frame.data[1]); 
        int ay=(float)((frame.data[2] << 8) | frame.data[3]);
        int az=(float)((frame.data[4] << 8) | frame.data[5]);
        int sign=(int)(frame.data[6]);;

        if(sign==1){
          ax4=-ax/16384.0;
          ay4=ay/16384.0;
          az4=az/16384.0;
        }else if(sign==2){
          ax4=ax/16384.0;
          ay4=-ay/16384.0;
          az4=az/16384.0;
        }else if(sign==3){
          ax4=-ax/16384.0;
          ay4=-ay/16384.0;
          az4=az/16384.0;                 
        }else if(sign==4){
          ax4=ax/16384.0;
          ay4=ay/16384.0;
          az4=-az/16384.0;
        }else if(sign==5){
          ax4=-ax/16384.0;
          ay4=ay/16384.0;
          az4=-az/16384.0;
        }else if(sign==6){
          ax4=ax/16384.0;
          ay4=-ay/16384.0;
          az4=-az/16384.0;
        }else if(sign==7){
          ax4=-ax/16384.0;
          ay4=-ay/16384.0;
          az4=-az/16384.0;
        }else if(sign==0){
          ax4=ax/16384.0;
          ay4=ay/16384.0;
          az4=az/16384.0;
        }
        Acc_flag[1]=1; 
      }
  }
/////////////////////////////////////////////////////////////////////////////////
  //   if(frame.can_id==3){
  //     if (frame.can_dlc == 7) {                                         ///DLC7-------> GX GY GZ
  //       int gx=(float)((frame.data[0]*256) + frame.data[1]);
  //       int gy=(float)((frame.data[2]*256) + frame.data[3]);
  //       int gz=(float)((frame.data[4]*256) + frame.data[5]);
  //       int sign=(int)(frame.data[6]);

  //       if(sign==1){
  //         gx3=-gx/131.0;
  //         gy3=gy/131.0;
  //         gz3=gz/131.0;
  //       }else if(sign==2){
  //         gx3=gx/131.0;
  //         gy3=-gy/131.0;
  //         gz3=gz/131.0;                  
  //       }else if(sign==3){
  //         gx3=-gx/131.0;
  //         gy3=-gy/131.0;
  //         gz3=gz/131.0;                    
  //       }else if(sign==4){
  //         gx3=gx/131.0;
  //         gy3=gy/131.0;
  //         gz3=-gz/131.0;                 
  //       }else if(sign==5){
  //         gx3=-gx/131.0;
  //         gy3=gy/131.0;
  //         gz3=-gz/131.0;                    
  //       }else if(sign==6){
  //         gx3=gx/131.0;
  //         gy3=-gy/131.0;
  //         gz3=-gz/131.0;                   
  //       }else if(sign==7){
  //         gx3=-gx/131.0;
  //         gy3=-gy/131.0;
  //         gz3=-gz/131.0;  
  //       }else if(sign==0){               
  //         gx3=gx/131.0;
  //         gy3=gy/131.0;
  //         gz3=gz/131.0;                   
  //       }
  //       Gyro_flag[2]=1; 

  //     }else if (frame.can_dlc == 8){                                                   ///DLC=8---------->   ACC X   &    ACC Y
  //       int ax=(float)((frame.data[0] << 8) | frame.data[1]); 
  //       int ay=(float)((frame.data[2] << 8) | frame.data[3]);
  //       int az=(float)((frame.data[4] << 8) | frame.data[5]);
  //       int sign=(int)(frame.data[6]);;

  //       if(sign==1){
  //         ax3=-ax/16384.0;
  //         ay3=ay/16384.0;
  //         az3=az/16384.0;
  //       }else if(sign==2){
  //         ax3=ax/16384.0;
  //         ay3=-ay/16384.0;
  //         az3=az/16384.0;
  //       }else if(sign==3){
  //         ax3=-ax/16384.0;
  //         ay3=-ay/16384.0;
  //         az3=az/16384.0;                 
  //       }else if(sign==4){
  //         ax3=ax/16384.0;
  //         ay3=ay/16384.0;
  //         az3=-az/16384.0;
  //       }else if(sign==5){
  //         ax3=-ax/16384.0;
  //         ay3=ay/16384.0;
  //         az3=-az/16384.0;
  //       }else if(sign==6){
  //         ax3=ax/16384.0;
  //         ay3=-ay/16384.0;
  //         az3=-az/16384.0;
  //       }else if(sign==7){
  //         ax3=-ax/16384.0;
  //         ay3=-ay/16384.0;
  //         az3=-az/16384.0;
  //       }else if(sign==0){
  //         ax3=ax/16384.0;
  //         ay3=ay/16384.0;
  //         az3=az/16384.0;
  //       }
  //       Acc_flag[2]=1; 
  //     }
  // }
  /////////////////FSR decoder/////////////////////////////////////////////////////////
  if(frame.can_id == 644){                  //FSR first packet
    if(frame.can_dlc == 6){
      fsr[1] = (float)((frame.data[1]*256) + frame.data[0]);
      fsr[3] = (float)((frame.data[3]*256) + frame.data[2]);
      fsr[6] = (float)((frame.data[5]*256) + frame.data[4]); 
      fsr_flag[0] = 1; 
    }else if (frame.can_dlc == 8){
      fsr[8] = (float)((frame.data[1]*256) + frame.data[0]);
      fsr[9] = (float)((frame.data[3]*256) + frame.data[2]);
      fsr[11] = (float)((frame.data[5]*256) + frame.data[4]); 
      fsr[14] = (float)((frame.data[7]*256) + frame.data[6]);;
      fsr_flag[1] = 1; 
    }
  }
}
///////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Define a function to read CAN data for a specific CAN ID in a separate thread
void ReadCANData(const std::string& interfaceName) {
  float decodedValue[6];

// Create a buffer for reading CAN frames
  struct can_frame frame;

  Gyro_flag[0] = 0;Gyro_flag[1] = 0;Gyro_flag[2] = 0;
  Acc_flag[0] = 0;Acc_flag[1] = 0;Acc_flag[2] = 0;
  enc_flag[0] = 0;enc_flag[1] = 0;
  motor_flag[0] = 0;motor_flag[1] = 0;
  fsr_flag[0]=0;fsr_flag[1]=0; fsr_flag[2];
  smc_flag[0]=0; smc_flag[1];
  int flags=0;


    while(flags<2){                 //with all fsr = 3+3+2+2+4=14
    
      int nbytes = read(CAN_Socket, &frame, sizeof(struct can_frame));
      
      if (nbytes < 0) {
        perror("Read error");
        break;
      } else {
        std::lock_guard<std::mutex> lock(std::mutex);
        decodeSensorData(frame);
        flags = Gyro_flag[0]+Gyro_flag[1]+Gyro_flag[2]+Acc_flag[0]+Acc_flag[1]+Acc_flag[2]+enc_flag[0]+enc_flag[1]+motor_flag[0]+motor_flag[1]+smc_flag[0]+smc_flag[1]+fsr_flag[0]+fsr_flag[1]+fsr_flag[2]+fsr_flag[3];
      }
      cout<<flags<<endl;
    }
  auto currentTime = std::chrono::system_clock::now();
  // Convert time point to a duration since the epoch in milliseconds
  auto durationSinceEpoch = currentTime.time_since_epoch();
  microseconds = std::chrono::duration_cast<std::chrono::microseconds>(durationSinceEpoch).count();
  // cout<<microseconds<<"_"<<flags<<endl;
}
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////// for back IMU ////////////////////////////////////////////////////////////////////////
void Readi2cData(void) {
// /////////////////////////////////////////i2c configuration////////////////////////////////////////////////////
  const char* device = "/dev/i2c-1"; // I2C device file
  int file;
  // Open the I2C device file
  if ((file = open(device, O_RDWR)) < 0) {
    perror("Failed to open the I2C device");
  }
  // Set the I2C slave address for MPU9250
  int addr = 0x68;
  if (ioctl(file, I2C_SLAVE, addr) < 0) {
    perror("Failed to set I2C address");
  }

  while(true){
    char buffer[14];                              // 14 bytes for accelerometer and gyroscope data
  //////////////////////////i2c write/read accel//////////////////////////////////////////////////////////////////////
    if (write(file, &ACCEL_XOUT_H, 1) != 1) {perror("Failed to select accelerometer data register");}
    if (read(file, buffer, sizeof(buffer)) != sizeof(buffer)) {perror("Failed to read from the I2C device");}

    // Process on the accel received data
    int acx = (buffer[0] << 8) | buffer[1];
    if(acx & (1 << 16 - 1)){
      acx -= (1<<16);}
    int acy = (buffer[2] << 8) | buffer[3];
    if(acy & (1 << 16 - 1)){
      acy -= (1<<16);}
    int acz = (buffer[4] << 8) | buffer[5];
    if(acz & (1 << 16 - 1)){
      acz -= (1<<16);}

  //////////////////////////i2c write/read gyro//////////////////////////////////////////////////////////////////////
    if (write(file, &gyro_XOUT_H, 1) != 1) {perror("Failed to select accelerometer data register");}
    if (read(file, buffer, sizeof(buffer)) != sizeof(buffer)) {perror("Failed to read from the I2C device");}
    // Process on the gyro received data
    int gyx = (buffer[0] << 8) | buffer[1];
    if(gyx & (1 << 16 - 1)){
      gyx -= (1<<16);} 
    int gyy = (buffer[2] << 8) | buffer[3];
    if(gyy & (1 << 16 - 1)){
      gyy -= (1<<16);} 
    int gyz = (buffer[4] << 8) | buffer[5];
    if(gyz & (1 << 16 - 1)){
      gyz -= (1<<16);} 

    b_ax = acx/16384.0;
    b_ay = acy/16384.0;
    b_az = acz/16384.0;
    b_gx = gyx/131.0;
    b_gy = gyy/131.0;
    b_gz = gyz/131.0;
  }
  close(file);
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////publishing code///////////////////////////////////////////////////
class Can_read_node : public rclcpp::Node
{
public:
  Can_read_node()
  : Node("can_read")
  {
    publisher_ = this->create_publisher<hexa_vi_interfaces::msg::Can>("CANdata", 10);  
    timer_ = this->create_wall_timer(1ms, std::bind(&Can_read_node::timer_callback, this));       
  }

private:
  void timer_callback()
  {
    auto data = hexa_vi_interfaces::msg::Can();                               // CHANGE
    ReadCANData(canInterface);
    data.back_ax = (b_ax-sum_bax);        
    data.back_ay = (b_ay-sum_bay);
    data.back_az = (b_az-sum_baz);
    data.back_gx = (b_gx-sum_bgx);        
    data.back_gy = (b_gy-sum_bgy);
    data.back_gz = (b_gz-sum_bgz);

    data.thigh_axl = (ax5-sum_taxl);;         
    data.thigh_ayl = (ay5-sum_tayl);;
    data.thigh_azl = (az5-sum_tazl);;
    data.thigh_gxl = (gx5-sum_tgxl);         
    data.thigh_gyl = (gy5-sum_tgyl);
    data.thigh_gzl = (gz5-sum_tgzl);

    data.thigh_axr = (ax4-sum_taxr);       
    data.thigh_ayr = (ay4-sum_tayr);
    data.thigh_azr = (az4-sum_tazr);
    data.thigh_gxr = (gx4-sum_tgxr);        
    data.thigh_gyr = (gy4-sum_tgyr);
    data.thigh_gzr = (gz4-sum_tgzr);

    data.ax = ax3;         
    data.ay = ay3;
    data.az = az3;
    data.gx = gx3;         
    data.gy = gy3;
    data.gz = gz3;

    data.smcr_pos = smc1_p-sum_smcmrp;         
    data.smcr_vel = smc1_v-sum_smcmrv;
    data.smcr_trq = smc1_tq;
    data.smcr_temp= smc1_temp;
    data.smcl_pos = smc2_p-sum_smcmlp;         
    data.smcl_vel = smc2_v-sum_smcmlv;
    data.smcl_trq = smc2_tq;
    data.smcl_temp = smc2_temp;

    // cout<<smc2_p<<endl;

    data.mr_pos = (((mp1-sum_mrp)*180)/3.14159265358979323846);         
    data.mr_vel = (((mv1-sum_mrv)*180)/3.14159265358979323846);
    data.mr_trq = mt1;
    data.ml_pos = (((mp2-sum_mlp)*180)/3.14159265358979323846);         
    data.ml_vel = (((mv2-sum_mlv)*180)/3.14159265358979323846);
    data.ml_trq = mt2;
    // # print('enc_l: ', 0.0912*data.enc_l-192.766, 'enc_r: ', -0.0861*data.enc_r+182.586)
    data.enc_r = (enc1-sum_encr);              //*-0.0861               *0.229739752120222
    data.enc_l = (enc2-sum_encl);              //*0.0912                *0.229739752120222
    data.fsr0 = fsr[0];
    data.fsr1 = fsr[1];
    data.fsr2 = fsr[2];
    data.fsr3 = fsr[3];
    data.fsr4 = fsr[4];
    data.fsr5 = fsr[5];
    data.fsr6 = fsr[6];
    data.fsr7 = fsr[7];
    data.fsr8 = fsr[8];
    data.fsr9 = fsr[9];
    data.fsr10 = fsr[10];
    data.fsr11 = fsr[11];
    data.fsr12 = fsr[12];
    data.fsr13 = fsr[13];
    data.fsr14 = fsr[14];
    data.fsr15 = fsr[15];

    publisher_->publish(data);
  }
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<hexa_vi_interfaces::msg::Can>::SharedPtr publisher_;         // CHANGE
};
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////main//////////////////////////////////////////////////////////////////////
int main(int argc, char * argv[])
{

  gettimeofday(&time_now, nullptr);
  time_start = (time_now.tv_sec * 1000) + (time_now.tv_usec / 1000);
//////////////////////////////////////////////CAN Bus setup initialization/////////////////////////////////////////////

  CAN_Socket = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (CAN_Socket == -1) {
    perror("Socket creation error");
  }
// Specify the CAN interface name (e.g., can0)
  struct ifreq ifr;
  std::strcpy(ifr.ifr_name, "can1");
  ioctl(CAN_Socket, SIOCGIFINDEX, &ifr);

// Bind the socket to the CAN interface
  struct sockaddr_can addr;
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (bind(CAN_Socket, (struct sockaddr *)&addr, sizeof(addr)) == -1) {
    perror("Bind error");
      close(CAN_Socket);
  }
////////////////////////////////////////////////////////////////////////
// bias calculation and remove it
int sum_counter=10; 
  for (int i = 1; i <= sum_counter; ++i) {
    ReadCANData(canInterface);
    sum_bax=sum_bax+b_ax;
    sum_bay=sum_bay+b_ay;
    sum_baz=sum_baz+b_az;
    sum_bgx=sum_bgx+b_gx;
    sum_bgy=sum_bgy+b_gy;
    sum_bgz=sum_bgz+b_gz;

    sum_taxr=sum_taxr+ax4;
    sum_tayr=sum_tayr+ay4;
    sum_tazr=sum_tazr+az4;
    sum_tgxr=sum_tgxr+gx4;
    sum_tgyr=sum_tgyr+gy4;
    sum_tgzr=sum_tgzr+gz4;

    sum_taxl=sum_taxl+ax5;
    sum_tayl=sum_tayl+ay5;
    sum_tazl=sum_tazl+az5;
    sum_tgxl=sum_tgxl+gx5;
    sum_tgyl=sum_tgyl+gy5;
    sum_tgzl=sum_tgzl+gz5;

    sum_mrp=sum_mrp+mp1;
    sum_mrv=sum_mrv+mv1;

    sum_mlp=sum_mlp+mp2;
    sum_mlv=sum_mlv+mv2;

    sum_smcmrp=sum_smcmrp + smc1_p;
    sum_smcmrv=sum_smcmrv + smc1_v;

    sum_smcmlp=sum_smcmlp+ smc2_p;
    sum_smcmlv=sum_smcmlv + smc2_v;

    sum_encr=sum_encr+enc1;
    sum_encl=sum_encl+enc2;
    } 

    sum_bax=sum_bax/sum_counter;
    sum_bay=sum_bay/sum_counter;
    sum_baz=sum_baz/sum_counter;
    sum_bgx=sum_bgx/sum_counter;
    sum_bgy=sum_bgy/sum_counter;
    sum_bgz=sum_bgz/sum_counter;

    sum_taxr=sum_taxr/sum_counter;
    sum_tayr=sum_tayr/sum_counter;
    sum_tazr=sum_tazr/sum_counter;
    sum_tgxr=sum_tgxr/sum_counter;
    sum_tgyr=sum_tgyr/sum_counter;
    sum_tgzr=sum_tgzr/sum_counter;

    sum_taxl=sum_taxl/sum_counter;
    sum_tayl=sum_tayl/sum_counter;
    sum_tazl=sum_tazl/sum_counter;
    sum_tgxl=sum_tgxl/sum_counter;
    sum_tgyl=sum_tgyl/sum_counter;
    sum_tgzl=sum_tgzl/sum_counter;

    sum_mrp=sum_mrp/sum_counter;
    sum_mrv=sum_mrv/sum_counter;

    sum_mlp=sum_mlp/sum_counter;
    sum_mlv=sum_mlv/sum_counter;

    sum_smcmrp=sum_smcmrp/sum_counter;
    sum_smcmrv=sum_smcmrv/sum_counter;

    sum_smcmlp=sum_smcmlp/sum_counter;
    sum_smcmlv=sum_smcmlv/sum_counter;

    sum_encr=sum_encr/sum_counter;
    sum_encl=sum_encl/sum_counter;
  std::cout<<"Sensors Bias Value Removed from Measurements Compeletely."<<endl;
  std::this_thread::sleep_for(std::chrono::milliseconds(3000)); // Sleep set 3 second 
/////////////////////////////////////////////////////////////////////////
  std::thread i2cThread(Readi2cData);  
  /////////////////////////////////////////////////////
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Can_read_node>());
  /////////////////////////////////////////////////////
  i2cThread.join(); 
  // Wait for the CAN threads to finish (optional)
  
  rclcpp::shutdown();
  return 0;
}