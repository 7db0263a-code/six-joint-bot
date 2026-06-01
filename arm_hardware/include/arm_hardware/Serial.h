#ifndef SERIAL_H
#define SERIAL_H

#include <string>
#include <termios.h>
#include "Serial.h"
#include <iostream>
#include <sstream>
#include <iomanip>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <thread>
#include <chrono>

class Serial {
private:
    int serial_fd;
    bool isConnected;
    std::string portName;
    
    // 私有辅助方法
    std::string WaitAndReadResponse(int timeoutMs = 1000);
    std::string BuildFrame(const std::string& command);
    void RemoveFrameHeaders(std::string& response);

public:
    // 构造函数和析构函数
    Serial();
    ~Serial();
    
    // 串口基础操作
    bool Open(const std::string& portName, int baudRate = B115200);
    void Close();
    bool IsConnected() const;
    std::string GetPortName() const;
    
    // 协议指令方法
    bool Ping(int id);
    bool Move(int id, int position, int speed);
    int ReadPos(int id);
    std::string ReadName();
    bool Rename(int oldId, int newId);
    
    // 调试方法
    void PrintRawData(const std::string& data, const std::string& label = "");
};

Serial::Serial() : serial_fd(-1), isConnected(false) {}

Serial::~Serial() {
    if (isConnected) {
        Close();
    }
}

bool Serial::Open(const std::string& portName, int baudRate) {
    this->portName = portName;
    
    // 打开串口设备
    serial_fd = open(portName.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
    if (serial_fd < 0) {
        std::cerr << "错误: 无法打开串口 " << portName 
                  << " - " << strerror(errno) << std::endl;
        return false;
    }

    // 检查是否为终端设备
    if (!isatty(serial_fd)) {
        std::cerr << "错误: " << portName << " 不是终端设备" << std::endl;
        close(serial_fd);
        return false;
    }

    // 获取当前串口配置
    struct termios options;
    if (tcgetattr(serial_fd, &options) != 0) {
        std::cerr << "错误: 无法获取串口配置 - " << strerror(errno) << std::endl;
        close(serial_fd);
        return false;
    }

    // 设置波特率
    cfsetispeed(&options, baudRate);
    cfsetospeed(&options, baudRate);

    // 设置数据位、停止位、校验位
    options.c_cflag &= ~CSIZE;  // 清除数据位设置
    options.c_cflag |= CS8;     // 8位数据位
    options.c_cflag &= ~PARENB; // 无校验位
    options.c_cflag &= ~CSTOPB; // 1位停止位

    // 设置原始模式
    options.c_cflag |= (CLOCAL | CREAD);
    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    options.c_oflag &= ~OPOST;
    options.c_iflag &= ~(IXON | IXOFF | IXANY);

    // 设置超时
    options.c_cc[VMIN] = 0;     // 最小读取字符数
    options.c_cc[VTIME] = 10;   // 超时时间（0.1秒）

    // 应用配置
    if (tcsetattr(serial_fd, TCSANOW, &options) != 0) {
        std::cerr << "错误: 无法设置串口配置 - " << strerror(errno) << std::endl;
        close(serial_fd);
        return false;
    }

    // 清空缓冲区
    tcflush(serial_fd, TCIOFLUSH);

    isConnected = true;
    std::cout << "串口 " << portName << " 打开成功" << std::endl;
    return true;
}

void Serial::Close() {
    if (isConnected) {
        close(serial_fd);
        isConnected = false;
        std::cout << "串口已关闭" << std::endl;
    }
}

bool Serial::IsConnected() const {
    return isConnected;
}

std::string Serial::GetPortName() const {
    return portName;
}

std::string Serial::BuildFrame(const std::string& command) {
    std::string frame;
    
    // 包头
    frame.push_back(static_cast<char>(0xFF));
    frame.push_back(static_cast<char>(0xFF));
    
    // 指令字符串
    frame += command;
    
    // 包尾
    frame.push_back('\n');
    
    return frame;
}

void Serial::RemoveFrameHeaders(std::string& response) {
    // 移除可能的包头（0xFF 0xFF）
    if (response.size() >= 2 && 
        static_cast<unsigned char>(response[0]) == 0xFF &&
        static_cast<unsigned char>(response[1]) == 0xFF) {
        response = response.substr(2);
    }
    
    // 移除包尾（换行符）
    if (!response.empty() && response.back() == '\n') {
        response.pop_back();
    }
}

std::string Serial::WaitAndReadResponse(int timeoutMs) {
    if (!isConnected) {
        return "";
    }

    std::string result;
    auto start = std::chrono::steady_clock::now();

    while (std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start).count() < timeoutMs) {
        
        char buffer[256];
        int bytesRead = read(serial_fd, buffer, sizeof(buffer) - 1);
        
        if (bytesRead > 0) {
            buffer[bytesRead] = '\0';
            result += std::string(buffer, bytesRead);
            
            // 如果收到换行符，认为数据接收完成
            if (result.find('\n') != std::string::npos) {
                break;
            }
        } else if (bytesRead < 0 && errno != EAGAIN) {
            std::cerr << "错误: 读取串口失败 - " << strerror(errno) << std::endl;
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    RemoveFrameHeaders(result);
    return result;
}

bool Serial::Ping(int id) {
    if (!isConnected) {
        std::cerr << "错误: 串口未连接" << std::endl;
        return false;
    }
    
    if (id < 0 || id > 253) {
        std::cerr << "错误: ID超出范围 (0-253)" << std::endl;
        return false;
    }
    
    std::stringstream ss;
    ss << "PING " << id;
    std::string command = BuildFrame(ss.str());
    
    std::cout << "发送PING指令 - ID: " << id << std::endl;
    PrintRawData(command, "发送数据");
    
    if (write(serial_fd, command.c_str(), command.size()) < 0) {
        std::cerr << "错误: 写入串口失败 - " << strerror(errno) << std::endl;
        return false;
    }
    
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    
    std::string response = WaitAndReadResponse();
    if (!response.empty()) {
        std::cout << "收到响应: " << response << std::endl;
        PrintRawData(response, "响应数据");
        return true;
    } else {
        std::cout << "未收到响应" << std::endl;
        return false;
    }
}

bool Serial::Move(int id, int position, int speed) {
    if (!isConnected) {
        std::cerr << "错误: 串口未连接" << std::endl;
        return false;
    }
    
    if (id < 0 || id > 7) {
        std::cerr << "错误: ID超出范围 (0-7)" << std::endl;
        return false;
    }
    
    if (position < 0 || position > 4095) {
        std::cerr << "错误: 位置超出范围 (0-4095)" << std::endl;
        return false;
    }
    
    if (speed < 0 || speed > 500) {
        std::cerr << "错误: 速度超出范围 (0-3400)" << std::endl;
        return false;
    }
    
    std::stringstream ss;
    ss << "MOVE " << id << " " << position << " " << speed;
    std::string command = BuildFrame(ss.str());
    
    std::cout << "发送MOVE指令 - ID: " << id 
              << ", 位置: " << position 
              << ", 速度: " << speed << std::endl;
    // PrintRawData(command, "发送数据");
    
    if (write(serial_fd, command.c_str(), command.size()) < 0) {
        std::cerr << "错误: 写入串口失败 - " << strerror(errno) << std::endl;
        return false;
    }
    
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    
    std::string response = WaitAndReadResponse();
    if (!response.empty()) {
        std::cout << "收到响应" << std::endl;
        // PrintRawData(response, "响应数据");
        return true;
    } else {
        std::cout << "未收到响应" << std::endl;
        return false;
    }
}

int Serial::ReadPos(int id) {
    if (!isConnected) {
        std::cerr << "错误: 串口未连接" << std::endl;
        return -1;
    }
    
    if (id < 0 || id > 253) {
        std::cerr << "错误: ID超出范围 (0-253)" << std::endl;
        return -1;
    }

    const int max =10;
    int c=0;
    bool success = false;

    while (!success && c<=max){
        std::stringstream ss("");
        ss << "READPOS " << id;
        std::string command = BuildFrame(ss.str());
    
        // std::cout << "发送READPOS指令 - ID: " << id << std::endl;
        // PrintRawData(command, "发送数据");
    
        if (write(serial_fd, command.c_str(), command.size()) < 0) {
            std::cerr << "错误: 写入串口失败 - " << strerror(errno) << std::endl;
            return -1;
        }
    
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    
        std::string response = WaitAndReadResponse();
        if (!response.empty()) {
            // std::cout << "收到响应: " << response << std::endl;
            // PrintRawData(response, "响应数据");
            //将字符串转化为数字
            std::stringstream rp(response);
            //52 65 63 76 3a 5b 52 45 41 44 50 4f 53 20 31 5d 0a 0a 31 39 34 37 31 0a 0a 0a
            rp.ignore(1000, '\n'); 
            rp.ignore(1000, '\n'); 
            int value;
            rp >> value;
            //将65535检测去掉
            if (value%10==id){std::cout << "id: " << value%10 << "位置: " << value << std::endl;
                if(value/10==65535){return 2048;}
                else{return value/10;}}
        } else {
            std::cout << "未收到响应，重试" << std::endl;
        }
    }

    std::cout << "10次内无正确信息" << std::endl;
    return -1;
}

std::string Serial::ReadName() {
    if (!isConnected) {
        std::cerr << "错误: 串口未连接" << std::endl;
        return "";
    }
    
    std::string command = BuildFrame("READNAME");
    
    std::cout << "发送READNAME指令" << std::endl;
    PrintRawData(command, "发送数据");
    
    if (write(serial_fd, command.c_str(), command.size()) < 0) {
        std::cerr << "错误: 写入串口失败 - " << strerror(errno) << std::endl;
        return "";
    }
    
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    
    std::string response = WaitAndReadResponse();
    if (!response.empty()) {
        std::cout << "收到响应: " << response << std::endl;
        PrintRawData(response, "响应数据");
    } else {
        std::cout << "未收到响应" << std::endl;
    }
    
    return response;
}

bool Serial::Rename(int oldId, int newId) {
    if (!isConnected) {
        std::cerr << "错误: 串口未连接" << std::endl;
        return false;
    }
    
    if (oldId < 0 || oldId > 253 || newId < 0 || newId > 253) {
        std::cerr << "错误: ID超出范围 (0-253)" << std::endl;
        return false;
    }
    
    std::stringstream ss;
    ss << "RENAME " << oldId << " " << newId;
    std::string command = BuildFrame(ss.str());
    
    std::cout << "发送RENAME指令 - 旧ID: " << oldId 
              << ", 新ID: " << newId << std::endl;
    PrintRawData(command, "发送数据");
    
    if (write(serial_fd, command.c_str(), command.size()) < 0) {
        std::cerr << "错误: 写入串口失败 - " << strerror(errno) << std::endl;
        return false;
    }
    
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    
    std::string response = WaitAndReadResponse();
    if (!response.empty()) {
        std::cout << "收到响应: " << response << std::endl;
        PrintRawData(response, "响应数据");
        return true;
    } else {
        std::cout << "未收到响应" << std::endl;
        return false;
    }
}

void Serial::PrintRawData(const std::string& data, const std::string& label) {
    if (!label.empty()) {
        std::cout << label << " (十六进制): ";
    } else {
        std::cout << "原始数据 (十六进制): ";
    }
    
    for (unsigned char c : data) {
        std::cout << std::hex << std::setw(2) << std::setfill('0') 
                 << (int)c << " ";
    }
    std::cout << std::dec << std::endl;
}

#endif // SERIAL_H
