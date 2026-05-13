#pragma once

#include <Client.h>
#include <Logger.h>
#include <Worker.h>
#include <driver/uart.h>
#include <esp_log.h>

//#define GPS_BUFFER_SIZE 82
#define GPS_BUFFER_SIZE 164
#define GPS_SERIAL_BUFFER_SIZE 1024

struct gps_config_t
{
    uint32_t baudrate;
    uint32_t talker_id;
    uint8_t int_pin;
    char uuid[37];
};

typedef struct gps_data_t
{   
    uint32_t talker_id;
    char uuid[37];
    unsigned int year;
    uint8_t month;
    uint8_t day;
    uint32_t time;
    uint32_t time_f;
    double latitude;
    double longitude;
    uint8_t quality;
    uint8_t sat_cnt;
    double h_precision;
    double altitude;
    double geoid_sep;
    double speed;
    double course;
    double std_lat;
    double std_long;
    double std_alt;
} gps_data_t;

class BazGpsClient : public Worker
{
private:
    Logger& _log;
    gps_config_t _config;
    gps_data_t _data;

    uart_config_t& _uart;
    int _uart_port_num;
    int _tx_pin;
    int _rx_pin;
    char _serial_buffer[GPS_SERIAL_BUFFER_SIZE];

    char _buffer[GPS_BUFFER_SIZE];
    uint8_t _idx = 0;
    bool _reading = false;
    int _intr_alloc_flags = 0;
    SemaphoreHandle_t _mtx;

    char _nmea[GPS_BUFFER_SIZE];
    TaskHandle_t _subscriber;

    bool put(char);
    bool parse();
    bool parseDTM(); //   Datum Reference
    bool parseGAQ(); //   Poll
    bool parseGBQ(); //   Poll
    bool parseGBS(); //   GPS Satellite Fault Detection
    bool parseGGA(); // + Global Positioning System Fix Data
    bool parseGLL(); //   Geographic Position - Latitude/Longitude
    bool parseGLQ(); //   Poll
    bool parseGNQ(); //   Poll
    bool parseGNS(); // + GNSS fix data
    bool parseGPQ(); //   Poll
    bool parseGQQ(); //   Poll
    bool parseGRS(); //   GPS Range Residuals
    bool parseGSA(); //   GPS DOP and active satellites
    bool parseGST(); // + Pseudorange Noise Statistics
    bool parseGSV(); //   Satellites in view
    bool parseRLM(); //   Return Link Message
    bool parseRMC(); //   Recommended Minimum Navigation Information
    bool parseTXT();
    bool parseVLW(); //   Distance Traveled through Water
    bool parseVTG(); // + Track made good and Ground speed
    bool parseZDA(); // + Time & Date - UTC, day, month, year and local time zone

    double convertLat(std::string&,char);
    double convertLon(std::string&,char);

    bool enableGST();
    bool setBaud();

    void notify();
    void flush();

public:
    BazGpsClient(Logger&, gps_config_t&, uart_config_t&, int uart_port_num, int tx_pin, int rx_pin);
    void init() override;
    void loop() override;
    int write(const char* msg, size_t len);
    const char* get_nmea();
    gps_data_t* get_data();
    bool has_fix();
    void subscribe(TaskHandle_t);
    bool powerOff();
    void powerOn();
    unsigned long _ts = 0;
};