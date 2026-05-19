#pragma once

#include <Worker.h>
#include <Client.h>
#include <Logger.h>
#include "driver/uart.h"

#define GPS_BUFFER_SIZE 164
#define GPS_STREAM_BUFFER_SIZE 1024

struct gps_config_t {
    const char uuid[37];
    int baudrate;
    int baud_default;
    uint32_t talker_id;
    uint32_t rx_buffer;
    uint8_t pwr_pin;
    uint8_t uart_num;
    uint8_t rx_pin;
    uint8_t tx_pin;
    uint8_t pattern_q_size;
};

typedef struct gps_data_t {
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

class GpsClient : public Worker
{
private:
    Logger& _log;
    gps_config_t _config;
    gps_data_t _data;

    char _buffer[GPS_BUFFER_SIZE];
    uint8_t _idx = 0;
    uint8_t _stream_buffer[GPS_STREAM_BUFFER_SIZE];
    bool _reading = false;
    char _nmea[GPS_BUFFER_SIZE];
    TaskHandle_t _subscriber;
    uart_event_t _event;
    QueueHandle_t _uart_queue;
    TaskHandle_t _task_handle = NULL;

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
    bool disableGSV();
    bool disableGSA();
    bool disableGLL();
    bool disableRMC();
    bool setBaud();

    void notify();
    void flush();

    void loop() override;

public:
    GpsClient(Logger&, gps_config_t&) ;
    void init() override;
    bool write_rtcm(const char* msg, size_t len);
    const char* get_nmea();
    gps_data_t* get_data();
    bool has_fix();
    void subscribe(TaskHandle_t);
    bool powerOff();
    void powerOn();

    static void task(void* params);
};