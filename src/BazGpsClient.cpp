#include "BazGpsClient.h"
#include <sstream>
#include <string>
#include <esp32-hal.h>

#define INCLUDE_vTaskSuspend 1
#define GPS_UART_RTS (UART_PIN_NO_CHANGE)
#define GPS_UART_CTS (UART_PIN_NO_CHANGE)


#define GPS_RATE 100.f //hz
#define GPS_STACK_SIZE 8196

#define GPS_ENABLE_GST_MSG "$PUBX,40,GST,0,1,0,0,0,0*5A\r\n"
#define GPS_POWEROFF_CMD {0xB5, 0x62, 0x02, 0x41, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x4D, 0x3B} 
#define GPS_STATUS_ID 0x02
#define GPS_SET_BAUD_MSG "$PUBX,41,2,0023,0023,230400,0*1D\r\n"
#define GPS_INITAL_PORT_BAUD 9600
#define GPS_BAUD_CFG_BIN {0xB5,0x62,0x06,0x00,0x14,0x00,0x01,0x00,0x00,0x00,0xD0,0x08,0x00,0x00,0x00,0x84,0x03,0x00,0x23,0x00,0x23,0x00,0x00,0x00,0x00,0x00,0xC0,0x88}

BazGpsClient::BazGpsClient
(
    Logger& log,
    gps_config_t& config,
    uart_config_t& uart,
    int uart_port_num,
    int tx_pin,
    int rx_pin
) : Worker(GPS_RATE, GPS_STACK_SIZE),
    _log(log),
    _config(config),
    _uart(uart),
    _uart_port_num(uart_port_num),
    _tx_pin(tx_pin),
    _rx_pin(rx_pin)
{
    _data.talker_id = _config.talker_id;
    memcpy(_data.uuid, _config.uuid, 37);
    #if CONFIG_UART_ISR_IN_IRAM
        _intr_alloc_flags = ESP_INTR_FLAG_IRAM;
    #endif
    if (_mtx == NULL) {
        _mtx = xSemaphoreCreateMutex();
    }
}

void BazGpsClient::init() {
    setBaud();
    enableGST();
    powerOn();
    xSemaphoreTake(_mtx, portMAX_DELAY);
    ESP_ERROR_CHECK(uart_driver_install(_uart_port_num, GPS_SERIAL_BUFFER_SIZE * 2, 0, 0, NULL, _intr_alloc_flags));
    ESP_ERROR_CHECK(uart_param_config(_uart_port_num, &_uart));
    ESP_ERROR_CHECK(uart_set_pin(_uart_port_num, _tx_pin, _rx_pin, GPS_UART_RTS, GPS_UART_CTS));
    xSemaphoreGive(_mtx);
}

void BazGpsClient::loop() {
    
    xSemaphoreTake(_mtx, portMAX_DELAY);
    int len = uart_read_bytes(_uart_port_num, _serial_buffer, (GPS_SERIAL_BUFFER_SIZE - 1), 20 / portTICK_PERIOD_MS);
    xSemaphoreGive(_mtx);
    for (size_t idx = 0; idx < len; ++idx) {
        uint8_t c = _serial_buffer[idx];
        if(c == '$') {
            _log.debug("GPS","begin reading");
            _reading = true;
            _idx = 0;
        }
        if (_reading) {
            put(c);
            if (c == '\n' ) {
                std::stringstream ss;
                ss << "read " << (unsigned int)_idx << " chars";
                _log.debug("GPS",ss.str());
                memset(_buffer+_idx, 0, GPS_BUFFER_SIZE - _idx);
                if (!parse()) {
                    _log.warn("GPS","unable to parse message");
                    _log.warn("GPS",_buffer);
                }
                _reading = false;
            }
        }
    }
}

bool BazGpsClient::put(char c) {
    if (_idx < GPS_BUFFER_SIZE) {
        _buffer[_idx++] = c;
        return true;
    }
    _log.error("GPS","buffersize %u to small", GPS_BUFFER_SIZE);
    _log.debug("GPS","%s",_buffer);
    _idx = 0;
    return false;
}

bool BazGpsClient::parse() {
    if (_buffer[0] != '$' && _buffer[1] != 'G') {
        return false;
    }
    switch(_buffer[2]) {
        case 'P':  // GPS, SBAS
        case 'L':  // GLONASS
        case 'A':  // Galileo
        case 'B':  // BeiDou
        case 'Q':  // QZSS
        case 'N': {  // GNSS combination
            switch(_buffer[3]) {
                case 'D': {
                    if(_buffer[4] == 'T' && _buffer[5] == 'M') {
                        return parseDTM();
                    }
                    return false;
                }
                case 'G': {
                    switch(_buffer[4]) {
                        case 'A' : {
                            if(_buffer[5] == 'Q') {
                                return parseGAQ();
                            }
                            return false;
                        }
                        case 'B' : {
                            switch(_buffer[5]) {
                                case 'Q': {
                                    return parseGBQ();
                                }
                                case 'S': {
                                    return parseGBS();
                                }
                                default: {
                                    return false;
                                }
                            }
                        }
                        case 'G' : {
                            if(_buffer[5] == 'A') {
                                return parseGGA();
                            }
                            return false;
                        }
                        case 'L' : {
                            switch(_buffer[5]) {
                                case 'L': {
                                    return parseGLL();
                                }
                                case 'Q': {
                                    return parseGLQ();
                                }
                                default: {
                                    return false;
                                }
                            }
                        }
                        case 'N' : {
                            switch(_buffer[5]) {
                                case 'Q': {
                                    return parseGNQ();
                                }
                                case 'S': {
                                    return parseGNS();
                                }
                                default: {
                                    return false;
                                }
                            }
                        }
                        case 'P' : {
                            if(_buffer[5] == 'Q') {
                                return parseGPQ();
                            }
                            return false;
                        }
                        case 'Q' : {
                            if(_buffer[5] == 'Q') {
                                return parseGQQ();
                            }
                            return false;
                        }
                        case 'R' : {
                            if(_buffer[5] == 'S') {
                                return parseGRS();
                            }
                            return false;
                        }
                        case 'S' : {
                            switch(_buffer[5]) {
                                case 'A': {
                                    return parseGSA();
                                }
                                case 'T': {
                                    return parseGST();
                                }
                                case 'V': {
                                    return parseGSV();
                                }
                                default: {
                                    return false;
                                }
                            }
                        }
                        default: {
                            return false;
                        }
                    }
                }
                case 'R': {
                    switch (_buffer[4]) {
                        case 'L':
                            if(_buffer[5] == 'M') {
                                return parseRLM();
                            }
                            return false;
                        case 'M':
                            if(_buffer[5] == 'C') {
                                return parseRMC();
                            }
                            return false;
                    default:
                        return false;
                    }
                }
                case 'T':
                    if(_buffer[4] == 'X' && _buffer[5] == 'T') {
                        return parseTXT();
                    }
                    return false;
                case 'V':
                    switch (_buffer[4]) {
                        case 'L':
                            if(_buffer[5] == 'W') {
                                return parseVLW();
                            }
                            return false;
                        case 'T':
                            if(_buffer[5] == 'G') {
                                return parseVTG();
                            }
                            return false;
                    default:
                        return false;
                    }
                case 'Z':
                    if(_buffer[4] == 'D' && _buffer[5] == 'A') {
                        return parseZDA();
                    }
                    return false;
                default: {
                    return false;
                }
            }
        }
        default: {
            _log.warn("GPS","unable to parse message, header unknown");
            return false;
        }
    }
}

int BazGpsClient::write(const char* msg, size_t len) {
    xSemaphoreTake(_mtx, portMAX_DELAY);
    uart_write_bytes(_uart_port_num, msg, len);
    xSemaphoreGive(_mtx);
}

bool BazGpsClient::parseDTM() {
    _idx = 0;
    _log.debug("GPS","received DTM-message");
    return true;
}

bool BazGpsClient::parseGAQ() {
    _idx = 0;
    _log.debug("GPS","received GAQ-message");
    return true;
}

bool BazGpsClient::parseGBQ() {
    _idx = 0;
    _log.debug("GPS","received GBQ-message");
    return true;
}

bool BazGpsClient::parseGBS() {
    _idx = 0;
    _log.debug("GPS","received GBS-message");
    return true;
}

bool BazGpsClient::parseGGA() {
    _log.debug("GPS","received GGA-message");
    memcpy(_nmea,_buffer,_idx);
    memset(_nmea+_idx,0,GPS_BUFFER_SIZE-_idx);
    std::string str(_nmea);
    size_t pos = 0;
    std::string data[16];
    size_t data_idx = 0;
    while ((pos = str.find(",")) != std::string::npos) {
        data[data_idx++] = str.substr(0,pos);
        str.erase(0, pos+1);
    }
    _data.time = (atoi(data[1].substr(0,data[1].size()-3).c_str()) * 1000) + (millis() % 1000);
    _data.latitude = convertLat(data[2],data[3].c_str()[0]);
    _data.longitude = convertLon(data[4],data[5].c_str()[0]);
    _data.quality = atoi(data[6].c_str());
    _data.sat_cnt = atoi(data[7].c_str());
    _data.h_precision = atof(data[8].c_str());
    _data.altitude = atof(data[9].c_str());
    _data.geoid_sep = atof(data[11].c_str());
    _idx = 0;
    _ts = micros();
    flush();
    return true;
}

bool BazGpsClient::parseGLL() {
    _idx = 0;
    _log.debug("GPS","received GLL-message");
    return true;
}

bool BazGpsClient::parseGLQ() {
    _idx = 0;
    _log.debug("GPS","received GLQ-message");
    return true;
}

bool BazGpsClient::parseGNQ() {
    _idx = 0;
    _log.debug("GPS","received GNQ-message");
    return true;
}

bool BazGpsClient::parseGNS() {
    _idx = 0;
    _log.debug("GPS","received GNS-message");
    _log.info("GPS","%s",_buffer);
    return true;
}

bool BazGpsClient::parseGPQ() {
    _idx = 0;
    _log.debug("GPS","received GPQ-message");
    return true;
}

bool BazGpsClient::parseGQQ() {
    _idx = 0;
    _log.debug("GPS","received GQQ-message");
    return true;
}

bool BazGpsClient::parseGRS() {
    _idx = 0;
    _log.debug("GPS","received GRS-message");
    return true;
}

bool BazGpsClient::parseGSA() {
    _idx = 0;
    _log.debug("GPS","received GSA-message");
    return true;
}

bool BazGpsClient::parseGST() {
    _log.debug("GPS","%s",_buffer);
    std::string str(_buffer);
    size_t pos = 0;
    std::string data[8];
    size_t data_idx = 0;
    while ((pos = str.find(",")) != std::string::npos) {
        data[data_idx++] = str.substr(0,pos);
        str.erase(0, pos+1);
    }
    _data.std_lat = atof(data[6].c_str());
    _data.std_long = atof(data[7].c_str());

    pos = str.find("*");
    _data.std_alt = atof(str.substr(0,pos).c_str());
    _idx = 0;
    return true;
}

bool BazGpsClient::parseGSV() {
    _idx = 0;
    _log.debug("GPS","received GSV-message");
    return true;
}

bool BazGpsClient::parseRLM() {
    _idx = 0;
    _log.debug("GPS","received RLM-message");
    return true;
}

bool BazGpsClient::parseRMC() { 
    _idx = 0;
    _log.debug("GPS","received RMC-message");
    return true;
}

bool BazGpsClient::parseTXT() {
    _idx = 0;
    _log.debug("GPS","received TXT-message");
    _log.error("GPS",_buffer);
    return true;
}

bool BazGpsClient::parseVLW() {
    _idx = 0;
    _log.debug("GPS","received VLW-message");
    return true;
}

bool BazGpsClient::parseVTG() {
    _log.debug("GPS","received VTG-message");
    std::string str(_buffer);
    size_t pos = 0;
    std::string data[12];
    size_t data_idx = 0;
    while ((pos = str.find(",")) != std::string::npos) {
        data[data_idx++] = str.substr(0,pos);
        str.erase(0, pos+1);
    }
    _data.speed = atof(data[7].c_str());
    _data.course = atof(data[1].c_str());
    _idx = 0;
    return true;
}

bool BazGpsClient::parseZDA() {
    _log.debug("GPS","received ZDA-message");
    _log.info("GPS","%s",_buffer);
    std::string str(_buffer);
    size_t pos = 0;
    std::string data[9];
    size_t data_idx = 0;
    while ((pos = str.find(",")) != std::string::npos) {
        data[data_idx++] = str.substr(0,pos);
        str.erase(0, pos+1);
    }
    _data.year = atoi(data[4].c_str());
    _data.month = atof(data[3].c_str());
    _data.day = atoi(data[2].c_str());
    _data.time_f = atoi(data[1].substr(0,data[1].size()-3).c_str());
    _idx = 0;
    return true;
}

void BazGpsClient::flush() {
    char buffer[1024];
    snprintf(buffer,1024,
        "{\"sensor\":\"gps\","
        "\"uuid\":\"%s\","
        "\"date\":\"%04u%02u%02u\","
        "\"time\":\"%09u\","
        "\"position\":[%.8f,%.8f,%.1f],"
        "\"std_dev\":[%.2f,%.2f,%.2f],"
        "\"velocity\":%.3f,"
        "\"course\":%.3f,"
        "\"mode\":%hhu,"
        "\"sat_cnt\":%hhu}",
        _data.uuid,_data.year,_data.month,_data.day,
        _data.time,_data.latitude,_data.longitude,
        _data.altitude,_data.std_lat,_data.std_long,_data.std_alt,
        _data.speed,_data.course,_data.quality,_data.sat_cnt);
    _log.info("GPS",buffer);
    notify();
}

double BazGpsClient::convertLat(std::string& str, char hemi) {
    if (str.size() != 10 ) {
        return 0.0;
    }
    int degree = atoi(str.substr(0,2).c_str());
    double minutes = (atof(str.substr(2,8).c_str()) / 60.0);
    if (hemi == 'S') {
        return (((double)degree) + minutes) * (-1.0);
    }
    return ((double)degree) + minutes;
}

double BazGpsClient::convertLon(std::string& str,char hemi) {
    if (str.size() != 11 ) {
        return 0.0;
    }
    int degree = atoi(str.substr(0,3).c_str());
    double minutes = (atof(str.substr(3,8).c_str()) / 60.0);
    if (hemi == 'W') {
        return (((double)degree) + minutes) * (-1.0);
    }
    return ((double)degree) + minutes;
}

bool BazGpsClient::enableGST() {
    const char buffer[] = GPS_ENABLE_GST_MSG;
    return write(buffer, sizeof(buffer));
}

bool BazGpsClient::setBaud() {
    if (_uart.baud_rate == _config.baudrate) {
        return 1;
    }
    //uint8_t buffer[] = GPS_SET_BAUD_MSG;
    const char buffer[] = GPS_BAUD_CFG_BIN;
    size_t ret = write(buffer, sizeof(buffer));
    delay(200);
    if (ret) {
        ESP_ERROR_CHECK(uart_driver_install(_uart_port_num, GPS_SERIAL_BUFFER_SIZE * 2, 0, 0, NULL, _intr_alloc_flags));
        ESP_ERROR_CHECK(uart_param_config(_uart_port_num, &_uart));
        ESP_ERROR_CHECK(uart_set_pin(_uart_port_num, _tx_pin, _rx_pin, GPS_UART_RTS, GPS_UART_CTS));
    } else {
        _log.error("GPS","could not update baudrate");
    }
    return ret;
}

bool BazGpsClient::powerOff() {
    digitalWrite(_config.int_pin, LOW);
    return true;
}

void BazGpsClient::powerOn() {
    digitalWrite(_config.int_pin, HIGH);
}

const char* BazGpsClient::get_nmea() {
    return _nmea;
}

gps_data_t* BazGpsClient::get_data() {
    return &_data;
}

bool BazGpsClient::has_fix() {
    return (_data.quality > 0);
}

void BazGpsClient::notify() {
    if (_subscriber != NULL) {
        uint32_t notificationValue = (uint32_t)_config.talker_id;
        xTaskNotify(_subscriber, notificationValue, eSetBits);
    }
}

void BazGpsClient::subscribe(TaskHandle_t task) {
    _subscriber = task;
}
