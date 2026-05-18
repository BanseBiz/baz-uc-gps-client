#include "GpsClient.h"
#include <sstream>
#include <string>
#include <esp32-hal.h>

#define GPS_STACK_SIZE 8196
#define GPS_POWEROFF_CMD {0xB5, 0x62, 0x02, 0x41, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x4D, 0x3B} 
// NMEA PUBX command to set the baud rate to 921600.
#define GPS_SET_BAUD_921600 "$PUBX,41,1,0007,0003,921600,0*18\r\n"
// NMEA PUBX commands to disable specific NMEA messages.
#define GPS_DISABLE_GSV "$PUBX,40,GSV,0,0,0,0,0,0*59\r\n"
#define GPS_DISABLE_GSA "$PUBX,40,GSA,0,0,0,0,0,0*4E\r\n"
#define GPS_DISABLE_RMC "$PUBX,40,RMC,0,0,0,0,0,0*47\r\n"
#define GPS_DISABLE_GLL "$PUBX,40,GLL,0,0,0,0,0,0*5C\r\n"
// NMEA PUBX commands to enable specific NMEA messages.
#define GPS_ENABLE_GST_MSG "$PUBX,40,GST,0,1,0,0,0,0*5A\r\n"

GpsClient::GpsClient
(
    Logger& log,
    gps_config_t& config
) : _log(log),
    _config(config)
{
    _data.talker_id = _config.talker_id;
    memcpy(_data.uuid, _config.uuid, 37);
}


void GpsClient::init() {
    powerOn();

    // Device has been reset by software to change baudrate
    int initial_baudrate = _config.baudrate;
    if (esp_reset_reason() != ESP_RST_SW) {
        initial_baudrate = _config.baud_default;
    }
    
    uart_config_t uart_config = {
        .baud_rate = initial_baudrate,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE
    };

    uart_param_config(_config.uart_num, &uart_config);
    uart_set_pin(_config.uart_num, _config.tx_pin, _config.rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(_config.uart_num, _config.rx_buffer, 0, _config.pattern_q_size, &_uart_queue, 0);
    uart_enable_pattern_det_baud_intr(_config.uart_num, '\n', 1, 9, 0, 0);

    // Reset the pattern queue
    uart_pattern_queue_reset(_config.uart_num, 1024);

    // If the default baudrate is active, command module to switch to target baudrate
    if (initial_baudrate != _config.baudrate) {
        setBaud();
    }

    enableGST();
    disableGSV();
    disableGSA();
    disableGLL();
    disableRMC();
}

void GpsClient::begin() {
    if (_task_handle != NULL) {
        return;
    }
    xTaskCreate(
        GpsClient::task,
        "gps-serial",
        GPS_STACK_SIZE,
        (void*) this,
        1,
        &_task_handle
    );
}

void GpsClient::end() {
    if (_task_handle != NULL) {
        vTaskDelete(_task_handle);
    }
}

void GpsClient::call() {
    while(true) {
        loop();
    }
}

void GpsClient::task(void* params) {
    GpsClient* instance = (GpsClient*) params;
    instance->call();
    vTaskDelete(NULL);
}

void GpsClient::loop() {
    if (xQueueReceive(_uart_queue, (void *)&_event, portMAX_DELAY)) {
        switch (_event.type) {
            case UART_PATTERN_DET: {
                int pos = uart_pattern_pop_pos(_config.uart_num);
                if (pos != -1) {

                    //size_t size = _link.read(_stream_buffer, GPS_STREAM_BUFFER_SIZE);
                    size_t size = uart_read_bytes(_config.uart_num, _stream_buffer, pos + 1, 100 / portTICK_PERIOD_MS);
                    for (size_t idx = 0; idx < size; ++idx) {
                        uint8_t c = _stream_buffer[idx];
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
            }
        }
    }
}

bool GpsClient::put(char c) {
    if (_idx < GPS_BUFFER_SIZE) {
        _buffer[_idx++] = c;
        return true;
    }
    _log.error("GPS","buffersize %u to small", GPS_BUFFER_SIZE);
    _log.debug("GPS","%s",_buffer);
    _idx = 0;
    return false;
}

bool GpsClient::parse() {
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

bool GpsClient::write_rtcm(const char* msg, size_t len) {
    return uart_write_bytes(_config.uart_num, msg, len);
}

bool GpsClient::parseDTM() {
    _idx = 0;
    _log.debug("GPS","received DTM-message");
    return true;
}

bool GpsClient::parseGAQ() {
    _idx = 0;
    _log.debug("GPS","received GAQ-message");
    return true;
}

bool GpsClient::parseGBQ() {
    _idx = 0;
    _log.debug("GPS","received GBQ-message");
    return true;
}

bool GpsClient::parseGBS() {
    _idx = 0;
    _log.debug("GPS","received GBS-message");
    return true;
}

bool GpsClient::parseGGA() {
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

    if (!data[1].empty() && data[1].length() >= 6) {
        // Parse Zeit hhmmss.ss
        uint32_t hours = atoi(data[1].substr(0, 2).c_str());
        uint32_t minutes = atoi(data[1].substr(2, 2).c_str());
        float seconds = atof(data[1].substr(4).c_str());
        // In Millisekunden seit Mitternacht umrechnen
        _data.time = hours * 3600000 + minutes * 60000 + (uint32_t)(seconds * 1000);
    }

    _data.latitude = convertLat(data[2],data[3].c_str()[0]);
    _data.longitude = convertLon(data[4],data[5].c_str()[0]);
    _data.quality = atoi(data[6].c_str());
    _data.sat_cnt = atoi(data[7].c_str());
    _data.h_precision = atof(data[8].c_str());
    _data.altitude = atof(data[9].c_str());
    _data.geoid_sep = atof(data[11].c_str());
    _idx = 0;
    flush();
    return true;
}

bool GpsClient::parseGLL() {
    _idx = 0;
    _log.debug("GPS","received GLL-message");
    return true;
}

bool GpsClient::parseGLQ() {
    _idx = 0;
    _log.debug("GPS","received GLQ-message");
    return true;
}

bool GpsClient::parseGNQ() {
    _idx = 0;
    _log.debug("GPS","received GNQ-message");
    return true;
}

bool GpsClient::parseGNS() {
    _idx = 0;
    _log.debug("GPS","received GNS-message");
    _log.info("GPS","%s",_buffer);
    return true;
}

bool GpsClient::parseGPQ() {
    _idx = 0;
    _log.debug("GPS","received GPQ-message");
    return true;
}

bool GpsClient::parseGQQ() {
    _idx = 0;
    _log.debug("GPS","received GQQ-message");
    return true;
}

bool GpsClient::parseGRS() {
    _idx = 0;
    _log.debug("GPS","received GRS-message");
    return true;
}

bool GpsClient::parseGSA() {
    _idx = 0;
    _log.debug("GPS","received GSA-message");
    return true;
}

bool GpsClient::parseGST() {
    _log.debug("GPS","received GST-message");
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

bool GpsClient::parseGSV() {
    _idx = 0;
    _log.debug("GPS","received GSV-message");
    return true;
}

bool GpsClient::parseRLM() {
    _idx = 0;
    _log.debug("GPS","received RLM-message");
    return true;
}

bool GpsClient::parseRMC() { 
    _idx = 0;
    _log.debug("GPS","received RMC-message");
    return true;
}

bool GpsClient::parseTXT() {
    _idx = 0;
    _log.debug("GPS","received TXT-message");
    _log.error("GPS",_buffer);
    return true;
}

bool GpsClient::parseVLW() {
    _idx = 0;
    _log.debug("GPS","received VLW-message");
    return true;
}

bool GpsClient::parseVTG() {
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

bool GpsClient::parseZDA() {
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

void GpsClient::flush() {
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
    digitalWrite(27, HIGH);
}

double GpsClient::convertLat(std::string& str, char hemi) {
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

double GpsClient::convertLon(std::string& str,char hemi) {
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

bool GpsClient::enableGST() {
    const char* cmd = GPS_ENABLE_GST_MSG;
    return uart_write_bytes(_config.uart_num, cmd, strlen(cmd));
}

bool GpsClient::disableGSV() {
    const char* cmd = GPS_DISABLE_GSV;
    return uart_write_bytes(_config.uart_num, cmd, strlen(cmd));
}

bool GpsClient::disableGSA() {
    const char* cmd = GPS_DISABLE_GSA;
    return uart_write_bytes(_config.uart_num, cmd, strlen(cmd));
}

bool GpsClient::disableGLL() {
    const char* cmd = GPS_DISABLE_GLL;
    return uart_write_bytes(_config.uart_num, cmd, strlen(cmd));
}

bool GpsClient::disableRMC() {
    const char* cmd = GPS_DISABLE_RMC;
    return uart_write_bytes(_config.uart_num, cmd, strlen(cmd));
}

bool GpsClient::setBaud() {
    // Dieser Befehl muss angepasst werden, wenn _config.baudrate von 921600 abweicht
    const char* cmd = GPS_SET_BAUD_921600;
    size_t ret = uart_write_bytes(_config.uart_num, cmd, strlen(cmd));
    delay(200);
    if (ret > 0) {
        _log.info("GPS", "Versuche, UART-Baudrate auf %d umzuschalten", _config.baudrate);
        uart_set_baudrate(_config.uart_num, _config.baudrate);
    } else {
        _log.error("GPS","could not update baudrate");
    }
    return ret;
}

bool GpsClient::powerOff() {
    if (_config.pwr_pin != -1) {
        digitalWrite(_config.pwr_pin, LOW);
    }
    return true;
}

void GpsClient::powerOn() {
    if (_config.pwr_pin != -1) {
        digitalWrite(_config.pwr_pin, HIGH);
    }
}

const char* GpsClient::get_nmea() {
    return _nmea;
}

gps_data_t* GpsClient::get_data() {
    return &_data;
}

bool GpsClient::has_fix() {
    return (_data.quality > 0);
}

void GpsClient::notify() {
    if (_subscriber != NULL) {
        uint32_t notificationValue = (uint32_t)_config.talker_id;
        xTaskNotify(_subscriber, notificationValue, eSetBits);
    }
}

void GpsClient::subscribe(TaskHandle_t task) {
    _subscriber = task;
}