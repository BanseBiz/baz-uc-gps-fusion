#pragma once

#include <GpsClient.h>
#include <Sink.h>

class GpsFusion : public Worker {
    public:
    GpsFusion(
        GpsClient& gps_1,
        GpsClient& gps_2,
        gps_config_t& config,
        Sink& sink
    );
    void init() override;
    void loop() override;
    gps_data_t* get_data();
    double calcBearing(gps_data_t* gps_1, gps_data_t* gps_2);
    void handle(gps_data_t*);

    private:
    
    
    void calcMid(gps_data_t* gps_1, gps_data_t* gps_2, gps_data_t* mid);
    void calcStdDev(gps_data_t* gps_1, gps_data_t* gps_2, gps_data_t* mid);
    void calcQuality(gps_data_t* gps_1, gps_data_t* gps_2, gps_data_t* mid);
    void calcSpeed(gps_data_t past, gps_data_t* current);
    double toRad(double);
    double toDeg(double);

    GpsClient& _gps_1;
    GpsClient& _gps_2;
    gps_config_t _config;
    Sink& _sink;
    gps_data_t _data;
    uint32_t _t1;
    uint32_t _t2;
};