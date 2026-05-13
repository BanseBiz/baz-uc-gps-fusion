#include <GpsFusion.h>
#include <math.h>

#define GPS_FUSION_RATE 100.f //hz
#define GPS_FUSION_STACK_SIZE 8196

#define GPS_FUSION_S1_NOTIFY_VAL 0x00000001
#define GPS_FUSION_S2_NOTIFY_VAL 0x00000002

#define GPS_SENSOR_PERIOD 1000 //ms

#define INCLUDE_xTaskGetCurrentTaskHandle 1

GpsFusion::GpsFusion
(
    GpsClient& gps_1,
    GpsClient& gps_2,
    gps_config_t& config,
    Sink& sink
) : Worker(GPS_FUSION_RATE, GPS_FUSION_STACK_SIZE),
    _gps_1(gps_1),
    _gps_2(gps_2),
    _config(config),
    _sink(sink)
{
    _data.talker_id = _config.talker_id;
    _gps_1.subscribe(xTaskGetCurrentTaskHandle());
    _gps_2.subscribe(xTaskGetCurrentTaskHandle());
}

void GpsFusion::init() {

}

void GpsFusion::loop() {
    uint32_t notiy_val = 0;
    xTaskNotifyWait(
        pdFALSE,            /* Don't clear any bits on entry. */
        ULONG_MAX,          /* Clear all bits on exit. */
        &notiy_val,         /* Receives the notification value. */
        portMAX_DELAY       /* Block indefinitely. */
    );
    switch (notiy_val)
    {
    case GPS_FUSION_S1_NOTIFY_VAL:
        _t1 = xTaskGetTickCount();
        if ((_t1 - _t2) < pdMS_TO_TICKS(GPS_SENSOR_PERIOD / 2)) {
            handle(_gps_1.get_data());
        }
        break;
    case GPS_FUSION_S2_NOTIFY_VAL:
        _t2 = xTaskGetTickCount();
        if ((_t2 - _t1) < pdMS_TO_TICKS(GPS_SENSOR_PERIOD / 2)) {
            handle(_gps_2.get_data());
        }
        break;
    }
}

void GpsFusion::handle(gps_data_t* current) {
    if (current->month != 0) {
        _data.year = current->year;
        _data.month = current->month;
        _data.day = current->day;
        _data.time = current->time;
    }
    _data.geoid_sep = current->geoid_sep;
    _data.course = calcBearing(_gps_1.get_data(), _gps_2.get_data());
    calcMid(_gps_1.get_data(), _gps_2.get_data(), &_data);
    calcStdDev(_gps_1.get_data(), _gps_2.get_data(), &_data);
}

double GpsFusion::calcBearing(gps_data_t* gps_1, gps_data_t* gps_2) {
    double y = sin(gps_2->longitude - gps_1->longitude) * cos(gps_2->latitude);
    double x = cos(gps_1->latitude) * sin(gps_2->latitude) - sin(gps_1->latitude) 
             * cos(gps_2->latitude) * cos(gps_2->longitude - gps_1->longitude);
    double theta = atan2(y, x);
    return fmod((theta * 180 / M_PI + 360), 360); // in degrees
}

void GpsFusion::calcMid(gps_data_t* gps_1, gps_data_t* gps_2, gps_data_t* mid) {
    double dLon = toRad(gps_2->longitude - gps_1->longitude);

    //convert to radians
    double lat1 = toRad(gps_1->latitude);
    double lat2 = toRad(gps_2->latitude);
    double lon1 = toRad(gps_1->longitude);

    double Bx = cos(lat2) * cos(dLon);
    double By = cos(lat2) * sin(dLon);
    mid->latitude = atan2(sin(lat1) + sin(lat2), sqrt((cos(lat1) + Bx) * (cos(lat1) + Bx) + By * By));
    mid->longitude = lon1 + atan2(By, cos(lat1) + Bx);
    mid->altitude = (gps_1->altitude + gps_2->altitude) / 2.0;
}

void GpsFusion::calcStdDev(gps_data_t* gps_1, gps_data_t* gps_2, gps_data_t* mid) {
    mid->std_long = (gps_1->longitude + gps_2->longitude) / 2.0;
    mid->std_lat = (gps_1->latitude + gps_2->latitude) / 2.0;
    mid->std_alt = (gps_1->altitude + gps_2->altitude) / 2.0;
}

void calcQuality(gps_data_t* gps_1, gps_data_t* gps_2, gps_data_t* mid) {
    (gps_1->quality < gps_2->quality) ? (mid->quality = gps_1->quality) : (mid->quality = gps_2->quality);
    (gps_1->sat_cnt < gps_2->sat_cnt) ? (mid->sat_cnt = gps_1->sat_cnt) : (mid->sat_cnt = gps_2->sat_cnt);
    (gps_1->sat_cnt < gps_2->sat_cnt) ? (mid->sat_cnt = gps_1->sat_cnt) : (mid->sat_cnt = gps_2->sat_cnt);
    (gps_1->h_precision > gps_2->h_precision) ? (mid->h_precision = gps_1->h_precision) : (mid->h_precision = gps_2->h_precision);
}

double GpsFusion::toRad(double deg) {
    return deg * (M_PI / 180);
}

double GpsFusion::toDeg(double rad) {
    return rad * (180.0 / M_PI);
}

gps_data_t* GpsFusion::get_data() {
    return &_data;
}