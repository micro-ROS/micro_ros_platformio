// Minimal POSIX TimeLib shim for Sim MCU (e.g. micro-ros_time_sync).
#ifndef SIM_MCU_TIMELIB_H
#define SIM_MCU_TIMELIB_H

#include <ctime>

inline time_t &_sim_mcu_epoch_ref()
{
    static time_t epoch = 0;
    return epoch;
}

inline void setTime(time_t t) { _sim_mcu_epoch_ref() = t; }
inline time_t now() { return _sim_mcu_epoch_ref(); }

inline struct tm _sim_mcu_tm()
{
    time_t t = _sim_mcu_epoch_ref();
    struct tm out{};
    gmtime_r(&t, &out);
    return out;
}

inline int year()   { return _sim_mcu_tm().tm_year + 1900; }
inline int month()  { return _sim_mcu_tm().tm_mon + 1; }
inline int day()    { return _sim_mcu_tm().tm_mday; }
inline int hour()   { return _sim_mcu_tm().tm_hour; }
inline int minute() { return _sim_mcu_tm().tm_min; }
inline int second() { return _sim_mcu_tm().tm_sec; }

#endif  // SIM_MCU_TIMELIB_H
