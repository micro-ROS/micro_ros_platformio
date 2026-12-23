// Minimal POSIX Arduino shim for Sim MCU (PlatformIO `platform = native`).
// Allows micro-ROS Arduino sketches to compile and run natively on Linux,
// communicating with micro_ros_agent over UDP4 via rmw_microxrcedds.
#ifndef SIM_MCU_ARDUINO_H
#define SIM_MCU_ARDUINO_H

#ifndef SIM_MCU
#define SIM_MCU 1
#endif

#include <arpa/inet.h>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <unistd.h>

typedef uint8_t byte;
typedef bool boolean;

#ifndef LED_BUILTIN
#define LED_BUILTIN 13
#endif
#ifndef INPUT
#define INPUT 0x0
#endif
#ifndef OUTPUT
#define OUTPUT 0x1
#endif
#ifndef INPUT_PULLUP
#define INPUT_PULLUP 0x2
#endif
#ifndef LOW
#define LOW 0x0
#endif
#ifndef HIGH
#define HIGH 0x1
#endif

inline uint64_t _sim_mcu_now_us()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    static const uint64_t base =
        (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
    const uint64_t now =
        (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
    return now - base;
}

inline unsigned long micros() { return (unsigned long)_sim_mcu_now_us(); }
inline unsigned long millis() { return (unsigned long)(_sim_mcu_now_us() / 1000ULL); }

inline void delay(unsigned long ms)
{
    struct timespec ts = {(time_t)(ms / 1000), (long)((ms % 1000) * 1000000L)};
    nanosleep(&ts, nullptr);
}

inline void delayMicroseconds(unsigned int us)
{
    struct timespec ts = {(time_t)(us / 1000000), (long)((us % 1000000) * 1000L)};
    nanosleep(&ts, nullptr);
}

inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t, uint8_t) {}
inline int digitalRead(uint8_t) { return LOW; }
inline void analogWrite(uint8_t, int) {}
inline int analogRead(uint8_t) { return 0; }

inline long map(long x, long in_min, long in_max, long out_min, long out_max)
{
    if (in_max == in_min) return out_min;
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

template <class T, class L, class H>
inline T constrain(T v, L lo, H hi)
{
    return v < (T)lo ? (T)lo : (v > (T)hi ? (T)hi : v);
}

inline long random(long howbig) { return howbig <= 0 ? 0 : (long)(::rand() % howbig); }
inline long random(long howsmall, long howbig)
{
    return howbig <= howsmall ? howsmall : howsmall + random(howbig - howsmall);
}
inline void randomSeed(unsigned long seed) { ::srand((unsigned)seed); }

template <class T, class L>
inline auto min(const T &a, const L &b) -> decltype((b < a) ? b : a)
{
    return (b < a) ? b : a;
}
template <class T, class L>
inline auto max(const T &a, const L &b) -> decltype((a < b) ? b : a)
{
    return (a < b) ? b : a;
}

class IPAddress {
public:
    IPAddress() { o_[0] = o_[1] = o_[2] = o_[3] = 0; }
    IPAddress(uint8_t a, uint8_t b, uint8_t c, uint8_t d)
    {
        o_[0] = a; o_[1] = b; o_[2] = c; o_[3] = d;
    }
    uint8_t operator[](int i) const { return o_[i & 3]; }
    uint8_t &operator[](int i) { return o_[i & 3]; }
private:
    uint8_t o_[4];
};

class Print {
public:
    virtual ~Print() = default;
    virtual size_t write(uint8_t c) = 0;
    virtual size_t write(const uint8_t *buf, size_t size)
    {
        size_t n = 0;
        for (size_t i = 0; i < size; ++i) n += write(buf[i]);
        return n;
    }
    size_t write(const char *s)
    {
        return s ? write(reinterpret_cast<const uint8_t *>(s), std::strlen(s)) : 0;
    }
    size_t print(const char *s) { return write(s); }
    size_t print(char c) { return write(static_cast<uint8_t>(c)); }
    size_t print(int v) { return printf("%d", v); }
    size_t print(unsigned int v) { return printf("%u", v); }
    size_t print(long v) { return printf("%ld", v); }
    size_t print(unsigned long v) { return printf("%lu", v); }
    size_t print(double v, int digits = 2) { return printf("%.*f", digits, v); }
    size_t println() { return write("\n"); }
    template <class T>
    size_t println(T v) { size_t n = print(v); return n + println(); }
    size_t println(double v, int digits) { size_t n = print(v, digits); return n + println(); }
    size_t printf(const char *fmt, ...)
    {
        char buf[512];
        va_list ap;
        va_start(ap, fmt);
        int n = std::vsnprintf(buf, sizeof(buf), fmt, ap);
        va_end(ap);
        if (n <= 0) return 0;
        size_t len = (size_t)n < sizeof(buf) ? (size_t)n : sizeof(buf) - 1;
        return write(reinterpret_cast<const uint8_t *>(buf), len);
    }
};

class Stream : public Print {
public:
    virtual int available() { return 0; }
    virtual int read() { return -1; }
    virtual int peek() { return -1; }
    virtual void flush() {}
};

class _SimMcuSerial : public Stream {
public:
    void begin(unsigned long) {}
    void setRxBufferSize(size_t) {}
    operator bool() const { return true; }
    size_t write(uint8_t c) override
    {
        std::fputc(c, stdout);
        if (c == '\n') std::fflush(stdout);
        return 1;
    }
    size_t write(const uint8_t *buf, size_t size) override
    {
        size_t n = std::fwrite(buf, 1, size, stdout);
        std::fflush(stdout);
        return n;
    }
    void flush() override { std::fflush(stdout); }
};

extern _SimMcuSerial Serial;
extern _SimMcuSerial Serial1;

#endif  // SIM_MCU_ARDUINO_H
