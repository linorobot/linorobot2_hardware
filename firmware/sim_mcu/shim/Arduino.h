#ifndef SIM_MCU_ARDUINO_H
#define SIM_MCU_ARDUINO_H

#include <arpa/inet.h>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unistd.h>

#ifndef HIGH
#define HIGH 1
#endif
#ifndef LOW
#define LOW 0
#endif
#ifndef INPUT
#define INPUT 0
#endif
#ifndef OUTPUT
#define OUTPUT 1
#endif
#ifndef INPUT_PULLUP
#define INPUT_PULLUP 2
#endif
#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif
#ifndef PI
#define PI 3.14159265358979323846
#endif

typedef uint8_t byte;
typedef bool boolean;

template <typename T, typename U, typename V>
inline T constrain(T amt, U low, V high)
{
    return (amt < (T)low) ? (T)low : ((amt > (T)high) ? (T)high : amt);
}

inline unsigned long millis()
{
    static const auto t0 = std::chrono::steady_clock::now();
    auto now = std::chrono::steady_clock::now();
    return (unsigned long)std::chrono::duration_cast<std::chrono::milliseconds>(now - t0).count();
}

inline unsigned long micros()
{
    static const auto t0 = std::chrono::steady_clock::now();
    auto now = std::chrono::steady_clock::now();
    return (unsigned long)std::chrono::duration_cast<std::chrono::microseconds>(now - t0).count();
}

inline void delay(unsigned long ms) { ::usleep((useconds_t)(ms * 1000UL)); }
inline void delayMicroseconds(unsigned int us) { ::usleep((useconds_t)us); }
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int digitalRead(int) { return LOW; }
inline int analogRead(int) { return 0; }
inline void analogWrite(int, int) {}
inline void analogWriteResolution(int) {}
inline void analogWriteFrequency(double) {}

class IPAddress
{
public:
    uint8_t octets[4] = {127, 0, 0, 1};
    IPAddress() = default;
    IPAddress(uint8_t a, uint8_t b, uint8_t c, uint8_t d) { octets[0]=a; octets[1]=b; octets[2]=c; octets[3]=d; }
    bool fromString(const char *s)
    {
        struct in_addr addr{};
        if (!s || ::inet_pton(AF_INET, s, &addr) != 1) return false;
        std::memcpy(octets, &addr.s_addr, 4);
        return true;
    }
    uint32_t asNetworkOrder() const
    {
        uint32_t v = 0;
        std::memcpy(&v, octets, 4);
        return v;
    }
    uint8_t operator[](int i) const { return octets[i & 3]; }
};

class _SimHostSerial
{
public:
    void begin(unsigned long) {}
    void setRxBufferSize(size_t) {}
    void setTxBufferSize(size_t) {}
    void print(const char *s) { if (s) std::fputs(s, stderr); }
    void println(const char *s = "") { std::fprintf(stderr, "%s\n", s ? s : ""); }
    void printf(const char *fmt, ...)
    {
        va_list ap;
        va_start(ap, fmt);
        std::vfprintf(stderr, fmt, ap);
        va_end(ap);
    }
};

extern _SimHostSerial Serial;

#include <Wire.h>

#endif
