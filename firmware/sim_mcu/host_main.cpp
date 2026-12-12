#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <env.h>
#include <cstdarg>
#include <csignal>
#include <cstdio>
#include <unistd.h>

_SimHostSerial Serial;
TwoWire Wire;
SPIClass SPI;

void initOta(void) {}
void runOta(void) {}
void initWifis(void) {}
void runWifis(void) {}
bool initEnv() { return false; }
bool envOk() { return false; }
bool envHasHumidity() { return false; }
EnvData readEnv() { return EnvData{false, 0.0f, 0.0f, 0.0f}; }
void syslog(uint16_t /*priority*/, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    std::vfprintf(stderr, fmt, ap);
    std::fputc('\n', stderr);
    va_end(ap);
}

static volatile sig_atomic_t g_running = 1;
static void handle_sig(int) { g_running = 0; }

void setup();
void loop();

int main()
{
    std::signal(SIGINT, handle_sig);
    std::signal(SIGTERM, handle_sig);
    setup();
    while (g_running)
    {
        loop();
        ::usleep(1000);
    }
    return 0;
}
