// Arduino runtime entry point for Sim MCU (PlatformIO `platform = native`).
// Define -DSIM_MCU_NO_MAIN if your project provides its own main().
#include <Arduino.h>
#include <csignal>
#include <cstdlib>

_SimMcuSerial Serial;
_SimMcuSerial Serial1;

#ifndef SIM_MCU_NO_MAIN
void setup();
void loop();

static volatile sig_atomic_t g_sim_mcu_stop = 0;
static void _sim_mcu_sig_handler(int)
{
    g_sim_mcu_stop = 1;
    _exit(0);
}

int main()
{
    std::signal(SIGINT, _sim_mcu_sig_handler);
    std::signal(SIGTERM, _sim_mcu_sig_handler);
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    ::setenv("RMW_IMPLEMENTATION", "rmw_microxrcedds", 1);

    setup();
    while (!g_sim_mcu_stop) {
        unsigned long t0 = micros();
        loop();
        // Avoid 100% CPU busy-spin if loop() is empty or non-blocking.
        if (micros() - t0 < 1000UL) {
            delay(1);
        }
    }
    return 0;
}
#endif  // SIM_MCU_NO_MAIN
