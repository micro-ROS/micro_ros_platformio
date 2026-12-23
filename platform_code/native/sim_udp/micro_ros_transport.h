// Sim MCU UDP4 transport header for PlatformIO `platform = native`.
#ifndef SIM_MCU_TRANSPORT_H
#define SIM_MCU_TRANSPORT_H

#include <Arduino.h>
#include <cstdint>

void set_microros_sim_transports(const char *agent_ip = nullptr, uint16_t agent_port = 0);

// Alias for projects using the sim_mcu_set_udp_transport() helper name.
static inline void sim_mcu_set_udp_transport()
{
    set_microros_sim_transports();
}

// Convenience fallback so unmodified Arduino serial sketches can run on sim_mcu.
static inline void set_microros_serial_transports(Stream &)
{
    set_microros_sim_transports();
}

#endif  // SIM_MCU_TRANSPORT_H
