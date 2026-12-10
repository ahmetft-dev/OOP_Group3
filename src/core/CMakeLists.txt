add_library(aerogrid_core STATIC
    SimEntity.cpp
    Battery.cpp
    GpsSensor.cpp
    CommTransceiver.cpp
    FlightBehavior.cpp
    UAVState.cpp
    UAV.cpp
    ReconUAV.cpp
    CargoUAV.cpp
    RelayUAV.cpp
    SimulationEngine.cpp
)

target_link_libraries(aerogrid_core
    PUBLIC aerogrid_types
)
