#pragma once

#include "fleetModel.hpp"
#include <string>
#include <vector>

struct Warehouse {
    std::vector<Station> stations;
    std::vector<SpawnPoint> spawnPoints;
    std::vector<std::size_t> pickupStations;
    std::vector<std::size_t> dropoffStations;
    std::vector<ChargingDock> docks;
};

[[nodiscard]] Warehouse loadWarehouse(const std::string& path);
