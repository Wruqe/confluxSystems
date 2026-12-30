#include "warehouse.hpp"

#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

namespace {
StationKind parseStationKind(const std::string& kind) {
    if (kind == "pickup")
        return StationKind::Pickup;
    if (kind == "shipping")
        return StationKind::Shipping;
    if (kind == "charger")
        return StationKind::Charger;
    if (kind == "packing")
        return StationKind::Packing;
    if (kind == "sorting")
        return StationKind::Sorting;
    if (kind == "dropoff")
        return StationKind::Dropoff;
    throw std::runtime_error("Unknown station kind: " + kind);
}

Position position(const nlohmann::json& entry) {
    return {entry.at("x").get<double>(), entry.at("y").get<double>()};
}
} // namespace

Warehouse loadWarehouse(const std::string& path) {
    std::ifstream file(path);
    if (!file)
        throw std::runtime_error("Could not open: " + path);

    const auto layout = nlohmann::json::parse(file);
    using Array = nlohmann::json::array_t;
    const auto& stations = layout.at("stations").get_ref<const Array&>();
    const auto& spawns = layout.at("spawn_points").get_ref<const Array&>();

    Warehouse warehouse;
    warehouse.stations.reserve(stations.size());
    for (const auto& entry : stations) {
        const auto index = warehouse.stations.size();
        const auto kind = parseStationKind(entry.at("kind").get<std::string>());
        const auto pos = position(entry);
        warehouse.stations.push_back(
            {entry.at("id").get<std::string>(), pos, entry.at("yaw").get<double>(), kind});
        switch (kind) {
        case StationKind::Pickup:
            warehouse.pickupStations.push_back(index);
            break;
        case StationKind::Shipping:
        case StationKind::Dropoff:
            warehouse.dropoffStations.push_back(index);
            break;
        case StationKind::Charger:
            warehouse.docks.push_back({pos, std::nullopt});
            break;
        case StationKind::Packing:
        case StationKind::Sorting:
            break;
        }
    }
    warehouse.spawnPoints.reserve(spawns.size());
    for (const auto& entry : spawns) {
        warehouse.spawnPoints.push_back(
            {entry.at("id").get<std::string>(), position(entry), entry.at("yaw").get<double>()});
    }
    return warehouse;
}
