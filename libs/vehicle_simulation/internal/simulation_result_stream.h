#pragma once

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

namespace orvd::vehicle_simulation {

[[noreturn]] inline void RejectSimulationResult(std::string detail) {
    throw std::runtime_error("vehicle dynamics qualification: " + detail);
}

inline void CloseResultStream(std::ofstream* stream, const std::filesystem::path& path) {
    stream->flush();
    if (!*stream) {
        RejectSimulationResult("could not flush '" + path.string() + "'");
    }
    stream->close();
    if (!*stream) {
        RejectSimulationResult("could not close '" + path.string() + "'");
    }
}

}  // namespace orvd::vehicle_simulation
