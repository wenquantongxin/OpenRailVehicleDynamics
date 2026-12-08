#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "vehicle_definition_json_reading_and_writing.h"

namespace {

double Number(const std::string& token, const std::string& field) {
    std::istringstream input(token);
    double value{};
    if (!(input >> value) || !input.eof() || !std::isfinite(value))
        throw std::invalid_argument(field + " requires a finite number, got '" + token + "'");
    return value;
}

orvd::tyre_road_contact::Fe253Parameters ReadParameters(const char* input, double relaxation_length) {
    std::ifstream file(input);
    if (!file) throw std::runtime_error(std::string("cannot open ") + input);

    // Each TYDEX row has a key, a description, a unit and the numeric value last.
    struct Entry { std::string unit, value; };
    std::map<std::string, Entry> values;
    bool in_parameters = false;
    for (std::string line; std::getline(file, line);) {
        std::istringstream fields(line.substr(0, line.find('!')));
        std::string key;
        if (!(fields >> key)) continue;
        if (key.starts_with("**")) {
            if (in_parameters) break;
            in_parameters = key == "**MODELPARAMETERS";
        } else if (in_parameters) {
            Entry entry;
            for (std::string word; fields >> word;) {
                entry.unit = std::move(entry.value);
                entry.value = std::move(word);
            }
            if (!values.emplace(key, std::move(entry)).second)
                throw std::invalid_argument("duplicate TDX parameter '" + key + "'");
        }
    }
    const auto read = [&](const char* key, std::string_view unit) {
        const auto it = values.find(key);
        if (it == values.end())
            throw std::invalid_argument(std::string("missing TDX parameter '") + key + "'");
        if (it->second.unit != unit)
            throw std::invalid_argument(std::string(key) + " requires unit '" + std::string(unit) +
                                        "', got '" + it->second.unit + "'");
        return Number(it->second.value, key);
    };
    return {.free_radius_meters = read("ovalldia", "m") / 2.0,
            .vertical_stiffness_newtons_per_meter = read("cz", "N/m"),
            .vertical_damping_newton_seconds_per_meter = read("dz", "Ns/m"),
            .nominal_load_newtons = read("F_z0", "N"),
            .nominal_friction = read("mu_0", "-"),
            .longitudinal_slip_stiffness_newtons = read("C_sigx0", "N"),
            .lateral_slip_stiffness_newtons = read("C_sigy0", "N"),
            .lateral_stiffness_load_slope = read("dC_sigy0", "-"),
            .sliding_slip = read("sig_sly", "-"),
            .sliding_force_newtons = read("F_sly", "N"),
            .asymptotic_force_newtons = read("F_infy", "N"),
            .inflation_pressure_kilopascals = read("inflpres", "kPa"),
            .nominal_width_meters = read("nomwidth", "m"),
            .relaxation_length_meters = relaxation_length,
            .rolling_resistance_coefficient = read("crr", "-"),
            .effective_radius_coefficient = read("fkrr", "-"),
            .lateral_stiffness_newtons_per_meter = read("cy", "N/m")};
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 4) {
        std::fputs("usage: convert_tdx <input.tdx> <relaxation_length_meters> <output.json>\n", stderr);
        return 2;
    }
    try {
        const auto tyre = ReadParameters(argv[1], Number(argv[2], "relaxation_length_meters"));
        orvd::configuration::strict_json::WriteJsonFile(
            argv[3], orvd::configuration::internal::EncodeFe253Parameters(tyre), 2);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "tyre conversion failed: %s\n", error.what());
        return 1;
    }
}
