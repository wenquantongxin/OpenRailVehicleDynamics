#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <set>
#include <stdexcept>
#include <variant>
#include <vector>

#include "orvd/configuration/load_track_geometry.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"

namespace {

void AddProbes(const auto& profile, double station, std::set<double>& probes) {
    std::vector<double> ends;
    for (const auto& segment : profile.segments) {
        const double length =
            std::visit([](const auto& row) { return row.length_meters; }, segment);
        probes.insert(station + length / 2);
        station += length;
        probes.insert(station);
        ends.push_back(station);
    }
    for (const auto& window : profile.seam_transitions) {
        const double middle = ends.at(window.preceding_segment_index);
        const double half = window.window_length_meters / 2;
        for (const double edge : {middle - half, middle + half}) {
            probes.insert(std::nextafter(edge, edge - 1));
            probes.insert(edge);
            probes.insert(std::nextafter(edge, edge + 1));
        }
        probes.insert(middle + half / 2);
    }
}

auto Sample(const orvd::track_geometry::TrackGeometry& line, double station) {
    std::vector<std::uint64_t> bits;
    const auto add = [&](double x) { bits.push_back(std::bit_cast<std::uint64_t>(x)); };
    const auto frame = line.EvaluateTrackFrame(station);
    for (double x : frame.pose().origin_in_inertial_meters()) {
        add(x);
    }
    for (double x : frame.pose().rotation_inertial_from_track().reshaped()) {
        add(x);
    }
    for (double x : frame.centerline_derivative_in_inertial_meters_per_meter()) {
        add(x);
    }
    for (double x : frame.track_frame_rotation_rate_in_inertial_radians_per_meter()) {
        add(x);
    }
    add(line.CurvatureRadiansPerMeter(station));
    add(line.SuperelevationMeters(station));
    add(line.CenterlineUpwardGrade(station));
    return bits;
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 4) {
        return 2;
    }
    const auto project = orvd::vehicle_project::ReadVehicleProjectFile({argv[1], argv[2]});
    const auto& record = project.track.value().geometry;
    const auto edited = orvd::configuration::BuildTrackGeometry(record);
    const auto library = orvd::configuration::LoadTrackGeometryFromJsonFile(argv[3]);
    const double start = record.start_track_station_meters;
    std::set<double> probes{start - 5, start, library.end_track_station_meters() + 5};
    AddProbes(record.curvature_profile, start, probes);
    AddProbes(record.vertical_profile, start, probes);
    AddProbes(record.superelevation_profile, start, probes);
    for (double station : probes) {
        if (Sample(edited, station) != Sample(library, station)) {
            std::cerr << argv[2] << ": geometry differs at " << station << '\n';
            return 1;
        }
    }
    std::cout << argv[2] << ": " << probes.size() << " stations equal bit for bit\n";
}
