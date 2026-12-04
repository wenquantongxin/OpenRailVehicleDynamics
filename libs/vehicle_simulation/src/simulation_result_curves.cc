#include "orvd/vehicle_simulation/simulation_result_curves.h"

#include <algorithm>
#include <array>
#include <fstream>
#include <map>
#include <stdexcept>
#include <utility>

#include <nlohmann/json.hpp>

#include "result_table_index.h"
#include "simulation_result_columns.h"

namespace orvd::vehicle_simulation {
namespace {

using Json = nlohmann::json;
using NamedChannels = std::map<std::string, ResultCurveChannel, std::less<>>;

std::string ReferenceFrame(ResultColumnFrame frame, const Json& observations) {
    switch (frame) {
        case ResultColumnFrame::kScalar: return {};
        case ResultColumnFrame::kWorld: return observations.at("reference_frame").get<std::string>();
        case ResultColumnFrame::kTrack: return "track_T";
        case ResultColumnFrame::kCarrierTrack: return observations.at("force_frame").get<std::string>();
        case ResultColumnFrame::kContact: return "contact";
    }
    std::unreachable();
}

ResultCurveChannel PhysicalQuantity(std::string object, const ResultColumn& quantity,
                                    const Json& observations, std::string column,
                                    std::optional<int> patch = std::nullopt) {
    return {std::move(object), quantity.name, quantity.unit, ReferenceFrame(quantity.frame, observations),
            std::move(column), patch};
}

NamedChannels ObservationChannels(const Json& observations, const std::vector<std::string>& header) {
    NamedChannels channels;
    const auto describe = [&](const std::string& owner, std::span<const ResultColumn> quantities,
                              const Json* column_names = nullptr) {
        for (const auto& quantity : quantities) {
            const std::string column = column_names ? column_names->at(quantity.metadata_key).get<std::string>()
                                                    : owner + '.' + quantity.name;
            channels.emplace(column, PhysicalQuantity(owner, quantity, observations, column));
        }
    };
    if (observations.contains("body_names")) {
        for (const std::string& body : observations.at("body_names").get<std::vector<std::string>>())
            describe(body, kWorldBodyColumns);
    }
    if (observations.contains("carriers")) {
        for (const auto& carrier : observations.at("carriers"))
            describe(carrier.at("name"), kBodyTrackColumns, &carrier);
        for (const auto& interface : observations.at("interfaces")) {
            const auto name = interface.at("name").get<std::string>();
            describe(name, kContactInterfaceColumns, &interface);
            describe(name, kContactForceColumns, &interface.at("force_columns"));
            describe(name, kPrimaryPatchColumns);
        }
        // Representative bodies share the track quantities. Only the header
        // names them, and a body's own name may include instance separators.
        for (const auto& column : header) {
            const auto dot = column.rfind('.');
            if (dot == std::string::npos || channels.contains(column)) continue;
            const auto quantity_name = std::string_view(column).substr(dot + 1);
            const auto* quantity = std::ranges::find(kBodyTrackColumns, quantity_name, &ResultColumn::name);
            if (quantity != std::end(kBodyTrackColumns))
                channels.emplace(column, PhysicalQuantity(column.substr(0, dot), *quantity, observations, column));
        }
    }
    return channels;
}

NamedChannels StateChannels(const Json& layout) {
    NamedChannels channels;
    constexpr std::array axes{"x", "y", "z"};
    constexpr std::array angles{"roll", "pitch", "yaw"};
    const auto velocity_start = layout.at("physical_velocities").at("start").get<int>();
    for (const auto& block : layout.at("coordinate_blocks")) {
        const auto owner = block.at("owner").get<std::string>();
        const auto add = [&](const char* prefix, int index, std::string quantity,
                             const std::string& unit, const std::string& frame) {
            const auto column = prefix + std::to_string(index);
            channels.emplace(column, ResultCurveChannel{owner, std::move(quantity), unit, frame, column, std::nullopt});
        };
        const auto& family = block.at("family");
        if (family == "force") {
            add(kInternalStateColumnPrefix, block.at("internal_state_start"), "internal_force", block.at("unit"), "");
            continue;
        }
        const auto velocity_kind = block.at("physical_velocity_kind").get<std::string>();
        const auto velocity_frame = block.at("physical_velocity_expression_frame").get<std::string>();
        const auto start = block.at("physical_velocity_start").get<int>() - velocity_start;
        const auto velocities = block.at("physical_velocity_size").get<int>();
        const bool quaternion = family == "quaternion";
        // The four stored quaternion components correspond to three angular velocities.
        const auto velocity_unit = quaternion ? "rad/s" : block.at("coordinate_velocity_unit").get<std::string>();
        for (int component = 0; component < velocities; ++component) {
            const auto quantity = velocities == 1 ? velocity_kind : velocity_kind + '_' + axes.at(component);
            add(kVelocityColumnPrefix, start + component, quantity, velocity_unit, velocity_frame);
        }
        const int position_start = block.at("coordinate_start");
        const int positions = block.at("size");
        const auto position_unit = quaternion ? "1" : block.at("position_unit").get<std::string>();
        const auto position_frame = family == "translation"
            ? block.at("position_expression_frame").get<std::string>() : velocity_frame;
        for (int component = 0; component < positions; ++component) {
            std::string quantity;
            if (quaternion) {
                quantity = std::string("stored_quaternion_") +
                           block.at("quaternion_order").get_ref<const std::string&>().at(component);
            } else if (family == "translation") {
                quantity = std::string("position_") + axes.at(component);
            } else {
                quantity = positions == 1 ? "joint_angle" : angles.at(component);
            }
            add(kPositionColumnPrefix, position_start + component, std::move(quantity),
                position_unit, position_frame);
        }
    }
    return channels;
}

class IndexedCurveTable {
  public:
    IndexedCurveTable(const std::filesystem::path& directory, const std::string& table, const Json& metadata)
        : index(directory / table) {
        const auto& columns = index.columns();
        if (table == kObservationsFile || table == kContinuousStatesFile) {
            auto named = table == kObservationsFile
                ? ObservationChannels(metadata.at("physical_observation_contract"), columns)
                : StateChannels(metadata.at("numerical_execution_contract").at("coordinate_layout"));
            for (std::size_t column = 0; column < columns.size(); ++column) {
                const auto found = named.find(columns[column]);
                if (found != named.end()) {
                    channels.push_back(std::move(found->second));
                    selections.push_back({column, {}});
                }
            }
        } else {
            std::span<const ResultColumn> quantities = kContactPatchColumns;
            if (table == kLinearDampersFile) quantities = kLinearDamperColumns;
            if (table == kHystereticSpringsFile) quantities = kHystereticSpringColumns;
            for (const auto& row : index.row_keys()) {
                for (std::size_t column = 0; column < columns.size(); ++column) {
                    const auto found = std::ranges::find(quantities, columns[column], &ResultColumn::name);
                    if (found != quantities.end()) {
                        channels.push_back(PhysicalQuantity(row.object, *found, metadata.at("physical_observation_contract"),
                                                            columns[column], row.patch_ordinal));
                        selections.push_back({column, row});
                    }
                }
            }
        }
    }

    internal::ResultTableIndex index;
    std::vector<ResultCurveChannel> channels;
    std::vector<internal::ResultColumnSelection> selections;
};

}  // namespace

class SimulationResultCurves::Catalogue {
  public:
    explicit Catalogue(const std::filesystem::path& path) : directory(path) {
        std::ifstream input(directory / "metadata.json");
        if (!input) throw std::runtime_error("could not open result metadata in '" + directory.string() + "'");
        input >> metadata;
        for (const auto* file : {kObservationsFile, kContinuousStatesFile, kContactPatchesFile,
                                 kLinearDampersFile, kHystereticSpringsFile}) {
            if (std::filesystem::exists(directory / file)) {
                tables.emplace_back(file);
                indexed.try_emplace(file);
            }
        }
    }

    IndexedCurveTable& Open(std::string_view table) {
        const std::string name(table);
        auto& entry = indexed.at(name);
        if (!entry) entry.emplace(directory, name, metadata);
        return *entry;
    }

    std::filesystem::path directory;
    Json metadata;
    std::vector<std::string> tables;
    std::map<std::string, std::optional<IndexedCurveTable>> indexed;
};

SimulationResultCurves::SimulationResultCurves(const std::filesystem::path& directory)
    : catalogue_(std::make_unique<Catalogue>(directory)) {}

SimulationResultCurves::~SimulationResultCurves() = default;

std::int64_t SimulationResultCurves::start_time_nanoseconds() const {
    return catalogue_->metadata.at("continuous_state_observation_contract").at("start_time_nanoseconds");
}

std::int64_t SimulationResultCurves::terminal_time_nanoseconds() const {
    return catalogue_->metadata.at("continuous_state_observation_contract").at("terminal_time_nanoseconds");
}

const std::vector<std::string>& SimulationResultCurves::tables() const {
    return catalogue_->tables;
}

const std::vector<ResultCurveChannel>& SimulationResultCurves::channels(std::string_view table) {
    return catalogue_->Open(table).channels;
}

std::vector<SampledResultCurve> SimulationResultCurves::ReadWindow(
    std::string_view table, std::span<const std::size_t> channel_indices,
    std::int64_t start_nanoseconds, std::int64_t end_nanoseconds, std::size_t pixel_width) {
    if (start_nanoseconds > end_nanoseconds || pixel_width == 0)
        throw std::invalid_argument("result curve window requires ordered times and a positive pixel width");
    const auto& opened = catalogue_->Open(table);
    std::vector<internal::ResultColumnSelection> selections;
    for (const auto channel : channel_indices) selections.push_back(opened.selections.at(channel));
    return opened.index.ReadWindow(selections, start_nanoseconds, end_nanoseconds, pixel_width);
}

}  // namespace orvd::vehicle_simulation
