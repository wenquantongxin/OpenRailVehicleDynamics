#include "orvd/contact_rs/contact_rs_field_tables.h"

#include <cstddef>
#include <fstream>
#include <iomanip>
#include <limits>

#include "orvd/contact_rs/contact_rs_solver.h"

namespace orvd::contact_rs {
namespace {

constexpr char kPatchKeyColumns[] = "sample_index\tinterface_name\tpatch_ordinal";

// A table whose failures throw, with numbers written to the last bit.
std::ofstream Open(const std::filesystem::path& path, std::ios::openmode mode) {
    std::ofstream output;
    output.exceptions(std::ios::failbit | std::ios::badbit);
    output.open(path, mode);
    output << std::setprecision(std::numeric_limits<double>::max_digits10);
    return output;
}

}  // namespace

ContactRsFieldTables::ContactRsFieldTables(const std::filesystem::path& directory)
    : grids_(directory / "contact_rs_patch_field_grids.tsv"),
      fields_(directory / "contact_rs_patch_fields.tsv") {
    auto grids = Open(grids_, std::ios::out);
    grids << kPatchKeyColumns
          << "\tgrid_count_longitudinal\tgrid_count_lateral"
             "\tgrid_first_center_longitudinal_meters\tgrid_first_center_lateral_meters"
             "\tgrid_step_longitudinal_meters\tgrid_step_lateral_meters";
    for (const char* axis : {"x", "y", "z"}) {
        for (const char* component : {"x", "y", "z"}) {
            grids << "\tcontact_frame_" << axis << "_axis_in_carrier_track_frame_" << component;
        }
    }
    grids << '\n';
    grids.close();
    auto fields = Open(fields_, std::ios::out);
    fields << kPatchKeyColumns
           << "\telement_index_longitudinal\telement_index_lateral"
              "\telement_center_longitudinal_meters\telement_center_lateral_meters"
              "\tnormal_pressure_pascals\tlongitudinal_traction_on_wheel_pascals"
              "\tlateral_traction_on_wheel_pascals\tstate\n";
    fields.close();
}

void ContactRsFieldTables::Append(std::uint64_t sample_index, std::string_view interface_name,
                                  const wheel_rail_contact::WheelContactDetail& detail) const {
    const auto& patches = static_cast<const ContactRsFields&>(detail).patches;
    auto grids = Open(grids_, std::ios::app);
    auto fields = Open(fields_, std::ios::app);
    for (std::size_t patch = 0; patch < patches.size(); ++patch) {
        const ContactRsPatchField& field = patches[patch];
        grids << sample_index << '\t' << interface_name << '\t' << patch << '\t'
              << field.longitudinal_count << '\t' << field.lateral_count << '\t'
              << field.first_longitudinal_meters << '\t' << field.first_lateral_meters << '\t'
              << field.longitudinal_step_meters << '\t' << field.lateral_step_meters;
        for (Eigen::Index axis = 0; axis < 3; ++axis) {
            for (Eigen::Index component = 0; component < 3; ++component) {
                grids << '\t' << field.rotation_track_from_contact(component, axis);
            }
        }
        grids << '\n';
        for (std::size_t iy = 0; iy < field.lateral_count; ++iy) {
            for (std::size_t ix = 0; ix < field.longitudinal_count; ++ix) {
                const std::size_t element = ix + field.longitudinal_count * iy;
                if (field.state[element] == 0) continue;
                fields << sample_index << '\t' << interface_name << '\t' << patch << '\t' << ix
                       << '\t' << iy << '\t'
                       << field.first_longitudinal_meters +
                              static_cast<double>(ix) * field.longitudinal_step_meters
                       << '\t'
                       << field.first_lateral_meters +
                              static_cast<double>(iy) * field.lateral_step_meters
                       << '\t' << field.normal_pressure_pascals[element] << '\t'
                       << field.longitudinal_traction_pascals[element] << '\t'
                       << field.lateral_traction_pascals[element] << '\t'
                       << (field.state[element] == 1 ? "adhesion" : "slip") << '\n';
            }
        }
    }
    grids.close();
    fields.close();
}

}  // namespace orvd::contact_rs
