#pragma once

#include <cstdint>
#include <filesystem>
#include <string_view>

#include "orvd/wheel_rail_contact/wheel_rail_contact_solver.h"

// The fields that CONTACT-rs kept of wheels, as two tables of a result
// directory. Both name a patch as the result's patch table does: by sample,
// interface and patch ordinal.
//
//   contact_rs_patch_field_grids.tsv  a row for each loaded patch: its grid, and
//       the axes of its contact frame in the carrier track frame. The frame has
//       its origin at the patch's contact point, x along the rail and z into the
//       rail.
//   contact_rs_patch_fields.tsv  a row for each element in contact: its place on
//       the grid and in the contact frame, the normal pressure, the tangential
//       tractions of the rail on the wheel, and whether it adheres or slips.
//
// Over an element the rail acts on the wheel with (longitudinal traction,
// lateral traction, -normal pressure) times the product of the grid steps.

namespace orvd::contact_rs {

class ContactRsFieldTables {
  public:
    // Starts both tables in the directory.
    explicit ContactRsFieldTables(const std::filesystem::path& directory);

    // Appends what the solver kept of one wheel at one sample: the detail of a
    // solver made by MakeContactRsSolver. Both files are closed when it returns.
    void Append(std::uint64_t sample_index, std::string_view interface_name,
                const wheel_rail_contact::WheelContactDetail& detail) const;

  private:
    std::filesystem::path grids_;
    std::filesystem::path fields_;
};

}  // namespace orvd::contact_rs
