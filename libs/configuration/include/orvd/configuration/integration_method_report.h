#pragma once

#include <functional>
#include <initializer_list>

#include "orvd/configuration/simulation_settings.h"

namespace orvd::system_assembly {
struct SystemInternalStateLayout;
}

namespace orvd::configuration {

namespace detail {
using IntegrationParameterScalar = std::variant<double, std::uint64_t, int, std::string_view>;
using IntegrationParameterSink = std::function<void(std::initializer_list<std::string_view>,
                                                    IntegrationParameterScalar)>;
void VisitIntegrationMethodReport(const IntegrationParameters& parameters,
                                  const IntegrationParameterSink& write,
                                  const system_assembly::SystemInternalStateLayout& states);

template <class Report>
auto FieldsInIntegrationRecord(Report& report) {
    return [&report](std::initializer_list<std::string_view> names,
                     IntegrationParameterScalar value) {
        auto* field = &report;
        for (const auto name : names)
            field = &(*field)[name];
        std::visit([&](auto scalar) { *field = scalar; }, value);
    };
}
}  // namespace detail

// Adds the resolved method's named scalar fields (including nested Newton scales)
// to a run report. The caller owns the destination and its output format.
template <class Report>
void EncodeIntegrationMethodReport(Report& report, const IntegrationParameters& parameters,
                                   const system_assembly::SystemInternalStateLayout& states) {
    detail::VisitIntegrationMethodReport(parameters, detail::FieldsInIntegrationRecord(report), states);
}

}  // namespace orvd::configuration
