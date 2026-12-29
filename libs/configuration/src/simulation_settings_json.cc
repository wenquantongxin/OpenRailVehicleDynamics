#include "simulation_settings_json.h"

#include <format>
#include <utility>
#include <vector>

#include "integration_parameter_fields.h"
#include "orvd/configuration/integration_method_report.h"

namespace orvd::configuration {
namespace {
using namespace strict_json;
using namespace internal::newton_fields;

template <class Integer>
Integer ReadInteger(const Json& value, const std::string& path) {
    if (value.is_number_unsigned()) {
        const auto number = value.get<std::uint64_t>();
        if (std::in_range<Integer>(number))
            return static_cast<Integer>(number);
    } else if (value.is_number_integer()) {
        const auto number = value.get<std::int64_t>();
        if (std::in_range<Integer>(number))
            return static_cast<Integer>(number);
    }
    ThrowExpected(path, "a representable integer");
}

void DecodeOptionalNumbers(const Json& object, const std::string& path, auto& record,
                           const auto& fields, std::vector<std::string_view> keys = {}) {
    for (const auto& field : fields) {
        if (const auto value = object.find(field.name); value != object.end()) {
            keys.push_back(field.name);
            record.*field.member = RequireFiniteNumber(*value, path + "." + field.name);
        }
    }
    RequireExactKeys(object, path, keys);
}

// Drafts keep every stated value. A run reports only the families in its state layout.
void VisitIntegrationMethodFields(const IntegrationParameters& parameters,
                                  const detail::IntegrationParameterSink& write,
                                  const IntegrationStateFamilies* states = nullptr) {
    write({"maximum_internal_steps_per_advance"},
          static_cast<std::uint64_t>(parameters.maximum_internal_steps_per_advance));
    std::visit([&](const auto& method) {
        if constexpr (requires { method.relative_tolerance; }) {
            if (internal::IsBdf(method.method))
                write({internal::kJacobianIncrementRule.name},
                      internal::JacobianIncrementRuleWord(method.jacobian_increment_rule));
            write({internal::kRelativeTolerance.name}, method.relative_tolerance);
            for (const auto& field : internal::kAbsoluteTolerances) {
                if (states && !field.applies(*states)) continue;
                if (const auto value = method.*field.member) write({field.name}, *value);
            }
        } else {
            write({"step_size_nanoseconds"}, method.step_size_nanoseconds);
            if constexpr (requires { method.newton; }) {
                write({"newton", kMaximumIterations.name}, method.newton.maximum_iterations);
                VisitFamilies([&](const auto& family, const auto& fields) {
                    if (states && !family.applies(*states)) return;
                    for (const auto& [name, member] : fields) {
                        if (const auto value = (method.newton.*family.member).*member)
                            write({"newton", "scales", family.name, name}, *value);
                    }
                });
            }
        }
    }, parameters.method);
}

}  // namespace

namespace internal {

IntegrationParameters DecodeIntegrationParameters(const Json& object, const std::string& path) {
    RequireObject(object, path);
    if (!object.contains("method"))
        ThrowExpected(path + ".method", "present");
    const auto word = RequireString(object.at("method"), path + ".method");
    const bool newmark = word == integrators::method_words::kNewmark;
    const bool zhai = word == integrators::method_words::kZhai;
    IntegrationParameters result{};
    bool bdf = false;
    if (!newmark && !zhai) {
        auto& method = std::get<OdeIntegrationParameters>(result.method);
        try {
            method.method = OdeMethodFromWord(word);
        } catch (const std::invalid_argument& error) {
            throw std::invalid_argument(path + ".method: " + error.what());
        }
        bdf = IsBdf(method.method);
    }
    const auto* name = kJacobianIncrementRule.name;
    const auto entry = object.find(name);
    if (!bdf && entry != object.end())
        throw std::invalid_argument(std::format(
            "{}.{} is only allowed with '{}' or '{}'", path, name,
            integrators::method_words::kCvodeBdf2, integrators::method_words::kCvodeBdf5));
    if (newmark || zhai) {
        if (newmark)
            RequireExactKeys(object, path,
                             {"method", "step_size_nanoseconds", "newton",
                              "maximum_internal_steps_per_advance"});
        else
            RequireExactKeys(
                object, path,
                {"method", "step_size_nanoseconds", "maximum_internal_steps_per_advance"});
        const auto step = ReadInteger<std::uint64_t>(object.at("step_size_nanoseconds"),
                                                     path + ".step_size_nanoseconds");
        if (zhai) {
            result.method = ZhaiIntegrationParameters{step};
        } else {
            auto& method = result.method.emplace<NewmarkIntegrationParameters>();
            method.step_size_nanoseconds = step;
            const auto& newton = object.at("newton");
            const auto newton_path = path + ".newton";
            RequireExactKeys(newton, newton_path, {kMaximumIterations.name, "scales"});
            method.newton.maximum_iterations = ReadInteger<int>(
                newton.at(kMaximumIterations.name), newton_path + "." + kMaximumIterations.name);
            const auto& scales = newton.at("scales");
            std::vector<std::string_view> keys;
            VisitFamilies([&](const auto& family, const auto& fields) {
                if (const auto group = scales.find(family.name); group != scales.end()) {
                    keys.push_back(family.name);
                    DecodeOptionalNumbers(*group, newton_path + ".scales." + family.name,
                                          method.newton.*family.member, fields);
                }
            });
            RequireExactKeys(scales, newton_path + ".scales", keys);
        }
    } else {
        auto& method = std::get<OdeIntegrationParameters>(result.method);
        std::vector<std::string_view> keys{
            "method", "maximum_internal_steps_per_advance", kRelativeTolerance.name};
        if (bdf) {
            const auto* rule =
                entry == object.end() ? nullptr : entry->get_ptr<const std::string*>();
            method.jacobian_increment_rule =
                JacobianIncrementRuleFromWord(rule ? *rule : std::string_view{}, path + "." + name);
            keys.push_back(name);
        }
        DecodeOptionalNumbers(object, path, method, kAbsoluteTolerances, std::move(keys));
        method.relative_tolerance = RequireFiniteNumber(object.at(kRelativeTolerance.name),
                                                       path + "." + kRelativeTolerance.name);
    }
    result.maximum_internal_steps_per_advance =
        ReadInteger<std::size_t>(object.at("maximum_internal_steps_per_advance"),
                                 path + ".maximum_internal_steps_per_advance");
    return result;
}

Json EncodeIntegrationParameters(const IntegrationParameters& parameters) {
    Json object{{"method", IntegrationMethodWord(parameters.method)}};
    if (std::holds_alternative<NewmarkIntegrationParameters>(parameters.method))
        object["newton"]["scales"] = Json::object();
    VisitIntegrationMethodFields(parameters, detail::FieldsInIntegrationRecord(object));
    return object;
}

Json EncodeSimulationSettings(const SimulationSettings& settings, const std::string& path) {
    Json result{{"duration_nanoseconds", settings.duration_nanoseconds},
                {"sample_period_nanoseconds", settings.sample_period_nanoseconds},
                {"frame_period_nanoseconds", settings.frame_period_nanoseconds},
                {"core_count", settings.core_count},
                {"integration", EncodeIntegrationParameters(settings.integration)}};
    RequireFiniteJsonNumbers(result, path);
    return result;
}

SimulationSettings DecodeSimulationSettings(const Json& object, const std::string& path) {
    RequireExactKeys(object, path,
                     {"duration_nanoseconds", "sample_period_nanoseconds",
                      "frame_period_nanoseconds", "core_count", "integration"});
    const auto& cores = object.at("core_count");
    if (!cores.is_number_unsigned() || cores.get<std::uint64_t>() == 0)
        ThrowExpected(path + ".core_count", "a positive integer");
    return {ReadInteger<std::int64_t>(object.at("duration_nanoseconds"),
                                      path + ".duration_nanoseconds"),
            ReadInteger<std::int64_t>(object.at("sample_period_nanoseconds"),
                                      path + ".sample_period_nanoseconds"),
            ReadInteger<std::int64_t>(object.at("frame_period_nanoseconds"),
                                      path + ".frame_period_nanoseconds"),
            cores.get<std::uint64_t>(),
            DecodeIntegrationParameters(object.at("integration"), path + ".integration")};
}

}  // namespace internal

void detail::VisitIntegrationMethodReport(const IntegrationParameters& parameters,
                                          const IntegrationParameterSink& write,
                                          const IntegrationStateFamilies& states) {
    VisitIntegrationMethodFields(parameters, write, &states);
    write({"integrator_recipe_identifier"}, IntegrationMethodWord(parameters.method));
    std::visit([&](const auto& method) {
        if constexpr (requires { method.step_size_nanoseconds; }) {
            write({"step_size_seconds"}, IntegrationStepSeconds(method.step_size_nanoseconds));
        } else if (internal::IsBdf(method.method)) {
            write({"maximum_bdf_order"}, method.method == OdeIntegrationMethod::kCvodeBdf2 ? 2 : 5);
        }
    }, parameters.method);
}

SimulationSettings ReadSimulationSettings(const std::filesystem::path& path) {
    return internal::DecodeSimulationSettings(
        ParseStrictJson(ReadWholeFile(path, "simulation settings")), "$");
}

IntegrationParameters ReadIntegrationConfiguration(const std::filesystem::path& path) {
    return internal::DecodeIntegrationParameters(
        ParseStrictJson(ReadWholeFile(path, "integration configuration")), "$");
}

void WriteIntegrationConfiguration(const std::filesystem::path& path,
                                   const IntegrationParameters& parameters) {
    const auto object = internal::EncodeIntegrationParameters(parameters);
    RequireFiniteJsonNumbers(object, "$");
    WriteJsonFile(path, object, 2);
}

}  // namespace orvd::configuration
