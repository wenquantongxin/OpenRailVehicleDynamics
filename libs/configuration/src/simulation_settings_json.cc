#include "simulation_settings_json.h"

#include <utility>
#include <vector>

#include "integration_parameter_fields.h"

namespace orvd::configuration {
namespace {
using namespace strict_json;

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

void DecodeNumbers(const Json& object, const std::string& path, auto& record, const auto& fields,
                   std::vector<std::string_view> keys = {}) {
    for (const auto& field : fields)
        keys.push_back(field.name);
    RequireExactKeys(object, path, keys);
    for (const auto& [name, member] : fields)
        record.*member = RequireFiniteNumber(object.at(name), path + "." + std::string(name));
}

Json EncodeNumbers(const auto& record, const auto& fields) {
    Json object = Json::object();
    for (const auto& [name, member] : fields)
        object[name] = record.*member;
    return object;
}

}  // namespace

namespace internal {

IntegrationParameters DecodeIntegrationParameters(const Json& object, const std::string& path) {
    RequireObject(object, path);
    if (!object.contains("method"))
        ThrowExpected(path + ".method", "present");
    const auto word = RequireString(object.at("method"), path + ".method");
    IntegrationParameters result{};
    if (word == "newmark" || word == "zhai") {
        if (word == "newmark")
            RequireExactKeys(object, path,
                             {"method", "step_size_nanoseconds", "newton",
                              "maximum_internal_steps_per_advance"});
        else
            RequireExactKeys(
                object, path,
                {"method", "step_size_nanoseconds", "maximum_internal_steps_per_advance"});
        const auto step = ReadInteger<std::uint64_t>(object.at("step_size_nanoseconds"),
                                                     path + ".step_size_nanoseconds");
        if (word == "zhai") {
            result.method = ZhaiIntegrationParameters{step};
        } else {
            auto& method = result.method.emplace<NewmarkIntegrationParameters>();
            method.step_size_nanoseconds = step;
            const auto& newton = object.at("newton");
            const auto newton_path = path + ".newton";
            RequireExactKeys(newton, newton_path, {"maximum_iterations", "scales"});
            method.newton.maximum_iterations = ReadInteger<int>(
                newton.at("maximum_iterations"), newton_path + ".maximum_iterations");
            const auto& scales = newton.at("scales");
            RequireExactKeys(scales, newton_path + ".scales",
                             {"translation", "angle", "quaternion", "force"});
            for (const auto& [name, member] : kCoordinateFamilies)
                DecodeNumbers(scales.at(name), newton_path + ".scales." + std::string(name),
                              method.newton.*member, kCoordinateScales);
            DecodeNumbers(scales.at("force"), newton_path + ".scales.force", method.newton.force,
                          kForceScales);
        }
    } else {
        auto& method = std::get<OdeIntegrationParameters>(result.method);
        try {
            method.method = OdeMethodFromWord(word);
        } catch (const std::invalid_argument& error) {
            throw std::invalid_argument(path + ".method: " + error.what());
        }
        DecodeNumbers(object, path, method, kOdeTolerances,
                      {"method", "maximum_internal_steps_per_advance"});
    }
    result.maximum_internal_steps_per_advance =
        ReadInteger<std::size_t>(object.at("maximum_internal_steps_per_advance"),
                                 path + ".maximum_internal_steps_per_advance");
    return result;
}

Json EncodeIntegrationParameters(const IntegrationParameters& parameters) {
    auto object = std::visit(
        [](const auto& method) -> Json {
            if constexpr (requires { method.relative_tolerance; }) {
                return EncodeNumbers(method, kOdeTolerances);
            } else {
                Json record{{"step_size_nanoseconds", method.step_size_nanoseconds}};
                if constexpr (requires { method.newton.maximum_iterations; }) {
                    Json scales{{"force", EncodeNumbers(method.newton.force, kForceScales)}};
                    for (const auto& [name, member] : kCoordinateFamilies)
                        scales[name] = EncodeNumbers(method.newton.*member, kCoordinateScales);
                    record["newton"] = {{"maximum_iterations", method.newton.maximum_iterations},
                                        {"scales", std::move(scales)}};
                }
                return record;
            }
        },
        parameters.method);
    object["method"] = IntegrationMethodWord(parameters.method);
    object["maximum_internal_steps_per_advance"] = parameters.maximum_internal_steps_per_advance;
    return object;
}

Json EncodeSimulationSettings(const SimulationSettings& settings) {
    Json result{{"duration_nanoseconds", settings.duration_nanoseconds},
                {"sample_period_nanoseconds", settings.sample_period_nanoseconds},
                {"integration", EncodeIntegrationParameters(settings.integration)}};
    RequireFiniteJsonNumbers(result, "$.simulation");
    return result;
}

SimulationSettings DecodeSimulationSettings(const Json& object, const std::string& path) {
    RequireExactKeys(object, path,
                     {"duration_nanoseconds", "sample_period_nanoseconds", "integration"});
    return {ReadInteger<std::int64_t>(object.at("duration_nanoseconds"),
                                      path + ".duration_nanoseconds"),
            ReadInteger<std::int64_t>(object.at("sample_period_nanoseconds"),
                                      path + ".sample_period_nanoseconds"),
            DecodeIntegrationParameters(object.at("integration"), path + ".integration")};
}

}  // namespace internal

SimulationSettings ReadSimulationSettings(const std::filesystem::path& path) {
    return internal::DecodeSimulationSettings(
        ParseStrictJson(ReadWholeFile(path, "simulation settings")), "$");
}


}  // namespace orvd::configuration
