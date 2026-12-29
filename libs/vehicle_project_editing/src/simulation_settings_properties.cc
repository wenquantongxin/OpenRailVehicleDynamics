#include <charconv>
#include <limits>
#include <utility>

#include "integration_parameter_fields.h"
#include "simulation_settings_editing.h"
#include "vehicle_project_settings_property_tables.h"

namespace orvd::vehicle_project_editing::internal {
namespace {

using Record = vehicle_project::VehicleProject;
using Ode = configuration::OdeIntegrationParameters;
using Newmark = configuration::NewmarkIntegrationParameters;
using Zhai = configuration::ZhaiIntegrationParameters;
using Member = EditableSettingsMember<Record>;
using Property = SettingsRecordProperty<Record>;
using ConvertedText = ConvertedSettingsMember<Record, std::string>;

template <typename Integer>
Integer DecimalInteger(
    std::string_view text,
    const char* reason = std::is_unsigned_v<Integer>
                             ? "expected a representable non-negative decimal integer"
                             : "expected a representable decimal integer") {
    Integer result;
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), result);
    if (error != std::errc{} || end != text.data() + text.size())
        throw std::invalid_argument(reason);
    return result;
}

// Put the decimal point nine places to the left of the stored nanosecond count.
// Both directions work on decimal digits, including for counts larger than 2^53.
std::string SecondsText(std::string ticks) {
    const bool negative = ticks.starts_with('-');
    if (negative)
        ticks.erase(0, 1);
    if (ticks.size() < 10)
        ticks.insert(0, 10 - ticks.size(), '0');
    ticks.insert(ticks.size() - 9, 1, '.');
    ticks.erase(ticks.find_last_not_of('0') + 1);
    if (ticks.back() == '.')
        ticks.pop_back();
    return negative ? "-" + ticks : ticks;
}

template <typename Integer>
Integer ReadSeconds(std::string_view text) {
    constexpr auto reason =
        std::is_unsigned_v<Integer>
            ? "expected non-negative seconds representable as a whole number of nanoseconds"
            : "expected seconds representable as a whole number of nanoseconds";
    const bool negative = text.starts_with('-');
    if (negative || text.starts_with('+'))
        text.remove_prefix(1);
    const auto exponent_mark = text.find_first_of("eE");
    int exponent = 0;
    if (exponent_mark != text.npos) {
        auto power = text.substr(exponent_mark + 1);
        if (power.starts_with('+')) {
            power.remove_prefix(1);
            if (power.starts_with('-'))
                throw std::invalid_argument(reason);
        }
        exponent = DecimalInteger<int>(power, reason);
        text = text.substr(0, exponent_mark);
    }
    const auto point = text.find('.');
    std::string digits(text);
    if (point != text.npos)
        digits.erase(point, 1);
    if (digits.empty() || digits.find_first_not_of("0123456789") != digits.npos)
        throw std::invalid_argument(reason);
    const auto first = digits.find_first_not_of('0');
    if (first == digits.npos)
        return 0;
    digits.erase(0, first);
    auto places = 9LL + exponent;
    if (point != text.npos)
        places -= static_cast<long long>(text.size() - point - 1);
    while (places < 0 && digits.ends_with('0')) {
        digits.pop_back();
        ++places;
    }
    if (places < 0 || places > std::numeric_limits<Integer>::digits10 + 1)
        throw std::invalid_argument(reason);
    digits.append(static_cast<std::size_t>(places), '0');
    if (negative)
        digits.insert(0, 1, '-');
    return DecimalInteger<Integer>(digits, reason);
}

template <typename Method>
bool Holds(const Record& project) {
    return std::holds_alternative<Method>(project.simulation.integration.method);
}

template <auto member, auto... nested>
decltype(auto) MethodMember(auto& project) {
    using Method = typename ClassOfMember<decltype(member)>::Type;
    return ReachMember<member, nested...>(std::get<Method>(project.simulation.integration.method));
}

template <auto member, auto... nested>
Property MethodNumber(std::string_view name, PropertyTitle title,
                      bool (*applies)(const configuration::IntegrationStateFamilies&) = nullptr) {
    using Method = typename ClassOfMember<decltype(member)>::Type;
    using Number = std::remove_cvref_t<decltype(MethodMember<member, nested...>(std::declval<Record&>()))>;
    return {name, title,
            Member(SettingsRecordMember<Record, Number>{
                [](const Record& project) -> const Number& {
                    return MethodMember<member, nested...>(project);
                },
                [](Record& project, const Number& value) {
                    MethodMember<member, nested...>(project) = value;
                }}),
            Holds<Method>, applies};
}

template <const auto& field>
Property OdeTolerance(PropertyTitle title) {
    return MethodNumber<field.member>(field.name, title, field.applies);
}

template <const auto& family, const auto& scale>
Property NewtonScale(PropertyTitle title) {
    static const auto name = configuration::internal::NewtonParameterPath(family.name, scale.name);
    return MethodNumber<&Newmark::newton, family.member, scale.member>(name, title, family.applies);
}

Property ForSeriesForceStates(Property property) {
    property.section = [](const configuration::IntegrationStateFamilies& states) {
        const auto count = states.series_force;
        const auto number = std::to_string(count);
        return Title{count == 1 ? "Applies to the internal force state of 1 series force element"
                                : "Applies to the internal force states of all " + number + " series force elements",
                     "作用于全部 " + number + " 个串联力元的内力状态"};
    };
    return property;
}

Property ForTyreStates(Property property) {
    property.section = [](const configuration::IntegrationStateFamilies& states) {
        const auto count = states.tyre_lateral_force;
        const auto number = std::to_string(count);
        return Title{"Applies to " + number + (count == 1 ? " tyre lateral force state" : " tyre lateral force states"),
                     "作用于全部 " + number + " 个轮胎的横向力状态"};
    };
    return property;
}

template <auto access, bool seconds = false>
constexpr ConvertedText IntegerProperty() {
    return {[](const Record& project) {
                auto text = std::to_string(access(project));
                if constexpr (seconds)
                    return SecondsText(std::move(text));
                return text;
            },
            [](Record& project, const std::string& text) {
                auto& target = access(project);
                using Integer = std::remove_cvref_t<decltype(target)>;
                if constexpr (seconds)
                    target = ReadSeconds<Integer>(text);
                else
                    target = DecimalInteger<Integer>(text);
            }};
}

constexpr auto kMethods = TokenChoices(std::to_array<TitledChoice>({
    {integrators::method_words::kCvodeBdf2, {"CVODE BDF2", "后向差分（最高二阶）"}},
    {integrators::method_words::kCvodeBdf5, {"CVODE BDF5", "后向差分（最高五阶）"}},
    {integrators::method_words::kRadau5, {"Radau5", "五阶 Radau 法"}},
    {integrators::method_words::kNewmark, {"Newmark", "平均加速度法"}},
    {integrators::method_words::kZhai, {"Zhai", "翟方法"}},
}));

}  // namespace

std::string_view SimulationPropertyForField(std::string_view field) {
    constexpr std::pair<std::string_view, std::string_view> times[] = {
        {"duration_nanoseconds", "duration_seconds"},
        {"sample_period_nanoseconds", "sample_period_seconds"},
        {"frame_period_nanoseconds", "frame_period_seconds"},
        {"step_size_nanoseconds", "step_size_seconds"}};
    for (const auto& [record_field, property] : times)
        if (record_field == field)
            return property;
    return field;
}

std::span<const SettingsRecordProperty<vehicle_project::VehicleProject>>
SimulationSettingsProperties() {
    using namespace configuration::internal::newton_fields;
    using namespace configuration::internal;
    using Selection = SettingsSelection<Record, std::string_view>;
    constexpr auto step = [](auto& project) -> auto& {
        if (auto* method = std::get_if<Newmark>(&project.simulation.integration.method))
            return method->step_size_nanoseconds;
        return std::get<Zhai>(project.simulation.integration.method).step_size_nanoseconds;
    };
    using Rule = integrators::BdfJacobianIncrementRule;
    static const auto rules = TokenChoices(std::to_array<TitledChoice>({
        {JacobianIncrementRuleWord(Rule::kCvode), {"Original CVODE formula", "CVODE 原公式"}},
        {JacobianIncrementRuleWord(Rule::kToleranceRatio),
         {"Scale by tolerance ratio", "按容差比定尺度"}},
    }));
    static const auto iterations = NewtonParameterPath({}, kMaximumIterations.name);
    static const auto properties = std::to_array<Property>({
        {SimulationPropertyForField("duration_nanoseconds"),
         {"Duration (s)", "时长 (s)"},
         Member(IntegerProperty<
                [](auto& project) -> auto& { return project.simulation.duration_nanoseconds; }, true>())},
        {SimulationPropertyForField("sample_period_nanoseconds"),
         {"Output interval (s)", "输出间隔 (s)"},
         ReadOnlySettingsMember<Record>(DerivedSettingsMember<Record, std::string>{[](const Record& project) {
             return SecondsText(std::to_string(project.simulation.sample_period_nanoseconds));
         }})},
        {SimulationPropertyForField("frame_period_nanoseconds"),
         {"Playback frame interval (s)", "回放帧间隔 (s)"},
         Member(IntegerProperty<
                [](auto& project) -> auto& { return project.simulation.frame_period_nanoseconds; }, true>())},
        {"core_count",
         {"Core count", "核心数"},
         Member(ConvertedText{
             [](const Record& project) { return std::to_string(project.simulation.core_count); },
             [](Record& project, const std::string& text) {
                 constexpr auto reason = "core_count must be a positive integer";
                 const auto count = DecimalInteger<std::uint64_t>(text, reason);
                 if (count == 0) throw std::invalid_argument(reason);
                 project.simulation.core_count = count;
             }})},
        {"method",
         {"Integration method", "积分方法"},
         Member(SettingsTokenMember<Record, std::string_view, Selection>{
             {[](const Record& project) {
                  return configuration::IntegrationMethodWord(project.simulation.integration.method);
              },
              [](Record& project, const std::string_view& word) {
                  return SelectSimulationMethod(project, word);
              }},
             kMethods.tokens,
             kMethods.titles,
             kMethods.tokens})},
        {kJacobianIncrementRule.name,
         {"Jacobian perturbation rule", "雅可比矩阵差分增量规则"},
         Member(SettingsTokenMember<Record, std::string_view, Selection>{
             {[](const Record& project) {
                  return JacobianIncrementRuleWord(
                      MethodMember<kJacobianIncrementRule.member>(project));
              },
              [](Record& project, const std::string_view& word) {
                  auto& rule = MethodMember<kJacobianIncrementRule.member>(project);
                  const auto selected = JacobianIncrementRuleFromWord(word);
                  return std::exchange(rule, selected) != selected;
              }},
             rules.tokens, rules.titles, rules.tokens}),
         [](const Record& project) {
             const auto* ode = std::get_if<Ode>(&project.simulation.integration.method);
             return ode && IsBdf(ode->method);
         }},
        {"maximum_internal_steps_per_advance",
         {"Internal step budget per run", "每次运行的内部步数预算"},
         Member(IntegerProperty<[](auto& project) -> auto& {
             return project.simulation.integration.maximum_internal_steps_per_advance;
         }>())},
        MethodNumber<kRelativeTolerance.member>(kRelativeTolerance.name, {"Relative tolerance", "相对容差"}),
        OdeTolerance<kPositionTolerance>({"Position absolute tolerance", "广义位置绝对容差"}),
        OdeTolerance<kVelocityTolerance>({"Velocity absolute tolerance", "广义速度绝对容差"}),
        ForSeriesForceStates(OdeTolerance<kSeriesForceTolerance>(
            {"Series force absolute tolerance (N)", "串联内力绝对容差 (N)"})),
        ForTyreStates(OdeTolerance<kTyreLateralForceTolerance>(
            {"Tyre lateral force absolute tolerance (N)", "轮胎横向力绝对容差 (N)"})),
        {SimulationPropertyForField("step_size_nanoseconds"),
         {"Nominal step size (s)", "名义步长 (s)"},
         Member(IntegerProperty<step, true>()),
         [](const Record& project) { return !Holds<Ode>(project); }},
        {iterations,
         {"Maximum Newton iterations", "Newton 迭代上限"},
         Member(IntegerProperty<[](auto& project) -> auto& {
             return MethodMember<&Newmark::newton, kMaximumIterations.member>(project);
         }>()),
         Holds<Newmark>},
        NewtonScale<kTranslation, kPositionCorrection>(
            {"Translation position correction (m)", "平动位置修正尺度 (m)"}),
        NewtonScale<kTranslation, kVelocityCorrection>(
            {"Translation velocity correction (m/s)", "平动速度修正尺度 (m/s)"}),
        NewtonScale<kTranslation, kAccelerationResidual>(
            {"Translation acceleration residual (m/s²)", "平动加速度残差尺度 (m/s²)"}),
        NewtonScale<kTranslation, kAccelerationReference>(
            {"Translation acceleration reference (m/s²)", "平动加速度参考尺度 (m/s²)"}),
        NewtonScale<kAngle, kPositionCorrection>(
            {"Angle position correction (rad)", "转角位置修正尺度 (rad)"}),
        NewtonScale<kAngle, kVelocityCorrection>(
            {"Angle velocity correction (rad/s)", "转角速度修正尺度 (rad/s)"}),
        NewtonScale<kAngle, kAccelerationResidual>(
            {"Angle acceleration residual (rad/s²)", "转角加速度残差尺度 (rad/s²)"}),
        NewtonScale<kAngle, kAccelerationReference>(
            {"Angle acceleration reference (rad/s²)", "转角加速度参考尺度 (rad/s²)"}),
        NewtonScale<kQuaternion, kPositionCorrection>(
            {"Quaternion position correction (1)", "四元数位置修正尺度 (1)"}),
        NewtonScale<kQuaternion, kVelocityCorrection>(
            {"Quaternion velocity correction (1/s)", "四元数速度修正尺度 (1/s)"}),
        NewtonScale<kQuaternion, kAccelerationResidual>(
            {"Quaternion acceleration residual (1/s²)", "四元数加速度残差尺度 (1/s²)"}),
        NewtonScale<kQuaternion, kAccelerationReference>(
            {"Quaternion acceleration reference (1/s²)", "四元数加速度参考尺度 (1/s²)"}),
        ForSeriesForceStates(NewtonScale<kSeriesForce, kCorrection>(
            {"Series force correction (N)", "串联内力修正尺度 (N)"})),
        ForSeriesForceStates(NewtonScale<kSeriesForce, kResidual>(
            {"Series force residual (N)", "串联内力残差尺度 (N)"})),
        ForSeriesForceStates(NewtonScale<kSeriesForce, kReference>(
            {"Series force reference (N)", "串联内力参考尺度 (N)"})),
        ForTyreStates(NewtonScale<kTyreLateralForce, kCorrection>(
            {"Tyre lateral force correction (N)", "轮胎横向力修正尺度 (N)"})),
        ForTyreStates(NewtonScale<kTyreLateralForce, kResidual>(
            {"Tyre lateral force residual (N)", "轮胎横向力残差尺度 (N)"})),
        ForTyreStates(NewtonScale<kTyreLateralForce, kReference>(
            {"Tyre lateral force reference (N)", "轮胎横向力参考尺度 (N)"})),
    });
    return properties;
}

}  // namespace orvd::vehicle_project_editing::internal
