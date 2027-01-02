#include "reasons_in_chinese.h"

#include <span>
#include <utility>
#include <vector>

#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project_editing/vehicle_project_model_tree_by_domains.h"

namespace orvd::vehicle_modeling_service {
namespace {

// In the English {} stands for a name, a list or a path as the library writes it, {n} for a number,
// <> for one of the phrases below and <sentence> for another of the sentences. The Chinese puts
// them in by their place in the English, from {0} on.
struct Sentence {
    std::string_view english, chinese;
};

constexpr Sentence kSentences[] = {
    // --- The project, its initial values and references ---
    {"vehicle project.{} must be a unit quaternion", "初始姿态必须是单位四元数。"},
    {"vehicle project.{} omits '{}'", "“{1}”缺少初始值。"},
    {"vehicle project.{} repeats '{}'", "“{1}”的初始值写了不止一次。"},
    {"vehicle project.{}.name is empty", "分组的名称不能为空。"},
    {"vehicle project.{} repeats the group name '{}'", "同一级里有不止一个分组叫“{1}”。"},
    {"vehicle project.{}.members names {} '{}', which this project does not contain",
     "分组里的“{2}”在工程中不存在。"},
    {"vehicle project.{}.members names {} '{}', which {} already contains; an element belongs to "
     "at most one group",
     "“{2}”在分组里出现了不止一次。一个对象最多属于一个分组。"},
    {"vehicle project.{} names no {} with an independent initial record",
     "初始值“{0}”所指的对象不存在，或不需要单独填写初始值。"},
    {"GravitationalAccelerationInInertial: the magnitude must be finite and positive, got {n} "
     "m/s^2; the direction is fixed by the inertial frame and is not the caller's to reverse "
     "through a negative magnitude",
     "重力加速度必须是有限的正数，现在是 {0} m/s²。方向固定，不能用负值反向。"},
    {"load_condition_identifier must be a non-empty logical identity", "载荷工况名不能为空。"},
    {"$.run.track is null: a resolved start-up state requires the track reference frame",
     "工程里有轮轨接触，必须有线路。"},
    {"$.run.wheel_rail_contact is null: declared wheel-rail interfaces require contact settings",
     "工程里有轮轨接触，必须有车轮和接触计算的设置。"},
    {"free body '{}' uses track coordinates but the root has no track at {}",
     "自由体“{0}”的初始条件以“轨道”为参考系，但工程没有线路。"},
    {"contact carrier body '{}' requires track coordinates at {}",
     "“{0}”是接触承载体的所属刚体，它的初始条件必须以“轨道”为参考系。"},
    {"resolved start-up assembly: contact carrier body '{}' requires positive initial longitudinal "
     "velocity",
     "“{0}”是接触承载体的所属刚体，它的初始纵向速度必须为正。"},
    {"{}$.model.vehicle_definition.{} names '{}', which this description never declares",
     "引用的“{2}”不存在。"},
    {"'{}' {} refers to undeclared object '{}'",
     "“{0}”引用的对象“{2}”不存在。请核对名称和子系统路径。"},
    {"object addresses '{}' and '{}' both declare solver name '{}'",
     "“{0}”和“{1}”在计算中都会叫“{2}”（路径里的斜线换成了点）。请给其中一个改名。"},
    {"{} cannot reference '{}'. Use the world origin or a rigid body at this level.",
     "这里不能引用“{1}”。请选世界原点或本级的刚体。"},
    {"{} cannot reference '{}'. Use the world origin or a frame at this level.",
     "这里不能引用“{1}”。请选世界原点或本级的坐标系。"},
    {"{} cannot reference '{}'. Use a frame on a rigid body at this level.",
     "这里不能引用“{1}”。请选本级刚体上的坐标系。"},
    {"{} cannot reference '{}'. Use the world origin or a frame declared at this level or below.",
     "这里不能引用“{1}”。请选世界原点，或本级及下级的坐标系。"},
    {"{} cannot reference '{}'. Use a rigid body at this level.",
     "这里不能引用“{1}”。请选本级的刚体。"},

    // --- Visual parts ---
    {"{} must be an RGB string like #1890A4 (#RRGGBB)",
     "“{0}”的颜色请用井号加六位十六进制数字填写，例如 #1890A4。"},
    {"'color' must be 'follow_style' or an RGB string like #1890A4 (#RRGGBB)",
     "颜色请选择“跟随样式”（follow_style），或填写井号加六位十六进制数字，例如 #1890A4。"},

    // --- Bodies and joints ---
    {"rigid body '{}' must have finite positive mass", "刚体“{0}”的质量必须是有限的正数。"},
    {"rigid body '{}' must have finite positive moments of inertia about its centre of mass",
     "刚体“{0}”关于质心的转动惯量必须是有限的正数。"},
    {"rigid body '{}' has a centre-of-mass inertia tensor that is not positive definite",
     "刚体“{0}”关于质心的惯量张量不是正定的。请核对绕质心的转动惯量和质心惯量积。"},
    {"multibody parameters: rigid body '{}''s central principal moments ({n}, {n}, {n}) are "
     "negative or violate the triangle inequality",
     "刚体“{0}”绕质心的三个主转动惯量除以质量后是 {1}、{2}、{3} m²，其中有负值，"
     "或有一个大于另外两个之和。请核对绕质心的转动惯量和质心惯量积。"},
    {"multibody parameters: rigid body '{}''s unit inertia moment component {n} is {n}, which is "
     "not finite",
     "刚体“{0}”绕体坐标系原点的转动惯量除以质量后，序号 {1} 的分量是 {2}，不是有限的数。"
     "请核对质量、质心位置和转动惯量。"},
    {"multibody parameters: rigid body '{}''s unit inertia product component {n} is {n}, which is "
     "not finite",
     "刚体“{0}”绕体坐标系原点的惯量积除以质量后，序号 {1} 的分量是 {2}，不是有限的数。"
     "请核对质量、质心位置和质心惯量积。"},
    {"multibody state: generalized velocity entry {n} is {n}, which is not finite",
     "广义速度中序号 {0} 的分量是 {1}，不是有限的数。请核对自由体的初始速度和各铰的速率。"},
    {"multibody model: cannot finalize: {n} rigid body has no path to the world: {}. Relate each "
     "one, or declare it free if that is what was meant; nothing was changed, so finalizing again "
     "after saying so will work",
     "有 {0} 个刚体没有通过铰与世界相连：{1}。"
     "请用铰把它接到世界或已相连的刚体上，或把它设为自由体。"},
    {"multibody model: cannot finalize: {n} rigid bodies have no path to the world: {}. Relate "
     "each one, or declare it free if that is what was meant; nothing was changed, so finalizing "
     "again after saying so will work",
     "有 {0} 个刚体没有通过铰与世界相连：{1}。"
     "彼此相连的一组刚体，可以用铰接到世界上，也可以把其中一个设为自由体。"},
    {"multibody model: rigid body '{}' already reaches the world through the joints stated; "
     "declaring it free as well says two different things about how it moves, and the model cannot "
     "tell which was meant",
     "刚体“{0}”已经通过铰连到世界或另一个自由体，不能再设为自由体。"},
    {"multibody model: joint '{}' would relate '{}' and '{}', which already reach each other "
     "through the relations already stated; another one closes a loop, and a loop is not a tree",
     "铰“{0}”所连的“{1}”和“{2}”已经通过别的铰相连，再连就成了环。铰不能连成环。"
     "若要建立闭链，请在环中选一处改用约束。"},
    {"multibody model: joint '{}' would relate body '{}' to itself; a body does not move with "
     "respect to itself",
     "铰“{0}”的两端都在刚体“{1}”上。"},
    {"multibody model: joint '{}' was given a zero axis, which is not a direction and cannot be "
     "made into one",
     "铰“{0}”的轴是零向量，不能表示方向。"},
    {"multibody model: frame '{}' was given a zero axis, which is not a direction and cannot be "
     "made into one",
     "坐标系“{0}”的转轴是零向量，不能表示方向。"},
    {"multibody model: revolute joint '{}' damping must be finite and non-negative",
     "转动铰“{0}”的转动阻尼必须是有限的非负数。"},
    {"multibody model: prismatic joint '{}' damping must be finite and non-negative",
     "移动副“{0}”的平移阻尼必须是有限的非负数。"},
    {"MultibodyPlant::Finalize(): parent/child ordering for ball_rpy joint {} in model instance {} "
     "would have to be reversed to make a tree-structured model for this system. Currently Drake "
     "does not support reversed ball_rpy joints. The joints that can be reversed are: prismatic, "
     "revolute, weld. Reverse the ordering in your joint definition so that its parent body is "
     "closer to World in the tree.",
     "球铰“{0}”的两端接反了。请对调，使父端位于连接关系中靠近世界的一侧。"},

    // --- Constraints ---
    {"constraints are not yet calculated together with frames driven by input angles",
     "带输入转角坐标系的工程暂时不能使用约束。"},
    {"{}$.model.vehicle_definition.constraints[{n}].name repeats '{}', the name of a joint or "
     "another constraint",
     "“{2}”已经是另一个铰或约束的名称。"},
    {"{}$.model.vehicle_definition.constraints[{n}].second_frame_name names the first frame again",
     "第二坐标系与第一坐标系相同。"},
    {"{}$.model.vehicle_definition.constraints[{n}].distance_meters must be a finite positive "
     "distance",
     "距离必须是有限的正数。"},
    {"{}$.model.vehicle_definition.constraints[{n}].origins_held_along leaves the origins free "
     "while no rotation is held: the constraint holds nothing",
     "这条约束没有限制任何运动。请至少选一个方向保持原点重合，或限制相对转动。"},
    // A coupling of joints in subsystems is named instead of its place.
    {"{}$.model.vehicle_definition.constraints[{n}].terms[{n}].joint_name '{}' must name a "
     "revolute or prismatic joint",
     "“{3}”不能用在坐标耦合里。请选一个转动铰或移动副。"},
    {"'{}'.terms[{n}].joint_name '{}' must name a revolute or prismatic joint",
     "“{2}”不能用在坐标耦合“{0}”里。请选一个转动铰或移动副。"},
    {"{}$.model.vehicle_definition.constraints[{n}].terms[{n}].joint_name repeats joint '{}'",
     "同一条坐标耦合里，铰“{3}”只能列一次。"},
    {"'{}'.terms[{n}].joint_name repeats joint '{}'", "坐标耦合“{0}”里，铰“{2}”只能列一次。"},
    {"{}$.model.vehicle_definition.constraints[{n}].terms must include at least one nonzero "
     "coefficient",
     "至少要有一个系数不为零。"},
    {"'{}'.terms must include at least one nonzero coefficient", "至少要有一个系数不为零。"},
    {"multibody constraints: '{}' holds nothing",
     "约束“{0}”没有限制任何运动。请至少选一个方向保持原点重合，或限制相对转动。"},
    {"multibody constraints: '{}' must hold a finite positive distance",
     "约束“{0}”的距离必须是有限的正数。"},
    {"multibody constraints: '{}' loses the coefficient of '{}' after normalization",
     "约束“{0}”的系数相差太大，归一化后“{1}”的系数变成了零。"},
    {"multibody constraints: '{}' needs a finite constant representable after normalization",
     "约束“{0}”的常数与系数相差太大，归一化后超出了可表示的范围。"},
    {"multibody constraints: both frames of '{}' belong to one body",
     "约束“{0}”的两个坐标系在同一个刚体上。"},
    {"multibody constraints: the joints leave no motion for constraints to hold",
     "各刚体用铰连接之后已经没有自由度，约束不起作用。请检查铰的连接方式，或去掉约束。"},
    {"multibody constraints: the frame origins of '{}' coincide, leaving no direction in which to "
     "hold their distance of {n} m",
     "约束“{0}”的两个原点重合，无法确定沿哪个方向保持 {1} m 的距离。"},
    {"multibody constraints: {} say no more than other equations and the joints do. Hold fewer "
     "directions, or start away from a singular position. If the repetition is intentional, select 'Allow "
     "redundancy' on the constraints involved",
     "在起动位置，算不出 {0} 有独立的限制：可能与其他约束、铰重复或近乎重复，"
     "也可能正处在奇异位置。请少限制几个方向，或换一个离奇异位置远些的起动位置。"
     "确实有意重复时，把涉及的约束都设为“允许冗余”。"},
    {"multibody constraints: at this position '{}' says no more than other equations and the "
     "joints do",
     "在这个位置，“{0}”没有增加新的限制。"
     "请检查它是否与其他约束或铰重复，或机构是否接近奇异位置。"},
    {"multibody constraints: the joints and other equations already enforce '{}'. Give this "
     "constraint permission to be redundant or hold fewer directions",
     "铰和其他约束已经限制了“{0}”对应的运动。"
     "请少限制几个方向，或把它所在的约束也设为“允许冗余”。"},
    {"multibody constraints: at this position the number of independent directions held by {} has "
     "decreased. Check the geometry or start away from a singular position",
     "在这个位置，{0} 中相互独立的方向变少了。请检查几何尺寸，或避开奇异位置起动。"},
    {"multibody constraints: at this position the number of independent directions held by {} is "
     "unclear. Check for nearly repeated constraints or start farther from a singular position",
     "在这个位置，分不清 {0} 中有几个方向相互独立。请检查有没有近乎重复的约束，"
     "或离奇异位置远一些起动。"},
    {"multibody constraints: the number of independent directions held by {} changes near the "
     "start. Start away from this singular position",
     "在起动位置附近，{0} 中相互独立的方向数会变。请避开这个奇异位置起动。"},
    {"multibody constraints: a motion allowed at the start cannot continue while keeping '{}' "
     "closed. Start away from this singular position",
     "起动位置上有一个瞬时允许的运动方向，沿它走下去就无法保持“{0}”闭合。"
     "请避开这个奇异位置起动。"},
    {"multibody constraints: no nearby position could be found that keeps {} closed along a motion "
     "allowed at the start. Try starting farther from a singular position",
     "沿起动时允许的一个运动方向，没有在附近找到使 {0} 保持闭合的位置。"
     "请换一个离奇异位置更远的起动位置。"},
    {"multibody constraints: the loads on {} cannot be determined reliably at this position. Check "
     "the masses and inertias or use a starting position farther from a singularity",
     "在这个位置无法可靠地求出 {0} 的约束载荷。请检查质量和惯量，或离奇异位置远一些起动。"},
    {"multibody constraints: masses differ so much that the mass matrix has lost digits it cannot "
     "do without",
     "质量或惯量相差过大，质量矩阵无法可靠地求解。请核对各刚体的质量、惯量及其单位。"},
    {"multibody constraints: the stated positions leave open {}, and no closed position was found "
     "nearby",
     "所填的初始位置不满足上面列出的约束，也没有在附近找到能满足的位置。"
     "请核对机构的尺寸和各处的初始位置。"},
    {"multibody constraints: the stated positions leave open {}. Closing would change <> by {n}. "
     "Without being asked for, gaps and changes are taken for rounding up to {n} m or rad",
     "所填的初始位置不满足上面列出的约束。试算闭合时，要把{1}改动 {2}。"
     "偏差与改动都不超过 {3}（m 或 rad）时，才会当作舍入自动修正。"
     "请在“初始条件”的“重新闭合”里勾选要保持不动的铰和自由体，预览合意后再应用。"},
    {"multibody constraints: the positions that the followers reach leave open {}, and no closed "
     "position was found nearby",
     "让没有勾选的铰和自由体跟随之后，上面列出的约束仍不满足，也没有在附近找到能满足的位置。"
     "请核对机构的尺寸和初始位置，或少勾选几项再预览。"},
    {"multibody constraints: the positions that the followers reach leave open {}. One way to "
     "close from there would change <> by {n}; what does not follow gives way to rounding alone, "
     "up to {n} m or rad",
     "让没有勾选的铰和自由体跟随之后，上面列出的约束仍不满足。"
     "试算得到的一种闭合方式，还要把{1}改动 {2}；勾选的项目只允许舍入量级的改动，"
     "不超过 {3}（m 或 rad）。可以少勾选几项再预览。"},
    {"multibody constraints: the stated velocities contradict {}. To fit, <> would have to change "
     "by {n} m/s or rad/s; let other velocities follow, or state ones that fit",
     "所填的初始速度不满足上面列出的约束。试算时，要把{1}改动 {2}（m/s 或 rad/s）。"
     "请改填初始速度，或在“初始条件”的“重新闭合”里只勾选要保持不动的铰和自由体，"
     "其余留给求解调整，预览合意后再应用。"},
    {"multibody constraints: after fitting the velocities, '{}' still opens at a rate of {n} per "
     "second. Check the velocities and the nearly repeated constraints",
     "修正速度之后，“{0}”的误差仍以每秒 {1} 的速率变化。"
     "请核对初始速度，并检查有没有近乎重复的约束。"},
    {"multibody constraints: no acceleration can keep '{}' closed at the fitted speeds. Check the "
     "starting velocities or start away from a singular position",
     "按修正后的速度，没有加速度能使“{0}”保持闭合。请检查初始速度，或避开奇异位置起动。"},
    {"<sentence> (the stated positions leave open {})",
     "{0}所填的初始位置还不满足上面列出的约束。"},
    {"<sentence> (the positions that the followers reach leave open {})",
     "{0}让没有勾选的铰和自由体跟随之后，上面列出的约束仍不满足。"},
    {"The stated positions leave open '{}' by {n}. The model starts where its constraints are met, "
     "with <> changed by {n}.",
     "初始位置在“{0}”上相差 {1}。仿真从修正后的位置开始，{2}改动了 {3}；工程里所填的位置不变。"},
    {"The stated velocities contradict '{}' by {n}. The model starts where its constraints are "
     "met, with <> changed by {n}.",
     "初始速度在“{0}”上相差 {1}。仿真从修正后的速度开始，{2}改动了 {3}；工程里所填的速度不变。"},

    // --- Force elements, torque couples and tyres ---
    {"{}$.model.vehicle_definition.{}.name repeats force-element name '{}', first declared at "
     "{}.name",
     "力元名称“{2}”重复。"},
    {"<> '{}' states an axis '{}' this library does not know",
     "{0}“{1}”的作用方向“{2}”无效。请选纵向、横向或垂向。"},
    {"vehicle force plan: <> '{}' names one frame as both of its ends",
     "{0}“{1}”的两端是同一个坐标系。"},
    {"vehicle force plan: <> '{}' <> has a negative component", "{0}“{1}”的{2}有负的分量。"},
    {"vehicle force plan: <> '{}' needs finite non-negative stiffness and damping",
     "{0}“{1}”的扭转刚度和扭转阻尼必须是有限的非负数。"},
    {"{} '{}' refers to '{}', which is not a revolute joint",
     "力元“{1}”引用的“{2}”不是转动铰。请填写本层的转动铰名，"
     "或用“实例名/铰名”指定下级实例中的转动铰。"},
    {"{}.joint_name of force element '{}' must be a relative object address with nonempty "
     "segments: '{}'",
     "力元“{1}”的转动铰地址“{2}”无效。斜线只能用在两个名称之间，例如“实例名/铰名”。"},
    {"'joint_name' names '{}', and this project has no revolute joint of that name",
     "“{0}”不是可选的转动铰。请填写本层的转动铰名或“实例名/铰名”。"},
    {"vehicle force plan: <> '{}' needs a finite nonzero direction_in_reference_frame",
     "{0}“{1}”的方向 direction_in_reference_frame 必须是有限的非零向量。"},
    {"'{}' is not a time input", "“{0}”不是时间属性，不能预览时间曲线。"},
    {"time plot width must be a non-negative integer", "时间曲线绘图区的宽度须为正整数。"},
    {"the time plot width must be between 1 and 4096 pixels",
     "时间曲线绘图区的宽度须为 1 至 4096 像素。"},
    {"a time plot needs an increasing finite range", "预览时间窗的起止时刻须为有限数，终点须晚于起点。"},
    {"<> '{}'.<> has a non-finite preview value", "{0}“{1}”的{2}预览值不是有限数。请检查数值和时间间隔。"},
    {"<> '{}'.<>.points needs at least two rows", "{0}“{1}”的{2}时间表至少要填两行。"},
    {"<> '{}'.<>.points row {n} time_seconds must be finite and strictly increasing",
     "{0}“{1}”的{2}时间表第 {3} 行时刻无效。请填写有限数，时刻须逐行递增。"},
    {"<> '{}'.<>.points row {n} value must be finite",
     "{0}“{1}”的{2}时间表第 {3} 行的值必须是有限数。"},
    {"<> '{}'.<>.points row {n}: interval from {n} to {n} s is too short for the required "
     "steps on the nanosecond clock",
     "{0}“{1}”的{2}时间表第 {3} 行与上一行间隔过短（{4} 至 {5} 秒）。"
     "请增大时间间隔，变化段的中点也要能与两端区分。"},
    {"<> '{}'.<> needs explicit confirmation to replace the time curve with a constant",
     "{0}“{1}”的{2}已设为时间曲线。请在曲线编辑器中确认替换为常量。"},
    {"vehicle force plan: <> '{}' needs finite positive normal stiffness",
     "{0}“{1}”的法向刚度必须是有限的正数。"},
    {"vehicle force plan: <> '{}' needs finite non-negative normal damping",
     "{0}“{1}”的法向阻尼必须是有限的非负数。"},
    {"vehicle force plan: <> '{}' needs a finite positive damping transition depth",
     "{0}“{1}”的阻尼过渡深度必须是有限的正数。"},
    {"vehicle force plan: <> '{}' needs a finite non-negative friction coefficient",
     "{0}“{1}”的摩擦系数必须是有限的非负数。"},
    {"vehicle force plan: <> '{}' needs a finite positive friction transition speed",
     "{0}“{1}”的摩擦过渡速度必须是有限的正数。"},
    {"vehicle force plan: <> '{}' needs finite positive nominal length and finite non-negative "
     "stiffness and damping",
     "{0}“{1}”的名义长度必须是有限的正数，刚度和阻尼必须是有限的非负数。"},
    {"vehicle force plan: <> '{}' needs finite positive nominal length and transition speed, "
     "non-negative stiffness and hysteresis ratio in [0, 1]",
     "{0}“{1}”的名义长度和过渡速度必须是有限的正数，刚度必须是有限的非负数，"
     "迟滞比须在 0 到 1 之间（含两端）。"},
    {"vehicle force plan: <> '{}' needs a finite positive series stiffness and damping; with "
     "either at zero it is an algebraic element and carries no state",
     "{0}“{1}”的弹簧刚度和黏性阻尼都必须是有限的正数，不能填零。"},
    {"vehicle force plan: <> '{}' has stiffness divided by damping outside the finite binary64 "
     "range",
     "{0}“{1}”的刚度除以阻尼超出了可表示的范围。"},
    {"vehicle force plan: <> '{}' needs four finite positive constants",
     "{0}“{1}”的弹簧刚度、拐点力、拐点以内阻尼和拐点以外阻尼都必须是有限的正数。"},
    {"vehicle force plan: <> '{}' has a stiffness-to-damping ratio or knee velocity outside the "
     "finite binary64 range",
     "{0}“{1}”的刚度与阻尼之比或拐点速度超出了可表示的范围。"},
    {"vehicle force plan: <> '{}' needs at least two curve points",
     "{0}“{1}”的曲线至少要有两个点。"},
    {"vehicle force plan: <> '{}' must start at the origin; the curve states the non-negative half "
     "and the other half is its odd reflection",
     "{0}“{1}”的力–速度曲线必须从原点开始。只填速度非负的一半，另一半按奇对称得出。"},
    {"vehicle force plan: <> '{}' has curve points that do not ascend strictly in velocity",
     "{0}“{1}”的力–速度曲线，各点速度必须严格递增。"},
    {"vehicle force plan: <> '{}' has a negative force on its non-negative velocity half, which "
     "would create rather than dissipate energy",
     "{0}“{1}”的力–速度曲线在速度非负的一半出现了负的力，元件会因此向系统输入能量。"
     "请核对力的符号。"},
    {"active torque couple plan: channel '{}' does not name three distinct bodies",
     "主动转矩力偶“{0}”的定轴体、受驱体和反作用体必须互不相同。"},
    {"active torque couple plan: more than one channel is named '{}'",
     "有不止一个主动转矩力偶叫“{0}”。"},
    {"active torque couple plan: more than one channel applies positive torque to body '{}'",
     "刚体“{0}”被不止一个主动转矩力偶选作受驱体。一个刚体只能被选一次。"},
    {"tyre '{}': road friction coefficients must be positive",
     "轮胎“{0}”的路面纵向摩擦系数和路面横向摩擦系数都必须为正。"},
    {"tyre '{}': <> must be finite and positive, got {n}",
     "轮胎“{0}”的{1}必须是有限的正数，现在是 {2}。"},
    {"tyre '{}': friction factor requires finite P >= 0, got {n} (sliding_force_newtons {n}, "
     "asymptotic_force_newtons {n}, nominal friction force {n} N)",
     "轮胎“{0}”的几个参数不相容，求不出摩擦因子：参数 P 算得 {1}，应为有限的非负数。"
     "请核对滑动力 {2} N、渐近力 {3} N，以及名义摩擦系数与名义载荷之积 {4} N。"},

    // --- Wheel-rail contact ---
    {"{}$.model.vehicle_definition.mechanical_track_station_layout.wheel_pair_station_reference_"
     "body_names names '{}', which is not a free body in the mechanical definition",
     "用来确定轮对里程的“{1}”必须是工程中已有的自由体。"
     "有轮轨接触时，请核对接触承载体的“所属刚体”。"},
    {"{}$.model.vehicle_definition.mechanical_track_station_layout.wheel_pair_station_reference_"
     "body_names repeats '{}'",
     "用来确定轮对里程的刚体“{1}”列了不止一次。"
     "有轮轨接触时，各接触承载体须选不同的“所属刚体”。"},
    {"wheel-rail contact declaration: at least one carrier with left and right interfaces is "
     "required",
     "至少要有一个接触承载体，并且左右各有一处轮轨接触。"},
    {"wheel-rail contact declaration: carrier '{}' requires one left and one right interface; "
     "missing <> interface",
     "接触承载体“{0}”还没有轮轨接触。左侧和右侧各要添加一处。"},
    {"wheel-rail contact declaration: carrier '{}' requires one left and one right interface; "
     "missing <> interface beside interface '{}'",
     "接触承载体“{0}”已有轮轨接触“{2}”，{1}还要添加一处。"},
    {"wheel-rail contact declaration: interface '{}' repeats the carrier side already supplied by "
     "interface '{}'",
     "轮轨接触“{0}”与“{1}”选了同一个接触承载体的同一侧。请改其中一个的轮侧或接触承载体。"},
    {"wheel-rail contact declaration: interface '{}' has no independent-wheel joint, so its wheel "
     "body must be carrier '{}' body '{}'",
     "轮轨接触“{0}”没有指定独立车轮转动铰，它的车轮刚体就必须选接触承载体“{1}”的所属刚体"
     "“{2}”。"},
    {"wheel-rail contact declaration: interface '{}' names an independent-wheel joint but acts on "
     "its carrier body '{}'",
     "轮轨接触“{0}”指定了独立车轮转动铰，它的车轮刚体应选这个铰带动的车轮，"
     "不能选接触承载体的所属刚体“{1}”。"},
    {"wheel-rail contact declaration: interface '{}' repeats independent-wheel joint '{}'",
     "轮轨接触“{0}”用的转动铰“{1}”已被另一处轮轨接触使用。"},
    {"wheel-rail contact declaration: interface '{}' joint '{}' must connect carrier body frame "
     "'{}' directly to wheel body frame '{}', without an offset or rotated mounting frame",
     "轮轨接触“{0}”的转动铰“{1}”必须直接连接两个体坐标系："
     "父坐标系选刚体“{2}”，子坐标系选车轮刚体“{3}”，不能接在标记点上。"},
    {"wheel-rail contact declaration: interface '{}' joint '{}' must have unit axis -R_BP * e_y in "
     "its carrier body frame",
     "轮轨接触“{0}”的转动铰“{1}”，转轴必须沿车轮廓形坐标系 y 轴的反方向。"
     "转轴在父坐标系里填写，廓形相对刚体有转角时须先换算。"},
    {"The target wheel load must be greater than 0. State it, or calculate it with 'Calculate "
     "preloads'.",
     "目标轮载必须大于 0。可以自己填写，也可以点“计算预载荷”算出。"},
    {"ContactGeometrySolver: invalid nominal rolling radius", "名义滚动半径必须是有限的正数。"},
    {"wheel-rail interface '{}': within +/-2 mm the nominal rail offset gives supports from {n} N "
     "to {n} N, which do not reach the target of {n} N",
     "轮轨接触“{0}”：钢轨名义竖向偏移取 +2 mm 与 −2 mm 时，支承力为 {1} N 与 {2} N，"
     "目标轮载 {3} N 不在两者之间。请核对目标轮载和车轮的初始位置。"},
    {"wheel-rail interface '{}': the support closest to the target of {n} N misses it by {n} N",
     "轮轨接触“{0}”：调整钢轨名义竖向偏移，所得的支承力与目标轮载 {1} N 最少仍差 {2} N。"
     "请核对目标轮载和车轮的初始位置。"},
    {"rail gauge datum: the track gauge is {n} m; it must be finite and positive",
     "轨距必须是有限的正数，现在是 {0} m。"},
    {"rail gauge datum: the gauge measuring depth is {n} m; it must be finite and positive, since "
     "the gauge face lies below the crown",
     "轨距测量深度必须是有限的正数，现在是 {0} m。"},
    {"rail gauge datum: '{}' never reaches {n} m below its crown, so it has no gauge face",
     "钢轨廓形“{0}”没有低到轨顶以下 {1} m，那里测不到轨距。请核对钢轨廓形和轨距测量深度。"},

    // --- Track ---
    {"TrackGeometry: the station node spacing must be finite and positive, got {n}",
     "站位节点间距必须是有限的正数，现在是 {0} m。"},
    {"TrackGeometry: a station node spacing of {n} m would make the whole line exceed the limit of "
     "{n} station nodes while processing a stretch of {n} m; choose a coarser spacing",
     "站位节点间距 {0} m 太小，整条线路会超过 {1} 个节点。请加大间距。"},
    {"TrackGeometry: the superelevation reference baselength must be finite and positive, got {n}",
     "超高参考基长必须是有限的正数，现在是 {0} m。"},
    {"TrackGeometry: the superelevation {n} m at station {n} m reaches or exceeds the "
     "superelevation reference baselength {n} m; the roll-to-superelevation derivative is singular "
     "there, so finite first-order track-frame kinematics cannot be formed",
     "里程 {1} m 处的超高是 {0} m，绝对值必须小于超高参考基长 {2} m。两者都以 m 填写，请核对。"},
    {"TrackGeometry: the <> profile covers [{n}, {n}] m while the curvature profile covers [{n}, "
     "{n}] m; one line has one station domain",
     "{0}的里程是 {1} m 到 {2} m，平面的里程是 {3} m 到 {4} m，两者必须一致。"},
    {"TrackGeometry::ProjectPointOntoSeededBranch: {}",
     "没有从给定的里程附近求出一个刚体在线路上的投影。"
     "请核对各刚体的初始里程、横向位置和竖向位置。"},
    {"at least one segment is required; a profile with no segments has no domain to evaluate on",
     "段表至少要有一段。"},
    {"at least one segment is required; an empty profile has no station domain",
     "段表至少要有一段。"},
    {"segment {n} must have positive length, got {n}", "段 {0} 的长度必须为正，现在是 {1} m。"},
    {"the length of segment {n} must be positive, got {n}",
     "段 {0} 的长度必须为正，现在是 {1} m。"},
    {"segment {n} has equal endpoint grades; use ConstantGradeSegment for the unique "
     "non-degenerate representation",
     "段 {0} 两端的坡度相等，请改用等坡段。"},
    {"segment {n} ends at {n} while segment {n} starts at {n} with no seam window declared across "
     "the boundary at station {n} m; declare a seam window or make the two values agree, because a "
     "jump leaves the first derivative undefined there",
     "段 {0} 的终点值 {1} 与段 {2} 的起点值 {3} 不相等，里程 {4} m 处又没有接缝。"
     "请加一条接缝，或使两段在那里的曲率（或超高）相等。"},
    {"segment {n} ends at grade {n} while segment {n} starts at grade {n} with no seam declared "
     "across their boundary",
     "段 {0} 的终点坡度 {1} 与段 {2} 的起点坡度 {3} 不相等，交界处又没有接缝。"
     "请加一条接缝，或使两个坡度相等。"},
    {"the polynomial coefficients of segment {n} are not finite for the declared values and length",
     "按所填的数值和长度，段 {0} 的多项式系数不是有限的数。"},
    {"the grade rate of segment {n} is not a finite non-zero binary64 value for the declared "
     "endpoints and length",
     "按所填的坡度和长度，段 {0} 的坡度变化率太小或太大。"},
    {"the inverse radius of segment {n} is not a finite non-zero binary64 value for the declared "
     "endpoints and length",
     "按所填的起点坡度、终点坡度和长度，段 {0} 的圆弧曲率太小或太大。请核对这三项。"},
    {"the endpoint inclination of segment {n} cannot be represented with finite circular "
     "derivatives",
     "段 {0} 端点的坡度太大，圆弧竖曲线无法表示。"},
    {"the endpoint of segment {n} is not a finite representable station strictly after {n} m",
     "段 {0} 的终点里程必须是大于起点里程 {1} m 的有限数。请检查它的长度是否太小或太大。"},
    {"the accumulated profile integral is not finite for the declared segments",
     "按所填的各段，曲率或超高沿里程的累积不是有限的数。请核对各段的数值和长度。"},
    {"the accumulated grade integral is not finite for the declared segments",
     "按所填的各段，累积的高程不是有限的数。请检查各段的坡度和长度。"},
    {"{} must be finite, got {n}", "数值必须是有限的，现在是 {1}。"},
    {"a seam polynomial coefficient is not finite for the declared window",
     "按所填的窗长，接缝的多项式系数不是有限的数。"},
    {"seam {n} must have positive window length, got {n}",
     "接缝 {0} 的窗长必须为正，现在是 {1} m。"},
    {"seam {n} is too narrow to form two finite representable window endpoints around station {n} "
     "m",
     "接缝 {0} 的窗长太小，在里程 {1} m 处分不出两个端点。"},
    {"seam {n} is too narrow to form representable endpoints around {n} m",
     "接缝 {0} 的窗长太小，在里程 {1} m 处分不出两个端点。"},
    {"seam {n} names segment {n}, which has no following segment to form a boundary with; the "
     "profile has {n} segments",
     "接缝 {0} 的前段序号是 {1}，而段表只有 {2} 段，它后面没有相邻的段。请改选前段。"},
    {"seam {n} names segment {n}, which has no following segment to form a boundary with",
     "接缝 {0} 的前段序号是 {1}，它后面没有相邻的段。请改选前段。"},
    {"seam {n} names segment {n}, which already carries a seam window; one boundary takes one "
     "window",
     "接缝 {0} 的前段是段 {1}，那个交界处已经有一条接缝。"},
    {"seam {n} names segment {n}, whose boundary already has a seam window",
     "接缝 {0} 的前段是段 {1}，那个交界处已经有一条接缝。"},
    {"seam {n} has half window {n} m, which reaches past an adjacent segment (left {n} m, right "
     "{n} m)",
     "接缝 {0} 的半窗 {1} m 超出了相邻的段（左 {2} m，右 {3} m）。请缩短窗长。"},
    {"half the window of seam {n} reaches past an adjacent segment",
     "接缝 {0} 的半窗超出了相邻的段。请缩短窗长。"},
    {"seam windows overlap between stations {n} m and {n} m",
     "里程 {0} m 到 {1} m 之间有两个接缝窗口重叠。请缩短接缝窗长。"},

    // --- Irregularities ---
    {"station-grid spacing must be positive", "采样间距必须为正。"},
    {"station-grid end must exceed its start", "采样终点必须大于起点。"},
    {"station-grid spacing must divide the stated interval",
     "采样终点与采样起点之差必须是采样间距的整数倍。"},
    {"station-grid sample count is not representable",
     "无法表示采样点数。请检查采样范围和采样间距。"},
    {"station-grid spacing violates the highest-frequency Nyquist limit",
     "采样间距必须小于最短波长的一半。请减小采样间距，或加长最短波长。"},
    {"placement end must exceed its start", "激励终点必须大于起点。"},
    {"placement must lie within the station grid", "激励范围必须在采样范围之内。"},
    {"both placement fade lengths must be positive", "渐入和渐出长度都必须为正。"},
    {"placement fade windows overlap", "渐入长度与渐出长度之和不能超过激励终点与激励起点之差。"},
    {"<> must coincide with a station-grid knot", "{0}必须落在采样点上。"},
    {"frequency_count must be at least two", "频点数至少为 2。"},
    {"maximum_cycles_per_meter must be finite", "最短波长为零或太小，它的倒数不是有限的数。"},
    {"minimum_cycles_per_meter must be finite", "最长波长为零或太小，它的倒数不是有限的数。"},
    {"minimum_cycles_per_meter must be positive", "最长波长必须是有限的正数。"},
    {"maximum_cycles_per_meter must exceed the minimum", "最短波长必须大于 0，并且小于最长波长。"},
    {"composite irregularity requires one transition between adjacent components",
     "相邻两个谱分量之间要有一个过渡区间。"},
    {"composite irregularity transitions must be ordered, nonoverlapping and inside the station "
     "grid",
     "各过渡区间必须按顺序排列、互不重叠，并且在采样范围之内。"},
    {"natural cubic spline: a value is not finite", "数据里有的值不是有限的数。"},
    {"std::bad_alloc", "内存不够。请检查有没有填得过大的长度或数量。"},
    {"Over the {n} m active interval, the relative phases of the harmonics repeat every {n} m.",
     "在 {0} m 的激励范围内，各谐波的相对相位每 {1} m 重复一次。"},
    {"$.track_station_meters[{n}] repeats the station at index {n}",
     "数据里序号 {1} 和 {0} 的里程相同。"},
    {"$.track_station_meters[{n}] must be strictly greater than its predecessor",
     "数据里的里程必须递增，而序号 {0} 处比前一个小。"},
    {"$.track_station_meters and $.{} must have the same length, but there are {n} and {n}",
     "数据里的里程有 {1} 个，“{0}”有 {2} 个，两者的个数必须相同。"},
    {"$.track_station_meters and $.{} must each contain at least two values",
     "数据里的里程和“{0}”都至少要有两个值。"},

    // --- Data files ---
    {"cannot read {} '{}'", "读不到文件“{1}”。"},
    {"could not open {} '{}'", "打不开文件“{1}”。"},
    {"could not read {} '{}'", "读不到文件“{1}”。"},
    {"invalid JSON syntax at byte {n} in {} (parse_error.{n})",
     "文件不是有效的 JSON：第 {0} 字节附近有语法错误，位置在 {1}。"},
    {"duplicate JSON object key at {}", "文件里的 {0} 写了不止一次。"},
    {"$ must be a JSON object", "文件的内容必须是一个 JSON 对象。"},
    {"{}$.{} is an unknown key", "文件里的字段“{1}”无法识别。请核对字段名。"},
    {"{}$.{} is required", "文件里缺少“{1}”。"},
    {"{}$.{} must be a positive integer", "文件里的“{1}”必须是正整数。"},
    {"{}$.{} is only allowed with '{}' or '{}'",
     "文件里的“{1}”只适用于“{2}”或“{3}”，请删去这个字段。"},
    {"{}$.{} must be '{}' or '{}' for BDF",
     "使用 BDF 时，文件里的“{1}”必须填“{2}”或“{3}”。"},
    {"{}$.{}.kind names an unknown force element kind '{}'",
     "文件里“{1}.kind”指定的力元种类“{2}”无法识别。请核对种类名称。"},
    {"missing required key $.{}", "文件里缺少“{0}”。"},
    {"{}$.{} must be a JSON object", "文件里的“{1}”必须是一个对象。"},
    {"{}$.{} must be a JSON array", "文件里的“{1}”必须是一个列表。"},
    {"{}$.{} must be a JSON string", "文件里的“{1}”必须是一段文字。"},
    {"{}$.{} must be a finite JSON number", "文件里的“{1}”必须是有限的数。"},
    {"$.{} must be a non-empty {}", "文件里的“{0}”不能为空。"},
    {"$.coordinate_frame must be '{}', the only convention this loader implements",
     "文件里的字段 coordinate_frame 必须填“{0}”。"},
    {"{} is a {} '{}' containing a character outside [A-Za-z0-9._-]; an identifier is a name, not "
     "a path or a sentence",
     "名称“{2}”里只能有英文字母、数字、点、下划线和连字符。"},
    {"$.series_identifier is '{}', but the field manifest references '{}'",
     "数据文件里的序列标识是“{0}”，清单引用的是“{1}”，两者必须相同。"},
    {"$.track_irregularity_identifier is '{}', but the caller requested '{}'",
     "清单里的数据标识是“{0}”，工程里填的是“{1}”，两者必须相同。"},

    // --- Simulation settings ---
    {"simulation sample clock: terminal time must be positive", "时长必须为正。"},
    {"simulation sample clock: sample period must be positive", "输出间隔必须为正。"},
    {"simulation sample clock: terminal time must be an integer multiple of the sample period",
     "时长必须是输出间隔的整数倍。"},
    {"playback frame interval must be positive", "回放帧间隔必须为正。"},
    {"core_count must be a positive integer", "核心数必须是正整数。"},
    {"advance budget must be positive", "内部步数预算必须为正。"},
    {"step size must be positive", "名义步长必须为正。"},
    {"Newmark configuration: nonlinear_solver.maximum_iterations must be positive",
     "Newton 迭代上限必须为正。"},
    {"the run requires at least {n} internal steps at the nominal step size",
     "按名义步长，这次运行至少需要 {0} 个内部步。请加大内部步数预算。"},
    {"a positive tolerance is required", "有一项绝对容差还没有填写，请填一个正数。"},
    {"a positive scale is required", "有一项尺度还没有填写，请填一个正数。"},
    {"scale must be positive and finite (value {n})", "尺度必须是有限的正数，现在是 {0}。"},
    {"continuous-state tolerances: absolute tolerance at entry {n} must be finite and positive "
     "(value {n})",
     "绝对容差必须是有限的正数，现在是 {1}。"},
    {"'jacobian_increment_rule' is one of '{}', '{}', not '{}'",
     "雅可比矩阵差分增量规则请选择“{0}”或“{1}”。"},
    {"continuous-state tolerances: relative tolerance must be finite and non-negative (value {n})",
     "相对容差必须是有限的非负数，现在是 {0}。"},
    {"Radau5 core: relative tolerance must exceed 1e-15 (value {n})",
     "五阶 Radau 法的相对容差必须大于 1e-15，现在是 {0}。"},
    {"Radau5 core: absolute/relative tolerance ratio is invalid (value {n})",
     "五阶 Radau 法的绝对容差与相对容差相差太大，两者之比不是有限的正数。绝对容差现在是 {0}。"},
};

// Read only where a sentence above has <>.
constexpr Sentence kPhrases[] = {
    {"joint '{}'", "铰“{0}”"},
    {"joint '{}' about {}", "铰“{0}”绕 {1} 轴"},
    {"body '{}' along {}", "刚体“{0}”沿世界坐标系 {1} 轴的分量"},
    {"the turning of body '{}'", "刚体“{0}”的转动"},

    {"nominal_angle_radians", "名义角度（nominal_angle_radians）"},
    {"additional_torque_newton_meters", "附加力矩（additional_torque_newton_meters）"},
    {"force_newtons", "力（force_newtons）"},
    {"stiffness", "刚度"},
    {"damping", "阻尼"},
    {"rotational damping", "转动阻尼"},
    {"translational stiffness", "平动刚度"},
    {"translational damping", "平动阻尼"},

    {"nominal_friction * nominal_load_newtons", "名义摩擦系数与名义载荷之积"},
    {"lateral_slip_stiffness_newtons", "横向滑移刚度"},
    {"sliding_slip", "滑动滑移量"},
    {"sliding_force_newtons", "滑动力"},
    {"inflation_pressure_kilopascals", "胎压"},
    {"nominal_width_meters", "名义宽度"},
    {"relaxation_length_meters", "松弛长度"},

    {"left", "左侧"},
    {"right", "右侧"},

    {"grade", "纵断面"},
    {"superelevation", "超高"},
    {"placement start", "激励起点"},
    {"placement end", "激励终点"},
    {"fade-in end", "渐入段终点"},
    {"fade-out start", "渐出段起点"},
};

// The file path or the property precedes the force and row in a time curve.
constexpr Sentence kTimeCurveErrors[] = {
    {"{} (<> '{}').<>.constant_value is only valid on its own in set_property",
     "{1}“{2}”的{3}只能在修改时单独使用 constant_value。新建时请直接填数值或时间曲线。"},
    {"{} (<> '{}').<>.constant_value must be a finite JSON number",
     "{1}“{2}”的{3}常量必须是有限数。"},
    {"{} (<> '{}').<> must be a finite number or a time curve",
     "{1}“{2}”的{3}应填有限数或包含 interpolation 和 points 的时间曲线。"},
    {"{} (<> '{}').<>.interpolation names an unknown interpolation '{}'",
     "{1}“{2}”的{3}无法识别插值方式“{4}”。请填 natural_cubic 或 smooth_step5。"},
    {"{} (<> '{}').<>.interpolation must be a JSON string",
     "{1}“{2}”的{3}插值方式应填 natural_cubic 或 smooth_step5。"},
    {"{} (<> '{}').<>.points must be a JSON array", "{1}“{2}”的{3}时间表应填一个列表。"},
    {"{} (<> '{}').<> row {n} must be a JSON object",
     "{1}“{2}”的{3}时间表第 {4} 行须填写时刻和数值。"},
    {"{} (<> '{}').<> row {n}.{} is required",
     "{1}“{2}”的{3}时间表第 {4} 行缺少“{5}”。"},
    {"{} (<> '{}').<> row {n}.{} is an unknown key",
     "{1}“{2}”的{3}时间表第 {4} 行有未知字段“{5}”。请只填 time_seconds 和 value。"},
    {"{} (<> '{}').<> row {n}.{} must be a finite JSON number",
     "{1}“{2}”的{3}时间表第 {4} 行的“{5}”必须是有限数。"},
    {"{} (<> '{}').<>.{} is required", "{1}“{2}”的{3}时间表缺少“{4}”。"},
    {"{} (<> '{}').<>.{} is an unknown key",
     "{1}“{2}”的{3}时间表有未知字段“{4}”。请只填 interpolation 和 points。"},
    {"{} (<> '{}').<> is required", "{1}“{2}”缺少{3}。"},
};

// Where a reason comes from. The Chinese leaves it out.
constexpr std::string_view kSources[] = {
    "TrackScalarProfile: ",
    "TrackVerticalProfile: ",
    "AAR track-irregularity generator: ",
    "ERRI B176 track-irregularity generator: ",
    "track-irregularity placement: ",
    "lateral: ",
    "vertical: ",
    "gauge: ",
    "roll: ",
};

// What stands at the places of the English. A name can hold any words, so that a text may be
// divided in more than one way.
struct Part {
    char kind;  // What follows the opening bracket: of {}, {n}, <> or <sentence>.
    std::string_view text;
};
struct Division {
    std::vector<Part> parts{};
    bool only_one{true};
};

// Nothing where the text is not this English.
std::optional<Division> Divide(std::string_view text, std::string_view english) {
    std::vector<std::string_view> fixed;
    Division division;
    auto& parts = division.parts;
    for (;;) {
        const auto open = english.find_first_of("{<");
        fixed.push_back(english.substr(0, open));
        if (open == english.npos) break;
        parts.push_back({english[open + 1], {}});
        english.remove_prefix(english.find_first_of("}>", open) + 1);
    }
    if (parts.empty()) return text == fixed.front() ? std::optional(division) : std::nullopt;
    if (!text.starts_with(fixed.front())) return std::nullopt;
    text.remove_prefix(fixed.front().size());
    if (!text.ends_with(fixed.back())) return std::nullopt;
    text.remove_suffix(fixed.back().size());

    // The pieces between them as far to the left as they go, and then as far to the right.
    std::size_t begin = 0;
    for (std::size_t i = 0; i + 1 < parts.size(); ++i) {
        const auto found = text.find(fixed[i + 1], begin);
        if (found == text.npos) return std::nullopt;
        parts[i].text = text.substr(begin, found - begin);
        begin = found + fixed[i + 1].size();
    }
    parts.back().text = text.substr(begin);
    for (std::size_t i = parts.size() - 1, end = text.size(); i > 0; --i) {
        const auto found = text.substr(0, end).rfind(fixed[i]);
        division.only_one &= text.data() + found + fixed[i].size() == parts[i].text.data();
        end = found;
    }
    return division;
}

// The one of these sentences that the text is, in Chinese. Nothing where it could be read in more
// than one way.
std::optional<std::string> Translate(std::string_view text, std::span<const Sentence> sentences) {
    const auto say = [](const Part& part) -> std::optional<std::string> {
        if (part.kind == '>') {
            for (const auto kind : vehicle_project::kForceElementKinds) {
                if (part.text == vehicle_project::DescribeElementKind(kind))
                    return vehicle_project_editing::ElementKindTitle(kind).zh;
            }
            return Translate(part.text, kPhrases);
        }
        if (part.kind == 's') return Translate(part.text, kSentences);
        // Digits, signs and points, and what inf and nan are written with.
        if (part.kind == 'n' && (part.text.empty() ||
                                 part.text.find_first_not_of("0123456789+-.einfa") !=
                                     std::string_view::npos))
            return std::nullopt;
        return std::string(part.text);
    };
    std::optional<std::string> translation;
    for (const auto& [english, chinese] : sentences) {
        const auto division = Divide(text, english);
        if (!division) continue;
        std::vector<std::string> said;
        for (const auto& part : division->parts)
            if (auto words = say(part)) said.push_back(*std::move(words));
        if (division->only_one && said.size() != division->parts.size()) continue;
        if (translation || !division->only_one) return std::nullopt;
        std::string& written = translation.emplace();
        for (std::size_t i = 0; i < chinese.size(); ++i) {
            if (chinese[i] != '{') {
                written += chinese[i];
                continue;
            }
            written += said[static_cast<std::size_t>(chinese[i + 1] - '0')];
            i += 2;
        }
    }
    return translation;
}

// Every bracket of the English opens a place, and every {0}, {1} and so on of the Chinese stands
// for one of them.
consteval bool HavePlacesThatFit(std::span<const Sentence> sentences) {
    for (const auto& [english, chinese] : sentences) {
        char places = '0';
        for (std::size_t i = 0; i < english.size(); ++i) {
            if (english[i] != '{' && english[i] != '<') continue;
            const auto rest = english.substr(i);
            if (!rest.starts_with("{}") && !rest.starts_with("{n}") && !rest.starts_with("<>") &&
                !rest.starts_with("<sentence>"))
                return false;
            ++places;
        }
        for (char before = 0; const char c : chinese) {
            if (before == '{' && !(c >= '0' && c < places)) return false;
            before = c;
        }
    }
    return true;
}
static_assert(HavePlacesThatFit(kSentences));
static_assert(HavePlacesThatFit(kPhrases));
static_assert(HavePlacesThatFit(kTimeCurveErrors));

}  // namespace

std::optional<std::string> ReasonInChinese(std::string_view reason) {
    for (const auto source : kSources) {
        if (!reason.starts_with(source)) continue;
        reason.remove_prefix(source.size());
        break;
    }
    if (auto message = Translate(reason, kTimeCurveErrors)) return message;
    return Translate(reason, kSentences);
}

}  // namespace orvd::vehicle_modeling_service
