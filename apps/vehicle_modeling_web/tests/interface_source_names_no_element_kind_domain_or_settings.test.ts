import assert from 'node:assert/strict';
import { readdirSync, readFileSync, statSync } from 'node:fs';
import { join, relative } from 'node:path';
import { test } from 'node:test';

import ts from 'typescript';

// The interface draws what the service and its server describe and knows none
// of it: no element kind, no settings word, none of the properties of a rigid
// body and the joints that attach it nor of the three orientations a project
// holds, no domain or row of the model tree, no title the service gives, and
// nothing of the starting points it is offered, their names, titles,
// descriptions and categories, may stand in its source.
// Kind names, property names, starting points' names and the longer settings
// words are distinctive and may stand nowhere, comments included; the two
// short settings words and every title, description and category are looked
// for as a whole text in code and markup, where knowledge of them would act.
// The starting points are read from this app's catalogue, so that every one it
// offers is looked for.

const elementKinds = [
  'rigid_body',
  'fixed_frame',
  'revolute_joint',
  'ball_rpy_joint',
  'weld_joint',
  'translational_spring_damper',
  'roll_spring_damper_couple',
  'series_spring_viscous_damper',
  'point_to_point_series_spring_bilinear_damper',
  'saturated_piecewise_linear_damper',
  'reference_frame_linear_bushing',
  'point_to_point_linear_spring_damper',
  'point_to_point_hysteretic_spring',
  'point_plane_contact',
  'revolute_spring_damper',
  'prescribed_force',
  'frame_pair_constraint',
  'distance_constraint',
  'coordinate_coupling_constraint',
  'contact_carrier',
  'contact_interface',
  'visual_box',
  'visual_cylinder',
  'visual_sphere',
  'visual_axes',
];

const distinctiveSettingsWords = ['simulation_settings', 'gravity', 'vehicle_identity', 'contact_computation', 'track_cross_section', 'track_irregularity', 'longitudinal_level', 'gauge_narrowing', 'track_roll', 'spectrum_parameters'];
const domainKeys = ['method', 'cvode_bdf2', 'cvode_bdf5', 'radau5', 'newmark', 'zhai',
  'cvode', 'tolerance_ratio',
  'alignment', 'track', 'track_geometry', 'curvature_profile', 'vertical_profile',
  'superelevation_profile', 'segments', 'seam_transitions', 'spectrum', 'components',
  'transitions', 'transition', 'aar5', 'aar6', 'erri_b176_low', 'erri_b176_high',
  'left_arc', 'right_arc', 'straight', 'constant', 'hermite_cubic_blend', 'constant_grade', 'parabolic_vertical_curve', 'circular_vertical_curve', 'seam_transition',
  'advance', 'observation', 'publication'];
const domainCommands = ['solve_preload', 'solve_running_start', 'close_start_on_constraints', 'generate_track_irregularity', 'select_track_irregularity', 'import_irregularity_manifest', 'import_irregularity_columns', 'replace_track_geometry', 'list_track_geometries', 'replace_track_cross_section', 'list_track_cross_sections'];
const settingsWords = [...distinctiveSettingsWords, 'wheel', 'rail'];
const domainMessageTerms = ['relative phases', 'harmonics', 'internal force states of all', 'internal force state of 1', '串联力元的内力状态'];
const workerProtocolWords = ['orvd_simulate_project', 'freeze_project', 'accepted_time_seconds', 'terminal_time_seconds',
  'simulation_results', 'working_directories', 'output_directory', 'COMPLETE', 'failure_result.json', 'original_message'];

/**
 * The properties of a rigid body and of the joints that attach it: which end is which and what only a free body has
 * come from the service; and the three orientations a project holds, which the service names as rotations.
 */
const propertyNames = ['speed_meters_per_second', 'duration_seconds', 'sample_period_seconds',
  'frame_period_seconds', 'core_count', 'jacobian_increment_rule',
  'maximum_internal_steps_per_advance', 'may_be_redundant',
  'step_size_seconds', 'relative_tolerance', 'generalized_position_absolute_tolerance',
  'generalized_velocity_absolute_tolerance', 'series_force_absolute_tolerance_newtons',
  'tyre_lateral_force_absolute_tolerance_newtons', 'newton.maximum_iterations',
  ...['translation', 'angle', 'quaternion'].flatMap((family) =>
    ['position_correction', 'velocity_correction', 'acceleration_residual', 'acceleration_reference']
      .map((field) => `newton.scales.${family}.${field}`)),
  ...['series_force', 'tyre_lateral_force'].flatMap((family) =>
    ['correction', 'residual', 'reference'].map((field) => `newton.scales.${family}.${field}`)),
  'minimum_wavelength_meters', 'maximum_wavelength_meters', 'frequency_count', 'realization_seed',
  'station_grid.start_meters', 'station_grid.end_meters', 'station_grid.spacing_meters', 'placement.start_meters', 'placement.end_meters',
  'placement.fade_in_length_meters', 'placement.fade_out_length_meters', 'library_identifier', 'manifest_path',
  ...['lateral', 'vertical', 'gauge', 'roll'].flatMap((channel) => ['file', 'station', 'value'].map((field) => `${channel}_${field}`)),
  'moves_freely_in_world',
  'track_geometry_path', 'track_cross_section_path', 'track_gauge_meters', 'gauge_measuring_depth_meters',
  'rail_profile.profile_identifier', 'rail_profile_identifier', 'rail_cant_radians', 'profile_origin_mode',
  'start_track_station_meters', 'station_node_spacing_meters', 'superelevation_reference_baselength_meters',
  'superelevation_meters', 'start_side', 'start_radius_meters', 'end_side', 'end_radius_meters', 'centerline_upward_grade',
  'start_centerline_upward_grade', 'end_centerline_upward_grade', 'start_superelevation_meters',
  'end_superelevation_meters', 'after_segment', 'before_segment', 'window_length_meters',
  'mass_kilograms',
  'center_of_mass_in_body_frame_meters',
  'inertia_moments_about_center_of_mass_kilogram_square_meters',
  'inertia_products_about_center_of_mass_kilogram_square_meters',
  'initial_state.position_meters',
  'initial_state.rotation_reference_from_body',
  'initial_state.position_radians',
  'initial_state.roll_pitch_yaw_angles_radians',
  'parent_frame_name',
  'child_frame_name',
  'axis_in_parent_frame',
  'damping_newton_metre_seconds_per_radian',
  'force_newtons', 'nominal_angle_radians', 'additional_torque_newton_meters',
  'natural_cubic', 'smooth_step5',
  'default_roll_pitch_yaw_angles_radians',
  'placement.rotation_local_track_from_body',
  'rotation_in_body_frame',
  'rotation_body_from_nonspinning_wheel_profile',
];

/** The titles the service gives, in both languages, as the contracts state them: rows of the model tree, kinds, the attachment's, and property sections. */
const titles = [
  ['Direction frame', '方向坐标系'], ['Application frame', '作用点坐标系'],
  ['Vector in direction frame', '方向坐标系中的向量'],
  ['Force (N)', '力 (N)'], ['Nominal angle (rad)', '名义角度 (rad)'],
  ['Additional torque (N·m)', '附加力矩 (N·m)'],
  ['Nominal angular velocity (rad/s)', '名义角速度 (rad/s)'],
  ['Time (s)', '时间 (s)'], ['Constant', '常量'],
  ['Natural cubic spline', '自然三次样条'], ['Quintic smooth step', '五次平滑过渡'],
  ['Internal force settings', '内力数值设置'],
  'Grid: track frame', '网格：线路坐标系',
  ['CVODE BDF2', '后向差分（最高二阶）'],
  ['CVODE BDF5', '后向差分（最高五阶）'],
  ['Radau5', '五阶 Radau 法'],
  ['Newmark', '平均加速度法'],
  ['Zhai', '翟方法'],
  ['Original CVODE formula', 'CVODE 原公式'],
  ['Scale by tolerance ratio', '按容差比定尺度'],
  ['Duration (s)', '时长 (s)'],
  ['Output interval (s)', '输出间隔 (s)'],
  ['Playback frame interval (s)', '回放帧间隔 (s)'],
  ['Core count', '核心数'],
  ['Integration method', '积分方法'],
  ['Jacobian perturbation rule', '雅可比矩阵差分增量规则'],
  ['Internal step budget per run', '每次运行的内部步数预算'],
  ['Relative tolerance', '相对容差'],
  ['Position absolute tolerance', '广义位置绝对容差'],
  ['Velocity absolute tolerance', '广义速度绝对容差'],
  ['Series force absolute tolerance (N)', '串联内力绝对容差 (N)'],
  ['Tyre lateral force absolute tolerance (N)', '轮胎横向力绝对容差 (N)'],
  ['Nominal step size (s)', '名义步长 (s)'],
  ['Maximum Newton iterations', 'Newton 迭代上限'],
  ['Translation position correction (m)', '平动位置修正尺度 (m)'],
  ['Translation velocity correction (m/s)', '平动速度修正尺度 (m/s)'],
  ['Translation acceleration residual (m/s²)', '平动加速度残差尺度 (m/s²)'],
  ['Translation acceleration reference (m/s²)', '平动加速度参考尺度 (m/s²)'],
  ['Angle position correction (rad)', '转角位置修正尺度 (rad)'],
  ['Angle velocity correction (rad/s)', '转角速度修正尺度 (rad/s)'],
  ['Angle acceleration residual (rad/s²)', '转角加速度残差尺度 (rad/s²)'],
  ['Angle acceleration reference (rad/s²)', '转角加速度参考尺度 (rad/s²)'],
  ['Quaternion position correction (1)', '四元数位置修正尺度 (1)'],
  ['Quaternion velocity correction (1/s)', '四元数速度修正尺度 (1/s)'],
  ['Quaternion acceleration residual (1/s²)', '四元数加速度残差尺度 (1/s²)'],
  ['Quaternion acceleration reference (1/s²)', '四元数加速度参考尺度 (1/s²)'],
  ['Series force correction (N)', '串联内力修正尺度 (N)'],
  ['Series force residual (N)', '串联内力残差尺度 (N)'],
  ['Series force reference (N)', '串联内力参考尺度 (N)'],
  ['Tyre lateral force correction (N)', '轮胎横向力修正尺度 (N)'],
  ['Tyre lateral force residual (N)', '轮胎横向力残差尺度 (N)'],
  ['Tyre lateral force reference (N)', '轮胎横向力参考尺度 (N)'],
  ['Generate from spectrum', '按谱生成'], ['Spectrum parameters', '谱参数'], ['Random seed', '随机种子'],
  ['Spectrum components', '谱分量'], ['Spectrum transitions', '谱过渡区间'], ['Transition interval', '过渡区间'],
  ['Spectrum', '谱种类与等级'], ['AAR5', 'AAR5'], ['AAR6', 'AAR6'],
  ['ERRI B176 low', 'ERRI B176 低干扰'], ['ERRI B176 high', 'ERRI B176 高干扰'],
  ['Sampling start', '采样起点'], ['Sampling end', '采样终点'], ['Sample spacing', '采样间距'],
  ['Excitation start', '激励起点'], ['Excitation end', '激励终点'], ['Fade-in length', '渐入长度'], ['Fade-out length', '渐出长度'],
  ['Minimum wavelength', '最短波长'], ['Maximum wavelength', '最长波长'], ['Frequency count', '频点数'],
  ['Transition start', '过渡起点'], ['Transition end', '过渡终点'],
  ['Source', '来源'], ['Dataset identifier', '数据标识'], ['Manifest', '清单'], ['Referenced series files', '清单引用的序列文件'],
  ['Track irregularity', '轨道不平顺'], ['Select dataset', '选用数据'], ['Import manifest and series', '导入清单和序列'],
  ['Import CSV or TSV', '导入 CSV 或 TSV'], ['Gauge after narrowing', '扣除缩窄后的轨距'],
  ['Alignment (+right)', '方向（向右为正）'], ['Longitudinal level (+down)', '高低（向下为正）'],
  ['Gauge narrowing (+narrower)', '轨距缩窄（变窄为正）'], ['Cross level (+right rail down)', '水平角（右轨下沉为正）'],
  ['Line geometry', '线形'], ['Track cross section', '铺轨横断面'], ['Replace cross section', '替换横断面'],
  ['Nominal gauge', '名义轨距'], ['Track gauge', '轨距'], ['Gauge measuring depth', '轨距测量深度'], ['Rail profile', '钢轨廓形'],
  ['Rail cant', '轨底坡'],
  ['Line parameters', '线形参数'], ['Horizontal alignment', '平面'], ['Longitudinal profile', '纵断面'],
  ['Superelevation', '超高'], ['Segments', '段表'], ['Seams', '接缝表'],
  ['Start station', '起点里程'], ['Station node spacing', '站位节点间距'], ['Superelevation reference baselength', '超高参考基长'],
  ['Straight', '直线'], ['Left circular curve', '左圆曲线'], ['Right circular curve', '右圆曲线'],
  ['Hermite cubic transition', 'Hermite 三次缓和段'], ['Hermite cubic transition', 'Hermite 三次过渡段'],
  ['Constant grade', '等坡段'], ['Parabolic vertical curve', '抛物线竖曲线'], ['Circular vertical curve', '圆弧竖曲线'],
  ['Constant', '常值段'], ['Seam', '接缝'],
  ['Station', '里程'], ['Centerline', '中心线'], ['Elevation', '高程'], ['Level difference', '超高值'],
  ['Inertial Y', '惯性系 Y'], ['Inertial X', '惯性系 X'], ['Left', '左弯'], ['Right', '右弯'],
  ['Start side', '起点侧别'], ['Start radius', '起点半径'], ['End side', '终点侧别'], ['End radius', '终点半径'],
  ['Shape', '段型'], ['Length', '长度'], ['Radius', '半径'], ['Grade', '坡度'],
  ['Start grade', '起点坡度'], ['End grade', '终点坡度'], ['Start level difference', '起点超高'], ['End level difference', '终点超高'],
  ['After segment', '前段序号'], ['Before segment', '后段序号'], ['Window length', '接缝窗长'],
  ['Replace line geometry', '替换线形'],
  ['Globals', '全局'],
  ['Gravity', '重力加速度'],
  ['Model identity', '模型标识'],
  ['Initial conditions', '初始条件'],
  ['Views', '观察视角'],
  ['Bodies', '刚体'],
  ['Markers', '标记点'],
  ['Geometry', '几何'],
  ['Owner not found', '归属未解析'],
  ['Joints', '铰'],
  ['Force elements', '力元'],
  ['Constraints', '约束'],
  ['Wheel-rail', '轮轨'],
  ['Wheel', '车轮'],
  ['Rail', '钢轨'],
  ['Contact computation', '接触计算'],
  ['Contact carriers', '接触承载体'],
  ['Track', '线路'],
  ['Subsystems', '子系统'],
  ['Rigid body', '刚体'],
  ['Marker', '标记点'],
  ['Revolute joint', '转动铰'],
  ['Ball joint', '球铰'],
  ['Weld joint', '固结铰'],
  ['Translational spring-damper', '平动弹簧阻尼'],
  ['Roll spring-damper couple', '侧滚弹簧阻尼力偶'],
  ['Series spring and viscous damper', '串联弹簧粘滞阻尼'],
  ['Point-to-point series spring and bilinear damper', '点对点串联弹簧双线性阻尼'],
  ['Saturated piecewise-linear damper', '饱和分段线性阻尼'],
  ['Linear bushing in the reference frame', '参考坐标系线性衬套'],
  ['Point-to-point linear spring-damper', '点对点线性弹簧阻尼'],
  ['Point-to-point hysteretic spring', '点对点迟滞弹簧'],
  ['Contact carrier', '接触承载体'],
  ['Wheel-rail contact', '轮轨接触'],
  ['Simulation settings', '仿真设置'],
  ['Attachment', '挂接'],
  ['6 DOF', '六自由度'],
  ['Not attached', '未接入'],
  ['Attachment unclear', '挂接不明'],
  ['Joint', '铰'],
  ['Held at', '挂接在'],
  ['Hangs on a joint', '由铰挂接'],
  ['Mass and inertia', '质量与惯量'],
  ['Preview placement', '预览摆放'],
].flat();

/** The starting points of this app's catalogue: their names, and their titles, descriptions and categories in both languages. */
const catalogue = JSON.parse(readFileSync(join(import.meta.dirname, '..', 'project_starting_point_catalogue.json'), 'utf8')).starting_points as {
  name: string;
  title: { en: string; zh: string };
  description: { en: string; zh: string };
  category: { en: string; zh: string };
}[];
const startingPointNames = catalogue.map((entry) => entry.name);
const startingPointTexts = catalogue.flatMap((entry) => [entry.title, entry.description, entry.category]).flatMap((text) => [text.en, text.zh]);

const source = join(import.meta.dirname, '..', 'src');

function files(directory: string): string[] {
  return readdirSync(directory).flatMap((name) => {
    const path = join(directory, name);
    return statSync(path).isDirectory() ? files(path) : [path];
  });
}

/** Every string, template text and markup text of a file, trimmed, with its line. */
function textsOf(path: string, content: string): { text: string; line: number }[] {
  const file = ts.createSourceFile(path, content, ts.ScriptTarget.ES2022, true, path.endsWith('.tsx') ? ts.ScriptKind.TSX : ts.ScriptKind.TS);
  const found: { text: string; line: number }[] = [];
  const visit = (node: ts.Node): void => {
    if (ts.isStringLiteralLike(node) || ts.isJsxText(node) || ts.isTemplateLiteralToken(node)) {
      found.push({ text: node.text.trim(), line: file.getLineAndCharacterOfPosition(node.getStart(file)).line + 1 });
    }
    ts.forEachChild(node, visit);
  };
  visit(file);
  return found;
}

test('the interface’s source names no element kind, no settings word, no such property, no row of the model tree, no title the service gives and no starting point', () => {
  const token = (word: string) => new RegExp(`(?<![A-Za-z0-9_.])${word.replaceAll('.', '\\.')}(?![A-Za-z0-9_])`);
  const found: string[] = [];
  for (const path of files(source)) {
    const content = readFileSync(path, 'utf8');
    const where = relative(source, path);
    content.split('\n').forEach((line, index) => {
      for (const word of [...elementKinds, ...distinctiveSettingsWords, ...propertyNames, ...domainCommands, ...domainMessageTerms, ...workerProtocolWords, ...startingPointNames]) if (token(word).test(line)) found.push(`${where}:${index + 1}: ${word}`);
    });
    if (!/\.tsx?$/.test(path)) continue;
    for (const { text, line } of textsOf(path, content)) {
      if (settingsWords.includes(text) || domainKeys.includes(text) || titles.includes(text) || startingPointTexts.includes(text)) found.push(`${where}:${line}: '${text}'`);
    }
  }
  assert.deepEqual(found, []);
});
