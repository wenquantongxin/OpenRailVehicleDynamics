// In-process client. Confine each session to one serial executor.
// This file uses the same library and protocols on Linux and iOS.
import Foundation
import ORVDEngine

struct ORVDError: LocalizedError {
    let message: String
    var errorDescription: String? { message }
    init(_ text: String) { message = text }
}

struct ORVDCurve: Sendable {
    struct Point: Sendable {
        let time: Double
        let value: Double
    }
    let channel: String
    let unit: String
    let segments: [[Point]]
}

final class ORVDSession {
    typealias Object = [String: Any]
    private let handle: OpaquePointer
    private let root: URL

    init(root: URL) throws {
        guard let h = orvd_create(root.path, root.path) else {
            throw ORVDError("无法加载模型库和线路库")
        }
        self.root = root
        handle = h
    }

    deinit { orvd_destroy(handle) }

    private func decode(_ raw: UnsafePointer<CChar>?) throws -> Object {
        guard let raw else { throw ORVDError("引擎未返回数据") }
        let data = Data(String(cString: raw).utf8)
        guard let obj = try JSONSerialization.jsonObject(with: data) as? Object else {
            throw ORVDError("无法解析引擎返回值")
        }
        return obj
    }

    @discardableResult
    func request(_ command: String, _ params: Object = [:], result: URL? = nil) throws -> Object {
        var payload = params
        payload["id"] = 1
        payload["command"] = command
        if let result { payload["result_directory"] = result.path }
        let data = try JSONSerialization.data(withJSONObject: payload)
        let json = String(decoding: data, as: UTF8.self)
        let reply = try decode(result == nil ? orvd_model(handle, json) : orvd_result(handle, json))
        guard reply["ok"] as? Bool == true, let obj = reply["result"] as? Object else {
            throw ORVDError("\(command) · \(reply)")
        }
        return obj
    }

    func load(_ name: String) throws {
        let app = root.appendingPathComponent("apps/vehicle_modeling_web")
        let data = try Data(contentsOf: app.appendingPathComponent("project_starting_point_catalogue.json"))
        let catalogue = try JSONSerialization.jsonObject(with: data) as? Object
        let entries = catalogue?["starting_points"] as? [Object]
        guard let entry = entries?.first(where: { $0["name"] as? String == name }),
              let source = entry["source"] as? Object else { throw ORVDError("找不到模型 \(name)") }
        if let example = source["example"] as? Object, let file = example["file"] as? String,
           let template = example["run_template_path"] as? String,
           let settings = example["simulation_settings_path"] as? String {
            try request("new_project_from_example", [
                "file": root.appendingPathComponent(file).path,
                "run_template_path": app.appendingPathComponent(template).path,
                "simulation_settings_path": app.appendingPathComponent(settings).path
            ])
        } else if let mechanism = source["mechanism"] as? [String: String],
                  let id = mechanism["name"] {
            try request("new_project_from_template", [
                "directory": root.appendingPathComponent("mechanism_library/\(id)").path,
                "name": id
            ])
        } else { throw ORVDError("请选择机构或车辆示例") }
        try check()
    }

    func check() throws {
        let state = try request("check")
        guard state["passed"] as? Bool == true else { throw ORVDError("装配检查失败 · \(state)") }
    }

    func changeLink(to metres: Double) throws -> [String] {
        let element = ["kind": "fixed_frame", "name": "coupler_end"]
        try request("set_property", ["subject": ["element": element],
            "property": "position_in_body_frame_meters", "value": [metres, 0, 0]])
        var p: Object = ["held_joints": ["crank_bearing"], "held_free_bodies": [], "preview": true]
        let predicted = try request("close_start_on_constraints", p)
        p["preview"] = false
        let actual = try request("close_start_on_constraints", p)
        guard NSDictionary(dictionary: predicted).isEqual(to: actual),
              let report = actual["report"] as? [Object] else { throw ORVDError("闭合预览与实际结果不同") }
        try check()
        return report.compactMap { $0["text"] as? String }
    }

    func freeze(to directory: URL) throws -> URL {
        let reply = try request("freeze_project", ["directory": directory.path])
        guard let path = reply["file"] as? String else { throw ORVDError("未生成工程快照") }
        return URL(fileURLWithPath: path)
    }

    func simulate(project: URL, output: URL) throws -> (samples: Int, simulatedSeconds: Double?) {
        let reply = try decode(orvd_simulate(handle, project.path, project.deletingLastPathComponent().path,
                                             output.path, nil, nil))
        guard reply["phase"] as? String == "complete", reply["stopped_by_constraints"] == nil,
              let count = reply["sample_count"] as? Int else { throw ORVDError("仿真中止 · \(reply)") }
        return (count, reply["accepted_time_seconds"] as? Double)
    }

    func curve(result: URL, table: String, object: String? = nil,
               quantity: String? = nil, pixels: Int = 360) throws -> ORVDCurve {
        let data = try request("open_result", result: result)
        let listing = try request("list_channels", ["table": table], result: result)
        guard let end = data["terminal_time_nanoseconds"] as? Int64,
              let channels = listing["channels"] as? [Object],
              let i = channels.firstIndex(where: { item in
                  (object == nil || item["object"] as? String == object) &&
                  (quantity == nil || item["quantity"] as? String == quantity)
              }) else { throw ORVDError("没有匹配的曲线通道") }
        let response = try request("read_curves", ["table": table, "channel_indices": [i],
             "pixel_width": pixels, "start_nanoseconds": 0, "end_nanoseconds": end], result: result)
        guard let curves = response["curves"] as? [Object],
              let parts = curves.first?["segments"] as? [[[NSNumber]]], !parts.isEmpty else {
            throw ORVDError("曲线数据为空")
        }
        let segments = try parts.map { points in
            try points.map { point -> ORVDCurve.Point in
                guard point.count == 2 else { throw ORVDError("采样点格式错误") }
                return .init(time: point[0].doubleValue / 1e9, value: point[1].doubleValue)
            }
        }
        let label = [channels[i]["object"], channels[i]["quantity"]]
            .compactMap { $0 as? String }.joined(separator: " · ")
        return .init(channel: label, unit: channels[i]["unit"] as? String ?? "", segments: segments)
    }
}

// The simulator host and the Linux static-link test use the same entry point.
// No subprocesses, precomputed curves or alternate dynamics model.
struct ORVDRun: Sendable {
    let samples: Int
    let simulatedSeconds: Double?
    let integrationSeconds: Double?
    let bodies: Int
    let frames: Int
    let closure: [String]
    let curves: [ORVDCurve]

    static func calculate(root: URL, work: URL, example: String, link: Double? = nil) throws -> Self {
        let session = try ORVDSession(root: root)
        let curved = example == "GZ18_aar6_curve"
        try session.load(curved ? "GZ18" : example)
        var changes: [String] = []
        if let link, example == "spring_four_bar" {
            changes = try session.changeLink(to: link)
        }
        if curved {
            try session.request("replace_track_geometry", [
                "track_geometry_path": root.appendingPathComponent(
                    "track_library/geometries/r300_centerline_superelevation_1100m.json").path])
            try session.request("select_track_irregularity", ["library_identifier": "aar6_irregularity"])
            try session.request("set_property", ["subject": ["settings": "simulation_settings"],
                "property": "duration_seconds", "value": "7"])
            try session.check()
        }
        try FileManager.default.createDirectory(at: work, withIntermediateDirectories: true)
        let project = try session.freeze(to: work.appendingPathComponent("snapshot"))
        let dest = work.appendingPathComponent("run")
        let simulation = try session.simulate(project: project, output: dest)
        let scene = try session.request("read_scene", result: dest)
        guard let description = scene["description"] as? ORVDSession.Object,
              let bodies = description["bodies"] as? [ORVDSession.Object],
              let frames = scene["frame_count"] as? Int else {
            throw ORVDError("无法读取回放场景")
        }
        var curves: [ORVDCurve] = []
        if example == "spring_four_bar" {
            curves.append(try session.curve(result: dest, table: "observations.tsv",
                object: "crank", quantity: "angular_velocity_y_radians_per_second"))
            curves.append(try session.curve(result: dest, table: "joint_reactions.tsv",
                object: "coupler_pin", quantity: "force_x_newtons"))
        } else {
            let motion: [String: String] = [
                "double_pendulum": "angular_velocity_y_radians_per_second",
                "geared_pendulum": "angular_velocity_y_radians_per_second",
                "pantograph": "angular_velocity_y_radians_per_second",
                "rectangular_bricard": "angular_velocity_z_radians_per_second",
                "thrown_wing_nut": "angular_velocity_x_radians_per_second"
            ]
            curves.append(try session.curve(result: dest, table: "observations.tsv", quantity: motion[example]))
            if example == "GZ18" || curved || example == "three_car" || example == "IRW" {
                curves.append(try session.curve(result: dest, table: "observations.tsv", quantity: "lateral_meters"))
            }
        }
        return .init(samples: simulation.samples, simulatedSeconds: simulation.simulatedSeconds,
                     integrationSeconds: integrationTime(in: dest), bodies: bodies.count,
                     frames: frames, closure: changes, curves: curves)
    }

    // Read the solver's advance timer before the temporary run directory is removed.
    // A missing performance report should never discard a successful simulation.
    static func integrationTime(in directory: URL) -> Double? {
        struct Report: Decodable { let advance_wall_seconds: Double }
        let url = directory.appendingPathComponent("performance.json")
        guard let data = try? Data(contentsOf: url),
              let seconds = try? JSONDecoder().decode(Report.self, from: data).advance_wall_seconds,
              seconds.isFinite, seconds >= 0 else { return nil }
        return seconds
    }
}

struct TimedRun: Sendable {
    let run: ORVDRun
    let totalSeconds: Double

    init(run: ORVDRun, elapsed: Duration) {
        self.run = run
        let parts = elapsed.components
        totalSeconds = Double(parts.seconds) + Double(parts.attoseconds) / 1e18
    }

    func realTimeFactor(for seconds: Double?) -> Double? {
        guard let simulated = run.simulatedSeconds, simulated.isFinite, simulated >= 0,
              let seconds, seconds.isFinite, seconds > 0 else { return nil }
        let factor = simulated / seconds
        return factor.isFinite ? factor : nil
    }
}
