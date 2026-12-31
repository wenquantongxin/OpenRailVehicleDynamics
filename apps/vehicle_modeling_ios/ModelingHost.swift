import Foundation
import ORVDEngine

typealias Object = [String: Any]

struct HostError: LocalizedError {
    let message: String
    init(_ message: String) { self.message = message }
    var errorDescription: String? { message }
}

func json(_ value: Any) throws -> String {
    String(decoding: try JSONSerialization.data(withJSONObject: value, options: [.withoutEscapingSlashes]), as: UTF8.self)
}

func object(_ text: String) throws -> Object {
    guard let reply = try JSONSerialization.jsonObject(with: Data(text.utf8)) as? Object else {
        throw HostError("引擎消息格式无效")
    }
    return reply
}

private func reply(_ id: Int, _ result: Object) throws -> String {
    try json(["id": id, "ok": true, "result": result, "revision": NSNull(),
              "can_undo": NSNull(), "can_redo": NSNull(), "has_unsaved_changes": NSNull()] as Object)
}

private func refusal(_ id: Int, _ reason: String) throws -> String {
    let error: Object = ["message": reason, "subject": NSNull(), "property": NSNull(), "message_zh": NSNull()]
    return try json(["id": id, "ok": false, "error": error] as Object)
}

final class Engine {
    let handle: OpaquePointer
    init(root: URL) throws {
        guard let engine = orvd_create(root.path, root.path) else { throw HostError("无法读取 ORVD 模型库") }
        handle = engine
    }
    deinit { orvd_destroy(handle) }

    // Caller owns the handle serially. Always copy the borrowed response before another command.
    func exchange(_ request: String, result: Bool = false) throws -> String {
        guard let answer = result ? orvd_result(handle, request) : orvd_model(handle, request) else {
            throw HostError("ORVD 引擎未返回数据")
        }
        return String(cString: answer)
    }
}

struct Locations: Sendable {
    let root: URL
    let projects: URL
    let results: URL
    let scratch: URL

    init(root: URL, testFolder: URL? = nil) {
        self.root = root
        projects = (testFolder ?? URL.documentsDirectory).appendingPathComponent("Projects")
        results = (testFolder ?? URL.cachesDirectory).appendingPathComponent("SimulationResults")
        scratch = (testFolder ?? URL.temporaryDirectory).appendingPathComponent("ORVDProgress")
    }

    func prepare() throws {
        for path in [projects, results, scratch] {
            try FileManager.default.createDirectory(at: path, withIntermediateDirectories: true)
        }
    }

    func startingPoints() throws -> String {
        let app = root.appendingPathComponent("apps/vehicle_modeling_web")
        let data = try Data(contentsOf: app.appendingPathComponent("project_starting_point_catalogue.json"))
        guard let catalogue = try JSONSerialization.jsonObject(with: data) as? Object,
              let points = catalogue["starting_points"] as? [Object] else { throw HostError("无法读取起点目录") }
        let prepared: [Object] = try points.map { point in
            var item = point
            guard let source = item.removeValue(forKey: "source") as? Object else { throw HostError("缺少工程来源") }
            let args: [String: String]
            let command: String
            if let example = source["example"] as? Object, let file = example["file"] as? String,
               let template = example["run_template_path"] as? String,
               let settings = example["simulation_settings_path"] as? String {
                command = "new_project_from_example"
                let path = root.appendingPathComponent(file).path
                item["example_file"] = path
                args = ["file": path, "run_template_path": app.appendingPathComponent(template).path,
                        "simulation_settings_path": app.appendingPathComponent(settings).path]
            } else if let mechanism = source["mechanism"] as? [String: String], let name = mechanism["name"] {
                command = "new_project_from_template"
                args = ["directory": root.appendingPathComponent("mechanism_library/\(name)").path, "name": name]
            } else if let template = source["vehicle_project_template"] as? [String: String],
                      let directory = template["directory"], let name = template["name"] {
                command = "new_project_from_template"
                args = ["directory": app.appendingPathComponent(directory).path, "name": name]
            } else { throw HostError("无法读取工程模板") }
            item["open"] = ["command": command, "arguments": args] as Object
            return item
        }
        return try json(prepared)
    }

    func runs() throws -> [Object] {
        let fm = FileManager.default
        var list: [Object] = []
        for project in try fm.contentsOfDirectory(at: results, includingPropertiesForKeys: [.isDirectoryKey], options: .skipsHiddenFiles) {
            guard (try? project.resourceValues(forKeys: [.isDirectoryKey]).isDirectory) == true else { continue }
            for run in try fm.contentsOfDirectory(at: project, includingPropertiesForKeys: nil, options: .skipsHiddenFiles)
                where fm.fileExists(atPath: run.appendingPathComponent("COMPLETE").path) {
                list.append(["project_name": project.lastPathComponent, "result_directory": run.path])
            }
        }
        return list.sorted { ($0["result_directory"] as? String ?? "") < ($1["result_directory"] as? String ?? "") }
    }

    func validate(_ request: Object, command: String) throws {
        // The packaged web UI can name only its own documents and the bundled model library.
        func check(_ value: Any?, under allowed: [URL]) throws {
            guard let path = value as? String, path.hasPrefix("/"), !path.contains("\0") else {
                throw HostError("文件路径无效")
            }
            let canonical = URL(fileURLWithPath: path).standardizedFileURL.resolvingSymlinksInPath().path
            guard allowed.contains(where: { parent in
                let base = parent.standardizedFileURL.resolvingSymlinksInPath().path
                return canonical == base || canonical.hasPrefix(base + "/")
            }) else { throw HostError("仅支持本机工程目录与内置资源") }
        }
        if command == "freeze_project" || command == "open_vehicle" {
            throw HostError("请使用示例或本机工程")
        }
        if let directory = request["directory"] {
            try check(directory, under: [command == "new_project_from_template" ? root : projects])
        }
        if let path = request["result_directory"] { try check(path, under: [results]) }
        if let name = request["name"] as? String,
           ["save_vehicle_project_as", "open_vehicle_project", "new_project_from_template"].contains(command),
           !Self.validName(name) {
            throw HostError("请输入有效的工程名称")
        }
        if let path = request["file"] {
            try check(path, under: command == "new_project_from_example" ? [root] : [projects])
        }
        if let definition = request["definition"] as? Object {
            if let path = definition["file"] { try check(path, under: [projects, root]) }
            if let path = definition["data_file"] { try check(path, under: [root]) }
        }
        for (key, value) in request where key.hasSuffix("_path") && value is String {
            try check(value, under: [root, projects])
        }
    }

    static func validName(_ name: String) -> Bool {
        !name.isEmpty && ![".", ".."].contains(name) && !name.contains("/") && !name.contains("\0")
    }
}

// One stable editing and result-reading session per web view, off the main actor.
// Only strings cross the actor boundary. Preserve request IDs, revisions, errors and undo history.
actor ModelingHost {
    private let paths: Locations
    private var session: Engine?
    private var latest: SimulationJob?
    private var sequence = 0
    private static let resultCommands: Set<String> = [
        "open_result", "list_channels", "read_curves", "read_sample", "read_scene", "read_scene_frames"
    ]

    init(paths: Locations) { self.paths = paths }

    func request(route: String, body: String) throws -> String {
        if session == nil {
            try paths.prepare()
            session = try Engine(root: paths.root)
        }
        guard let session else { throw HostError("无法初始化引擎") }
        switch route {
        case "project_starting_points": return try paths.startingPoints()
        case "vehicle_projects_directory": return try json(["directory": paths.projects.path])
        case "command": break
        default: throw HostError("未知的本地请求")
        }
        let message = try object(body)
        guard let command = message["command"] as? String, let id = message["id"] as? Int else {
            throw HostError("缺少命令或请求编号")
        }
        do {
            try paths.validate(message, command: command)
            switch command {
            case "list_results": return try reply(id, ["results": paths.runs()])
            case "get_job": break
            case "start_job":
                guard latest?.running != true else { throw HostError("已有任务正在运行") }
                let started = ContinuousClock.now
                let folder = paths.scratch.appendingPathComponent(UUID().uuidString)
                let frozen = folder.appendingPathComponent("project")
                try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
                var submitted = false
                defer { if !submitted { try? FileManager.default.removeItem(at: folder) } }
                let command = try json(["command": "freeze_project", "id": id, "directory": frozen.path] as Object)
                let answer = try session.exchange(command)
                let response = try object(answer)
                guard response["ok"] as? Bool == true else { return answer }
                guard let project = response["result"] as? Object, let name = project["name"] as? String,
                      Locations.validName(name), let file = project["file"] as? String else {
                    throw HostError("无法创建仿真快照")
                }
                sequence += 1
                let job = try SimulationJob(id: sequence, paths: paths, folder: folder, file: file, name: name, started: started)
                latest = job
                job.start()
                submitted = true
            case "clear_job":
                guard let active = latest, active.id == message["job_id"] as? Int, !active.running else {
                    throw HostError("请等待当前任务完成")
                }
                latest = nil
            case "cancel_job": throw HostError("此版引擎未提供中途停止功能")
            default:
                return try session.exchange(body, result: Self.resultCommands.contains(command))
            }
            let report: Any = latest.map { $0.report as Any } ?? NSNull()
            return try reply(id, ["job": report])
        } catch {
            return try refusal(id, error.localizedDescription)
        }
    }
}
