import Foundation
import ORVDEngine

// The compute queue owns a second handle and a frozen project. The only shared
// mutable value is the job report, copied under lock when the UI asks for it.
final class SimulationJob: @unchecked Sendable {
    let id: Int
    private let paths: Locations
    private let scratch: URL
    private let file: String
    private let output: URL
    private let started: ContinuousClock.Instant
    private let lock = NSLock()
    private var state: Object
    var report: Object { lock.withLock { state } }
    var running: Bool { lock.withLock { state["status"] as? String == "running" } }

    init(id: Int, paths: Locations, folder: URL, file: String, name: String, started: ContinuousClock.Instant) throws {
        self.id = id
        self.paths = paths
        self.scratch = folder
        self.file = file
        self.started = started
        let parent = paths.results.appendingPathComponent(name)
        try FileManager.default.createDirectory(at: parent, withIntermediateDirectories: true)
        let stamp = Date().ISO8601Format(.iso8601(timeZone: .gmt, includingFractionalSeconds: true))
            .replacingOccurrences(of: ":", with: "-")
        output = parent.appendingPathComponent("\(stamp)-\(id)")
        state = ["job_id": id, "project_name": name, "phase": "check", "status": "running",
                 "time_seconds": NSNull(), "end_time_seconds": NSNull(),
                 "result_directory": NSNull(), "failure_record": NSNull(), "reason": NSNull()]
    }

    func start() {
        DispatchQueue.global(qos: .userInitiated).async { [self] in
            do {
                let event = try runFrozen()
                update(event)
                guard event["phase"] as? String == "complete",
                      FileManager.default.fileExists(atPath: output.appendingPathComponent("COMPLETE").path) else {
                    let error = (event["error"] as? Object)?["message"] as? String
                    throw HostError(event["reason"] as? String ?? error ?? "求解失败")
                }
                let timing = timingSummary(seconds: event["accepted_time_seconds"] as? Double)
                lock.withLock {
                    state["result_directory"] = output.path
                    state["reason"] = event["stopped_by_constraints"] ?? NSNull()
                    state["timing"] = timing
                    state["status"] = "completed"
                }
            } catch {
                lock.withLock {
                    state["phase"] = "failed"
                    state["status"] = "failed"
                    state["reason"] = error.localizedDescription
                }
            }
        }
    }

    private func runFrozen() throws -> Object {
        defer { try? FileManager.default.removeItem(at: scratch) }
        let worker = try Engine(root: paths.root)
        return try withExtendedLifetime(worker) {
            let root = scratch.appendingPathComponent("project")
            let context = Unmanaged.passUnretained(self).toOpaque()
            guard let raw = orvd_simulate(worker.handle, file, root.path, output.path, { raw, context in
                guard let context, let raw, let event = try? object(String(cString: raw)) else { return }
                Unmanaged<SimulationJob>.fromOpaque(context).takeUnretainedValue().update(event)
            }, context) else { throw HostError("没有收到求解器结果") }
            return try object(String(cString: raw))
        }
    }

    private func update(_ event: Object) {
        lock.withLock {
            if let phase = event["phase"] as? String { state["phase"] = phase }
            if let time = event["accepted_time_seconds"] as? Double { state["time_seconds"] = time }
            if let end = event["terminal_time_seconds"] as? Double { state["end_time_seconds"] = end }
        }
    }

    // Total covers freezing and publication, independent of the web UI's polling time.
    private func timingSummary(seconds: Double?) -> String {
        let parts = started.duration(to: .now).components
        let elapsed = Double(parts.seconds) + Double(parts.attoseconds) / 1e18
        let perf = output.appendingPathComponent("performance.json")
        let data = try? Data(contentsOf: perf)
        let stats = data.flatMap { try? JSONSerialization.jsonObject(with: $0) as? Object }
        func metric(_ time: Double?) -> String {
            guard let time, time.isFinite, time >= 0 else { return "—" }
            let duration = String(format: "%.3f s", time)
            guard let seconds, seconds.isFinite, time > 0 else { return duration }
            return duration + String(format: " (%.2f×)", seconds / time)
        }
        return "纯积分 \(metric(stats?["advance_wall_seconds"] as? Double)) · 总耗时 \(metric(elapsed))"
    }
}
