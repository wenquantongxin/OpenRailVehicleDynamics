import Foundation

// Link this check with the app's ORVDSession.swift and pass ORVDData and a fresh work directory.
@main
enum TimingChecks {
    static func main() throws {
        let args = CommandLine.arguments
        guard args.count == 3 else { throw ORVDError("Expected DATA and WORK directories") }
        let root = URL(fileURLWithPath: args[1], isDirectory: true)
        let output = URL(fileURLWithPath: args[2], isDirectory: true)
        let cases = [("three_car", 1.0, 2001), ("double_pendulum", 10.0, 1001),
                     ("GZ18_aar6_curve", 7.0, 14001)]
        for (example, duration, samples) in cases {
            let work = output.appendingPathComponent(example)
            let start = ContinuousClock.now
            let run = try ORVDRun.calculate(root: root, work: work, example: example)
            let measured = TimedRun(run: run, elapsed: start.duration(to: .now))
            let file = work.appendingPathComponent("run/performance.json")
            let json = try JSONSerialization.jsonObject(with: Data(contentsOf: file)) as? [String: Any]
            guard let details = json?["numerical_timings"] as? [String: Any],
                  let advance = details["advance_wall_seconds"] as? Double,
                  let integrated = run.integrationSeconds, integrated > 0,
                  abs(integrated - advance) < 1e-12,
                  let simulated = run.simulatedSeconds, abs(simulated - duration) < 1e-9,
                  run.samples == samples, run.frames > 0, !run.curves.isEmpty,
                  measured.totalSeconds >= integrated,
                  let solverFactor = measured.realTimeFactor(for: integrated),
                  let fullFactor = measured.realTimeFactor(for: measured.totalSeconds),
                  abs(solverFactor * advance - duration) < 1e-9,
                  abs(fullFactor * measured.totalSeconds - duration) < 1e-9,
                  measured.realTimeFactor(for: nil) == nil,
                  measured.realTimeFactor(for: 0) == nil,
                  measured.realTimeFactor(for: .nan) == nil,
                  measured.realTimeFactor(for: -2) == nil,
                  TimedRun(run: run, elapsed: .milliseconds(1250)).totalSeconds == 1.25
            else { throw ORVDError("Timing mismatch for " + example) }
            if example == "three_car" { precondition(run.bodies == 51 && run.curves.count == 2) }
            print(example, run.bodies, run.samples, simulated, integrated, measured.totalSeconds,
                  solverFactor, fullFactor)
        }
        let stub = output.appendingPathComponent("unavailable")
        try FileManager.default.createDirectory(at: stub, withIntermediateDirectories: true)
        precondition(ORVDRun.integrationTime(in: stub) == nil)
        for badReport in ["{}", "invalid", #"{"advance_wall_seconds":-1}"#] {
            try Data(badReport.utf8).write(to: stub.appendingPathComponent("performance.json"))
            precondition(ORVDRun.integrationTime(in: stub) == nil)
        }
        print("Timing checks passed")
    }
}
