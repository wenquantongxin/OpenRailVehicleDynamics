// Apple-only test host for the statically linked engine.
import SwiftUI
import Charts

@main
struct EngineLab: App {
    var body: some Scene { WindowGroup { RunView() } }
}

private struct RunView: View {
    @State private var example = "three_car"
    @State private var lengthMM = 1100
    @State private var busy = false
    @State private var completed: TimedRun?
    @State private var failure: String?

    var body: some View {
        NavigationStack {
            Form {
                Section("模型") {
                    Picker("示例", selection: $example) {
                        Text("三车编组").tag("three_car")
                        Text("GZ18 · 直线").tag("GZ18")
                        Text("GZ18 · R300 / AAR6 · 7 s").tag("GZ18_aar6_curve")
                        Text("独立旋转车轮").tag("IRW")
                        Text("虚拟轨道列车").tag("VTT")
                        Text("弹簧四连杆").tag("spring_four_bar")
                        Text("受电弓").tag("pantograph")
                        Text("双摆").tag("double_pendulum")
                        Text("齿轮摆").tag("geared_pendulum")
                        Text("正交双滑块").tag("orthogonal_sliders")
                        Text("矩形 Bricard 机构").tag("rectangular_bricard")
                        Text("抛起的蝶形螺母").tag("thrown_wing_nut")
                    }
                    if example == "spring_four_bar" {
                        Stepper(value: $lengthMM, in: 600...1300, step: 10) {
                            LabeledContent("连杆端点", value: "\(lengthMM) mm")
                                .monospacedDigit()
                        }
                        Text("锁定曲柄并重新闭合。端点修改不调整质量和转动惯量。")
                            .font(.footnote).foregroundStyle(.secondary)
                    }
                    if busy {
                        ProgressView("本机求解中…")
                    } else {
                        Button(action: calculate) {
                            Label("运行仿真", systemImage: "play.fill").font(.headline)
                        }
                    }
                }
                .disabled(busy)
                .onChange(of: example) { reset() }
                .onChange(of: lengthMM) { reset() }
                if let failure {
                    Section("求解诊断") { Text(failure).font(.footnote).textSelection(.enabled) }
                }
                if let completed {
                    let result = completed.run
                    PerformanceSection(measurement: completed)
                    Section("仿真结果") {
                        LabeledContent("刚体", value: String(result.bodies))
                        LabeledContent("采样点", value: String(result.samples))
                        LabeledContent("回放帧", value: String(result.frames))
                        ForEach(result.closure.indices, id: \.self) { i in
                            Text(result.closure[i]).font(.caption.monospacedDigit())
                        }
                    }
                    ForEach(result.curves.indices, id: \.self) { i in
                        let curve = result.curves[i]
                        Section {
                            Text(curve.channel).font(.caption).textSelection(.enabled)
                            Chart {
                                ForEach(curve.segments.indices, id: \.self) { part in
                                    let points = curve.segments[part]
                                    ForEach(points.indices, id: \.self) { index in
                                        LineMark(x: .value("时间", points[index].time),
                                                 y: .value("读数", points[index].value),
                                                 series: .value("段", part))
                                    }
                                }
                            }
                            .chartXAxisLabel("时间 (s)").chartYAxisLabel(curve.unit)
                            .chartYScale(domain: .automatic(includesZero: false))
                            .foregroundStyle(.teal).frame(height: 192)
                        }
                    }
                }
            }
            .navigationTitle("ORVD 引擎测试")
        }
    }

    private func reset() { completed = nil; failure = nil }

    private func calculate() {
        guard !busy else { return }
        let start = ContinuousClock.now
        reset()
        guard let root = Bundle.main.resourceURL?.appendingPathComponent("ORVDData") else {
            failure = "未找到模型资源"
            return
        }
        let folder = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
        let choice = example
        let value = lengthMM == 900 ? nil : Double(lengthMM) / 1000
        busy = true
        Task { @MainActor in
            defer { busy = false }
            do {
                let run = try await Task.detached(priority: .userInitiated) {
                    defer { try? FileManager.default.removeItem(at: folder) }
                    return try ORVDRun.calculate(root: root, work: folder, example: choice, link: value)
                }.value
                completed = TimedRun(run: run, elapsed: start.duration(to: .now))
            } catch {
                failure = error.localizedDescription
            }
        }
    }
}

private struct PerformanceSection: View {
    let measurement: TimedRun

    var body: some View {
        let run = measurement.run
        Section {
            LabeledContent("仿真时长", value: duration(run.simulatedSeconds))
            LabeledContent("纯积分耗时", value: duration(run.integrationSeconds))
            LabeledContent("积分实时系数", value: factor(run.integrationSeconds))
            LabeledContent("总耗时", value: duration(measurement.totalSeconds))
            LabeledContent("总实时系数", value: factor(measurement.totalSeconds))
        } header: {
            Text("性能统计")
        } footer: {
            Text("实时系数 = 仿真时长 ÷ 对应耗时。1× 表示与实时等速。总耗时从点击运行算到结果就绪。")
        }
        .monospacedDigit()
    }

    private func duration(_ seconds: Double?) -> String {
        guard let seconds, seconds.isFinite, seconds >= 0 else { return "—" }
        if seconds < 0.1 {
            return (seconds * 1000).formatted(.number.precision(.fractionLength(3))) + " ms"
        }
        return seconds.formatted(.number.precision(.fractionLength(3))) + " s"
    }

    private func factor(_ seconds: Double?) -> String {
        guard let value = measurement.realTimeFactor(for: seconds) else { return "—" }
        if value > 0 && value < 0.001 { return "<0.001×" }
        return value.formatted(.number.precision(.fractionLength(3))) + "×"
    }
}
