import SwiftUI

struct OperatorDashboardView: View {
    @ObservedObject var controller: CellController

    var body: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: 12) {
                header
                feedPanel
                guideCard
                eoatStrip
                bayStrip
                signalRow
                beltRow
                controlsCard
                telemetryCard
                hardwareCard
            }
            .padding(14)
        }
        .background(Color(red: 0.086, green: 0.110, blue: 0.141))
    }

    private var header: some View {
        HStack {
            VStack(alignment: .leading, spacing: 2) {
                Text("Robot Cell Dashboard")
                    .font(.headline)
                    .foregroundStyle(.white)
                Text("7-DOF Automotive Door Pick & Fit")
                    .font(.caption)
                    .foregroundStyle(Color(red: 0.56, green: 0.63, blue: 0.71))
            }
            Spacer()
            Text(controller.isBusy ? "ACTIVE" : "IDLE")
                .font(.caption.weight(.bold))
                .padding(.horizontal, 8)
                .padding(.vertical, 4)
                .background(controller.isBusy ? Color.orange.opacity(0.25) : Color.green.opacity(0.22))
                .foregroundStyle(controller.isBusy ? Color.orange : Color.green)
                .clipShape(Capsule())
        }
    }

    private var feedPanel: some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack {
                Text("Door feed")
                    .font(.caption.weight(.semibold))
                    .foregroundStyle(.white)
                Spacer()
                Text(controller.feedMode.label)
                    .font(.caption)
                    .foregroundStyle(.secondary)
            }
            HStack(spacing: 8) {
                ForEach(FeedMode.allCases) { mode in
                    Button(mode.label) { controller.setFeedMode(mode) }
                        .buttonStyle(FeedToggleStyle(active: controller.feedMode == mode))
                }
            }
        }
        .padding(10)
        .background(cardBackground)
    }

    private var guideCard: some View {
        VStack(alignment: .leading, spacing: 8) {
            Text("Operator Guide")
                .font(.caption.weight(.semibold))
                .foregroundStyle(.white)
            labeled("Now", controller.nowText)
            labeled("Next", controller.nextText)
            if let blocked = controller.blockedText, controller.isBusy || controller.feedMode == .conveyor {
                labeled("Blocked", blocked, valueColor: Color.orange)
            }
            HStack {
                Text(progressLabel)
                    .font(.caption2)
                    .foregroundStyle(.secondary)
                Spacer()
                Text("\(Int(controller.cycleProgress * 100))%")
                    .font(.caption2.monospacedDigit())
                    .foregroundStyle(.secondary)
            }
            ProgressView(value: controller.cycleProgress)
                .tint(Color.orange)
            VStack(alignment: .leading, spacing: 3) {
                ForEach(controller.stepperPhases) { phase in
                    HStack(spacing: 6) {
                        Circle()
                            .fill(stepColor(phase))
                            .frame(width: 7, height: 7)
                        Text(phase.stepperLabel ?? phase.rawValue)
                            .font(.caption2)
                            .foregroundStyle(phase == controller.cellPhase ? Color.white : Color(red: 0.70, green: 0.76, blue: 0.84))
                    }
                }
            }
        }
        .padding(10)
        .background(cardBackground)
    }

    private var eoatStrip: some View {
        let st = controller.active
        return HStack(spacing: 8) {
            pill("Vacuum", st.vacuumOn ? "ON" : "OFF", on: st.vacuumOn)
            pill("Clamps", st.clampsClosed ? "CLOSED" : "OPEN", on: st.clampsClosed)
            pill("Payload", st.payloadLabel, on: st.carrying)
        }
    }

    private var bayStrip: some View {
        HStack(spacing: 8) {
            ForEach(controller.stations) { st in
                VStack(alignment: .leading, spacing: 4) {
                    Text("Bay \(st.id) · \(st.id == 0 ? "Blue" : "Crimson")")
                        .font(.caption2.weight(.semibold))
                        .foregroundStyle(st.paint)
                    Text(st.bayState)
                        .font(.caption)
                        .foregroundStyle(.white)
                    Text("Door #\(st.doorInstance)")
                        .font(.caption2)
                        .foregroundStyle(.secondary)
                }
                .padding(8)
                .frame(maxWidth: .infinity, alignment: .leading)
                .background(cardBackground)
            }
            VStack(alignment: .leading, spacing: 4) {
                Text("Car fit")
                    .font(.caption2.weight(.semibold))
                    .foregroundStyle(.white)
                Text(controller.stations.allSatisfy(\.doorFitted) ? "Both sides fitted" : "Fitting")
                    .font(.caption)
                    .foregroundStyle(.white)
                Text("BIW-\(String(format: "%02d", controller.biwIndex))")
                    .font(.caption2)
                    .foregroundStyle(.secondary)
            }
            .padding(8)
            .frame(maxWidth: .infinity, alignment: .leading)
            .background(cardBackground)
        }
    }

    private var signalRow: some View {
        HStack {
            Text("Signal")
                .font(.caption)
                .foregroundStyle(.secondary)
            Text(controller.andon.label)
                .font(.caption.weight(.bold))
                .padding(.horizontal, 8)
                .padding(.vertical, 3)
                .background(controller.andon.color.opacity(0.25))
                .foregroundStyle(controller.andon.color)
                .clipShape(Capsule())
            Text(controller.andon.detail)
                .font(.caption)
                .foregroundStyle(.white)
            Spacer()
        }
    }

    private var beltRow: some View {
        HStack(alignment: .top) {
            Text("Belt")
                .font(.caption)
                .foregroundStyle(.secondary)
            Text(controller.beltStatus)
                .font(.caption)
                .foregroundStyle(.white)
            Spacer()
        }
    }

    private var controlsCard: some View {
        VStack(alignment: .leading, spacing: 8) {
            Text("Cell Controls")
                .font(.caption.weight(.semibold))
                .foregroundStyle(.white)
            Text(controller.actionFeedback)
                .font(.caption)
                .foregroundStyle(Color.orange)

            if let title = controller.confirmTitle {
                VStack(alignment: .leading, spacing: 6) {
                    Text(title).font(.caption.weight(.bold)).foregroundStyle(.white)
                    Text(controller.confirmDetail ?? "")
                        .font(.caption)
                        .foregroundStyle(.secondary)
                    HStack {
                        Button("Confirm") { controller.resolveConfirm(true) }
                            .buttonStyle(.borderedProminent)
                            .tint(.red)
                        Button("Cancel") { controller.resolveConfirm(false) }
                    }
                }
                .padding(8)
                .background(Color.red.opacity(0.12))
                .clipShape(RoundedRectangle(cornerRadius: 8))
            }

            Toggle("Auto-Demo Loop (same-side line feed)", isOn: $controller.autoDemo)
                .font(.caption)
                .toggleStyle(.checkbox)

            HStack {
                Button("Pick & Fit") { controller.requestPickAndFit() }
                    .keyboardShortcut("p", modifiers: [])
                    .buttonStyle(.borderedProminent)
                    .tint(.orange)
                Button("Abort") { controller.requestAbort() }
                    .keyboardShortcut(.escape, modifiers: [])
                    .disabled(!controller.isBusy)
                Button("Home") { controller.requestHome() }
                    .keyboardShortcut("h", modifiers: [])
                Button(controller.active.doorLatched ? "Unlatch" : "Latch") { controller.toggleLatch() }
                    .keyboardShortcut("l", modifiers: [])
                    .disabled(!controller.canLatch)
                Button("Reset") { controller.requestReset() }
                    .keyboardShortcut("r", modifiers: [])
            }

            Picker("Stock", selection: Binding(
                get: { controller.selectedBay },
                set: { controller.selectBay($0) }
            )) {
                Text("Bay 0: Blue Primer").tag(0)
                Text("Bay 1: Crimson Finish").tag(1)
            }
            .pickerStyle(.menu)

            labeledSlider("Speed", value: $controller.cycleSpeed, range: 0.4...2.0, format: { String(format: "%.2fx", $0) })
            labeledSlider("Belt", value: $controller.beltSpeed, range: 0.10...0.55, format: { String(format: "%.2f m/s", $0) })
                .disabled(controller.feedMode != .conveyor)
            labeledSlider("Car X", value: $controller.carXOffset, range: -0.12...0.12, format: { String(format: "%+.3f m", $0) })
            labeledSlider("Car Y", value: $controller.carYOffset, range: -0.08...0.08, format: { String(format: "%+.3f m", $0) })
        }
        .padding(10)
        .background(cardBackground)
    }

    private var telemetryCard: some View {
        let st = controller.active
        return VStack(alignment: .leading, spacing: 6) {
            Text("Cycle & Fit Telemetry")
                .font(.caption.weight(.semibold))
                .foregroundStyle(.white)
            Text("PHASE: \(controller.cellPhase.rawValue)")
                .font(.caption.monospaced())
                .foregroundStyle(Color.orange)
            kv("Vacuum / Clamps", "\(st.vacuumOn ? "ON" : "OFF") / \(st.clampsClosed ? "CLOSED" : "OPEN")")
            kv("Hinges / Latch", "\(st.doorFitted ? "SEATED" : "OPEN") / \(st.doorLatched ? "LATCHED" : "OPEN")")
            kv("Cycle / Completed", String(format: "%.2f s / %d done", controller.cycleClock, controller.completedCycles))
            kv("Verification", st.phase == .done || st.doorFitted ? "PASS" : "PENDING")
            kv("TCP (X, Y, Z)", String(format: "%+.3f, %+.3f, %+.3f m", st.tcpX, st.tcpY, st.tcpZ))
            kv("Radial Reach", String(format: "%.3f m (%.0f%%)", controller.tcpReach, 100 * controller.tcpReach / CellConstants.maxReach))
            kv("Carried Payload", String(format: "%.2f kg", controller.payloadKg))
        }
        .padding(10)
        .background(cardBackground)
    }

    private var hardwareCard: some View {
        VStack(alignment: .leading, spacing: 6) {
            Text("Cell & Hardware Dimensions")
                .font(.caption.weight(.semibold))
                .foregroundStyle(.white)
            kv("DOFs", "7 (1 Rail + 6 Arm) + 2 Clamps")
            kv("Door Size", "480 × 44 × 475 mm (6.50 kg)")
            kv("Hinge Pin Pitch", "140 mm")
            kv("Max Reach", "1.016 m")
            Text("Keys: P Pick · H Home · L Latch · R Reset · A Auto · Esc Abort")
                .font(.caption2)
                .foregroundStyle(.secondary)
        }
        .padding(10)
        .background(cardBackground)
    }

    private var progressLabel: String {
        let steps = controller.stepperPhases
        if let idx = steps.firstIndex(of: controller.cellPhase) {
            return "Step \(idx + 1) / \(steps.count)"
        }
        return "Idle"
    }

    private var cardBackground: some View {
        RoundedRectangle(cornerRadius: 8)
            .fill(Color(red: 0.110, green: 0.141, blue: 0.184))
            .overlay(
                RoundedRectangle(cornerRadius: 8)
                    .stroke(Color(red: 0.169, green: 0.212, blue: 0.275), lineWidth: 1)
            )
    }

    private func labeled(_ k: String, _ v: String, valueColor: Color = .white) -> some View {
        HStack(alignment: .top) {
            Text(k)
                .font(.caption2.weight(.semibold))
                .foregroundStyle(.secondary)
                .frame(width: 52, alignment: .leading)
            Text(v)
                .font(.caption)
                .foregroundStyle(valueColor)
            Spacer()
        }
    }

    private func pill(_ k: String, _ v: String, on: Bool) -> some View {
        VStack(alignment: .leading, spacing: 3) {
            Text(k).font(.caption2).foregroundStyle(.secondary)
            Text(v)
                .font(.caption.weight(.semibold))
                .foregroundStyle(on ? Color.green : Color.secondary)
        }
        .padding(8)
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(cardBackground)
    }

    private func kv(_ k: String, _ v: String) -> some View {
        HStack {
            Text(k).font(.caption2).foregroundStyle(.secondary)
            Spacer()
            Text(v).font(.caption.monospaced()).foregroundStyle(.white)
        }
    }

    private func labeledSlider(_ title: String, value: Binding<Double>, range: ClosedRange<Double>, format: (Double) -> String) -> some View {
        HStack {
            Text(title)
                .font(.caption)
                .foregroundStyle(.secondary)
                .frame(width: 48, alignment: .leading)
            Slider(value: value, in: range)
            Text(format(value.wrappedValue))
                .font(.caption.monospacedDigit())
                .foregroundStyle(.white)
                .frame(width: 72, alignment: .trailing)
        }
    }

    private func stepColor(_ phase: CellPhase) -> Color {
        if phase == controller.cellPhase { return .orange }
        let steps = controller.stepperPhases
        guard let current = steps.firstIndex(of: controller.cellPhase),
              let idx = steps.firstIndex(of: phase) else { return .gray.opacity(0.4) }
        return idx < current ? .green : .gray.opacity(0.4)
    }
}

private struct FeedToggleStyle: ButtonStyle {
    var active: Bool
    func makeBody(configuration: Configuration) -> some View {
        configuration.label
            .font(.caption.weight(.semibold))
            .padding(.horizontal, 12)
            .padding(.vertical, 6)
            .background(active ? Color.orange : Color.white.opacity(0.06))
            .foregroundStyle(active ? Color.black : Color.white)
            .clipShape(RoundedRectangle(cornerRadius: 6))
            .opacity(configuration.isPressed ? 0.8 : 1)
    }
}
