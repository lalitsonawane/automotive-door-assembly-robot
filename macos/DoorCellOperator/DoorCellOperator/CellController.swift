import Combine
import Foundation
import SwiftUI

@MainActor
final class CellController: ObservableObject {
    @Published var feedMode: FeedMode = .rack
    @Published var selectedBay: Int = 0
    @Published var autoDemo: Bool = true
    @Published var cycleSpeed: Double = 1.0
    @Published var beltSpeed: Double = CellConstants.defaultBelt
    @Published var carXOffset: Double = 0.0
    @Published var carYOffset: Double = 0.0
    @Published var stations: [StationSnapshot] = []
    @Published var biwIndex: Int = 1
    @Published var carX: Double = 0.0
    @Published var linePhase: CellPhase? = nil
    @Published var completedCycles: Int = 0
    @Published var cycleClock: TimeInterval = 0
    @Published var actionFeedback: String = "Ready — Rack feed"
    @Published var confirmTitle: String? = nil
    @Published var confirmDetail: String? = nil

    private var timer: AnyCancellable?
    private var lastTick = Date()
    private var lineElapsed: TimeInterval = 0
    private var pendingConfirm: (() -> Void)?
    private var nextDoorId: [Int] = [1, 1]
    private var runningCycle: Bool = false

    init() {
        resetStations(keepIds: false)
        startClock()
        if autoDemo {
            startPickAndFit(bay: selectedBay, fromAuto: true)
        }
    }

    var active: StationSnapshot { stations[selectedBay] }

    var andon: AndonSignal {
        if linePhase == .departCar || linePhase == .clearStation || linePhase == .arriveBiw {
            return .amber
        }
        if stations.allSatisfy({ $0.doorFitted }) {
            return .green
        }
        return .red
    }

    var cellPhase: CellPhase {
        if let linePhase { return linePhase }
        let focused = stations[selectedBay].phase
        if focused != .idle && focused != .done { return focused }
        if let busy = stations.first(where: { $0.phase != .idle && $0.phase != .done }) {
            return busy.phase
        }
        if stations.allSatisfy({ $0.phase == .done }) { return .done }
        return .idle
    }

    var nowText: String { cellPhase.nowText }
    var nextText: String { cellPhase.nextText }

    var blockedText: String? {
        let st = stations[selectedBay]
        if feedMode == .conveyor && !st.doorReady && st.phase == .idle {
            return "Door not yet at pick window"
        }
        if st.phase.isCycleMotion || st.phase == .waitConveyor {
            return "Cycle active on \(st.shortLabel)"
        }
        return st.blocked
    }

    var stepperPhases: [CellPhase] {
        var steps: [CellPhase] = []
        if feedMode == .conveyor { steps.append(.waitConveyor) }
        steps.append(contentsOf: [
            .prePick, .approachPick, .grasp, .liftFromStock, .retractFromStock,
            .swingToCar, .preFitAlign, .insertDoor, .seatAndLatch, .seatSettle,
            .releaseAndRetract, .returnHome, .verifySettled, .done,
        ])
        if feedMode == .conveyor {
            steps.append(contentsOf: [.departCar, .clearStation, .arriveBiw])
        }
        return steps
    }

    var cycleProgress: Double {
        let steps = stepperPhases
        guard let idx = steps.firstIndex(of: cellPhase) else {
            return cellPhase == .idle ? 0 : 1
        }
        return Double(idx + 1) / Double(steps.count)
    }

    var beltStatus: String {
        if feedMode == .rack { return "Rack feed — static cradles" }
        let st = stations[selectedBay]
        if st.carrying { return "Door #\(st.doorInstance) held on EOAT · belt still running" }
        if st.doorReady { return "Door #\(st.doorInstance) at pick window" }
        return "Door #\(st.doorInstance) approaching · \(String(format: "%.2f", beltSpeed)) m/s"
    }

    var payloadKg: Double { stations.contains(where: { $0.carrying }) ? CellConstants.doorMass : 0 }

    var tcpReach: Double {
        let st = active
        let robotY = CellConstants.robotY[st.id]
        let dx = st.tcpX
        let dy = st.tcpY - robotY
        return min(CellConstants.maxReach, hypot(dx, dy))
    }

    func startClock() {
        lastTick = Date()
        timer = Timer.publish(every: 1.0 / 30.0, on: .main, in: .common)
            .autoconnect()
            .sink { [weak self] now in
                self?.tick(now: now)
            }
    }

    func setFeedMode(_ mode: FeedMode) {
        guard mode != feedMode else { return }
        if isBusy {
            requestConfirm(
                title: "Change door feed?",
                detail: "Abort the active cycle and switch to \(mode.label) feed."
            ) { [weak self] in
                self?.abortInternal()
                self?.applyFeedMode(mode)
            }
            return
        }
        applyFeedMode(mode)
    }

    func selectBay(_ bay: Int) {
        selectedBay = min(max(bay, 0), 1)
        actionFeedback = "Stock bay \(selectedBay) selected"
    }

    func requestPickAndFit() {
        if isBusy {
            requestConfirm(
                title: "Restart cycle?",
                detail: "Abort the active cycle and start Pick & Fit on bay \(selectedBay)."
            ) { [weak self] in
                guard let self else { return }
                self.abortInternal()
                self.startPickAndFit(bay: self.selectedBay, fromAuto: false)
            }
            return
        }
        startPickAndFit(bay: selectedBay, fromAuto: false)
    }

    func requestAbort() {
        guard isBusy else {
            actionFeedback = "Nothing to abort"
            return
        }
        requestConfirm(
            title: "Abort cycle?",
            detail: "Stop Auto-Demo, restore doors, and idle the arm."
        ) { [weak self] in
            self?.autoDemo = false
            self?.abortInternal()
        }
    }

    func requestHome() {
        if stations[selectedBay].carrying {
            requestConfirm(
                title: "Home with payload?",
                detail: "A door is still on the EOAT. Home anyway and keep the payload?"
            ) { [weak self] in
                self?.beginHoming()
            }
            return
        }
        beginHoming()
    }

    func toggleLatch() {
        let i = selectedBay
        guard stations[i].doorFitted, stations[i].phase == .idle || stations[i].phase == .done else {
            actionFeedback = "Latch stays disabled until a fitted door is idle"
            return
        }
        stations[i].doorLatched.toggle()
        actionFeedback = stations[i].doorLatched ? "Door latched on B-pillar" : "Door unlatched — swinging on A-pillar hinges"
        if !stations[i].doorLatched {
            stations[i].doorYaw = stations[i].id == 0 ? 0.55 : -0.55
        } else {
            stations[i].doorYaw = 0
        }
    }

    func requestReset() {
        if isBusy {
            requestConfirm(
                title: "Reset cell?",
                detail: "Restore feed, idle the arms, and clear fitted doors."
            ) { [weak self] in
                self?.autoDemo = false
                self?.fullReset()
            }
            return
        }
        fullReset()
    }

    func resolveConfirm(_ yes: Bool) {
        let work = pendingConfirm
        confirmTitle = nil
        confirmDetail = nil
        pendingConfirm = nil
        if yes { work?() }
        else { actionFeedback = "Cancelled" }
    }

    var isBusy: Bool {
        linePhase != nil || stations.contains { phaseIsBusy($0.phase) }
    }

    var canLatch: Bool {
        let st = stations[selectedBay]
        return st.doorFitted && (st.phase == .idle || st.phase == .done) && linePhase == nil
    }

    private func applyFeedMode(_ mode: FeedMode) {
        feedMode = mode
        resetStations(keepIds: false)
        carX = 0
        linePhase = nil
        actionFeedback = mode == .rack ? "Rack feed — doors in static cradles" : "Conveyor feed — doors ride the belts"
        if autoDemo {
            startPickAndFit(bay: selectedBay, fromAuto: true)
        }
    }

    private func startPickAndFit(bay: Int, fromAuto: Bool) {
        selectedBay = bay
        var st = stations[bay]
        if feedMode == .conveyor && !st.doorReady {
            st.phase = .waitConveyor
            st.phaseElapsed = 0
            stations[bay] = st
            runningCycle = true
            actionFeedback = fromAuto
                ? "Auto-Demo waiting for door at bay \(bay) pick window"
                : "Blocked: door not yet at pick window"
            return
        }
        beginPhase(.prePick, on: bay)
        runningCycle = true
        cycleClock = 0
        actionFeedback = fromAuto ? "Auto-Demo Pick & Fit · bay \(bay)" : "Pick & Fit started · bay \(bay)"
    }

    private func abortInternal() {
        linePhase = .aborting
        lineElapsed = 0
        for i in stations.indices {
            stations[i].phase = .aborting
            stations[i].phaseElapsed = 0
            stations[i].carrying = false
            stations[i].vacuumOn = false
            stations[i].clampsClosed = false
        }
        actionFeedback = "Aborting — restoring feed"
    }

    private func beginHoming() {
        linePhase = nil
        for i in stations.indices where phaseIsBusy(stations[i].phase) || stations[i].phase == .idle {
            stations[i].phase = .homing
            stations[i].phaseElapsed = 0
        }
        actionFeedback = "Homing arms"
    }

    private func fullReset() {
        linePhase = nil
        runningCycle = false
        cycleClock = 0
        carX = 0
        biwIndex = 1
        completedCycles = 0
        resetStations(keepIds: false)
        actionFeedback = "Cell reset"
        if autoDemo { startPickAndFit(bay: selectedBay, fromAuto: true) }
    }

    private func requestConfirm(title: String, detail: String, work: @escaping () -> Void) {
        confirmTitle = title
        confirmDetail = detail
        pendingConfirm = work
    }

    private func tick(now: Date) {
        let dt = min(0.08, now.timeIntervalSince(lastTick))
        lastTick = now
        let scaled = dt * max(0.4, cycleSpeed)

        if runningCycle { cycleClock += dt }

        advanceConveyors(dt: dt)
        advanceLine(dt: scaled)
        for i in stations.indices {
            advanceStation(i, dt: scaled)
            updateArmPose(i)
        }
        maybeAutoContinue()
    }

    private func advanceConveyors(dt: TimeInterval) {
        guard feedMode == .conveyor, linePhase != .aborting else { return }
        for i in stations.indices {
            var st = stations[i]
            if st.carrying || st.doorFitted { continue }
            if !st.doorReady {
                st.doorX += beltSpeed * dt
                if st.doorX >= st.pickX - CellConstants.pickTol {
                    st.doorX = st.pickX
                    st.doorReady = true
                }
            } else {
                st.doorX = st.pickX
            }
            st.doorY = CellConstants.conveyorY[i]
            st.doorZ = CellConstants.conveyorDoorZ
            stations[i] = st
        }
    }

    private func advanceLine(dt: TimeInterval) {
        guard let phase = linePhase else { return }
        lineElapsed += dt
        let carTarget: Double
        switch phase {
        case .departCar: carTarget = CellConstants.carDepartX
        case .clearStation: carTarget = CellConstants.carDepartX
        case .arriveBiw: carTarget = 0
        case .aborting: carTarget = carX
        default: carTarget = carX
        }

        switch phase {
        case .departCar:
            carX += (carTarget - carX) * min(1, dt / 0.35)
            for i in stations.indices {
                stations[i].phase = .departCar
                if stations[i].doorFitted {
                    stations[i].doorX = carX
                    stations[i].doorY = CellConstants.carBaseY + CellConstants.carDoorRelY[i] + carYOffset
                }
            }
            if lineElapsed >= CellPhase.departCar.duration {
                linePhase = .clearStation
                lineElapsed = 0
                carX = CellConstants.carDepartX
            }
        case .clearStation:
            for i in stations.indices {
                stations[i].doorFitted = false
                stations[i].doorLatched = false
                stations[i].doorYaw = 0
                stations[i].phase = .clearStation
                spawnDoor(on: i, atPick: false)
            }
            if lineElapsed >= CellPhase.clearStation.duration {
                linePhase = .arriveBiw
                lineElapsed = 0
                carX = CellConstants.carArriveX
                biwIndex += 1
            }
        case .arriveBiw:
            carX += (0 - carX) * min(1, dt / 0.40)
            for i in stations.indices { stations[i].phase = .arriveBiw }
            if lineElapsed >= CellPhase.arriveBiw.duration {
                carX = 0
                linePhase = nil
                for i in stations.indices {
                    stations[i].phase = .idle
                    stations[i].phaseElapsed = 0
                }
                runningCycle = false
                actionFeedback = "BIW-\(String(format: "%02d", biwIndex)) arrived — waiting for doors"
            }
        case .aborting:
            if lineElapsed >= CellPhase.aborting.duration {
                linePhase = nil
                runningCycle = false
                resetStations(keepIds: true)
                actionFeedback = "Aborted — feed restored"
            }
        default:
            break
        }
    }

    private func advanceStation(_ i: Int, dt: TimeInterval) {
        var st = stations[i]
        if linePhase != nil && linePhase != .aborting { return }

        if st.phase == .waitConveyor {
            if st.doorReady {
                beginPhase(.prePick, on: i)
            }
            return
        }

        if st.phase == .homing {
            st.phaseElapsed += dt
            if st.phaseElapsed >= CellPhase.homing.duration {
                st.phase = .idle
                st.phaseElapsed = 0
                st.railX = 0
            }
            stations[i] = st
            return
        }

        guard st.phase.isCycleMotion else { return }
        st.phaseElapsed += dt
        applyPhaseEffects(&st)
        if st.phaseElapsed >= st.phase.duration {
            stations[i] = st
            advanceToNextPhase(on: i)
            return
        }
        stations[i] = st
    }

    private func applyPhaseEffects(_ st: inout StationSnapshot) {
        switch st.phase {
        case .grasp:
            st.vacuumOn = true
            st.clampsClosed = true
            st.carrying = true
            st.doorReady = false
        case .liftFromStock, .retractFromStock, .swingToCar, .preFitAlign, .insertDoor:
            st.carrying = true
            st.vacuumOn = true
            st.clampsClosed = true
            st.doorX = st.tcpX
            st.doorY = st.tcpY
            st.doorZ = st.tcpZ
        case .seatAndLatch:
            st.carrying = true
            st.doorFitted = true
            st.doorX = carX + carXOffset
            st.doorY = CellConstants.carBaseY + CellConstants.carDoorRelY[st.id] + carYOffset
            st.doorZ = CellConstants.stockDoorZ
            st.doorYaw = 0
        case .releaseAndRetract:
            st.vacuumOn = false
            st.clampsClosed = false
            st.carrying = false
            st.doorFitted = true
            st.doorLatched = true
        case .returnHome, .verifySettled:
            st.carrying = false
            st.vacuumOn = false
            st.clampsClosed = false
        default:
            break
        }
    }

    private func advanceToNextPhase(on i: Int) {
        let current = stations[i].phase
        let next: CellPhase
        switch current {
        case .prePick: next = .approachPick
        case .approachPick: next = .grasp
        case .grasp: next = .liftFromStock
        case .liftFromStock: next = .retractFromStock
        case .retractFromStock: next = .swingToCar
        case .swingToCar: next = .preFitAlign
        case .preFitAlign: next = .insertDoor
        case .insertDoor: next = .seatAndLatch
        case .seatAndLatch: next = .seatSettle
        case .seatSettle: next = .releaseAndRetract
        case .releaseAndRetract: next = .returnHome
        case .returnHome: next = .verifySettled
        case .verifySettled: next = .done
        default: next = .idle
        }
        beginPhase(next, on: i)
        if next == .done {
            completedCycles += 1
            runningCycle = false
            actionFeedback = "Bay \(i) fit verified on BIW-\(String(format: "%02d", biwIndex))"
        }
    }

    private func maybeAutoContinue() {
        if linePhase != nil { return }
        let bothDone = stations.allSatisfy { $0.phase == .done || $0.doorFitted }
        if feedMode == .conveyor, bothDone, stations[selectedBay].phase == .done {
            linePhase = .departCar
            lineElapsed = 0
            runningCycle = true
            actionFeedback = "Both sides fitted — departing BIW-\(String(format: "%02d", biwIndex))"
            return
        }
        guard autoDemo, !isBusy else { return }
        if stations[selectedBay].phase == .done || stations[selectedBay].phase == .idle {
            if stations[selectedBay].doorFitted && feedMode == .rack {
                stations[selectedBay].doorFitted = false
                stations[selectedBay].doorLatched = false
                spawnDoor(on: selectedBay, atPick: true)
            }
            if stations[selectedBay].phase == .done && feedMode == .rack {
                stations[selectedBay].phase = .idle
            }
            if stations[selectedBay].phase == .idle {
                startPickAndFit(bay: selectedBay, fromAuto: true)
            }
        }
    }

    private func beginPhase(_ phase: CellPhase, on i: Int) {
        stations[i].phase = phase
        stations[i].phaseElapsed = 0
        stations[i].blocked = nil
    }

    private func updateArmPose(_ i: Int) {
        var st = stations[i]
        let t = st.phase.duration > 0 ? min(1, st.phaseElapsed / st.phase.duration) : 1
        let pickX = st.pickX
        let pickY = feedMode == .conveyor ? CellConstants.conveyorY[i] : CellConstants.stockDoorY[i]
        let pickZ = feedMode == .conveyor ? CellConstants.conveyorDoorZ : CellConstants.stockDoorZ
        let fitX = carX + carXOffset
        let fitY = CellConstants.carBaseY + CellConstants.carDoorRelY[i] + carYOffset
        let homeY = CellConstants.robotY[i]
        let side: Double = i == 0 ? -1 : 1

        var x = 0.0
        var y = homeY + side * 0.22
        var z = CellConstants.homeTCPZ
        var rail = 0.0

        switch st.phase {
        case .prePick, .waitConveyor:
            x = lerp(0, pickX, t)
            y = lerp(homeY + side * 0.22, pickY - side * 0.08, t)
            z = lerp(CellConstants.homeTCPZ, pickZ + 0.06, t)
            rail = lerp(0, pickX, t)
        case .approachPick, .grasp:
            x = pickX
            y = pickY
            z = pickZ
            rail = pickX
        case .liftFromStock:
            x = pickX
            y = pickY
            z = lerp(pickZ, pickZ + 0.10, t)
            rail = pickX
        case .retractFromStock:
            x = pickX
            y = lerp(pickY, homeY + side * 0.18, t)
            z = pickZ + 0.10
            rail = pickX
        case .swingToCar:
            x = lerp(pickX, fitX, t)
            y = lerp(homeY + side * 0.18, fitY, t)
            z = lerp(pickZ + 0.10, CellConstants.stockDoorZ + 0.04, t)
            rail = lerp(pickX, fitX, t)
        case .preFitAlign, .insertDoor, .seatAndLatch, .seatSettle:
            x = fitX
            y = fitY
            z = CellConstants.stockDoorZ
            rail = fitX
        case .releaseAndRetract:
            x = fitX
            y = lerp(fitY, homeY + side * 0.18, t)
            z = lerp(CellConstants.stockDoorZ, CellConstants.homeTCPZ, t)
            rail = lerp(fitX, 0, t)
        case .returnHome, .homing, .verifySettled, .idle, .done, .aborting:
            x = lerp(st.tcpX, 0, min(1, t + 0.15))
            y = homeY + side * 0.22
            z = CellConstants.homeTCPZ
            rail = lerp(st.railX, 0, min(1, t + 0.15))
        case .departCar, .clearStation, .arriveBiw:
            x = 0
            y = homeY + side * 0.22
            z = CellConstants.homeTCPZ
            rail = 0
        }

        st.tcpX = x
        st.tcpY = y
        st.tcpZ = z
        st.railX = max(-0.55, min(0.55, rail))

        if st.carrying {
            st.doorX = st.tcpX
            st.doorY = st.tcpY
            st.doorZ = st.tcpZ
            st.doorYaw = (st.phase == .swingToCar) ? (i == 0 ? 0.4 * t : -0.4 * t) : 0
        } else if st.doorFitted {
            st.doorX = carX + carXOffset
            st.doorY = CellConstants.carBaseY + CellConstants.carDoorRelY[i] + carYOffset
            st.doorZ = CellConstants.stockDoorZ
        }
        stations[i] = st
    }

    private func resetStations(keepIds: Bool) {
        stations = [0, 1].map { i in
            if !keepIds { nextDoorId[i] = 1 }
            return makeStation(i, doorId: nextDoorId[i], atPick: feedMode == .rack)
        }
        if feedMode == .conveyor {
            for i in stations.indices {
                stations[i].doorX = CellConstants.spawnX[i]
                stations[i].doorY = CellConstants.conveyorY[i]
                stations[i].doorZ = CellConstants.conveyorDoorZ
                stations[i].doorReady = false
            }
        }
    }

    private func spawnDoor(on i: Int, atPick: Bool) {
        nextDoorId[i] += 1
        let id = nextDoorId[i]
        var st = stations[i]
        if atPick || feedMode == .rack {
            st.doorX = st.pickX
            st.doorY = CellConstants.stockDoorY[i]
            st.doorZ = CellConstants.stockDoorZ
            st.doorReady = true
        } else {
            st.doorX = CellConstants.spawnX[i]
            st.doorY = CellConstants.conveyorY[i]
            st.doorZ = CellConstants.conveyorDoorZ
            st.doorReady = false
        }
        st.doorInstance = id
        st.doorFitted = false
        st.doorLatched = false
        st.doorYaw = 0
        stations[i] = st
    }

    private func makeStation(_ i: Int, doorId: Int, atPick: Bool) -> StationSnapshot {
        let pickX = CellConstants.stockBayX[i]
        return StationSnapshot(
            id: i,
            phase: .idle,
            phaseElapsed: 0,
            vacuumOn: false,
            clampsClosed: false,
            carrying: false,
            doorFitted: false,
            doorLatched: false,
            doorReady: atPick || feedMode == .rack,
            doorInstance: doorId,
            doorX: atPick || feedMode == .rack ? pickX : CellConstants.spawnX[i],
            doorY: feedMode == .conveyor ? CellConstants.conveyorY[i] : CellConstants.stockDoorY[i],
            doorZ: feedMode == .conveyor ? CellConstants.conveyorDoorZ : CellConstants.stockDoorZ,
            doorYaw: 0,
            railX: 0,
            tcpX: 0,
            tcpY: CellConstants.robotY[i] + (i == 0 ? -0.22 : 0.22),
            tcpZ: CellConstants.homeTCPZ,
            pickX: pickX,
            stockY: CellConstants.stockDoorY[i],
            fitY: CellConstants.carBaseY + CellConstants.carDoorRelY[i],
            shortLabel: i == 0 ? "Bay 0 Right" : "Bay 1 Left",
            paintName: i == 0 ? "Blue Primer" : "Crimson Finish",
            paint: i == 0 ? Color(red: 0.14, green: 0.42, blue: 0.78) : Color(red: 0.74, green: 0.16, blue: 0.18),
            blocked: nil
        )
    }

    private func phaseIsBusy(_ phase: CellPhase) -> Bool {
        switch phase {
        case .idle, .done: return false
        default: return true
        }
    }

    private func lerp(_ a: Double, _ b: Double, _ t: Double) -> Double {
        a + (b - a) * min(max(t, 0), 1)
    }
}
