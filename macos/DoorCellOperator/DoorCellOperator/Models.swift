import Foundation
import SwiftUI

enum FeedMode: String, CaseIterable, Identifiable {
    case rack
    case conveyor

    var id: String { rawValue }

    var label: String {
        switch self {
        case .rack: return "Rack"
        case .conveyor: return "Conveyor"
        }
    }
}

enum AndonSignal: String {
    case red
    case amber
    case green

    var label: String { rawValue.uppercased() }

    var detail: String {
        switch self {
        case .red: return "Hold next BIW — fitting required"
        case .amber: return "Settle / arrive transition"
        case .green: return "Both sides fitted — next BIW may advance"
        }
    }

    var color: Color {
        switch self {
        case .red: return Color(red: 0.86, green: 0.22, blue: 0.22)
        case .amber: return Color(red: 0.91, green: 0.73, blue: 0.22)
        case .green: return Color(red: 0.19, green: 0.77, blue: 0.46)
        }
    }
}

enum CellPhase: String, CaseIterable, Identifiable {
    case idle = "IDLE"
    case waitConveyor = "WAIT_CONVEYOR"
    case prePick = "PRE_PICK"
    case approachPick = "APPROACH_PICK"
    case grasp = "GRASP"
    case liftFromStock = "LIFT_FROM_STOCK"
    case retractFromStock = "RETRACT_FROM_STOCK"
    case swingToCar = "SWING_TO_CAR"
    case preFitAlign = "PRE_FIT_ALIGN"
    case insertDoor = "INSERT_DOOR"
    case seatAndLatch = "SEAT_AND_LATCH"
    case seatSettle = "SEAT_SETTLE"
    case releaseAndRetract = "RELEASE_AND_RETRACT"
    case returnHome = "RETURN_HOME"
    case verifySettled = "VERIFY_SETTLED"
    case done = "DONE"
    case departCar = "DEPART_CAR"
    case clearStation = "CLEAR_STATION"
    case arriveBiw = "ARRIVE_BIW"
    case homing = "HOMING"
    case aborting = "ABORTING"

    var id: String { rawValue }

    var stepperLabel: String? {
        switch self {
        case .waitConveyor: return "0. Wait belt"
        case .prePick: return "1. Pre-pick"
        case .approachPick: return "2. Approach"
        case .grasp: return "3. Grasp"
        case .liftFromStock: return "4. Lift"
        case .retractFromStock: return "5. Retract"
        case .swingToCar: return "6. Swing"
        case .preFitAlign: return "7. Align"
        case .insertDoor: return "8. Insert"
        case .seatAndLatch: return "9. Seat"
        case .seatSettle: return "10. Settle"
        case .releaseAndRetract: return "11. Release"
        case .returnHome: return "12. Home"
        case .verifySettled: return "13. Verify"
        case .done: return "14. Done"
        case .departCar: return "15. Depart BIW"
        case .clearStation: return "16. Clear / spawn"
        case .arriveBiw: return "17. Arrive BIW"
        case .idle, .homing, .aborting: return nil
        }
    }

    var nowText: String {
        switch self {
        case .idle: return "Idle — cell ready"
        case .waitConveyor: return "Waiting for conveyor door at pick window"
        case .prePick: return "Moving to pre-pick standoff at stock"
        case .approachPick: return "Approaching door pickup pad"
        case .grasp: return "Grasping — vacuum & clamps engaging"
        case .liftFromStock: return "Lifting door from pick station"
        case .retractFromStock: return "Retracting carried door from pick station"
        case .swingToCar: return "Swinging door toward car aperture"
        case .preFitAlign: return "Aligning door to car body opening"
        case .insertDoor: return "Inserting door into the aperture"
        case .seatAndLatch: return "Seating hinges and closing latch"
        case .seatSettle: return "Settling fitted door"
        case .releaseAndRetract: return "Releasing EOAT and retracting"
        case .returnHome: return "Returning arm to home"
        case .verifySettled: return "Verifying settled door pose"
        case .done: return "Cycle complete — door fitted"
        case .departCar: return "Fitted BIW departing station (+X)"
        case .clearStation: return "Station clear — next door spawning upstream"
        case .arriveBiw: return "Empty BIW arriving at station (−X)"
        case .homing: return "Homing arm"
        case .aborting: return "Aborting cycle and restoring feed"
        }
    }

    var nextText: String {
        switch self {
        case .idle: return "Press Pick & Fit, or leave Auto-Demo on"
        case .waitConveyor: return "Approach & grasp when the door arrives"
        case .prePick: return "Linear approach to the door pickup pad"
        case .approachPick: return "Vacuum ON and clamps close (grasp)"
        case .grasp: return "Lift door clear of the feed / cradle"
        case .liftFromStock: return "Retract clear of rack / conveyor"
        case .retractFromStock: return "Swing 180° across cell toward the car"
        case .swingToCar: return "Align door parallel to A/B pillars"
        case .preFitAlign: return "Insert door into the aperture"
        case .insertDoor: return "Seat hinges and latch"
        case .seatAndLatch: return "Settle, then release the EOAT"
        case .seatSettle: return "Release vacuum and retract"
        case .releaseAndRetract: return "Return the arm home"
        case .returnHome: return "Verify settled pose"
        case .verifySettled: return "Mark cycle done"
        case .done: return "Conveyor: depart BIW · Rack: next Pick & Fit"
        case .departCar: return "Clear station and release next door upstream"
        case .clearStation: return "Empty BIW arrives from −X"
        case .arriveBiw: return "Wait for door at pick window, then Pick & Fit"
        case .homing: return "Idle when the arm reaches home"
        case .aborting: return "Idle after feed restore"
        }
    }

    var duration: TimeInterval {
        switch self {
        case .idle, .done: return 0
        case .waitConveyor: return 0
        case .prePick: return 1.15
        case .approachPick: return 0.85
        case .grasp: return 0.55
        case .liftFromStock: return 0.70
        case .retractFromStock: return 0.80
        case .swingToCar: return 1.20
        case .preFitAlign: return 0.70
        case .insertDoor: return 0.85
        case .seatAndLatch: return 0.55
        case .seatSettle: return 0.45
        case .releaseAndRetract: return 0.70
        case .returnHome: return 0.90
        case .verifySettled: return 0.40
        case .departCar: return 1.40
        case .clearStation: return 0.70
        case .arriveBiw: return 1.30
        case .homing: return 0.80
        case .aborting: return 0.60
        }
    }

    var isCycleMotion: Bool {
        switch self {
        case .prePick, .approachPick, .grasp, .liftFromStock, .retractFromStock,
             .swingToCar, .preFitAlign, .insertDoor, .seatAndLatch, .seatSettle,
             .releaseAndRetract, .returnHome, .verifySettled:
            return true
        default:
            return false
        }
    }
}

struct StationSnapshot: Identifiable {
    let id: Int
    var phase: CellPhase
    var phaseElapsed: TimeInterval
    var vacuumOn: Bool
    var clampsClosed: Bool
    var carrying: Bool
    var doorFitted: Bool
    var doorLatched: Bool
    var doorReady: Bool
    var doorInstance: Int
    var doorX: Double
    var doorY: Double
    var doorZ: Double
    var doorYaw: Double
    var railX: Double
    var tcpX: Double
    var tcpY: Double
    var tcpZ: Double
    var pickX: Double
    var stockY: Double
    var fitY: Double
    var shortLabel: String
    var paintName: String
    var paint: Color
    var blocked: String?

    var payloadLabel: String {
        carrying ? "Door #\(doorInstance) · 6.50 kg" : "Empty"
    }

    var bayState: String {
        if doorFitted { return doorLatched ? "Fitted · latched" : "Fitted · unlatched" }
        if carrying { return "On EOAT" }
        if doorReady { return "At pick window" }
        if phase == .waitConveyor { return "Approaching" }
        return "In rack"
    }
}

enum CellConstants {
    static let stockBayX: [Double] = [-0.34, 0.34]
    static let carBaseY = 0.86
    static let robotY: [Double] = [0.0, 1.72]
    static let stockDoorY: [Double] = [-0.58, 2.30]
    static let stockDoorZ = 0.48
    static let carDoorRelY: [Double] = [-0.34, 0.34]
    static let conveyorY: [Double] = [-0.60, 2.32]
    static let conveyorDoorZ = 0.540
    static let spawnX: [Double] = [-2.20, -1.45]
    static let pickTol = 0.030
    static let defaultBelt = 0.28
    static let carWaitX = -1.95
    static let carDepartX = 3.35
    static let carArriveX = -3.35
    static let maxReach = 1.016
    static let doorMass = 6.50
    static let homeTCPZ = 0.62
}
